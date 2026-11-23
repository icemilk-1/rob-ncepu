"""Canonical signed occupancy map, conservative masks and shared grid A*.

Unknown and occupied cells receive identical metric inflation. No start/goal
clearing, snapping, radius reduction or map mutation is permitted here.
"""
import hashlib
import heapq
import math
import threading
from collections import OrderedDict
from concurrent.futures import Future
import numpy as np


#: uint8 occupancy byte -> 1 when the cell blocks inflation. ``255`` is the
#: unknown cell; >=50 is occupied. Unknown may follow the caller's policy.
_BLOCK_UNKNOWN = bytes(
    1 if ((byte - 256 if byte > 127 else byte) < 0
          or (byte - 256 if byte > 127 else byte) >= 50) else 0
    for byte in range(256))
_BLOCK_KNOWN = bytes(
    1 if (byte - 256 if byte > 127 else byte) >= 50 else 0
    for byte in range(256))


def obstacle_bits(data, unknown_blocks=True):
    """Map a uint8 occupancy raster to a read-only 0/1 obstacle raster."""
    return bytes(data).translate(_BLOCK_UNKNOWN if unknown_blocks else _BLOCK_KNOWN)


#: Process-wide inflation cache: the same map snapshot and radius is inflated
#: once, no matter which consumer (explorer, planner, navigator) asks first.
INFLATION_CACHE_SIZE = 4
_INFLATION_CACHE = OrderedDict()
_INFLATION_INFLIGHT = {}
_INFLATION_LOCK = threading.Lock()


class ExplorationGrid(object):
    def __init__(self,width,height,resolution,origin,data,frame_id='map',session_id='map',
                 revision=None,native_blocked=None,edge_allowed=None):
        self.width,self.height=int(width),int(height)
        self.resolution=float(resolution)
        self.origin=tuple(float(x) for x in origin)
        if (min(self.width,self.height)<=0 or self.resolution<=0 or
                not all(math.isfinite(x) for x in (self.resolution,)+self.origin) or len(self.origin)!=3):
            raise ValueError('Invalid map geometry')
        values=np.asarray(data,dtype=np.int16).reshape(self.height,self.width)
        if np.any((values < -1)|(values>100)):raise ValueError('Occupancy must be -1 or 0..100')
        self.data=(values.astype(np.int16)&255).astype(np.uint8).tobytes()
        self._blocked_cache={}
        self.frame_id,self.name,self.session_id=str(frame_id),str(frame_id),str(session_id)
        self.revision=revision
        self.native_blocked=None if native_blocked is None else np.asarray(native_blocked,bool).reshape(values.shape).copy()
        self.edge_allowed=edge_allowed
        self.identity=hashlib.sha256(bytes(self.data)+repr((self.width,self.height,self.resolution,self.origin,
            self.frame_id,self.session_id)).encode()).hexdigest()
        if self.native_blocked is not None:
            self.native_blocked.flags.writeable=False

    def contains_cell(self,x,y):return 0<=x<self.width and 0<=y<self.height
    def at(self,x,y):
        if not self.contains_cell(x,y):return -1
        v=self.data[y*self.width+x];return v-256 if v>127 else v
    def is_free(self,x,y):return 0<=self.at(x,y)<50
    def world_to_cell(self,x,y):
        dx,dy=x-self.origin[0],y-self.origin[1];c,s=math.cos(self.origin[2]),math.sin(self.origin[2])
        return ((c*dx+s*dy)/self.resolution,(-s*dx+c*dy)/self.resolution)
    def world_to_index(self,x,y):
        u,v=self.world_to_cell(x,y);return math.floor(u),math.floor(v)
    def cell_center(self,x,y):
        u,v=(x+.5)*self.resolution,(y+.5)*self.resolution;c,s=math.cos(self.origin[2]),math.sin(self.origin[2])
        return self.origin[0]+c*u-s*v,self.origin[1]+s*u+c*v


def _squared_distances(values):
    # Same exact separable squared Euclidean transform as the frozen Host.
    sites=[];boundaries=[]
    for i,value in enumerate(values):
        if math.isinf(value):continue
        boundary=-math.inf
        while sites:
            previous=sites[-1]
            boundary=((value+i*i-values[previous]-previous*previous)/(2*(i-previous)))
            if boundary>boundaries[-1]:break
            sites.pop();boundaries.pop()
        if not sites:boundary=-math.inf
        sites.append(i);boundaries.append(boundary)
    if not sites:return [math.inf]*len(values)
    result=[];site=0
    for i in range(len(values)):
        while site+1<len(sites) and boundaries[site+1]<i:site+=1
        source=sites[site];result.append(values[source]+(i-source)**2)
    return result


def _inflate_bits(width, height, radius_cells, bits):
    """Dilate a 0/1 obstacle raster by the exact Euclidean radius.

    Vectorised with numpy on purpose: the previous pure-Python transform held
    the GIL for ~0.6 s on a live 250x250 map, which starved the bridge lease
    keepalive thread and dropped control every time the mask was recomputed.
    """
    if radius_cells <= 0.:
        return bits
    obstacles = np.frombuffer(bits, dtype=np.uint8).reshape(height, width) != 0
    columns = np.arange(width, dtype=np.int64)
    far = width + height + 1
    left = np.where(obstacles, columns, -far)
    np.maximum.accumulate(left, axis=1, out=left)
    left_distance = np.where(left >= 0, columns - left, far)
    right = np.where(obstacles, columns, far)
    right = np.minimum.accumulate(right[:, ::-1], axis=1)[:, ::-1]
    right_distance = np.where(right <= width, right - columns, far)
    horizontal = np.minimum(left_distance, right_distance).astype(np.int64)
    horizontal *= horizontal
    # Separable transform: min over rows of (horizontal + dy^2). Offsets beyond
    # the radius cannot change the mask, so the vertical search is bounded.
    limit = int(math.ceil(radius_cells)) + 1
    limit_squared = radius_cells * radius_cells + 1e-9
    best = np.full((height, width), np.inf)
    for offset in range(-limit, limit + 1):
        candidate = np.full((height, width), np.inf)
        if offset > 0:
            candidate[offset:, :] = horizontal[:height - offset, :]
        elif offset < 0:
            candidate[:height + offset, :] = horizontal[-offset:, :]
        else:
            candidate[:, :] = horizontal
        candidate += float(offset * offset)
        np.minimum(best, candidate, out=best)
    return (best <= limit_squared).astype(np.uint8).tobytes()


def shared_inflation(width, height, resolution, radius_m, obstacle_raster,
                     unknown_blocks=True):
    """Return the inflated 0/1 mask for one grid snapshot (process-wide cache).

    The key is the geometry, the radius, the unknown-region policy and the full
    obstacle raster, so a republished or timestamp-only map hits the cache while
    an in-place obstacle change misses immediately. A concurrent cold request
    for the same key waits for the single computing thread; hits for other keys
    keep working meanwhile.
    """
    width, height = int(width), int(height)
    resolution, radius_m = float(resolution), float(radius_m)
    if min(width, height) <= 0 or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Invalid map geometry')
    if not math.isfinite(radius_m) or radius_m < 0:
        raise ValueError('Invalid inflation radius')
    bits = bytes(obstacle_raster)
    if len(bits) != width * height:
        raise ValueError('Obstacle raster does not match its dimensions')
    key = (width, height, resolution, radius_m, bool(unknown_blocks), bits)
    with _INFLATION_LOCK:
        cached = _INFLATION_CACHE.get(key)
        if cached is not None:
            _INFLATION_CACHE.move_to_end(key)
            return cached
        inflight = _INFLATION_INFLIGHT.get(key)
        if inflight is None:
            inflight = Future()
            _INFLATION_INFLIGHT[key] = inflight
            owner = True
        else:
            owner = False
    if not owner:
        return inflight.result()
    try:
        result = _inflate_bits(width, height, radius_m / resolution, bits)
        with _INFLATION_LOCK:
            _INFLATION_CACHE[key] = result
            _INFLATION_CACHE.move_to_end(key)
            while len(_INFLATION_CACHE) > INFLATION_CACHE_SIZE:
                _INFLATION_CACHE.popitem(last=False)
        inflight.set_result(result)
        return result
    except BaseException as error:
        inflight.set_exception(error)
        raise
    finally:
        with _INFLATION_LOCK:
            _INFLATION_INFLIGHT.pop(key, None)


def blocked_mask(grid,radius_m,allow_unknown=False):
    radius_m=float(radius_m)
    if not math.isfinite(radius_m) or radius_m<0:raise ValueError('Invalid inflation radius')
    key=(radius_m,bool(allow_unknown))
    if key in grid._blocked_cache:return grid._blocked_cache[key]
    result=shared_inflation(grid.width,grid.height,grid.resolution,radius_m,
                            obstacle_bits(grid.data,unknown_blocks=not allow_unknown),True)
    if grid.native_blocked is not None:
        result=bytes(a or bool(b) for a,b in zip(result,grid.native_blocked.ravel()))
    grid._blocked_cache[key]=result
    return result


def neighbors(grid,cell,blocked):
    x,y=cell
    for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
        nx,ny=x+dx,y+dy
        if not grid.contains_cell(nx,ny) or blocked[ny*grid.width+nx]:continue
        if dx and dy and (blocked[y*grid.width+nx] or blocked[ny*grid.width+x]):continue
        if grid.edge_allowed is not None and not grid.edge_allowed(cell,(nx,ny)):continue
        yield (nx,ny),grid.resolution*(math.sqrt(2.) if dx and dy else 1.)


def search(grid,start,blocked,goal=None,targets=None,max_distance=math.inf):
    """One shared search: A* for a goal; Dijkstra for candidate reachability."""
    if not grid.contains_cell(*start) or blocked[start[1]*grid.width+start[0]]:return {},{}
    costs={start:0.};parents={};pending=None if targets is None else set(targets)
    heuristic=lambda cell:0. if goal is None else math.hypot(cell[0]-goal[0],cell[1]-goal[1])*grid.resolution
    queue=[(heuristic(start),0.,start)]
    while queue:
        _,cost,cell=heapq.heappop(queue)
        if cost!=costs[cell]:continue
        if goal is not None and cell==goal:break
        if pending is not None:
            pending.discard(cell)
            if not pending:break
        for nxt,step in neighbors(grid,cell,blocked):
            value=cost+step
            if value>max_distance+1e-9:continue
            if value<costs.get(nxt,math.inf):
                costs[nxt]=value;parents[nxt]=cell;heapq.heappush(queue,(value+heuristic(nxt),value,nxt))
    return costs,parents


def reconstruct(grid,start,goal,parents):
    cells=[goal]
    while cells[-1]!=start:
        if cells[-1] not in parents:return []
        cells.append(parents[cells[-1]])
    cells.reverse();return [grid.cell_center(*cell) for cell in cells]


def line_clear(grid,blocked,a,b):
    """Bounded supercover traversal, including corner side cells.

    Endpoint near-ties must never advance a completed axis beyond its end cell.
    This fixes the deterministic empty-map false rejection in the old Host DDA.
    """
    ax,ay=grid.world_to_cell(*a);bx,by=grid.world_to_cell(*b)
    x,y=math.floor(ax),math.floor(ay);ex,ey=math.floor(bx),math.floor(by)
    def free(u,v):return grid.contains_cell(u,v) and not blocked[v*grid.width+u]
    if not free(x,y) or not free(ex,ey):return False
    dx,dy=bx-ax,by-ay;sx=1 if dx>0 else -1;sy=1 if dy>0 else -1
    tx=abs(1./dx) if dx else math.inf;ty=abs(1./dy) if dy else math.inf
    nx=((x+1-ax) if dx>0 else (ax-x))*tx if dx else math.inf
    ny=((y+1-ay) if dy>0 else (ay-y))*ty if dy else math.inf
    for _ in range(abs(ex-x)+abs(ey-y)+2):
        if (x,y)==(ex,ey):return True
        tie=abs(nx-ny)<1e-12
        if tie:
            if not free(x+sx,y) or not free(x,y+sy):return False
            # Keep conservative side-cell checks, but terminate at the actual
            # mapped endpoint rather than walking past it due to roundoff.
            if x!=ex:x+=sx;nx+=tx
            if y!=ey:y+=sy;ny+=ty
        elif (nx<ny and x!=ex) or y==ey:
            x+=sx;nx+=tx
        else:y+=sy;ny+=ty
        if not free(x,y):return False
    return (x,y)==(ex,ey)


def start_bubble_mask(grid, blocked, start, start_inflate_m, radius_m, start_exit_m=None,
                      allow_unknown=False):
    """Reapply a smaller self-inflation inside the robot's start-exit zone.

    The robot physically occupies this zone, so ``start_inflate_m`` applies
    there (radius 0 = raw obstacle mask); every cell outside keeps the strict
    ``radius_m`` inflation. ``start_exit_m`` is the zone radius and defaults to
    ``max(0.5, 3 * start_inflate_m)``. The shared strict mask is never mutated.
    """
    try:
        bubble = float(start_inflate_m or 0.)
        radius_m = float(radius_m)
    except (TypeError, ValueError):
        return blocked
    if not (0. < bubble < radius_m):
        return blocked
    try:
        region = float(start_exit_m) if start_exit_m else max(.5, 3. * bubble)
    except (TypeError, ValueError):
        region = max(.5, 3. * bubble)
    region = max(region, bubble)
    if not grid.contains_cell(*start):
        return blocked
    if not blocked[start[1] * grid.width + start[0]]:
        return blocked
    inner = blocked_mask(grid, bubble, allow_unknown=allow_unknown)
    cells = int(math.ceil(region / grid.resolution))
    adjusted = bytearray(blocked)
    for y in range(max(0, start[1] - cells), min(grid.height, start[1] + cells + 1)):
        for x in range(max(0, start[0] - cells), min(grid.width, start[0] + cells + 1)):
            if (x - start[0]) ** 2 + (y - start[1]) ** 2 <= cells * cells:
                adjusted[y * grid.width + x] = inner[y * grid.width + x]
    return bytes(adjusted)


def plan_path(grid,start_xy,goal_xy,radius_m, diagnose_start=False, start_inflate_m=0.,
              start_exit_m=None, allow_unknown=False):
    blocked=blocked_mask(grid,radius_m,allow_unknown=allow_unknown);start=grid.world_to_index(*start_xy);goal=grid.world_to_index(*goal_xy)
    blocked=start_bubble_mask(grid,blocked,start,start_inflate_m,radius_m,start_exit_m,
                              allow_unknown=allow_unknown)
    for label,cell in [('start',start),('goal',goal)]:
        if not grid.contains_cell(*cell):return dict(status=label+'_out_of_map',path=[])
        if blocked[cell[1]*grid.width+cell[0]]:
            result = dict(status=label+'_blocked', path=[])
            if label == 'start' and diagnose_start:
                result['start_diagnosis'] = start_diagnosis(
                    grid, start_xy, radii=(radius_m,), precomputed={radius_m: blocked})
            elif label == 'goal':
                # Same evidence as a blocked start, recorded for the requested
                # goal so an operator can see which occupied/unknown cells and
                # which inflation radius caused the refusal.  The mask and the
                # map are read-only here; nothing is cleared or shrunk.
                result['goal_diagnosis'] = goal_diagnosis(
                    grid, goal_xy, radius_m, precomputed={radius_m: blocked})
            return result
    costs,parents=search(grid,start,blocked,goal=goal)
    if goal not in costs:return dict(status='unreachable',path=[])
    result=path_from_search(grid,start_xy,goal_xy,parents,blocked)
    if result['status']=='path_found':result['cost_m']=float(costs[goal])
    return result


def path_from_search(grid,start_xy,goal_xy,parents,blocked):
    """Reuse the same settled reachability tree instead of running A* again."""
    start=grid.world_to_index(*start_xy);goal=grid.world_to_index(*goal_xy)
    path=reconstruct(grid,start,goal,parents)
    if not path:return dict(status='unreachable',path=[])
    path[0]=tuple(start_xy)
    if len(path)==1:path.append(tuple(goal_xy))
    else:path[-1]=tuple(goal_xy)
    # Bound smoothing work, preserving supercover and every native terrain edge.
    if grid.edge_allowed is None:
        simplified=[path[0]];i=0
        while i<len(path)-1:
            j=min(len(path)-1,i+40)
            while j>i+1 and not line_clear(grid,blocked,path[i],path[j]):j-=1
            if not line_clear(grid,blocked,path[i],path[j]):return dict(status='path_geometry_rejected',path=[])
            simplified.append(path[j]);i=j
        path=simplified
    return dict(status='path_found',path=path)


def start_diagnosis(grid,pose,radii=(.30,.45),precomputed=None,tf_valid=None,
                    sensor_fresh=None,dynamic_cells=(),static_cells=(),self_cells=()):
    if pose is None or not all(math.isfinite(float(x)) for x in pose[:2]):return dict(status='invalid_pose')
    cell=grid.world_to_index(*pose[:2]);result=dict(cell=list(cell),raw_value=grid.at(*cell),
        pose=list(pose),frame_id=grid.frame_id,origin=list(grid.origin),resolution=grid.resolution,
        map_identity=grid.identity,revision=grid.revision,physical_source='unconfirmed')
    if not grid.contains_cell(*cell):result['status']='start_out_of_map';return result
    causes={}
    inflation_sources = {}
    radius_cells = max(float(r) for r in radii) / grid.resolution
    radius_squared = radius_cells * radius_cells + 1e-9
    for kind,predicate in [('occupied',lambda v:v>=50),('unknown',lambda v:v<0)]:
        matches=[]
        pad=int(math.ceil(max(radii)/grid.resolution))+2
        for y in range(max(0,cell[1]-pad),min(grid.height,cell[1]+pad+1)):
            for x in range(max(0,cell[0]-pad),min(grid.width,cell[0]+pad+1)):
                if predicate(grid.at(x,y)):
                    center=grid.cell_center(x,y)
                    matches.append(dict(cell=[x,y],center=list(center),
                        center_distance_m=math.hypot(center[0]-pose[0],center[1]-pose[1]),
                        grid_center_distance_m=math.hypot(x-cell[0],y-cell[1])*grid.resolution))
        causes[kind]=sorted(matches,key=lambda r:(r['center_distance_m'],r['cell']))[:30]
        if matches:
            nearest = min(matches, key=lambda item: item['grid_center_distance_m'])
            x, y = nearest['cell']
            if (x - cell[0]) ** 2 + (y - cell[1]) ** 2 <= radius_squared:
                inflation_sources[kind] = nearest
    precomputed=precomputed or {}
    result['nearby_sources']=causes
    result['inflation_sources'] = inflation_sources
    result['inflation']={str(r):bool((precomputed[r] if r in precomputed else blocked_mask(grid,r))[cell[1]*grid.width+cell[0]]) for r in radii}
    result['status']='start_blocked' if any(result['inflation'].values()) else 'start_free'
    result['tf_valid']=tf_valid
    result['sensor_fresh']=sensor_fresh
    blocked=result['status']=='start_blocked'
    if tf_valid is False:
        result['diagnosis_code']='START_INVALID_TF'
    elif sensor_fresh is False:
        result['diagnosis_code']='START_SENSOR_STALE'
    elif not blocked:
        result['diagnosis_code']='START_CLEAR'
    else:
        radius=max(float(r) for r in radii)
        nearby=causes['occupied']+causes['unknown']
        within=[item['cell'] for item in nearby
                if item['center_distance_m']<=radius+grid.resolution*math.sqrt(2.)]
        dynamic={tuple(item) for item in dynamic_cells}
        static={tuple(item) for item in static_cells}
        self_observed={tuple(item) for item in self_cells}
        if any(tuple(item) in self_observed for item in within):
            result['diagnosis_code']='START_BLOCKED_SELF_OBSERVATION'
        elif any(tuple(item) in dynamic for item in within):
            result['diagnosis_code']='START_BLOCKED_DYNAMIC'
        elif any(tuple(item) in static for item in within):
            result['diagnosis_code']='START_BLOCKED_STATIC'
        elif any(grid.at(x,y)<0 for x,y in within):
            result['diagnosis_code']='START_BLOCKED_UNKNOWN'
        else:
            # Occupancy without cell provenance cannot safely be labeled static,
            # dynamic, or self-reflection.
            result['diagnosis_code']='START_BLOCKED_UNKNOWN_SOURCE'
    result['footprint']='circle configuration; body envelope and self returns require physical evidence'
    return result


def goal_diagnosis(grid,goal_xy,radius_m,precomputed=None):
    """Evidence for a refused goal: which cells inside the inflation radius block it.

    Reuses the start-side diagnosis (cell, raw value, nearest occupied/unknown
    centres, inflation sources) with goal wording, so field logs answer "why was
    this point rejected" without re-deriving the mask.  It never alters the goal,
    the map or the radius.
    """
    result = start_diagnosis(grid, goal_xy, radii=(radius_m,),
                             precomputed=precomputed)
    result['role'] = 'goal'
    if result.get('status') == 'start_blocked':
        result['status'] = 'goal_blocked'
    elif result.get('status') == 'start_free':
        result['status'] = 'goal_free'
    code = result.get('diagnosis_code')
    if isinstance(code, str) and code.startswith('START_'):
        result['diagnosis_code'] = 'GOAL_' + code[len('START_'):]
    return result
