"""Host occupancy and MuJoCo log-odds adapters for the same frontier core."""
import math
import numpy as np
from navigation_core.exploration_grid import ExplorationGrid
from navigation_core.unified_frontier import UnifiedFrontier
from navigation_core.frontier_clusters import find_frontiers


def from_host_grid(grid):
    # Every consumer (explorer, navigator, path planner) used to rebuild this
    # canonical grid, and with it the pure-Python inflation mask, once per map
    # update. Share one instance per (geometry, content) snapshot instead; the
    # cache dies with the Host GridMap and is invalidated on in-place edits.
    raw = bytes(grid.data)
    width, height, resolution = int(grid.width), int(grid.height), float(grid.resolution)
    x, y, yaw_deg = grid.origin
    origin = (x, y, math.radians(yaw_deg))
    frame, session = grid.name, getattr(grid, 'session_id', 'map')
    stamp = getattr(grid, 'source_stamp', None)
    key = (width, height, resolution, origin, frame, session, stamp,
           getattr(grid, 'map_identity', ''), getattr(grid, 'content_revision', 0))
    cached = getattr(grid, '_canonical_exploration_snapshot', None)
    if cached is not None and cached[0] == key and cached[1].data == raw:
        return cached[1]
    values = np.frombuffer(raw, dtype=np.int8).reshape(height, width)
    canonical = ExplorationGrid(width, height, resolution, origin, values,
        frame_id=frame, session_id=session, revision=stamp)
    try:
        grid._canonical_exploration_snapshot = (key, canonical)
    except AttributeError:
        pass
    return canonical


def from_mujoco_grid(grid,occupied_threshold=.7,radius_m=.45):
    values=np.where(grid.log_odds<=-.18,0,np.where(grid.log_odds>=occupied_threshold,100,-1)).astype(np.int8)
    hazards=getattr(grid,'terrain_hazard',None)
    if hazards is not None:values[np.asarray(hazards,bool)]=100
    # Preserve native hard inflation, map-edge and terrain/slope constraints.
    native=grid.inflated(radius_m,occupied_threshold)
    allowed=None
    if hasattr(grid,'height_m'):
        # Exact native _neighbors height gate, without enumerating all eight
        # neighbours again for each candidate edge.
        def allowed(a,b):
            x,y=a;nx,ny=b
            age=grid.clock_s-min(grid.height_updated_s[y,x],grid.height_updated_s[ny,nx])
            if age>float(grid.settings.get('height_observation_timeout_s',.5)):return True
            first,second=grid.height_m[y,x],grid.height_m[ny,nx]
            limit=grid.settings.get('surface_height_tolerance_m',.02)
            limit+=grid.resolution*math.hypot(nx-x,ny-y)*math.tan(math.radians(grid.settings['max_slope_deg']))
            return not (np.isfinite(first) and np.isfinite(second) and abs(second-first)>limit)
    return ExplorationGrid(grid.width,grid.height,grid.resolution,(grid.x_min,grid.y_min,0.),values,
        frame_id='map',session_id=getattr(grid,'session_id','map'),revision=getattr(grid,'clock_s',None),
        native_blocked=native,edge_allowed=allowed)


class HostExplorationAdapter(object):
    """Existing Host explorer API, with decisions owned by UnifiedFrontier."""
    def __init__(self,cfg):
        self.cfg=dict(cfg);self.core=UnifiedFrontier(cfg);self.last_grid=None
    def reset(self):self.core.reset()
    def next_goal(self,grid,pose,now):
        decision=self.step(grid,pose,now)
        return None if decision['goal'] is None else tuple(decision['goal'])
    def step(self,grid,pose,now,**kwargs):
        self.last_grid=None if grid is None else from_host_grid(grid)
        normalized_pose=pose
        if pose is not None and len(pose)>=3:
            normalized_pose=(pose[0],pose[1],math.radians(pose[2]))
        return self.core.step(self.last_grid,normalized_pose,now,**kwargs)
    def blacklist(self,x,y,reason='',now=None):
        if now is None:raise ValueError('Shared suppression requires an explicit clock')
        self.core.suppress((x,y),reason,now)
    def mark_visited(self,x,y,grid):
        now=self.core.last_now
        if now is None:return False
        self.core.suppress((x,y),'visited',now,failed=False);self.core.failures=0;return True
    def frontiers_preview(self,grid,limit=200):
        return [] if grid is None else [list(f.centroid) for f in find_frontiers(from_host_grid(grid),
                                         int(self.core.cfg['min_frontier_cells']))[:limit]]
    def stats(self):return self.core.stats()


class MujocoExplorationAdapter(object):
    def __init__(self,cfg):self.core=UnifiedFrontier(cfg)
    def step(self,grid,pose,now,occupied_threshold=.7,**kwargs):
        canonical=None if grid is None else from_mujoco_grid(grid,occupied_threshold,self.core.cfg['inflate_m'])
        return self.core.step(canonical,pose,now,**kwargs)
