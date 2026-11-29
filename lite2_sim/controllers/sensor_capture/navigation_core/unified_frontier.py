"""Shared frontier mission decisions. Pure data in, goals/paths/status out.

Never emits recovery velocities. Blocked starts stop and await new evidence or
operator intervention; TTL recovery re-evaluates planning, not physical motion.
"""
import math
from collections import deque
from navigation_core.frontier_clusters import find_frontiers
from navigation_core.coverage_sweeps import CoverageSweeps
from navigation_core.exploration_grid import (blocked_mask,line_clear,neighbors,search,reconstruct,path_from_search,start_bubble_mask,start_diagnosis)


DEFAULTS=dict(min_frontier_cells=8,min_goal_distance_m=.8,max_goal_distance_m=15.,
    gain_weight=.5,risk_weight=1.,inflate_m=.45,max_backoff_m=.5,
    blacklist_radius_m=.3,blacklist_ttl_s=30.,goal_hold_s=2.,switch_improvement=.25,
    max_consecutive_failures=3,recovery_cooldown_s=5.,arrival_tolerance_m=.3,
    completion_settle_s=3.,completion_map_updates=3,
    # 机器人脚下自膨胀半径：小于 inflate_m 时，仅起点脱离区内改用该掩膜，
    # 让机身自身回波不再把起点判死；区外仍是完整 inflate_m。
    start_inflate_m=0.,start_exit_m=0.)


def _nearest_clear(grid,blocked,start,pose,max_radius_m):
    """Nearest cell outside the inflated mask, for operator guidance only.

    This never changes the decision or the map: a blocked start still stops and
    waits. It only tells the operator which way and how far the nearest clear
    cell is, so the dog can be driven there manually.
    """
    limit=int(math.ceil(min(1.5,max(0.1,float(max_radius_m)))/grid.resolution))
    raw=blocked_mask(grid,0.)
    sx,sy=start
    attempts=0
    for radius in range(1,limit+1):
        candidates=[]
        for dy in range(-radius,radius+1):
            for dx in range(-radius,radius+1):
                if max(abs(dx),abs(dy))!=radius:continue
                x,y=sx+dx,sy+dy
                if not grid.contains_cell(x,y) or blocked[y*grid.width+x]:continue
                wx,wy=grid.cell_center(x,y)
                candidates.append((math.hypot(wx-pose[0],wy-pose[1]),x,y,wx,wy))
        for distance,x,y,wx,wy in sorted(candidates)[:4]:
            if attempts>=40:return None
            attempts+=1
            # Guidance must be drivable: do not point across a wall the operator
            # would have to pass through.
            if not line_clear(grid,raw,(pose[0],pose[1]),(wx,wy)):continue
            bearing=math.degrees(math.atan2(wy-pose[1],wx-pose[0]))
            relative=bearing
            if len(pose)>=3:
                relative=(bearing-math.degrees(pose[2])+180.)%360.-180.
            return dict(cell=[x,y],x=wx,y=wy,distance_m=distance,
                        bearing_deg=bearing,relative_deg=relative,
                        ring_m=radius*grid.resolution)
    return None


class UnifiedFrontier(object):
    def __init__(self,config=None):
        self.cfg=dict(DEFAULTS);self.cfg.update(config or {})
        for name,default in DEFAULTS.items():
            try:value=float(self.cfg[name])
            except (ValueError,TypeError):value=float(default)
            self.cfg[name]=value if math.isfinite(value) and value>=0 else float(default)
        self.cfg['min_frontier_cells']=max(1,int(self.cfg['min_frontier_cells']))
        self.cfg['blacklist_ttl_s']=max(.1,self.cfg['blacklist_ttl_s'])
        self.reset()

    def reset(self):
        self.goal=None;self.score=None;self.path=[];self.suppressed=[];self.failures=0
        self.goal_yaw_rad = None
        self.goal_since=0.;self.retry_after=0.;self.session=None;self.last_now=None
        self.cancelled=False;self.goal_gain=0;self.no_frontier_since=None;self.completion_revisions=set()
        self.coverage = CoverageSweeps() if self.cfg.get('coverage_sweeps') else None
        self.last_decision=dict(status='idle',goal=None,path=[],reason='idle',candidates=[])

    def suppress(self,point,reason,now,failed=True):
        if self.coverage is not None:
            self.coverage.finish(point, visited=reason == "visited" and not failed)
        if point is not None:
            self.suppressed.append(dict(point=tuple(point),reason=reason,
                                   expires=now+self.cfg['blacklist_ttl_s']))
        if failed:
            self.failures+=1
            if self.failures>=self.cfg['max_consecutive_failures']:
                self.retry_after=now+self.cfg['recovery_cooldown_s']
        self.goal=None;self.path=[];self.score=None
        self.goal_yaw_rad = None

    def blocked_goal(self,point):
        return any(math.hypot(point[0]-s['point'][0],point[1]-s['point'][1])<=self.cfg['blacklist_radius_m'] for s in self.suppressed)

    def _backoff(self,grid,centroid,pose,blocked):
        # Bounded BFS over raw observed free cells; the returned goal and route
        # still must be outside every inflated occupied/unknown cell.
        root=grid.world_to_index(*centroid);queue=deque([root]);seen={root};best=[]
        while queue:
            cell=queue.popleft();point=grid.cell_center(*cell)
            if math.hypot(point[0]-centroid[0],point[1]-centroid[1])>self.cfg['max_backoff_m']+1e-9:continue
            if not grid.is_free(*cell):continue
            if not blocked[cell[1]*grid.width+cell[0]]:
                best.append((math.hypot(point[0]-centroid[0],point[1]-centroid[1]),
                             math.hypot(point[0]-pose[0],point[1]-pose[1]),cell,point))
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                nxt=cell[0]+dx,cell[1]+dy
                if nxt in seen or not grid.contains_cell(*nxt):continue
                if dx and dy and (not grid.is_free(cell[0]+dx,cell[1]) or not grid.is_free(cell[0],cell[1]+dy)):continue
                seen.add(nxt);queue.append(nxt)
        return None if not best else min(best)[-1]

    def _emit(self,status,reason,grid=None,candidates=None,goal=None,path=None):
        self.last_decision=dict(status=status,reason=reason,goal=None if goal is None else list(goal),
            path=list(path or []),score=self.score,candidates=list(candidates or []),
            failures=self.failures,suppressed=len(self.suppressed),
            map_identity=None if grid is None else grid.identity,core_version='unified_frontier_v1')
        if goal is not None:
            self.last_decision['goal_yaw_rad'] = self.goal_yaw_rad
        return self.last_decision

    def step(self,grid,pose,now,pose_valid=True,map_valid=True,event=None):
        now=float(now)
        if not math.isfinite(now):return self._emit('invalid_time','nonfinite_clock')
        session=None if grid is None else (grid.frame_id,grid.session_id)
        if (grid is not None and self.session is not None and session!=self.session) or (self.last_now is not None and now<self.last_now):self.reset()
        if grid is not None:self.session=session
        self.last_now=now
        self.suppressed=[s for s in self.suppressed if now<s['expires']]
        if event=='cancelled':
            self.cancelled=True
        if self.cancelled:
            self.goal=None;self.path=[];return self._emit('cancelled','operator_cancelled',grid)
        if event=='arrived':
            self.suppress(self.goal,'visited',now,failed=False);self.failures=0
        elif event in ('failed','stalled'):
            self.suppress(self.goal,event,now)
        if not pose_valid or pose is None or len(pose)<2 or not all(math.isfinite(float(x)) for x in pose):
            self.goal=None;self.path=[];return self._emit('localization_lost','invalid_pose',grid)
        if not map_valid or grid is None:
            self.goal=None;self.path=[];return self._emit('map_invalid','stale_or_missing_map',grid)
        allow_unknown = bool(self.cfg.get('allow_unknown', False))
        blocked=blocked_mask(grid,self.cfg['inflate_m'],allow_unknown=allow_unknown);start=grid.world_to_index(*pose[:2])
        if not grid.contains_cell(*start):
            self.goal=None;self.path=[];return self._emit('start_out_of_map','start_out_of_map',grid)
        if blocked[start[1]*grid.width+start[0]]:
            blocked=start_bubble_mask(grid,blocked,start,self.cfg.get('start_inflate_m',0.),
                                      self.cfg['inflate_m'],self.cfg.get('start_exit_m',0.),
                                      allow_unknown=allow_unknown)
        if blocked[start[1]*grid.width+start[0]]:
            self.goal=None;self.path=[]
            result=self._emit('start_blocked','inflated_occupied_or_unknown_start; no physical recovery',grid)
            result['start_diagnosis']=start_diagnosis(grid,pose,radii=(self.cfg['inflate_m'],),
                precomputed={self.cfg['inflate_m']:blocked})
            result['start_escape']=_nearest_clear(grid,blocked,start,pose,
                min(self.cfg['max_goal_distance_m'],1.5))
            return result
        if now<self.retry_after:return self._emit('cooldown','planning_failures_cooldown',grid)
        raw=find_frontiers(grid,1);frontiers=[f for f in raw if f.cells>=self.cfg['min_frontier_cells']]
        if raw:
            self.no_frontier_since=None;self.completion_revisions.clear()
        proposed=[]
        for f in frontiers:
            point=self._backoff(grid,f.centroid,pose,blocked)
            if point is None or self.blocked_goal(point):continue
            distance=math.hypot(point[0]-pose[0],point[1]-pose[1])
            if not self.cfg['min_goal_distance_m']<=distance<=self.cfg['max_goal_distance_m']:continue
            proposed.append((point,f))
        targets={grid.world_to_index(*p) for p,_ in proposed}
        if self.goal is not None:targets.add(grid.world_to_index(*self.goal))
        costs,parents=search(grid,start,blocked,targets=targets,max_distance=self.cfg['max_goal_distance_m']) if targets else ({},{})
        ranked=[]
        for point,f in proposed:
            cell=grid.world_to_index(*point)
            if cell not in costs:continue
            x,y=cell;near=[blocked[ny*grid.width+nx] for ny in range(max(0,y-2),min(grid.height,y+3))
                          for nx in range(max(0,x-2),min(grid.width,x+3))]
            risk=float(sum(near))/max(1,len(near))
            score=costs[cell]-self.cfg['gain_weight']*math.sqrt(f.gain)+self.cfg['risk_weight']*risk
            ranked.append(dict(goal=list(point),score=score,path_length_m=costs[cell],risk=risk,
                               gain=f.gain,frontier_cells=f.cells,anchor_cell=list(f.anchor_cell)))
        ranked.sort(key=lambda r:(r['score'],r['goal']))
        best=None if not ranked else ranked[0]
        holding=False
        if self.goal is not None and not self.blocked_goal(self.goal):
            old_cell=grid.world_to_index(*self.goal)
            old_safe=(grid.contains_cell(*old_cell) and not blocked[old_cell[1]*grid.width+old_cell[0]] and old_cell in costs)
            # Re-evaluate reachability every map; hold only a still-safe goal.
            if old_safe:
                x,y=old_cell
                nearby=[blocked[ny*grid.width+nx] for ny in range(max(0,y-2),min(grid.height,y+3))
                        for nx in range(max(0,x-2),min(grid.width,x+3))]
                old_score=costs[old_cell]-self.cfg['gain_weight']*math.sqrt(self.goal_gain)
                old_score+=self.cfg['risk_weight']*float(sum(nearby))/max(1,len(nearby))
                candidate_score=old_score if best is None else best['score']
                if now-self.goal_since<self.cfg['goal_hold_s'] or candidate_score>=old_score-self.cfg['switch_improvement']:
                    holding=True;best=dict(goal=list(self.goal),score=old_score,gain=self.goal_gain)
        if holding and self.coverage is not None:
            continuation = self.coverage.retry_path(grid, pose, self.goal, self.cfg['inflate_m'])
            if continuation:
                self.path = continuation
                result = self._emit('holding', 'coverage_sweep', grid, ranked, self.goal, self.path)
                result.update(raw_frontiers=len(raw), covered_sweeps=len(self.coverage.completed))
                return result
            if continuation is not None:
                self.coverage.finish(self.goal, visited=False)
                self.goal = None
                best = ranked[0] if ranked else None
                holding = False
        if best is None and raw and self.coverage is not None:
            sweep = self.coverage.choose(grid, blocked, pose, self.blocked_goal, self.cfg['inflate_m'])
            if sweep is not None:
                goal, path, score = sweep
                if path:
                    self.goal, self.path, self.score = goal, path, score
                    self.goal_yaw_rad = None
                    self.goal_since = now
                    self.goal_gain = 0
                    result = self._emit('goal_selected', 'coverage_sweep', grid, ranked, goal, path)
                    result.update(raw_frontiers=len(raw), covered_sweeps=len(self.coverage.completed))
                    return result
        if best is None:
            self.goal=None;self.path=[];self.score=None
            closed_boundary=all(grid.at(x,y)>=50 for x,y in
                [(x,0) for x in range(grid.width)]+[(x,grid.height-1) for x in range(grid.width)]+
                [(0,y) for y in range(grid.height)]+[(grid.width-1,y) for y in range(grid.height)])
            if not raw and 255 not in grid.data and closed_boundary:
                if self.no_frontier_since is None:self.no_frontier_since=now
                if grid.revision is not None:self.completion_revisions.add(grid.revision)
                if (now-self.no_frontier_since>=self.cfg['completion_settle_s'] and
                        len(self.completion_revisions)>=self.cfg['completion_map_updates']):
                    return self._emit('map_complete','closed_known_map_confirmed_by_fresh_updates',grid)
            return self._emit('waiting_for_map','no_frontiers' if not raw else 'no_reachable_frontier',grid,ranked)
        selected=tuple(best['goal'])
        planned=path_from_search(grid,pose[:2],selected,parents,blocked)
        if planned['status']!='path_found':
            self.suppress(selected,planned['status'],now)
            return self._emit('planning_failed',planned['status'],grid,ranked)
        if not holding:
            anchor = grid.cell_center(*best['anchor_cell'])
            dx, dy = anchor[0] - selected[0], anchor[1] - selected[1]
            if math.hypot(dx, dy) < grid.resolution / 2:
                # With no backoff, use the final nonzero leg of the route.
                for px, py in reversed(planned['path'][:-1]):
                    dx, dy = selected[0] - px, selected[1] - py
                    if math.hypot(dx, dy) > 1e-3:
                        break
            self.goal_yaw_rad = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-3 else None
        if selected!=self.goal:self.goal_since=now
        self.goal=selected;self.score=float(best['score']);self.path=planned['path'];self.goal_gain=best.get('gain',0)
        result=self._emit('holding' if holding else 'goal_selected','hysteresis_hold' if holding else 'ranked_reachable_frontier',
                          grid,ranked,self.goal,self.path)
        result['raw_frontiers']=len(raw);return result

    def stats(self):
        d=self.last_decision
        return dict(frontiers=d.get('raw_frontiers',len(d.get('candidates',[]))),raw_frontiers=d.get('raw_frontiers',0),
            blacklisted=len(self.suppressed),visited=sum(s['reason']=='visited' for s in self.suppressed),
            decision_reason=d['reason'],last_goal=d['goal'],last_score=d.get('score'),
            shared_state=d['status'],core_version='unified_frontier_v1')
