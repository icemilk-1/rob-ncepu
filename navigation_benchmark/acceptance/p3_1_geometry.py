"""Read-only geometry audit of recorded start blockage. Units: metres/degrees."""
import argparse
import hashlib
import inspect
import json
import math
from pathlib import Path

from navigation_benchmark.acceptance.replay_real_data import ROOT, _load_saved_map
from host_ui.app.nav import _build_blocked, plan_path
from host_ui.app.types import GridMap


def rectangle(center, half_size, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return [(center[0] + c*x - s*y, center[1] + s*x + c*y)
            for x, y in [(-half_size[0], -half_size[1]), (half_size[0], -half_size[1]),
                         (half_size[0], half_size[1]), (-half_size[0], half_size[1])]]


def polygons_contact(first, second, epsilon=1e-10):
    """Convex polygon SAT; touching counts as contact, without inflation."""
    for polygon in (first, second):
        for a, b in zip(polygon, polygon[1:] + polygon[:1]):
            axis = (a[1]-b[1], b[0]-a[0])
            length = math.hypot(*axis)
            if length == 0:
                continue
            axis = (axis[0]/length, axis[1]/length)
            project = lambda points: [p[0]*axis[0] + p[1]*axis[1] for p in points]
            p, q = project(first), project(second)
            if max(p) < min(q)-epsilon or max(q) < min(p)-epsilon:
                return False
    return True


def synthetic_cases():
    results=[]
    for name, obstacle, yaw, map_yaw in (
        ('inside_body',(.20,0),0,0), ('outside_body',(.60,.60),0,0),
        ('rotated_corner_contact',(.06,.34),45,0),
        ('boundary_contact',(.305,0),0,0),
        ('rotated_map_inside',(.20,0),0,30)):
        grid=GridMap(300,300,.01,(-1.5,-1.5,map_yaw),data=bytes(90000))
        cell=grid.world_to_index(*obstacle); grid.set(*cell,100)
        center=grid.cell_center(*cell)
        footprint=rectangle((0,0),(.30,.22),yaw)
        polygon=rectangle(center,(.005,.005),map_yaw)
        plan=plan_path(grid,(0,0),(-.5,-.5),.30,False)
        results.append(dict(name=name,obstacle_cell=cell,obstacle_center=center,
                            map_yaw_deg=map_yaw,body_yaw_deg=yaw,
                            footprint_contact=polygons_contact(footprint,polygon),
                            planner_ok=plan.ok,planner_reason=plan.reason))
    return results


def audit(map_path, output):
    grid, document = _load_saved_map(map_path)
    pose = document['pose']
    xy = (pose['x'], pose['y'])
    start = grid.world_to_index(*xy)
    footprint = rectangle(xy, (.30, .22), pose['yaw_deg'])
    occupied = []
    sources = []
    radius = .30
    for row in range(grid.height):
        for col in range(grid.width):
            value = grid.at(col, row)
            if value < 50 and value >= 0:
                continue
            center = grid.cell_center(col, row)
            distance = math.dist(xy, center)
            lattice_distance = grid.resolution * math.hypot(col-start[0], row-start[1])
            item = dict(column=col, row=row, value=value, center_world_m=center,
                        pose_to_center_m=distance, start_cell_center_distance_m=lattice_distance,
                        corners_world_m=rectangle(center, (grid.resolution/2,)*2, grid.origin[2]))
            if lattice_distance <= radius + 1e-9:
                sources.append(item)
            if value >= 50:
                item['footprint_contact'] = polygons_contact(footprint, item['corners_world_m'])
                occupied.append(item)
    nearest = min(occupied, key=lambda item: item['pose_to_center_m'])
    rows = []
    for inflation in (0, .05, .10, .15, .20, .25, .30, .35, .40):
        result = plan_path(grid, xy, (xy[0]+1, xy[1]), inflation, False)
        blocked, _, _ = _build_blocked(grid, inflation, False)
        rows.append(dict(inflation_m=inflation, plan_ok=result.ok, reason=result.reason,
                         start_blocked=bool(blocked[start[1]*grid.width+start[0]])))
    roundtrip_errors = [math.dist(grid.world_to_cell(*grid.cell_center(col, row)),
                                 (col+.5, row+.5))
                        for col, row in (start, (0, 0), (grid.width-1, grid.height-1))]
    findings = dict(map_source=str(map_path.resolve()), map_sha256=hashlib.sha256(map_path.read_bytes()).hexdigest(),
        resolution_m=grid.resolution, origin_world_m_yaw_deg=grid.origin,
        pose_map_m_yaw_deg=[*xy, pose['yaw_deg']], start_cell_column_row=start,
        start_cell_center_world_m=grid.cell_center(*start), start_raw_value=grid.at(*start),
        nearest_occupied=nearest, inflation_sources=sorted(sources, key=lambda item:item['start_cell_center_distance_m']),
        assumed_footprint_m=[.60,.44], footprint_world_corners_m=footprint,
        inflation_distance_definition='Euclidean distance between grid-cell centers, evaluated at the start cell; unknown participates when allow_unknown=False',
        inflation_sweep=rows, max_center_roundtrip_error_cells=max(roundtrip_errors),
        heading_contact=[dict(yaw_deg=yaw, nearest_cell_contact=polygons_contact(
            rectangle(xy,(.30,.22),yaw),nearest['corners_world_m'])) for yaw in (0,45,90,180,pose['yaw_deg'])],
        planner_heading_dependency=False,
        synthetic_cases=synthetic_cases(),
        circular_envelope_consistency=dict(assumed_body_corner_radius_m=math.hypot(.30,.22),
            inflation_m=.30,circle_covers_assumed_rectangle=False,
            status='Model mismatch under assumed footprint, not proof of physical Lite2 dimensions; no safety semantics changed'),
        rejection_branch=dict(file=str(Path(inspect.getsourcefile(plan_path)).resolve()),
                              function='plan_path', branch='if blocked[gy * width + gx] -> raw free but inflated obstacle/unknown coverage'),
        conclusion='Planner refusal follows its documented circular cell-center inflation. Nearest occupied cell intersects assumed physical footprint; physical source is unconfirmed without synchronized raw observations.',
        safety_change=False)
    output.mkdir(parents=True, exist_ok=True)
    (output/'geometry_audit.json').write_text(json.dumps(findings,ensure_ascii=False,indent=2),encoding='utf-8')
    visualize(grid, xy, footprint, nearest, output/'geometry_visualization.png')
    (output/'map_findings.md').write_text(
        '# 地图与起点几何审计\n\n原始起点格自由；0.30 m 膨胀后被占据/未知源覆盖。距离变换以起点格中心为查询位置，不能将机器人到占据格中心的连续距离直接当作膨胀阈值。\n\n'
        '最近占据格的完整边界与假设 0.60×0.44 m 旋转 footprint 相交。Host A* 使用圆形膨胀、点路径与相同膨胀地图的短时中心轨迹检查；该调用链没有再次叠加矩形 footprint。航向不参与圆形起点判断。\n\n'
        '目前未证实坐标变换或重复膨胀缺陷。中心往返转换误差、所有膨胀源及最近格索引/边界见 geometry_audit.json。边界接触按碰撞处理，栅格中心膨胀与完整矩形格相交属于不同几何模型，不能混同。\n\n'
        '合成旋转角点案例证实模型不一致：0.30 m 圆膨胀不包络假设矩形的 0.372 m 角点半径，存在矩形接触占据格而圆形起点判定通过的情况。这不解释当前快照拒绝（快照同时被两种模型判为接触），但会限制未来安全解释。实机包络未标定，因此不能直接把假设尺寸作为部署参数。建议补丁：明确选择带实测包络的统一几何模型，先用矩形格相交/旋转接触测试验证；可能增加拒绝率。此为安全语义变更提案，本次没有修改或部署。\n\n'
        '物理来源仍未确认：缺同步原始点云与传感器/地图变换，无法区分自体反射、历史残留、定位误差与真实障碍。保留起点受阻，不修改安全参数。\n',encoding='utf-8')
    return findings


def visualize(grid, xy, footprint, nearest, target):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle
    blocked,_,_=_build_blocked(grid,.30,False)
    fig,ax=plt.subplots(figsize=(8,7),layout='constrained')
    for row in range(max(0,grid.world_to_index(*xy)[1]-16),min(grid.height,grid.world_to_index(*xy)[1]+17)):
        for col in range(max(0,grid.world_to_index(*xy)[0]-16),min(grid.width,grid.world_to_index(*xy)[0]+17)):
            value=grid.at(col,row); center=grid.cell_center(col,row)
            color='black' if value>=50 else ('orange' if blocked[row*grid.width+col] else ('lightgray' if value<0 else 'white'))
            ax.add_patch(Polygon(rectangle(center,(grid.resolution/2,)*2,grid.origin[2]),facecolor=color,edgecolor='gray',linewidth=.3,alpha=.65))
    ax.add_patch(Polygon(footprint,fill=False,edgecolor='blue',linewidth=2,label='Assumed body 0.60 x 0.44 m'))
    ax.add_patch(Polygon(nearest['corners_world_m'],fill=False,edgecolor='red',linewidth=3,label='Nearest occupied cell'))
    ax.add_patch(Circle(grid.cell_center(*grid.world_to_index(*xy)),.30,fill=False,linestyle='--',label='0.30 m lattice query radius'))
    ax.scatter(*xy,c='blue',label='Saved robot center')
    ax.set(xlim=(xy[0]-.8,xy[0]+.8),ylim=(xy[1]-.8,xy[1]+.8),aspect='equal',xlabel='Map x (m)',ylabel='Map y (m)',title='Saved grid: orange=inflated blocked; gray=unknown')
    ax.legend(fontsize=8); fig.savefig(target,dpi=180); plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map',type=Path,default=ROOT/'docs/acceptance/map_start_diagnosis_20261115.json')
    parser.add_argument('--out',type=Path,default=ROOT/'navigation_benchmark/results/p3_1_diagnostics/map_geometry')
    args=parser.parse_args(); audit(args.map,args.out)
