"""Offline log-odds replay of transient occupancy; no ROS or robot commands.

This models individual voxels, not full 3-D raycasting or SLAM accuracy.
"""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]


def replay(hit, miss, lower, upper):
    def logodds(p):
        return math.log(p / (1 - p))
    low, high = logodds(lower), logodds(upper)
    def update(value, observation):
        return min(high, max(low, value + logodds(hit if observation else miss)))
    person = wall = hidden = 0.0
    for unused in range(120):
        person = update(person, True)
        wall = update(wall, True)
        hidden = update(hidden, True)
    cleared_after = None
    history = []
    for frame in range(1, 21):
        person = update(person, False)  # measured free ray through old position
        wall = update(wall, True)      # static wall remains visible
        history.append({'free_observations': frame, 'person_occupied': person >= 0,
                        'wall_occupied': wall >= 0, 'hidden_occupied': hidden >= 0})
        if person < 0 and cleared_after is None:
            cleared_after = frame
    return {'clear_after_free_observations': cleared_after, 'history': history}


def main():
    launch = ET.parse(ROOT / 'lite2_sim/hardware/navigation_mapping.launch')
    node = launch.find("node[@name='octomap_server']")
    params = {p.get('name'): p.get('value') for p in node.findall('param')}
    current = replay(*(float(params['sensor_model/' + name])
                       for name in ('hit', 'miss', 'min', 'max')))
    baseline = replay(.7, .4, .12, .97)
    assert current['clear_after_free_observations'] < baseline['clear_after_free_observations']
    assert all(x['wall_occupied'] and x['hidden_occupied'] for x in current['history'])
    result = {'scope': 'offline_voxel_logodds_model_only', 'hardware_validated': False,
              'baseline': baseline, 'candidate': current}
    path = ROOT / 'docs/acceptance/dynamic_occupancy_replay_20261115.json'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps({'baseline_free_observations': baseline['clear_after_free_observations'],
                      'candidate_free_observations': current['clear_after_free_observations'],
                      'wall_and_hidden_retained': True, 'output': str(path)}))


if __name__ == '__main__':
    main()
