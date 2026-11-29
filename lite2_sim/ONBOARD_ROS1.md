# Standalone Xavier ROS1 navigation

The onboard runtime reuses `host_ui.app.node.HostNode`, `host_ui.app.nav.PointNavigator`,
`navigation_core` (Frontier/A*/Pure Pursuit), and `OnboardNode` mission/safety state.
It does not import or start FastAPI. ROS1 ingress remains a small native ROS process;
the Python 3 controller runs separately and communicates over a permission-restricted
Unix socket. In shadow mode the controller publishes no SDK command and no
`/airace/cmd_vel` topic; `/airace/onboard/candidate` is a `std_msgs/String`
diagnostic suggestion only. In execute mode (deployed service: `--control-socket`
/ `LITE2_MODE=execute`) it sends authorized velocities over the permission-restricted
Unix socket to the vendor bridge, under the bridge lease and SafetyCore gates.

## ROS contract

- Inputs: `/projected_map` (`OccupancyGrid`), `/rslidar_points` (`PointCloud2`),
  `/odom`, exact-time `map→base_link` and `odom→base_link` TF, graph correction,
  `/airace/state`, `/airace/execution`, depth, `/airace/onboard/task`, and
  `/airace/onboard/heartbeat` (`std_msgs/String`, JSON).
- Task JSON: `{"command":"GOTO","task_id":"...","command_id":"...","x":1.0,"y":0.0}`;
  commands also include `START`, `PAUSE`, `RESUME`, and `CANCEL`. Send a heartbeat at
  least once per second while an operator owns an active task. Lost heartbeat, stale
  map/TF/sensors/execution, or ingress loss stops the suggestion and pauses the task.
- Outputs: `/airace/onboard/status` (`String` JSON), `/airace/onboard/path` (`nav_msgs/Path`),
  `/airace/onboard/candidate` (`String` JSON), `/airace/onboard/ingress_status`.
- The ROS ingress process has a singleton lock; the Python controller and the existing
  onboard UI server share the same mission-ledger lock. Running a second controller
  against the same ledger fails closed. A Windows Host connected to the vendor bridge
  is not fenced by this local lock; never run Host motion and onboard execute at the
  same time — the bridge control-owner file/lease is the single motion authority. The
  deployed service runs `--mode execute` (manual teleop hardware-verified 2026-11-21;
  autonomous GOTO motion still pending S0 field acceptance).

## Xavier dependencies

- Ubuntu/Xavier ROS1 with `roscpp`/`rospy`, `tf`, `nav_msgs`, `geometry_msgs`,
  `sensor_msgs`, and `std_msgs` (the ingress script supports the existing Melodic
  Python 2 ROS installation).
- Python 3.10+ for the navigation process, with the minimal dependency in
  `lite2_sim/requirements-onboard.txt`. The core is intentionally independent of the
  ROS Python ABI. Use a Xavier-compatible NumPy wheel; the Windows lock file is not a
  Xavier dependency lock.
- Existing `/projected_map`, vendor state/execution topics, depth stream, graph
  correction publisher and TF tree. The launch does not start a second LiDAR or SLAM.

## Build and run

Keep the full repository on the Xavier (the Python controller imports `host_ui` and
the shared core). Expose its ROS package in the catkin workspace with a symlink, then
build:

```bash
mkdir -p ~/catkin_ws/src
ln -s /home/ysc/airace_p6_onboard/source/lite2_sim ~/catkin_ws/src/lite2_sim
cd ~/catkin_ws
catkin_make
source /opt/ros/melodic/setup.bash
source ~/catkin_ws/devel/setup.bash
```

Install Python dependencies into the Python 3 environment used by `/usr/bin/python3`.
Start the ROS ingress before starting the mapping launch on a fresh startup. The vendor
`/hdl_graph_slam/odom2pub` stream is a non-latched graph-update event. If ingress starts
after the mapper's last keyframe update, it cannot recover that event from the
continuously broadcast `map→odom` TF. Localization must remain invalid until ingress
receives a new original graph correction. Do not treat the fallback or cached TF
broadcast as proof that ingress has received a graph correction.

On an already-running mapper, starting ingress remains shadow-only until a new graph
correction arrives. Do not move the robot to force a new keyframe while execution safety
is unverified. Keep the Lite2 bridge running and do not start another LiDAR driver:

```bash
cd /home/ysc/airace_p6_onboard/source
python3.10 -m pip install --require-hashes -r lite2_sim/requirements-onboard-lock.txt
sudo systemctl start airace-onboard-ingress.service
roslaunch lite2_sim onboard_navigation.launch \
  config:=/home/ysc/airace_p6_onboard/source/host_ui/config.json \
  ledger:=/home/ysc/airace_p6_onboard/onboard_data/tasks.json
```

Or enable `airace-onboard-navigation.service` after installing the supplied unit; do
not run that service and the `roslaunch` controller simultaneously. Check outputs:

```bash
rostopic echo -n 1 /airace/onboard/ingress_status
rostopic echo -n 1 /airace/onboard/status
rostopic echo -n 1 /airace/onboard/path
rostopic info /airace/cmd_vel
```

`/airace/cmd_vel` must remain owned by the existing bridge path; this node must not
appear as a publisher. To submit a task, publish JSON to `/airace/onboard/task`; while
active, publish any JSON heartbeat to `/airace/onboard/heartbeat` at 1 Hz.

## TF evidence collection

Run the read-only timing probe while LiDAR, odometry and SLAM are active:

`onboard_ros1_diagnostics.py` was removed on 2026-11-29; `onboard_timing_probe.py` is the
current passive probe (stamped `lookupTransform` only, default window 25 s):

```bash
source /opt/ros/melodic/setup.bash
python lite2_sim/hardware/onboard_timing_probe.py \
  --seconds 120 --output /tmp/airace_tf_diagnostics.json
```

The report includes every sampled cloud's ROS age, closest odometry stamp delta, and
exact-stamp `map→base_link` / `odom→base_link` lookup result. Preserve it with the
ingress status report and ROS logs. The probe sends no task or movement command.

## Stop and rollback

```bash
sudo systemctl stop airace-onboard-navigation.service  # if service mode was used
sudo systemctl stop airace-onboard-ingress.service
```

For roslaunch mode, Ctrl-C the launch, then stop ingress. Remove only the
`airace-onboard-navigation.service` enablement and return task publication to the
existing Host UI/bridge workflow. Mapping, LiDAR and vendor bridge services are not
modified by this package. The candidate topic remains diagnostic, so stopping this
runtime does not issue an SDK stop; the existing controller retains all execution
authority.

## Current limits

No Xavier build or runtime was available for today's work. This package is ROS1
Melodic-ingress compatible by protocol, but its catkin launch and Python 3 dependency
set still need a Xavier build check. Existing historical bags show map/odom/cloud
timestamp mismatches; they do not locate current live TF latency. This remains a
shadow-only software delivery, not robot motion acceptance.
