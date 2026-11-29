# P6-VISION Xavier deployment checklist

This is a preparation sequence. It does not authorize motion. Keep the current shadow service and `motion_output_enabled=false` until the separate S0 motion gate is passed.

## Software path

The rescue overlay includes the camera worker, checkpoint, ROS ingress and onboard
task code. The base onboard checkout provides `host_ui`, the existing hardware
dependencies and service configuration. Keep a backup of that checkout before
applying the overlay. Rebuild catkin after installing it and use the same source
checkout for both navigation and vision.

Before launching, source the ROS environment and use the exact Python executable
passed to roslaunch for the preflight. This checks imports, an image conversion
round trip and one synthetic inference without starting a ROS node.

```bash
/path/to/vision/bin/python3 lite2_sim/scripts/run_rescue_vision.py --preflight \
  --weights research/rescue_vision/weights/yolov8n_hslvision.pt --device cpu
```

During the stationary camera check, inspect `/airace_rescue_vision/status`.
The topic reports the latest 128 inference samples as p95 in milliseconds,
counts overwritten and expired frames, and identifies depth or image-time TF
failures. A live status topic with zero dequeued RGB frames indicates that the
worker is running but the configured color topic has supplied no frames.

1. Preserve the existing single authorized SDK bridge. Windows UI sends task IDs/commands and displays map, targets, screenshots and status only.
2. Start the existing ROS1 sensor ingress and Python 3 shared-core runtime with `lite2_sim/launch/onboard_navigation.launch`. Confirm task channel, heartbeat, localization, map and depth freshness before START.
3. Launch the separate camera worker with `roslaunch lite2_sim rescue_vision.launch` using the interpreter, source-root and weight paths described in [README.md](README.md). Confirm camera frames reach `/rescue/detections` and the existing task ledger in shadow mode. Deployment and timing on Xavier remain to be verified.
   With `.onnx` weights the worker selects the OpenCV DNN backend and needs neither Torch nor Ultralytics; the repository candidate is `research/rescue_vision/weights/yolov8n_ball_h_public1k_20261127.onnx` (classes `soccer_ball`, `finish_h` → `h`). Preflight with `--preflight --weights <model>.onnx` checks this path without ROS.
   The independent letter-H worker (`roslaunch lite2_sim finish_marker.launch source_root:=... model:=...`) needs no Ultralytics/Torch; it uses the same camera topics, aligned depth and image-time TF, and a model produced by `lite2_sim/tools/vision/train_h_marker.py`. It may run without the ball worker. See [docs/design/h_finish_marker.md](../../docs/design/h_finish_marker.md).
4. Configure aligned RGB/depth, camera intrinsics, the color optical frame, map frame, and exact image-time TF. Reject stale image/depth/TF independently. Keep the queue at latest-frame semantics and record drops and inference time.
5. Use CPU inference first for functional wiring. Measure Xavier CPU, GPU, memory, frame age and impact on navigation/SLAM under combined load before selecting accelerator settings. CUDA/TensorRT are not acceptance assumptions.
6. Keep unknown 3-D swept volume as a stop. Do not use the planar map or a fresh depth heartbeat as proof of tunnel or rough-terrain clearance.

## Next real Lite2 session

1. Verify robot identity, battery, footing, spotter, physical E-stop and vendor joystick authority. Confirm the shadow process has no SDK publisher and cannot win control arbitration.
2. Passive capture only: RGB, aligned depth, CameraInfo, `/tf`, `/tf_static`, odometry, map correction, LiDAR, vendor state and monotonic receive times. Record wall/ROS/monotonic clock relationships.
3. Calibrate RGB-depth alignment and camera-to-body transform. Use a calibration target and known distance; record residuals. Verify lookup at each image stamp, never substitute latest TF.
4. Build a Lite2 rubble-domain labeled, session-separated set covering normal/weak light, occlusion, stones, pipe openings, other balls, blur and distance. HSLVision's official soccer test results do not represent rubble scenes; both its fine-tuned model and COCO baseline miss the separate CC0 close-up soccer photo. Keep these as documented domain-transfer failures.
5. Validate surface depth, map point, uncertainty and ball-center correction on stationary targets. Confirm duplicate association on close distinct balls and on the same target from different headings.
6. Run navigation and vision in shadow while stationary, then on an approved empty flat area with the existing vendor control path. Confirm target events do not stop or steer the robot and that stale perception does not block the navigation loop.
7. Before any movement, resolve TF/map-correction freshness and integrate/accept the independent 3-D collision gate with a measured Lite2 body envelope and verified depth coverage. Test fixed obstacles and unknown swept volume stopping before turns.
8. Only after separate safety authorization: S0 short straight pulse, stop, short turn, stop, then network-loss and sensor-loss stop checks. Keep a spotter and physical E-stop. Do not proceed to S-bend, ramp, rubble or tunnel until the preceding gate passes.
9. Run a bounded search course with one visible target, one occluded target, a decoy, a dead end and a dynamic obstacle. Compare task ledger, screenshots and bag timestamps after each run. Verify cancel and rollback to the previous service/configuration.

## Rollback

Stop the shadow process, restore the previously recorded service/configuration and ROS launch set, verify the old authorized SDK bridge remains the sole control path, and confirm a zero/idle state through the vendor interface. Do not remove the deployment backup until status, ledger and sensor logs are copied off the robot.
