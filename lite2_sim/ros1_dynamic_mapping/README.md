# lite2_dynamic_mapping (ROS1)

This catkin package installs the optional `dynamic_map_layer_node.py` adapter and its pure ray-evidence module. It publishes `/p5_dynamic_map`; it has no velocity, posture, or actuator publisher.

Copy this folder into the robot's catkin workspace `src/`, build and source that workspace, then launch the existing mapping launch with `enable_dynamic_map_layer:=true`. That launch argument also switches the Host stream's `/host_ui/map_topic` to `/p5_dynamic_map`. Leave it false until timestamp-aligned bag/replay validates the layer and an on-site operator approves any later motion trial.

The node requires a valid normalized, axis-aligned map origin quaternion and exact-time TF for each cloud. It skips clouds when TF lookup fails or the cloud is stale. It uses the projected map's 2-D geometry and is intended first for read-only replay. Do not use its synthetic replay plot as robot acceptance.
