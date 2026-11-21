# M2.5 onboard Shadow candidate

Runtime/API requires Python 3.10 or newer. The ROS Melodic ingress is a separate system Python/ROS process. The WSL validation ran on Ubuntu 22.04 x86_64; this does not establish Xavier/aarch64 compatibility.

The candidate is Shadow-only: `OnboardNode` uses `ShadowRosTransport`, reports `motion_output_enabled=false`, and has no SDK publisher. The supplied systemd units still contain site-specific `/home/ysc/airace_p6_onboard/source` paths and must be reviewed and edited for a deployment site. Do not start them as part of this build.

For WSL development, run `bash lite2_sim/hardware/run_onboard_shadow_wsl.sh`. For an onsite deployment, first follow `docs/M25_ONBOARD_INTEGRATION_REPORT.md` and its read-only checklist.
