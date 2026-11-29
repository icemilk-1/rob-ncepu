# P6-VISION offline implementation and evidence

## Acceptance summary

| Requirement | Verified evidence and remaining limits |
| --- | --- |
| Football inference | YOLOv8n baseline and HSLVision fine-tune ran on the 911-image labeled HSLVision test split. F1 at IoU 0.5 was 0.530 and 0.895 respectively. Both models missed the external close-up. |
| Inputs | The onboard replay uses three public RGB frames from HSLVision. Depth, TF, maps, and motion feedback are synthetic. Distractors include real basketball and stone photos plus synthetic stone and pipe images. |
| Confirmation and deduplication | Regression cases cover duplicate timestamps, timing windows, loss and reacquisition, adjacent targets and reused camera track IDs. Real cross-view association thresholds remain uncalibrated. |
| Map localization and persistence | Capture-time TF and aligned depth produced a synthetic map point. Reopening the ledger preserved one report with its frame and location timestamp. |
| Existing mission integration | The onboard runtime consumed the vision payload through its IPC ingress and wrote the report to its existing ledger. |
| Continued exploration | The default shadow navigation configuration produced forward suggestions before and after the report. Integrating those suggestions drove the synthetic point model to the frontier. Subsequent closed-map updates completed the mission. |
| Abnormal data | Regressions exercise depth loss, stale TF, invalid transforms, detector timeout and observation feedback interruption. Slope and tunnel requests without approval preserve the current path. Approved observation uses simulated executor feedback in offline tests. |
| Field work | Use the deployment checklist for D435i alignment, extrinsics and image-time TF, Xavier timing and contention, close targets and independent stop acknowledgement. |

The [onboard acceptance XML](results/onboard_acceptance.xml) contains both
onboard replay results and the regression suite. The [public RGB replay](results/public_rgb_closed_loop.json)
records detector frames and target events. The Xavier overlay ships shadow-only
configuration and a preflight command. The archived evidence covers desktop
replay and does not establish field readiness.

## Shared task and navigation path

- `lite2_sim/onboard/OnboardNode` wraps the existing shared `HostNode`; its Explorer, A*, Pure Pursuit and safety checks remain the base navigation implementation. Replay, MuJoCo and onboard adapters use the same source package.
- SCAN is not imported by `navigation_core.__init__`; normal base-navigation imports do not load `scan_adapter`. SCAN remains an optional research/safety adapter.
- `RescueMission` covers start, perception, goal selection, navigation, recovery, target confirmation/location/reporting, resumed search, completion and cancellation. `RescueTargetTracker` performs multi-frame confirmation and deduplication. Confirmed but unlocated candidates are explicitly retained as `UNLOCATED`.
- Onboard vision events are processed by a bounded worker independent from navigation. Events update the target ledger without issuing motion or stopping navigation. The UI remains outside autonomous speed computation.

## YOLOv8n COCO sports-ball baseline

The optional adapter in `lite2_sim/controllers/sensor_capture/navigation_core/soccer_vision.py` uses the COCO `sports ball` category as a candidate detector; it is not soccer-specific. The pinned YOLOv8n weights are at `weights/yolov8n.pt`. Ultralytics and Torch are loaded lazily and are not navigation-core dependencies.

Run media inference from the repository root:

```powershell
python lite2_sim/tools/detect_soccer_media.py --input <image-or-video-or-folder> --output <result-folder> --weights research/rescue_vision/weights/yolov8n.pt
```

This workspace's default Windows Python has a Torch DLL load failure (`WinError 1114`). The existing `yolo_env` can run inference and training on the RTX 4060; set the process-local MKL variables shown below to avoid its duplicate OpenMP runtime error.

```powershell
$env:OMP_NUM_THREADS='1'; $env:MKL_NUM_THREADS='1'; $env:MKL_THREADING_LAYER='SEQUENTIAL'
conda activate yolo_env
python lite2_sim/tools/detect_soccer_media.py --input research/rescue_vision/fixtures/Soccer_ball_on_ground.jpg --output research/rescue_vision/results/yolov8n_cc0_soccer_smoke --weights research/rescue_vision/weights/yolov8n.pt --device 0
```

The COCO baseline smoke run on the CC0 soccer photo returned no `sports ball` detection and assigned a `toilet` prediction at confidence 0.881. The HSLVision-fine-tuned model also missed this separate close-up photo, predicting `robot` instead. These failures show the public soccer-field model does not cover this external scene. Both results and annotated frames are under `results/yolov8n_cc0_soccer_smoke/` and `results/hslvision_cc0_smoke/`; `accuracy_metrics` remains null for this single external image. The synthetic icon fixture also produced no sports-ball detection.

### Public-data fine-tuning

The selected adaptation dataset is [HSLVision](https://huggingface.co/datasets/whirlwind-ams/hslvision), a CC BY 4.0 robot-camera soccer dataset. Its upstream release has 4,247 train, 910 validation and 911 test images, with seven labeled categories (ball plus six other field objects). The dataset has robot-mounted viewpoints and a separate paired-depth release, but scenes are still soccer fields rather than rubble. `lite2_sim/tools/prepare_hslvision_yolo.py` downloads the exact upstream revision and preserves its split assignment while exporting YOLO labels. It accepts per-split limits for download/training smoke runs. `lite2_sim/tools/train_hslvision_yolo.py` fine-tunes YOLOv8n with the other classes retained, then evaluates the held-out upstream test split for the ball class. Results and error cases must remain separate from the one-photo CC0 external check.

Commands (the full 6,068-image export is preserved under `data/hslvision_yolo/`):

```powershell
python lite2_sim/tools/prepare_hslvision_yolo.py --output research/rescue_vision/data/hslvision_yolo
$env:OMP_NUM_THREADS='1'; $env:MKL_NUM_THREADS='1'; $env:MKL_THREADING_LAYER='SEQUENTIAL'
conda activate yolo_env
python lite2_sim/tools/train_hslvision_yolo.py --data research/rescue_vision/data/hslvision_yolo/data.yaml --weights research/rescue_vision/weights/yolov8n.pt --output research/rescue_vision/training --device 0 --fraction 1.0 --epochs 10 --batch 8
```

The RTX 4060 Laptop GPU completed 10 epochs on all 4,247 training images at 640 px, batch 8. The upstream 911-image test split scored P=0.963, R=0.835, F1=0.895 at confidence 0.25 and IoU 0.5 with the same evaluator used for the COCO model (baseline P=0.912, R=0.373, F1=0.530). Ultralytics test-split mAP50 was 0.889 and mAP50-95 was 0.689. Detailed records: `training/training_result.json`, `results/hslvision_test_finetuned_iou50_conf025.json`, and `results/hslvision_test_coco_baseline.json`. The usable checkpoint is `weights/yolov8n_hslvision.pt` (SHA-256 `38BAA208B5F3A02CC8008E0B34A67FFDB55CD57A046228F589D7B106057F4BA7`).

The included photo `fixtures/Soccer_ball_on_ground.jpg` is a CC0 1.0 image by Petey21, downloaded from [Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Soccer_ball_on_ground.jpg). HSLVision is CC BY 4.0; its image/annotation source and exact revision are recorded in `data/hslvision_yolo/dataset_manifest.json`. The YOLOv8n initial weight was downloaded from the official Ultralytics v8.3.0 release asset. Ultralytics distributes the software/model under AGPL-3.0 or an enterprise license; review licensing before redistribution or commercial deployment. Keep the attribution with this workspace.

## RGB-D location and target lifecycle

The onboard task config accepts `onboard.vision.min_frames` (default 3),
`min_confidence` (0.5), `merge_radius_m` (0.16), `candidate_timeout_s` (1.0)
and `target_lost_s` (2.0) under the same section. These settings apply to
each new rescue task. The confirmation count must fit within the candidate
time window. Adjust these values using observed camera cadence and separately
measured localization errors.

`robust_bbox_depth` selects a depth layer supported near the bounding-box center, then takes the median of matching samples in the inner box. `localize_detections` requires the RGB stamp, aligned-depth stamp, observation-time camera-to-map TF stamp, and current time. Missing, stale, or mismatched inputs leave the 2-D candidate intact and emit no map `xyz`.

The projected point represents the visible surface, not the ball center. Location uncertainty is uncalibrated; no covariance is invented. D435i depth, bounding-box, extrinsic and TF uncertainty plus the soccer-ball radius correction must be measured before reporting center accuracy. Spatial target merge radius `.16 m` is provisional.

The optional ROS1 adapter publishes timestamped JSON to the existing `/rescue/detections` ingress. It processes the newest pending RGB frame, selects the nearest buffered aligned depth by timestamp, and requests TF at the RGB stamp. If depth, calibration or TF is unavailable, the event carries 2-D detections only. Frames that exceed the age limit during inference are discarded.

Use a Python 3 environment that can import `rospy`, `sensor_msgs`, `std_msgs`, `tf`, `tf2_ros` and `cv_bridge`. PyTorch and Ultralytics are only needed for `.pt`/TorchScript weights; `.onnx` weights use the OpenCV DNN backend below. On Xavier with ROS Melodic, the Python 3 ROS modules and the matching `cv_bridge` build must be available in that environment. Install the package with catkin or make the source script executable on Linux for a source workspace launch. Pass absolute paths to the interpreter, repository root and checkpoint.

```bash
roslaunch lite2_sim rescue_vision.launch source_root:=/path/to/airace \
  python:=/path/to/vision/bin/python3 weights:=/path/to/yolov8n_hslvision.pt
```

The launch and Python source were checked on the development PC. Xavier runtime validation requires the target ROS environment and camera stream.

## ONNX backend (no Torch/Ultralytics)

`run_rescue_vision.py` selects `OnnxSoccerDetector` when `~weights` ends with `.onnx`. It uses `cv2.dnn.readNetFromONNX` with letterbox, YOLOv8 head decoding and per-class NMS, so neither Torch nor Ultralytics is needed. The repository models are `research/rescue_vision/weights/yolov8n_ball_h_*.onnx` (classes `soccer_ball`, `finish_h`; ultralytics export at opset 12, static 640). `finish_h` is emitted as `label:"h"` in `detections`, so the shared RGB-D localisation and the finish-marker gates apply to the same frame. Preflight skips the Torch/Ultralytics import check for `.onnx`:

```bash
python3 lite2_sim/scripts/run_rescue_vision.py --preflight \
  --weights research/rescue_vision/weights/yolov8n_ball_h_public1k_20261127.onnx
```

One 640 forward took about 104 ms on a Windows CPU via OpenCV DNN. Xavier timing is unmeasured; the finish gate needs three frames inside `onboard.finish_marker.window_s` (default 1 s), so a slow board may require raising that window. `~device` accepts `cpu` (default) and `cuda` (requires an OpenCV build with CUDA). Local validation against 12 labelled composites matched ground truth at IoU 0.92–0.98 for both classes.

## Letter-H finish marker (independent node)

`lite2_sim/scripts/run_finish_marker.py` detects the finish letter H without Ultralytics or Torch: OpenCV candidates are scored by a HOG/SVM model trained with `lite2_sim/tools/vision/train_h_marker.py`, then localised with the same aligned depth and image-time TF helpers. It publishes the usual `lite2-target-detection-v1` event with `label:"h"` to `/rescue/detections`; the existing three-frame confirmation and early-stop gates in the onboard runtime decide completion. Design, data format and acceptance limits: [docs/design/h_finish_marker.md](../../docs/design/h_finish_marker.md). No field frames or trained model ship with the repository, so accuracy is unmeasured until site data exists.

## Offline evidence

Run the targeted tests and synthetic end-to-end replay:

```powershell
pytest -q lite2_sim/tests/test_rescue_mission.py lite2_sim/tests/test_onboard_runtime.py lite2_sim/tests/test_onboard_ros_ingress.py
python lite2_sim/tools/verify_rescue_replay.py --out research/rescue_vision/results/synthetic_closed_loop.json
```

`results/synthetic_closed_loop.json` labels its inputs `synthetic_inputs_only` and `detector_executed: false`. It exercises the shared A*/Pure Pursuit route, nonzero motion recommendation, blocked-route stop, dead-end recovery, synthetic RGB-D projection, target confirmation/reporting, continued navigation without vision control, and fail-closed depth/TF/pose checks. This establishes software-interface behavior only. The image-model smoke record above is a separate real detector run.

## Deployment and real-system gates

- Establish a Lite2-domain validation set with rubble, pipe openings, decoys, occlusion, lighting, blur and distance strata; split by recording session. Fine-tuning improved HSLVision test recall, but both COCO and HSLVision models miss the independent close-up photo and no rubble-domain claim is established.
- Measure the ROS image/depth matching and image-stamp TF lookup on Xavier. Verify alignment, map correction, surface-to-center semantics and duplicate handling on close balls.
- A planar route and fresh depth heartbeat do not prove 3-D body clearance. Unknown swept volume must stop. Integrate the independent 3-D collision gate using Lite2's measured body envelope and validated sensor coverage before rough-terrain or tunnel motion.
- Existing TF timing/map-correction freshness remains an S0 real-motion blocker. The onboard service remains shadow-only (`motion_output_enabled=false`); SDK authority was not changed.
- Xavier CPU/GPU, memory, latency, queue-drop and combined SLAM/navigation load are unmeasured. PC CPU timing does not transfer to Xavier.

See [ONBOARD_DEPLOYMENT_CHECKLIST.md](ONBOARD_DEPLOYMENT_CHECKLIST.md) and `docs/subsystems/onboard/TF_TIMING_REPORT.md`, `CONTROL_AUTHORITY_AUDIT.md`, and `S0_REAL_ACCEPTANCE.md` for the field gates and rollback procedure.
