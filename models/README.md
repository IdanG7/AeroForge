# Model files

Neural-network models used by optional modules. They are data, not code built here.

| File | Used by | Source | Licence | Size | SHA-256 |
|------|---------|--------|---------|------|---------|
| `object_tracking_vittrack_2023sep.onnx` | `type: vit` tracker (`src/tracking/vit_tracker.cpp`) | [OpenCV Zoo, object_tracking_vittrack](https://github.com/opencv/opencv_zoo/tree/main/models/object_tracking_vittrack), downloaded 2026-11-29 | Apache-2.0 | 714,726 bytes | `2990f0b7cd44d92afa48cd97db6de7be113fc1d9594fddb74e2725c10478e91d` |
| `object_detection_yolox_2022nov.onnx` (not committed, manifest `yolox_s.json`) | `type: person_yolox` detector (`src/vision/detector_person_yolox.cpp`) | [OpenCV Zoo, object_detection_yolox](https://github.com/opencv/opencv_zoo/tree/main/models/object_detection_yolox) (YOLOX-s), downloaded 2026-11-30; hash equals the Git LFS pointer's oid | Apache-2.0 | 35,858,002 bytes | `c5c2d13e59ae883e6af3b45daea64af4833a4951c92d116ec270d9ddbe998063` |
| `pose_estimation_mediapipe_2023mar.onnx` | `type: pose_rtmpose` with `model: mediapipe_pose`, the default (`src/perception/pose_dnn.cpp`); manifest `pose_mediapipe.json` | [OpenCV Zoo, pose_estimation_mediapipe](https://github.com/opencv/opencv_zoo/tree/main/models/pose_estimation_mediapipe), downloaded 2026-11-30 | Apache-2.0 (LICENSE file in that directory) | 5,557,238 bytes | `9d89c599319a18fb7d2e28451a883476164543182bafca5f09eb2cf767ed2f3f` |
| `rtmpose-t_simcc-body7_pt-body7_420e-256x192-026a1439_20230504.onnx` | `type: pose_rtmpose` with `model: rtmpose` (not the default). **No manifest: manual step.** The fetch script takes single files and this model is published only inside a zip | Download [the zip](https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/rtmpose-t_simcc-body7_pt-body7_420e-256x192-026a1439_20230504.zip) (12,547,710 bytes, SHA-256 `937003a70832d9cc34ea16927f504792f3133e92dda1b9c626236bbbe9e805cb`) linked from the [MMPose RTMPose page](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose), extract `.../end2end.onnx` into an empty directory, copy it to `models/` under this name and check the SHA-256. Downloaded 2026-11-30. Its tests skip while it is absent | MMPose code: Apache-2.0. Weights: no licence statement found on the project page. Trained on 7 public datasets (AI Challenger, COCO, CrowdPose, MPII, sub-JHMDB, Halpe, PoseTrack18) whose terms were not checked: **unknown** | 13,350,364 bytes | `a6c2f6a3896a4d51131d14d7a80a3d08b50f559af5a58a45d5b098aef510a70f` |

To check a file: `sha256sum models/<file>` (Git Bash, macOS, Linux) or
`Get-FileHash models\<file>` (PowerShell).

Paths in configs are relative to the directory the application is started from, so run it
from the repository root or give an absolute `model_path`.

The application does not check the hash when it loads the model (see `docs/TECHNICAL_DEBT.md`
1.21); compare it by hand after a download.

## Fetching models

Each model has a manifest `models/<id>.json`. Only VitTrack (`vittrack.json`) is committed as a
binary; every other model must not be committed, it gets a manifest and is downloaded.

```
cmake -P tools/fetch_models.cmake                      # fetch whatever is missing
cmake -DMODEL=vittrack -P tools/fetch_models.cmake     # one manifest only
cmake -DCHECK_ONLY=ON -P tools/fetch_models.cmake      # verify only; a missing file is an error
```

It can be run from any directory. A file that is present with the right SHA-256 prints `ok` and
causes no network access. A file that is present with a different hash is an error and is never
overwritten. Downloads go to `<file>.part`, are hash-checked, then renamed.

Manifest fields (all required):

| Field | Meaning |
|-------|---------|
| `file` | Bare file name under `models/` (no `/`, `\` or `..`) |
| `url` | Direct download URL, must start with `https://` |
| `sha256` | 64 hex characters |
| `size` | Size in bytes (integer) |
| `licence` | Licence of the model |
| `source` | Where the model comes from |
