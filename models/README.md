# Model files

Neural-network models used by optional modules. They are data, not code built here.

| File | Used by | Source | Licence | Size | SHA-256 |
|------|---------|--------|---------|------|---------|
| `object_tracking_vittrack_2023sep.onnx` | `type: vit` tracker (`src/tracking/vit_tracker.cpp`) | [OpenCV Zoo, object_tracking_vittrack](https://github.com/opencv/opencv_zoo/tree/main/models/object_tracking_vittrack), downloaded 2026-11-29 | Apache-2.0 | 714,726 bytes | `2990f0b7cd44d92afa48cd97db6de7be113fc1d9594fddb74e2725c10478e91d` |

To check a file: `sha256sum models/<file>` (Git Bash, macOS, Linux) or
`Get-FileHash models\<file>` (PowerShell).

Paths in configs are relative to the directory the application is started from, so run it
from the repository root or give an absolute `model_path`.

The application does not check the hash when it loads the model (see `docs/TECHNICAL_DEBT.md`
1.21); compare it by hand after a download.
