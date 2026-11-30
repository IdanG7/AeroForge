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
