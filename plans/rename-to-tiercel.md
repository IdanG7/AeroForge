# Rename AeroForge to Tiercel (plan)

Status (2026-11-30): **approved by the owner with all four recommendations, and applied on
branch `chore/rename-to-tiercel`** (on top of the stage B commit, not on a merged base, at the
owner's direction). The GitHub repository rename and the push are not done. The owner chose
the name "Tiercel" (a male falcon) on 2026-11-30.

Differences from the plan below:
- `vcpkg.json` keeps `"name": "aeroforge"`. The field is cosmetic, and editing that file risks
  a 44-minute dependency rebuild locally and in CI.
- The PyTracking wire prefix `AFJSON ` (a string exchanged between the C++ side and the Python
  wrapper) is unchanged.
- The system constant `AF_UNIX` was excluded from the `AF_` to `TC_` replacement.
- Batch files that `cd` into the local checkout still name `D:\Projects\AeroForge`, because
  the local folder is not renamed (decision 4).
- The GCC compile check under WSL (step 5) was not run.

## Name check

Two web searches on 2026-11-30 ("Tiercel" with drone, robotics, computer vision; "tiercel"
GitHub repository) found no software project of that name. This is not a trademark search
and does not cover package registries. **[unverified]** that the name is free everywhere.

## When

After the stage B commit on `feat/stage-b0-scaffolding`, and preferably after pull request 2
(stage A) is merged. The rename touches about 100 files; done earlier it conflicts with both.
It goes on its own branch, as one commit that changes names and nothing else, so the diff
can be reviewed as a pure rename.

## What changes

Counts are from `git grep` on 2026-11-30: `aeroforge` 286 hits in 98 files, `AeroForge` 88 in
36, `AEROFORGE` 84 in 20.

| Item | From | To |
|---|---|---|
| CMake project | `project(AeroForge ...)` | `project(Tiercel ...)` |
| CMake options | `AEROFORGE_WITH_IMGUI`, `_WITH_DJI`, `_BUILD_TESTS`, `_BUILD_APPS` | `TIERCEL_...` |
| Executables | `aeroforge-track`, `aeroforge-annotate` (and their source file names) | `tiercel-track`, `tiercel-annotate` |
| Public headers | `include/aeroforge/` (22 files), `#include "aeroforge/..."` | `include/tiercel/` |
| Test variable | `AEROFORGE_REQUIRE_MODELS` | `TIERCEL_REQUIRE_MODELS` |
| Norfair socket default | `/tmp/aeroforge_norfair.sock` (C++ and `services/norfair`) | `/tmp/tiercel_norfair.sock` |
| CI and release workflows | version grep on `project(AeroForge VERSION`, artifact names `aeroforge-windows-x64-...` | new names |
| vcpkg manifest name, presets, `test_wrapper.bat`, `python/`, `services/norfair/` | `aeroforge` | `tiercel` |
| README, `docs/`, `plans/` | AeroForge | Tiercel, with one line saying it was formerly AeroForge |

## Decisions for the owner

1. **Namespace and library prefix.** The code uses `namespace af` and CMake targets `af_*`
   (`af_pipeline`, `af_perception`, ...). Recommended: rename to `tc` and `tc_*` in the same
   commit, so no trace of the old initials stays. Alternative: leave `af`, which keeps the
   diff much smaller but leaves a prefix that no longer means anything.
2. **Recordings.** `meta.json` has a key `aeroforge_version`. Recommended: write
   `tiercel_version`, and keep reading `aeroforge_version` when the new key is absent, so
   existing recordings load. No format version change. A test loads an old-style `meta.json`.
3. **GitHub repository name.** `IdanG7/AeroForge` to `IdanG7/Tiercel`. GitHub redirects the
   old URL. This is done in the repository settings by the owner, or by me only on an explicit
   yes; the local remote URL is updated afterwards.
4. **Local folder.** `D:\Projects\AeroForge` can stay. Renaming it also moves where the
   assistant's saved notes for this project are looked up, so it is better left, or done
   last and by hand.

## What does not change

- Behaviour, config file keys and module type names (`person_yolox`, `bytetrack`, ...).
- The version number. The release workflow publishes when the version changes, so the rename
  must not touch it.
- Git history, tags and existing releases.

## Steps

1. New branch from the merged base.
2. `git mv` the header directory and the two app source files.
3. Replace the three spellings by script, in a fixed order, excluding `vcpkg/`, `build/`,
   `.claude/` and binary files; then the namespace and target prefix if decision 1 is yes.
4. Recording key with the fallback (decision 2), with a test seen failing first.
5. Format; build and run the whole test suite in Release and Debug on Windows; the GCC
   compile check under WSL.
6. `git grep -i aeroforge` must return only the intended mentions: the "formerly AeroForge"
   line, the recording fallback, and historical text in `plans/`.
7. Commit; push and open a pull request only on the owner's yes. CI then checks macOS and
   Linux, which cannot be checked locally.

## Risks

- Anything outside the repository that calls `aeroforge-track` by name (scripts, shortcuts)
  breaks. None is known.
- The release workflow parses `CMakeLists.txt` for the version by project name; a missed
  edit there breaks releases silently until the next version bump. Covered by step 6.
- A stale build directory keeps the old option names in its cache; the build directories are
  reconfigured from scratch for step 5 (dependencies are not rebuilt).
