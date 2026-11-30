# AGENTS.md

Working rules for agents in the RDK Stereo Camera SDK. For user-facing build and usage instructions, start at [README.md](README.md). For contribution and review rules, see [CONTRIBUTING.md](CONTRIBUTING.md).

## Start with the right checkout

- Check the repository path, branch, upstream and `git status --short --branch` before writing. The session workspace, SDK checkout and board checkout may be different directories.
- Start new work on `feature/<topic>` from the latest `origin/develop`. If the maintainer is editing another branch, use a separate Git worktree. Do not switch their checkout, stash their changes or copy an old local file over their version.
- Pin down the scope and success criteria before editing. Ask before expanding the scope or changing API/ABI behavior beyond the request. A review or investigation is read-only unless implementation is requested.
- Give parallel tasks disjoint file scopes. The lead checks the combined diff and owns synchronization to the board.

## Where to make changes

| Area | Source of truth |
| --- | --- |
| Public C API and ABI | [core/include/dstereo_cam.h](core/include/dstereo_cam.h) and [core/src/dstereo_cam.cpp](core/src/dstereo_cam.cpp) |
| C device presets | [core/include/dstereo_cam_define.h](core/include/dstereo_cam_define.h), using GNU C initializers |
| Camera pipeline | [core/src/devices/pipeline](core/src/devices/pipeline); the Makefile selects one backend, included through `DSC_PLATFORM_IMPL` |
| IMU and EEPROM models | [core/src/devices/imu](core/src/devices/imu) and [core/src/devices/eeprom](core/src/devices/eeprom) |
| Timing, rectification, I2C and FIFO | [core/src/base](core/src/base) |
| CLI commands | [core/samples/dsc](core/samples/dsc) and the corresponding program in [core/samples](core/samples) or [core/src/tools](core/src/tools) |
| Python binding | [python/dstereo_cam](python/dstereo_cam); update ctypes declarations, config, presets and type stubs where the C contract changes |
| ROS 2 wrapper | [ros2/src/dstereo_cam](ros2/src/dstereo_cam); it consumes the C library and C presets, not the Python binding |

Keep every consumer of a changed C struct in sync, including field order, types and alignment. Compare Python presets with C macros before claiming parity. Check actual topic, launch and parameter names against the ROS source. Update both README languages for user-facing behavior changes.

Do not conflate the LPWM trigger edge used for FSYNC tracking, the camera exposure-midpoint estimate and the IMU timestamp published after group-delay compensation. Keep time bases and units explicit; do not apply the SDK compensation again in a wrapper. A timestamp difference between two messages is not by itself a measured transport delay or physical alignment error.

## Board work and temporary files

- Board access, source sync, builds, installs and service restarts are separate actions. Do not infer authorization from a local change. If asked not to sync, stay local.
- Before a board operation, identify the board, OS, checkout path, branch and exact source revision. Before opening shared camera/IMU hardware or binding a port, check the actual owner; do not stop unrelated processes.
- Treat board edits as user work. Before uploading, compare the destination with the version read for the edit. On divergence, rebase onto the latest file; never overwrite a whole checkout to resolve a conflict. If requested, sync each verified file as it finishes.
- Put diagnostics, builds and preview services in a task-specific temporary directory. Keep only requested deliverables or needed evidence off the board. On completion, remove only artifacts you created and can identify exactly. Never clean by deleting everything outside an allowlist under `/root`.
- For a service the user wants left running, report the verified URL, process or service identity and stop command. Verify the data path from the user's side, not just the port: for a camera preview, check that new frames arrive over the intended protocol.

## Build and verify only what the change needs

Build the native SDK on a supported RDK environment with its platform headers and libraries. From `core/`, run `DSC_NO_CONFIRM=1 make RDKX5 lib` for a library-only X5 build. Use the correct first goal for other platforms (`RDKS100` or `RDKS600`); see [core/README.md](core/README.md) for sample, tool and package targets.

Build the core before testing wrappers. For Python tests, point `DSC_LIB` at the intended build; the wheel does not bundle the native library. For ROS 2, use matching headers and library; set `DSC_INCLUDE_DIR` and `DSC_LIBRARY` explicitly when needed. CMake resolves them separately. C presets expand at compile time, so rebuild affected consumers and verify the loaded library and preset rather than trusting old install or build output. Use a fresh build directory when dependency tracking or cached paths are in doubt. See [python/README.md](python/README.md) and the [ROS 2 README](ros2/src/dstereo_cam/README.md).

- Check the final scope and run `git diff --check`. For comment-only edits, compare code tokens with the baseline, preserving strings, character literals and preprocessor continuations. Keep licenses and SPDX notices intact. Use English first, then Chinese, when adding paired C/C++ comments; keep constraints, units and ownership rules, not narration of obvious code.
- For a Python-only change, run targeted Python checks. For a behavior change, exercise both success and failure paths and the affected consumer. Use the real hardware path before making a hardware claim; a skipped test, simulation or successful build is not a device run.
- Report the exact check, environment and result. For timing or sensor measurements, distinguish measured values from estimates or replay results and state the setup that produced them. Use “supported” only where there is evidence of a build and run on that platform; a checked-in preset alone does not establish support.
- Do not commit generated builds, recordings, logs, credentials or per-user editor settings. Leave unrelated modifications untouched.

## Delivery and releases

Fetch and compare `origin/develop` before committing or pushing. Stage only reviewed files. When authorized to submit, commit and push the feature branch; open a PR targeting `develop` if credentials are available, otherwise provide the compare link. State the scope, checks and gaps. **Do not push directly to `develop` or `main`, self-approve, or merge on behalf of the maintainer.** Rewriting a published feature branch requires explicit approval and an exact `--force-with-lease=<ref>:<old-tip>`.

The maintainer chooses the release version and any Alpha/Beta suffix. The suffix belongs on the tag, not in [VERSION](VERSION). For a version bump, update `VERSION` and [the ROS 2 manifest](ros2/src/dstereo_cam/package.xml) together, then verify the reported versions. Submit the bump to `develop` by PR with the maintainer's go-ahead. The maintainer then merges `develop` into `main` with `--no-ff` and authorizes the annotated release tag on that merge commit. Never move or delete an existing release tag. A request to develop or test a feature is not a release request.
