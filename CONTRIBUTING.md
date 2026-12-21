# Contributing

## Checks

Run from the repository root. Formatting requires clang-format 18 on the host.
The linter and simulation tests run in Docker.

```bash
make format-check  # Use make format to apply fixes.
make test          # C++ scenarios, ROS 2 and the viewer under Xvfb.
make lint          # clang-tidy 18 on the project's CMake targets.
python3 -m unittest discover -s .github/scripts
```

CI runs on pull requests and pushes to `dev` and `main`. See the
[test criteria](docs/tests.md) and [optional SDK test](docs/tests.md#sharpa-sdk).

## Build dependencies

`make build` initializes the [W01 submodule](.gitmodules) and builds the ROS 2
package with colcon in Docker. The build uses the high-fidelity hand models
and [extracts joint limits](src/sharpa_mujoco/tools/extract_limits.py) from
Sharpa's firmware tables.

CMake downloads the MuJoCo library, headers and Simulate sources from one
[release archive](https://github.com/google-deepmind/mujoco/releases), verifies
its SHA-256 checksum and caches it with BuildKit. To upgrade, change
`MUJOCO_VERSION` and `URL_HASH` in [CMakeLists.txt](thirdparty/mujoco/CMakeLists.txt)
and run `make test`.

If GitHub is reachable from the host but the Docker build stalls during
download, try `make build BUILD_NETWORK=host`. This affects only the build.
The emulator and tests still run with `--network none`.

## Versioning

Use a title like `feat: add a gesture` or `fix(viewer): handle pause` for PRs into `main`.
After a merge passes CI, GitHub Actions updates [package.xml](src/sharpa_mujoco/package.xml)
in a separate commit. The bot needs permission to push to `main`.

| PR title prefix | Version change |
| --- | --- |
| Any supported type with `!`, e.g. `feat!:` | Major |
| `feat:` | Minor |
| `fix:`, `perf:`, `refactor:` | Patch |
| `docs:`, `test:`, `ci:`, `build:`, `chore:` | None |

Direct pushes and reruns of an already processed PR keep the current version.
