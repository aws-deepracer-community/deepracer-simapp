---
name: deepracer-dockerfile-update
description: "Use when: updating Dockerfile.upstream or Dockerfile.upstream-adjusted to a new deepracer-on-aws-simapp version; syncing changes from a new upstream ECR image; inspecting docker image layers to find version bumps; reverse-engineering changes between simapp image versions."
---

# DeepRacer SimApp Dockerfile Update

## Overview

`Dockerfile.upstream` tracks `public.ecr.aws/aws-solutions/deepracer-on-aws-simapp` verbatim.  
`Dockerfile.upstream-adjusted` is a derived variant with local patches (e.g. removing `ros-$ROS_DISTRO-desktop`, adding custom `web-video-server`, different ROS repo config).

Apply changes found in the new upstream image to **both** files, but only apply changes to `Dockerfile.upstream-adjusted` where the relevant section exists and was not intentionally diverged.

---

## Workflow

### 1. Confirm the image is available locally

```bash
docker images | grep deepracer-on-aws-simapp
```

If not present, pull it:

```bash
docker pull public.ecr.aws/aws-solutions/deepracer-on-aws-simapp:<VERSION>
```

### 2. Inspect image metadata

Get environment variables, entrypoint, working directory, and labels:

```bash
docker inspect public.ecr.aws/aws-solutions/deepracer-on-aws-simapp:<VERSION> | python3 -c "
import json, sys
data = json.load(sys.stdin)
cfg = data[0].get('Config', {})
print('Created:', data[0].get('Created'))
print('ID:', data[0].get('Id')[:20])
print('Env:', json.dumps(cfg.get('Env', []), indent=2))
print('Entrypoint:', cfg.get('Entrypoint'))
print('WorkingDir:', cfg.get('WorkingDir'))
"
```

### 3. Extract and compare layer history

Save full layer history for both the previous and new version:

```bash
docker history public.ecr.aws/aws-solutions/deepracer-on-aws-simapp:<OLD> \
  --no-trunc --format "{{.CreatedBy}}" > /tmp/old_history.txt

docker history public.ecr.aws/aws-solutions/deepracer-on-aws-simapp:<NEW> \
  --no-trunc --format "{{.CreatedBy}}" > /tmp/new_history.txt

diff <(sort /tmp/old_history.txt) <(sort /tmp/new_history.txt)
```

The diff output shows exactly which layers changed. Each line is a Dockerfile `RUN`, `ENV`, `COPY`, etc. instruction.

### 4. Identify changes

For each differing layer, determine the category:

| Category | Example | What to update |
|----------|---------|----------------|
| Package version bump | `curl==8.16.0` → `conda-forge::curl==8.19.0` | Version pin in both files |
| New package added | new apt/pip install | Add to both files |
| Package removed | layer deleted | Remove from both files |
| New ENV variable | `ENV FOO=bar` | Add ENV to both files |
| New COPY/layer | new COPY instruction | Evaluate if applicable to adjusted |
| Structural change | reordered layers | Update both files if order matters |

### 5. Update the Dockerfile headers

Always update the comment block at the top of `Dockerfile.upstream`:

```dockerfile
# Optimized Dockerfile for public.ecr.aws/aws-solutions/deepracer-on-aws-simapp:<NEW_VERSION>
# Image ID: <first 12 chars of image ID>
# Base: Ubuntu 24.04 (Noble)
# Built: <Creation date from docker inspect>
# Optimized: <today's date>
```

For `Dockerfile.upstream-adjusted`, update the same header fields.

### 6. Apply changes

Use `multi_replace_string_in_file` to apply all edits in a single call across both files.

**Key divergences in `Dockerfile.upstream-adjusted`** — do NOT revert these intentional differences:
- Uses `ros-$ROS_DISTRO-web-video-server` instead of `ros-$ROS_DISTRO-desktop`
- Adds `COPY ./bundle/src/deepracer_node_monitor/config/*.txt /opt/amazon/script/config/`
- Build/log cleanup after ROS packages build: `rm -rf /opt/amazon/log /opt/amazon/build`

### 7. Validate

After editing:

```bash
# Check both files parse (no syntax errors)
docker buildx build --check -f docker/Dockerfile.upstream .
docker buildx build --check -f docker/Dockerfile.upstream-adjusted .
```

---

## Reference: Known Version History

> **Always add a row to this table when completing an update.** Record the version, built date, and a concise summary of every change found in the layer diff.

| Image Version | Key Changes |
|---------------|-------------|
| v1.0.6 | Baseline for `Dockerfile.upstream-adjusted` |
| v1.0.8 | Baseline for `Dockerfile.upstream` |
| v1.0.9 | Added `conda-forge::curl==8.16.0`, `libcurl==8.16.0` (security fix) |
| v1.0.11 | Bumped `conda-forge::curl==8.19.0`, `conda-forge::libcurl==8.19.0` |
| v1.0.12 | Baseline (from v1.0.11 base) |
| v1.0.13 | Base Ubuntu layer refresh only; `LABEL org.opencontainers.image.ref.name=ubuntu` removed; no package changes |
| v1.1.3 | Base Ubuntu layer refresh; `urllib3==2.7.0`; `conda-forge::curl==8.20.0`, `conda-forge::libcurl==8.20.0`; added `nginx==1.31.1` to conda install; removed `19-aws-sdk.list` from rosdep init |
| v1.1.4 | Base layer rebuild only; no package changes |
| v1.1.7 | Base layer rebuild only; no package changes (layer history identical to v1.1.4) |
| v1.2.0 | Base layer rebuild only; no package changes (layer history identical to v1.1.7; base Ubuntu layer SHA unchanged) |
| v1.2.1 | `cryptography==48.0.1` (was `46.0.7`); `nginx==1.31.2` (was `1.31.1`) |
| v1.2.2 | Base layer rebuild only; no package changes (layer history identical to v1.2.1; built 2026-06-29) |
| v1.2.3 | `conda-forge::curl==8.21.0`, `conda-forge::libcurl==8.21.0` (was `8.20.0`); built 2026-07-13 |
| v1.2.4 | `pillow==12.3.0` (was `12.2.0`); `nginx==1.31.3` (was `1.31.2`); built 2026-07-17 |
| v1.2.9 | `cryptography==50.0.0` (was `48.0.1`); debconf frontend switched to `Dialog`; built 2026-08-12 |
| v1.2.10 | Base Ubuntu layer refresh; Redis bumped to `8.10.1` (was `8.8.0`) with Redis module directories removed before build; built 2026-09-08 |
| v1.2.11 | `conda-forge::curl==8.22.0` and `conda-forge::libcurl==8.22.0` (was `8.21.0`); built 2026-09-15 |
| v1.3.1 | `urllib3==2.8.0` in pip and conda (was `2.7.0`); remove `opensslv.h` from both conda environments; built 2026-10-02 |
| v1.3.3 | Base Ubuntu layer refresh only; no package changes (all other layer history identical to v1.3.1); built 2026-10-12 |
| v1.3.4 | `conda-forge::curl==8.23.0`, `conda-forge::libcurl==8.23.0` (was `8.22.0`); `nginx==1.31.7` (was `1.31.3`); base Ubuntu layer unchanged; built 2026-10-19 |
| v1.3.7 | Base Ubuntu layer refresh; `pillow==13.0.0` (was `12.3.0`); conda `brotli-python==1.2.1` (was `1.2.0`); built 2026-11-06 |
| v1.4.0 | Major rewrite: Ubuntu 26.04, ROS 2 Lyrical (snapshot 2026-10-05, was Jazzy), Python 3.14 (Miniconda py314 26.7.1-1, checksum-verified), Gazebo Jetty via ROS vendor packages (Gazebo apt repo, `gz-harmonic`, source-built CMake 3.20.6 and `apt --only-upgrade` step removed); `apt-get upgrade` + single base package layer; bsdtar as `tar` during build; added `ros2-controllers`, `ros-packages.txt` dump, `FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA`; AWS SDK C++ 1.11.907 (commit-pinned), Redis 8.10.2 (sha256-verified); all pip pins bumped (numpy 2.5.3, tensorflow 2.22.0rc0 + keras-nightly + tf_keras, pygame-ce, protobuf 7.36.2, setuptools 84.0.0, wheel 0.48.0 …); conda env/pinned conda install reworked (`environment.yml` copied before env creation, conda-forge strict channel); built 2026-11-10 |
| v1.4.1 | Image rebuild only; no package, ENV or layer-history changes (identical to v1.4.0; base Ubuntu layer unchanged); built 2026-11-12 |
| v1.4.6 | Base Ubuntu layer refresh; added `semver==3.2.0` to pip; added conda `brotli-python==1.2.1`, `brotlicffi==1.2.1.0`, `semver==3.2.0`, and `nginx==1.31.10`; built 2026-12-14 |
| v1.4.7 | Ubuntu 26.04 base layer rebuilt; Docker history instructions and image configuration unchanged; derived layer sizes changed; built 2026-12-21 |
| v1.4.8 | `conda-forge::curl==8.24.0`, `conda-forge::libcurl==8.24.0` (was `8.23.0`), also `curl==8.24.0` in `bundle/configs/environment.yml`; keep the `Dockerfile.build-core` curl pins in step; other copied files, `ros-packages.txt`, image config and Ubuntu base layer unchanged; built 2026-12-29 |
