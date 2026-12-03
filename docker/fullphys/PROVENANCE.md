# Artifact provenance (partial build)

The local official base image ID is `sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b`. `docker image inspect` also reports `theamanansari/meity-uav-challenge@sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b` in RepoDigests. The Dockerfile pins that digest; `build.sh` also checks the cached `latest` image ID before staging. Remote registry content has not independently been checked.

On Spot, `stage_context.sh` checks these exact SHA-256 values before copying:

* Webots `/home/azureuser/simbench_v1/wb_opt/install-v1/bin/webots-bin`: `3f75a857bf6295fb3bed4590bb9533a5c2bf1b5b6c42ad0127819492cac16f98`. The project's `W_FINAL_02_BINARY_PROVENANCE.md` attributes this v1 build to the cached install archive, R2025a source and the v1 patches. A source rebuild is not bit reproducible according to that record.
* Patched ArduCopter `/home/azureuser/pushpak_webots_work/ardupilot_build_patched/arducopter`: `202c2a8d9e2ee2f5be33a7fc72cdb9d3d8b44bcceeea3c38c836e319065b2ae7`. The same provenance record identifies the clock-sync experimental build and leaves exact source-to-binary reproduction unresolved.
* M001 weights `/home/azureuser/uavx-artifacts/models/m001/best.pt`: `c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586`.

The adapter and assets are copied from the working Spot stack but are not yet individually pinned. The staging script copies only the generator's `pushpak_webots` package, not the complete generator tree; completeness has not been demonstrated. No training datasets are staged. The Python 3.14 host environment cannot be copied as binary extensions into the official image's Python 3.10. The Dockerfile proposes different compatible versions; equivalence and offline reproduction remain unverified. Transitive packages are not locked, so this is not yet a reproducible submission build.

## 2 Dec investigation

The tested local `wip-second` image ID is `sha256:b43c5eb93162871043d7b480f5e14aabef28b13e1be6c6b652a5821e6b5a1fd8`, 23,160,774,007 bytes. No image was rebuilt or exported during this investigation. The image contains both `copter.parm` and `gazebo-iris.parm`, and the live SITL reported loading them along with the five configured overlays. Spot was unreachable by SSH, so current host parameter file hashes and environment parity remain UNKNOWN. Build success does not establish mission acceptance.

## 2 Dec follow-up

The app layer was rebuilt on Main from `pushpak/uavx-runtime:wip` (`sha256:8c85eb5b75c46bc63e1982f2fe29e9e0cc0fd1afa79e8e8d9c73a0d3454f9f7f`) with the readiness gate in `docker/cal_gps.py`. The tested image is `sha256:3cb34573d5ac70a5b26bc614847e6433a33389bf91142604184165c5ed533ac0`, 23,160,774,241 bytes. No underlying Webots or SITL binary was rebuilt. Spot was not contacted; the host adapter path was unavailable on Main. Earlier provenance limitations still apply. Smoke and shutdown evidence is recorded in `VERIFICATION_RESULT.md`; mission acceptance remains unknown.
