# PUSHPAK UAV-X full-physics image (Webots + ArduPilot SITL), reproducible from a git clone.
# Binary runtime pieces that are not in git (custom Webots build, its runtime libraries, the
# patched ArduCopter SITL binary, the Webots adapter/scene, the organiser uavsim package and the
# YOLO weights) are downloaded from this repository's GitHub release ${ASSET_TAG} and verified
# against docker/fullphys/release_assets.sha256 (committed in git) before use.
ARG ORGANISER_BASE=theamanansari/meity-uav-challenge@sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b

FROM ${ORGANISER_BASE} AS fetch
USER root
ARG ASSET_TAG=fullphys-runtime-v1
ARG ASSET_BASE=https://github.com/Atech158/Gamechangers-UAV-X-BVLOS-Pushpak-GC/releases/download/${ASSET_TAG}
COPY docker/fullphys/release_assets.sha256 /tmp/assets/release_assets.sha256
RUN set -eu; cd /tmp/assets; \
    for f in $(awk '{print $2}' release_assets.sha256); do \
      curl -fsSL --retry 5 --retry-delay 5 -o "$f" "${ASSET_BASE}/$f"; done; \
    sha256sum -c release_assets.sha256; \
    mkdir -p /stage /wheels; \
    cat pushpak-fullphys-runtime-v1.tar.gz.part* | tar -xzf - -C /stage; \
    tar -xzf pushpak-fullphys-wheels-v1.tar.gz -C /wheels; \
    echo '3f75a857bf6295fb3bed4590bb9533a5c2bf1b5b6c42ad0127819492cac16f98  /stage/deps/webots/bin/webots-bin' | sha256sum -c -; \
    echo '202c2a8d9e2ee2f5be33a7fc72cdb9d3d8b44bcceeea3c38c836e319065b2ae7  /stage/deps/ardupilot/build/sitl/bin/arducopter' | sha256sum -c -; \
    echo 'c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586  /stage/deps/model/best.pt' | sha256sum -c -; \
    rm -rf /tmp/assets
# Arrange runtime (same layout as the verified Dec-2 Dockerfile.deps + Dockerfile.runtime) in one tree
# so the final stage needs few layers (the legacy builder commits every step of a ~20 GB image).
RUN set -eu; R=/rt/opt/pushpak; mkdir -p $R/runtime; \
    mv /stage/deps/webots /stage/deps/adapter /stage/deps/scene /stage/deps/uavsim /stage/deps/ardupilot /stage/deps/model $R/; \
    mv /stage/runtime/lib $R/runtime/lib; \
    rm -rf $R/ardupilot/ArduCopter; mv /stage/runtime/ArduCopter $R/ardupilot/ArduCopter; \
    cp -a $R/runtime/lib/ld-linux-x86-64.so.2 $R/webots/bin/ld-pushpak; \
    cp -a /stage/runtime/webots-launcher.sh $R/webots/webots; rm -rf /stage
# Application layer (swappable by commit: only this part changes between candidates).
COPY src/uavx/ /app/opt/pushpak/app/src/uavx/
COPY scripts/ /app/opt/pushpak/app/scripts/
COPY config/ /app/opt/pushpak/app/config/
COPY tools/ /app/opt/pushpak/app/tools/
COPY docker/ /tmp/docker/
RUN set -eu; A=/app/opt/pushpak; F=/tmp/docker/fullphys; mkdir -p $A/app/docker $A/bin $A/adapter/controllers/pushpak_ardupilot_controller; \
    cp /tmp/docker/entrypoint.sh $A/app/docker/lightsim-entrypoint.sh; \
    cp $F/entrypoint.sh $F/launch.py $F/parameters.py $F/ros-python.sh $F/cal_gps.py $F/smoke_one.py $A/; \
    cp $F/uavsim-shim.sh $A/bin/uavsim; \
    cp $F/webots_overlay/pushpak_ardupilot_controller.py $A/adapter/controllers/pushpak_ardupilot_controller/; \
    chmod 0755 $A/entrypoint.sh $A/launch.py $A/bin/uavsim $A/app/docker/lightsim-entrypoint.sh; \
    find /app -name __pycache__ -prune -exec rm -rf {} +; rm -rf /tmp/docker

FROM ${ORGANISER_BASE}
USER root
COPY --from=fetch /rt/ /
COPY --from=fetch /wheels/ /tmp/wheels/
RUN python3 -m pip install --no-cache-dir --no-index --find-links /tmp/wheels -r /tmp/wheels/requirements.lock && \
    python3 -m pip check && rm -rf /tmp/wheels
COPY --from=fetch /app/ /
RUN echo '90328b409dadc3864f2b30b09ea4cdb2e7ab3b149d083adfa6ce1e5637e4eae2  /opt/pushpak/adapter/controllers/pushpak_ardupilot_controller/pushpak_ardupilot_controller.py' | sha256sum -c - && \
    test "$(grep -c '^MAX_VEHICLES = 10$' /opt/pushpak/adapter/pushpak_webots/manifest.py)" -eq 1 && \
    sed -i 's/^MAX_VEHICLES = 10$/MAX_VEHICLES = 14/' /opt/pushpak/adapter/pushpak_webots/manifest.py && \
    grep -qx 'MAX_VEHICLES = 14' /opt/pushpak/adapter/pushpak_webots/manifest.py && \
    grep -Fq 'EXTRA_OUT_BASE_PORT + 10 * i' /opt/pushpak/adapter/pushpak_webots/manifest.py && \
    sed -i 's/"__GLX_VENDOR_LIBRARY_NAME": "nvidia",/"__GLX_VENDOR_LIBRARY_NAME": "mesa",/' /opt/pushpak/adapter/gz_adapter/uavsim_webots.py && \
    chmod 0755 /opt/pushpak/webots/webots /opt/pushpak/webots/bin/ld-pushpak
ENV PYTHONPATH=/opt/pushpak/app/src:/opt/pushpak/app LANG=C.UTF-8 LC_ALL=C.UTF-8 PUSHPAK_EVAL_PARAMS=/opt/pushpak/app/config/eval_params_default.yaml
WORKDIR /opt/pushpak/app
# Default: FULL PHYSICS (Webots + ArduPilot SITL). Lightweight sim only with -e PUSHPAK_SIM=lightsim.
ENTRYPOINT ["/opt/pushpak/entrypoint.sh"]
CMD ["--mission"]
