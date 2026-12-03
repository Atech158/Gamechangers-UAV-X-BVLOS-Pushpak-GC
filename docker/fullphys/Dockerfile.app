FROM pushpak/uavx-runtime:wip
USER root
COPY src/uavx/ /opt/pushpak/app/src/uavx/
COPY scripts/ /opt/pushpak/app/scripts/
COPY config/ /opt/pushpak/app/config/
COPY docker/entrypoint.sh docker/launch.py docker/parameters.py docker/ros-python.sh docker/cal_gps.py docker/smoke_one.py /opt/pushpak/
COPY docker/uavsim-shim.sh /opt/pushpak/bin/uavsim
COPY docker/webots_overlay/pushpak_ardupilot_controller.py /opt/pushpak/adapter/controllers/pushpak_ardupilot_controller/pushpak_ardupilot_controller.py
RUN echo '90328b409dadc3864f2b30b09ea4cdb2e7ab3b149d083adfa6ce1e5637e4eae2  /opt/pushpak/adapter/controllers/pushpak_ardupilot_controller/pushpak_ardupilot_controller.py' | sha256sum -c - && \
    test "$(grep -c '^MAX_VEHICLES = 10$' /opt/pushpak/adapter/pushpak_webots/manifest.py)" -eq 1 && \
    sed -i 's/^MAX_VEHICLES = 10$/MAX_VEHICLES = 14/' /opt/pushpak/adapter/pushpak_webots/manifest.py && \
    grep -qx 'MAX_VEHICLES = 14' /opt/pushpak/adapter/pushpak_webots/manifest.py && \
    test "$(grep -c '^MAX_VEHICLES[[:space:]]*=' /opt/pushpak/adapter/pushpak_webots/manifest.py)" -eq 1 && \
    grep -Fq 'EXTRA_OUT_BASE_PORT + 10 * i' /opt/pushpak/adapter/pushpak_webots/manifest.py
RUN sed -i 's/"__GLX_VENDOR_LIBRARY_NAME": "nvidia",/"__GLX_VENDOR_LIBRARY_NAME": "mesa",/' /opt/pushpak/adapter/gz_adapter/uavsim_webots.py
ENV PYTHONPATH=/opt/pushpak/app/src
ENTRYPOINT ["/opt/pushpak/entrypoint.sh"]
CMD ["--mission"]
