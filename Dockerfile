FROM python:3.12-slim
WORKDIR /opt/pushpak/app
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 \
    PYTHONPATH=/opt/pushpak/app/src:/opt/pushpak/app \
    PUSHPAK_EVAL_PARAMS=/opt/pushpak/app/config/eval_params_default.yaml
# Optional mirror/offline-build knobs (empty = default PyPI). Example: --build-arg PIP_FIND_LINKS=http://host:8000/ --build-arg PIP_NO_INDEX=1 --build-arg PIP_TRUSTED_HOST=host
ARG PIP_INDEX_URL=
ARG PIP_FIND_LINKS=
ARG PIP_NO_INDEX=
ARG PIP_TRUSTED_HOST=
COPY requirements-docker.txt ./
RUN pip install --no-cache-dir -r requirements-docker.txt \
    && mkdir /out && chmod 1777 /out
COPY . .
ENTRYPOINT ["/bin/sh", "docker/entrypoint.sh"]
CMD ["mission"]
