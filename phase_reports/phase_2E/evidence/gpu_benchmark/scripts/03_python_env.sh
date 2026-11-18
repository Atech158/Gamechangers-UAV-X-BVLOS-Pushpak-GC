#!/bin/bash
# Worker Python env: Python 3.14 via uv (main VM runs 3.14.4), pinned to the main VM's versions of the packages the stack imports.
set -euxo pipefail
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y build-essential   # pymavlink builds a C extension
curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH=$HOME/.local/bin:$PATH
uv python install 3.14
uv venv --clear --python 3.14 ~/uavx-env
uv pip install --python ~/uavx-env/bin/python mavsdk==3.17.2 pymavlink==2.4.49 numpy==2.5.2 opencv-python==5.0.0.93 \
  PyYAML==6.0.3 pytest==9.1.1 networkx==3.6.1 scipy==1.18.1 matplotlib==3.11.1 pydantic==2.13.5 pydantic-settings==2.15.0
~/uavx-env/bin/python -V
echo PYENV_DONE
