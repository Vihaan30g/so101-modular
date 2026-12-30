# GraspGen-X inference, SAM 2.1 segmentation and the Viser viewer. Build from the repo root (see docker/README.md).
FROM python:3.12-slim-bookworm@sha256:632b142d1919e68b62ff253ce73cec78dc0ea7ae7809f096f50e36311ac3d0b2

# git: fetch the source. The others are shared libraries that Open3D and the viewers load.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates git libegl1 libgl1 libglib2.0-0 libgomp1 libx11-6 \
    && rm -rf /var/lib/apt/lists/*

COPY --from=ghcr.io/astral-sh/uv:0.13.6 /uv /usr/local/bin/uv

ARG GRASPGENX_COMMIT=16349a5c5d5cea1da6c3b0541d60c8312f0b0db6
WORKDIR /opt/GraspGenX
RUN git init -q . \
    && git fetch -q --depth 1 https://github.com/NVlabs/GraspGenX.git "$GRASPGENX_COMMIT" \
    && git checkout -q FETCH_HEAD

# Upstream has no lock file. pyproject.toml is upstream's plus open3d; uv.lock pins every package.
COPY docker/grasping/pyproject.toml docker/grasping/uv.lock ./
ENV UV_PROJECT_ENVIRONMENT=/opt/venv UV_LINK_MODE=copy UV_PYTHON_DOWNLOADS=never
RUN uv sync --frozen --no-dev --extra visualization --no-cache

# Meshes and sample depth are Git LFS files; without this step they are only small text pointers.
RUN apt-get update && apt-get install -y --no-install-recommends git-lfs \
    && rm -rf /var/lib/apt/lists/* \
    && git remote add origin https://github.com/NVlabs/GraspGenX.git \
    && git lfs install --local && git lfs pull --include "assets/**" && rm -rf .git/lfs \
    && /opt/venv/bin/python -c "import numpy; assert numpy.load('assets/sample_data/real_world/00/depth.npy').shape == (720, 1280)"

# PyTorch's compiled kernels (Triton) need a C/C++ compiler at run time, not only at build time.
RUN apt-get update && apt-get install -y --no-install-recommends g++ \
    && rm -rf /var/lib/apt/lists/*

# SAM 2.1 lives in its own environment, /opt/venv-sam. The .pth line lets it reuse PyTorch and the other
# packages of /opt/venv (saves several GB). GraspGen-X never sees the packages added here.
COPY docker/grasping/requirements-sam.txt /opt/requirements-sam.txt
RUN uv venv -q --python /usr/local/bin/python3.12 /opt/venv-sam \
    && echo /opt/venv/lib/python3.12/site-packages > /opt/venv-sam/lib/python3.12/site-packages/_shared.pth \
    && uv pip install -q --python /opt/venv-sam --no-deps --no-cache \
        --extra-index-url https://download.pytorch.org/whl/cu130 -r /opt/requirements-sam.txt \
    && /opt/venv-sam/bin/python -c "import torchvision; from transformers import Sam2Model, Sam2Processor"

# Open3D loads libusb when it is imported.
RUN apt-get update && apt-get install -y --no-install-recommends libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/* && /opt/venv/bin/python -c "import open3d"

# HOME is writable for any user id, because compose runs the container as the host user.
ENV PATH=/opt/venv/bin:$PATH HOME=/tmp PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 \
    GRASPGENX_CHECKPOINT_DIR=/models/graspgenx \
    GRASPGENX_GRIPPER_CFG_DIR=/models/gripper_descriptions
CMD ["bash"]
