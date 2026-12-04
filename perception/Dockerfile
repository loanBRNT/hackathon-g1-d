# syntax=docker/dockerfile:1
#
# Crate pose service: FoundationPose + weights + crate mesh + perception/pose_service (HTTP, images in, pose out).
# It opens no camera and never talks to the robot.
#
# Build (any x86_64 machine with Docker, no GPU needed), from perception/ with weights/ in place (README):
#     docker build -t g1d-pose-service:1.0 .
#
# Versions par defaut : CUDA 12.8 / PyTorch 2.7.1, de Turing (RTX 20xx, T600) a Blackwell (RTX 50xx).
# Pilote NVIDIA requis sur la machine d'execution : >= 570. Pour un pilote plus ancien, par exemple :
#     docker build --build-arg CUDA_VERSION=12.4.1 --build-arg TORCH_VERSION=2.6.0 \
#         --build-arg TORCHVISION_VERSION=0.21.0 --build-arg TORCH_INDEX=https://download.pytorch.org/whl/cu124 \
#         --build-arg TORCH_CUDA_ARCH_LIST="7.5;8.0;8.6;8.9;9.0" -t g1d-pose-service:1.0-cu124 .

ARG CUDA_VERSION=12.8.1
ARG UBUNTU=ubuntu22.04

# ============================================================================ etape 1 : compilation
FROM nvidia/cuda:${CUDA_VERSION}-devel-${UBUNTU} AS build
ARG TORCH_VERSION=2.7.1
ARG TORCHVISION_VERSION=0.22.1
ARG TORCH_INDEX=https://download.pytorch.org/whl/cu128
ARG TORCH_CUDA_ARCH_LIST="7.5;8.0;8.6;8.9;9.0;12.0"
ARG NVDIFFRAST_REF=v0.4.0
ARG PYTORCH3D_REF=v0.7.9
ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1 PIP_DISABLE_PIP_VERSION_CHECK=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-dev python3-venv git build-essential ninja-build \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv /opt/venv
ENV PATH=/opt/venv/bin:$PATH
RUN pip install --upgrade pip setuptools wheel ninja \
    && pip install torch==${TORCH_VERSION} torchvision==${TORCHVISION_VERSION} --index-url ${TORCH_INDEX}

# nvdiffrast : extension CUDA compilee pour les architectures listees (pas de GPU pendant le build).
ENV TORCH_CUDA_ARCH_LIST=${TORCH_CUDA_ARCH_LIST} MAX_JOBS=4
RUN pip wheel --no-build-isolation --no-deps -w /wheels \
        "git+https://github.com/NVlabs/nvdiffrast.git@${NVDIFFRAST_REF}"
# pytorch3d : FoundationPose n'en utilise que pytorch3d.transforms (Python pur) ; la partie compilee
# doit seulement exister a l'import -> compilation CPU seule, bien plus rapide.
RUN FORCE_CUDA=0 pip wheel --no-build-isolation --no-deps -w /wheels \
        "git+https://github.com/facebookresearch/pytorch3d.git@${PYTORCH3D_REF}"

# ============================================================================ etape 2 : image finale
# Image "base" : les bibliotheques CUDA viennent des roues PyTorch, le pilote de la machine hote.
FROM nvidia/cuda:${CUDA_VERSION}-base-${UBUNTU}
ARG TORCH_VERSION=2.7.1
ARG TORCHVISION_VERSION=0.22.1
ARG TORCH_INDEX=https://download.pytorch.org/whl/cu128
ARG FOUNDATIONPOSE_REF=a1b694b83e633c2cb6115b9063d940a687759392
ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1 PIP_DISABLE_PIP_VERSION_CHECK=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-venv git ca-certificates \
        libgl1 libegl1 libglib2.0-0 libgomp1 libsm6 libx11-6 libxext6 libxrender1 \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv /opt/venv
ENV PATH=/opt/venv/bin:$PATH
RUN pip install --upgrade pip \
    && pip install torch==${TORCH_VERSION} torchvision==${TORCHVISION_VERSION} --index-url ${TORCH_INDEX}
COPY --from=build /wheels /tmp/wheels
RUN pip install /tmp/wheels/*.whl && rm -rf /tmp/wheels

# FoundationPose, a un commit fige (celui sur lequel le programme a ete ecrit).
RUN git clone https://github.com/NVlabs/FoundationPose.git /opt/FoundationPose \
    && git -C /opt/FoundationPose checkout ${FOUNDATIONPOSE_REF} \
    && rm -rf /opt/FoundationPose/.git
RUN pip install -r /opt/FoundationPose/requirements.txt

# Poids des reseaux (telecharges a la main, voir README) : refiner + scorer.
COPY weights/ /opt/FoundationPose/weights/
RUN for run in 2023-10-28-18-33-37 2024-01-11-20-02-45; do \
        for f in config.yml model_best.pth; do \
            test -f /opt/FoundationPose/weights/$run/$f || { echo "poids manquant : weights/$run/$f"; exit 1; }; \
        done; \
    done

# Crate mesh and service.
COPY crate_model/caisse.obj crate_model/caisse.mtl crate_model/caisse_texture.png crate_model/caisse_info.json \
     /opt/perception/crate_model/
COPY pose_service/ /opt/perception/pose_service/

# Controles sans GPU : imports, presence de l'extension nvdiffrast (chargee seulement a l'execution,
# pilote requis) et hauteur du maillage (103 mm).
RUN python -c "import cv2, numpy, trimesh, open3d, kornia, warp, omegaconf, pytorch3d.transforms, pytorch3d.renderer" \
    && python -c "import importlib.util as u; assert u.find_spec('_nvdiffrast_c'), 'nvdiffrast not compiled'" \
    && python /opt/perception/pose_service/check_mesh.py /opt/perception/crate_model/caisse.obj

ENV FOUNDATIONPOSE_DIR=/opt/FoundationPose \
    CRATE_MESH=/opt/perception/crate_model/caisse.obj \
    PYTHONUNBUFFERED=1
WORKDIR /data
ENTRYPOINT ["python", "/opt/perception/pose_service/pose_service.py"]
CMD ["serve"]
