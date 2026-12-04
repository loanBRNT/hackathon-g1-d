#!/usr/bin/env bash
# Pose service (FoundationPose, GPU) in Docker, on this PC: http://127.0.0.1:8080
#   tools/pose_service.sh start     # create or restart the container, wait until it answers
#   tools/pose_service.sh stop
#   tools/pose_service.sh status
#   tools/pose_service.sh logs
# Image: g1d-pose-service:1.0 (perception/Dockerfile) if built, else g1d-pose-dev:local (perception/Dockerfile.dev,
# code and weights mounted from this repository).
set -euo pipefail
cd "$(dirname "$0")/.."
NAME=pose_service
URL=http://127.0.0.1:8080/health

wait_ready() {
    for _ in $(seq 1 60); do
        if curl -sf -m 2 "$URL"; then echo; return 0; fi
        sleep 2
    done
    echo "no answer from $URL: tools/pose_service.sh logs"; return 1
}

case "${1:-status}" in
start)
    if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then echo "already running"; wait_ready; exit; fi
    if docker ps -a --format '{{.Names}}' | grep -qx "$NAME"; then docker start "$NAME" >/dev/null; wait_ready; exit; fi
    mkdir -p outputs/pose_service
    if docker image inspect g1d-pose-service:1.0 >/dev/null 2>&1; then
        docker run -d --name "$NAME" --gpus all --network host -v "$PWD/outputs/pose_service":/data \
            g1d-pose-service:1.0 >/dev/null
    else
        docker image inspect g1d-pose-dev:local >/dev/null 2>&1 || \
            docker build -f perception/Dockerfile.dev -t g1d-pose-dev:local perception
        docker run -d --name "$NAME" --gpus all --network host --user "$(id -u):$(id -g)" -e HOME=/tmp \
            -v "$PWD/perception":/opt/perception:ro \
            -v "$PWD/perception/weights":/opt/CaisseFoundationPose/weights:ro \
            -v "$PWD/outputs/pose_service":/data -w /data g1d-pose-dev:local \
            python /opt/perception/pose_service/pose_service.py serve --fp-dir /opt/CaisseFoundationPose \
            --mesh /opt/perception/crate_model/caisse.obj >/dev/null
    fi
    wait_ready ;;
stop) docker rm -f "$NAME" >/dev/null 2>&1 && echo stopped || echo "not running" ;;
status) docker ps -a --filter "name=^${NAME}$" --format '{{.Names}}: {{.Status}} ({{.Image}})'; curl -s -m 2 "$URL" || echo "no answer" ;;
logs) docker logs --tail 50 "$NAME" ;;
*) echo "usage: $0 start|stop|status|logs"; exit 1 ;;
esac
