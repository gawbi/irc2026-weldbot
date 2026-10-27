#!/usr/bin/env bash
# LeRobot(v0.5.x, Thor GPU torch cu130) 도커 실행 래퍼. 프로젝트를 /workspace/IRC2026 로 마운트.
#   scripts/lerobot_docker.sh python scripts/...py
SP=/lerobot/src_repo/.venv/lib/python3.12/site-packages
# HF 토큰(π0.5 토크나이저 = 승인 저장소용): 값을 명령줄에 넣지 않고(ps 에 보임) 파일을 읽기 전용으로 마운트
TOK=(); [ -f ~/.cache/huggingface/token ] && TOK=(-v "$HOME/.cache/huggingface/token:/run/hf_token:ro" -e HF_TOKEN_PATH=/run/hf_token)
exec docker run --rm --runtime nvidia --gpus all --network host --ipc host --cpuset-cpus 0-7 --cpu-shares 256 \
  -u "$(id -u):$(id -g)" --group-add 2002 -v /etc/passwd:/etc/passwd:ro -v /etc/group:/etc/group:ro \
  -e HOME=/workspace/IRC2026/.docker_home -e HF_LEROBOT_HOME=/workspace/IRC2026/datasets \
  -e HF_HOME=/workspace/IRC2026/.docker_home/cache/huggingface -e TORCH_HOME=/workspace/IRC2026/.docker_home/cache/torch \
  -e TRITON_CACHE_DIR=/workspace/IRC2026/.docker_home/cache/triton -e XDG_CACHE_HOME=/workspace/IRC2026/.docker_home/cache \
  -e LD_LIBRARY_PATH=$SP/nvpl/lib:$SP/nvidia/cu13/lib:/usr/local/cuda-13.2/lib64:/usr/local/cuda-13.2/targets/sbsa-linux/lib:/opt/cudnn9-lib \
  -v /usr/local/cuda-13.2:/usr/local/cuda-13.2:ro -v /opt/cudnn9-lib:/opt/cudnn9-lib:ro \
  -e PATH=/lerobot/src_repo/.venv/bin:/usr/local/bin:/usr/bin:/bin \
  -e MUJOCO_GL=egl -e PYOPENGL_PLATFORM=egl \
  -v /home/ubuntu/project/IRC2026:/workspace/IRC2026 \
  "${TOK[@]}" -w /workspace/IRC2026 --entrypoint "" lerobot-workspace:latest "$@"
