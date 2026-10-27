#!/usr/bin/env bash
# 로컬 LLM 서버 (llama.cpp, Jetson Thor). 반드시 CUDA 13.0 빌드 사용(13.2.78 빌드는 IQ 커널 오컴파일).
# 사용: MODEL=qwen36 ./scripts/run_llm.sh   (qwen36 | qwen38)
set -e
CUDA=/home/ubuntu/cuda-13.0-local/root/usr/local/cuda-13.0
BIN=/home/ubuntu/project/benchmark/llama.cpp/build-cuda130/bin
export LD_LIBRARY_PATH=$CUDA/lib64:${LD_LIBRARY_PATH:-}
MODEL=${MODEL:-qwen36}
PORT=${PORT:-8080}
CTX=${CTX:-65536}
EXTRA=()
case "$MODEL" in
  qwen36)
    GGUF=/home/ubuntu/models/Qwen3.6-35B-A3B-GGUF/Qwen3.6-35B-A3B-Q8_0.gguf
    MMPROJ=/home/ubuntu/models/Qwen3.6-35B-A3B-GGUF/mmproj-F16.gguf
    if [ "${MTP:-0}" = "1" ]; then   # MTP 드래프트(bartowski, Q8_0 1.99 GB) — E46 실측 후 기본값 결정
      EXTRA+=(--model-draft /home/ubuntu/models/Qwen3.6-35B-A3B-GGUF/mtp-Qwen_Qwen3.6-35B-A3B-Q8_0.gguf --spec-type draft-mtp --spec-draft-n-max ${DRAFT_N:-3})
    fi ;;
  qwen38)
    GGUF=/home/ubuntu/models/Qwen3.8-27B-GGUF/Qwen3.8-27B-Q8_0.gguf
    MMPROJ=/home/ubuntu/models/Qwen3.8-27B-GGUF/mmproj-F16.gguf
    if [ "${MTP:-1}" = "1" ]; then
      EXTRA+=(--model-draft /home/ubuntu/models/Qwen3.8-27B-GGUF/MTP/mtp-Qwen3.8-27B-Q4_0.gguf --spec-type draft-mtp --spec-draft-n-max 3)
    fi ;;
  *) echo "unknown MODEL=$MODEL"; exit 1 ;;
esac
exec $BIN/llama-server -m "$GGUF" --mmproj "$MMPROJ" --alias weldbot-llm \
  -ngl 999 -fa on -c "$CTX" -np 1 --jinja \
  --chat-template-kwargs '{"enable_thinking":false}' \
  --temp 0.7 --top-p 0.8 --top-k 20 --presence-penalty 1.5 \
  --ctx-checkpoints 32 --host 127.0.0.1 --port "$PORT" "${EXTRA[@]}"
