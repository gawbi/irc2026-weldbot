# 용접선 YOLO TensorRT FP16 변환과 비교 (2026-11-11)

상단 카메라 용접선 모델 `outputs/seamdet/seam2b_top/weights/last.pt`를 TensorRT FP16 엔진으로 바꾸고, 같은 검증 이미지로 PyTorch와 비교했다.
결론: **정확도는 같고 추론은 약 2.1배 빠르다**(predict 중앙값 8.1 → 3.8 ms).

**결정(11/11):** 앞으로 새로 쌓는 ACT 데이터는 이 모델(`seam2b_top`, TensorRT FP16 엔진)로 용접선 끝점을 뽑는다(아래 "적용").

## 대상 모델

| 항목 | 값 |
|---|---|
| 가중치 | `outputs/seamdet/seam2b_top/weights/last.pt` (YOLO11n-pose, 파라미터 298만, 8.0 GFLOPs) |
| 클래스 | 0 `tplate_seam`, 1 `corner3_seam` (통합 모델) |
| 키포인트 | 선 하나에 11점(위치 11 + 보임 11 = `kpt_shape [22, 3]`) |
| 입력 | 640×640 고정, 배치 1 |
| 쓰는 곳 | `weldbot-seam-yolo` 서비스(`scripts/seam_yolo_view.py`의 `SEAM2_TOP`) |

## 결과

검증 세트는 `datasets/seam2_yolo/top/images/val`의 1,010장이다. T판 947장(실물 프레임 약 690장 + 합성 256장), corner3 63장.
두 모델에 같은 이미지를 넣고, 클래스마다 신뢰도가 가장 높은 검출 하나씩을 비교했다.

| 항목 | PyTorch `.pt` | TensorRT FP16 `.engine` |
|---|---|---|
| 정답 대비 키포인트 평균 오차, 중앙값 / p95 / 최대 | 0.93 / 1.42 / 2.88 px | 0.91 / 1.47 / 2.74 px |
| 가림 판정 정확도(보임 확률 > 0.6 과 라벨 비교) | 97.62 % | 97.70 % |
| 추론 시간(`predict` 전체), 중앙값 / p95 | 8.1 / 11.6 ms | **3.8 / 6.5 ms** |

PyTorch와 엔진 사이의 차이:

| 항목 | 중앙값 | p95 | 최대 |
|---|---|---|---|
| 키포인트 위치 차(이미지마다 11점 중 최대) | 0.52 px | 1.20 px | 3.14 px |
| 보임 확률 차(이미지마다 최대) | 0.024 | 0.198 | 0.422 |
| 검출 신뢰도 차 | 0.002 | 0.004 | 0.022 |

- 검출 여부가 갈린 경우는 0건이다(1,010쌍 모두 양쪽 검출).
- 가림 판정이 갈린 점은 11,110점 중 72점(0.65 %)이다. 라벨 대비 정확도는 오히려 0.08 %p 높다.
- 엔진 빌드는 23초 걸렸고, 엔진 파일은 8.8 MB다.
- 시간은 RTX 5070 Laptop에서 쟀다. `predict()` 한 번 전체(전처리·NMS·후처리 포함)이고, 워밍업 10회 뒤 이미지마다 1회씩 쟀다. 측정 중에도 `weldbot-seam-yolo` 서비스가 같은 GPU에서 돌고 있었다.

## 재현

```bash
# 엔진 만들기 + 비교(결과는 last.compare.json 에도 저장)
PYTHONPATH=outputs/trt_runtime:outputs/yolo_runtime YOLO_OFFLINE=1 .venv/bin/python scripts/export_seam_trt.py \
    --weights outputs/seamdet/seam2b_top/weights/last.pt --data datasets/seam2_yolo/top

# 이미 만든 엔진으로 비교만
PYTHONPATH=outputs/trt_runtime:outputs/yolo_runtime YOLO_OFFLINE=1 .venv/bin/python scripts/export_seam_trt.py --skip-export
```

만들어지는 파일(모두 `.pt` 옆): `last.onnx`(FP32), `last.fp16.onnx`, `last.engine`, `last.compare.json`.

## 환경

TensorRT와 ONNX 패키지는 `outputs/trt_runtime`에 따로 설치했다(`pip install --target`, 4.4 GB). `.venv`는 `~/irc2026/.venv`와 같은 환경이라 건드리지 않는다.

| 패키지 | 버전 | 비고 |
|---|---|---|
| tensorrt-cu13 | 11.4.0.106 | 라이브러리 휠 하나가 3.8 GB |
| onnx / onnxslim | 1.23.2 / 0.1.99 | |
| onnxconverter-common | 1.16.0 | `--no-deps`로 설치 |
| ultralytics | 8.4.190 | 기존 `outputs/yolo_runtime` |
| torch | 2.11.0+cu130 | 기존 `.venv` |

`--target` 설치 때 numpy 2.5.4, sympy 등 `.venv`에 이미 있는 패키지가 같이 깔려 `.venv` 버전을 가린다. 그래서 그 패키지들은 지웠다(numpy는 `.venv`의 2.2.6을 쓴다).
다시 설치하면 같은 정리를 해야 한다.

```bash
.venv/bin/pip install --no-cache-dir --target outputs/trt_runtime "onnx>=1.12,<2" "onnxslim>=0.1.71" tensorrt-cu13
.venv/bin/pip install --no-cache-dir --no-deps --target outputs/trt_runtime "onnxconverter-common==1.16.0"
# 그 뒤 outputs/trt_runtime 에서 numpy, numpy.libs, sympy, mpmath, packaging, typing_extensions(+ dist-info) 삭제
```

## TensorRT 11 FP16 변환에서 막힌 점

1. **TensorRT 11에는 FP16 빌더 플래그가 없다**(강한 타입 네트워크만 지원). ultralytics 8.4는 이 경우 ONNX 자체를 FP16으로 바꾸려고 `nvidia-modelopt`를 부른다.
   그런데 `nvidia-modelopt[onnx]`는 torch 2.15, CUDA 툴킷, cupy, triton까지 새로 끌고 와서 기존 torch 2.11과 충돌할 수 있다. 그래서 설치하지 않았다.
2. 대신 `scripts/export_seam_trt.py`가 ultralytics의 `modelopt_quantize_onnx`를 `onnxconverter-common`의 `convert_float_to_float16`으로 바꿔 끼운다.
   - Pose 헤드(`/model.23/`)에서 `/cv` 합성곱이 아닌 디코딩 노드 37개(DFL softmax, 앵커·stride 좌표 계산, concat)는 FP32로 남긴다.
     640 px 근처 좌표는 FP16으로 0.5 px 단위밖에 표현하지 못하기 때문이다. 입출력도 FP32로 유지한다(`keep_io_types`).
   - `onnxconverter-common` 1.16은 `node_block_list`와 `keep_io_types`를 같이 쓰면 `remove_unnecessary_cast_node`에서 `ValueError`를 낸다.
     이 단계는 남는 Cast 쌍을 정리하기만 하므로 끈다. 남은 Cast는 TensorRT가 합친다.
3. ultralytics 8.4에서 내보낸 모델은 `predict()` 전까지 predictor가 없다(`names`는 임시 predictor를 만들었다가 버린다).
   그래서 `weldbot/seam_yolo.py`의 `kpt_count()`는 `.engine`이면 빈 영상으로 한 번 추론한 뒤 메타데이터에서 `kpt_shape`를 읽는다.

## 주의

- 엔진은 **만든 GPU와 TensorRT 버전에서만** 돈다. 3090 Ti나 Thor에서는 그 장비에서 다시 만들어야 한다.
- 모델을 다시 학습하면 엔진도 다시 만들고, 위 비교를 다시 돌린다.
- INT8은 시도하지 않았다. 끝점 위치가 몇 px 흔들릴 수 있고, 지금 모델이 이미 3.8 ms라 얻을 것이 적다.
- `weldbot/seam_yolo.py`의 `prefer_engine()`은 `.pt` 옆의 `.engine`이 `.pt`보다 새것일 때만 엔진을 고른다. `.pt`를 다시 학습하고 엔진을 안 만들었으면 `.pt`로 돌아간다. `WELDBOT_SEAM_ENGINE=0`이면 항상 `.pt`다.
  엔진을 읽을 때만 `outputs/trt_runtime`을 `sys.path` 맨 뒤에 붙이므로, 실행 명령의 `PYTHONPATH`는 바꿀 필요가 없다.

## 적용

### 용접선 보기 서비스(`weldbot-seam-yolo`, :8792)

2026-11-11 22:25부터 상단 카메라는 엔진으로 돈다(`bash scripts/run_seam_yolo.sh`가 시작할 때 쓰는 가중치를 출력한다).
실시간 추론은 프레임당 5.4~6.7 ms다. 손목 카메라는 엔진이 없어서 `.pt`를 쓴다.

### 용접선 끝점: YOLO만 쓴다

**결정(11/11 밤):** 템플릿 매칭은 버리고 끝점은 무조건 YOLO로 뽑는다. `weldbot/seam_endpoint.py`의 `SeamDetector`가 이제 YOLO다.
ACT 녹화·trim·실행(A 표시 / B 좌표), C 접근, GUI 참고 에피소드 순위, 참고 프레임 생성이 모두 같은 YOLO 검출기를 쓴다.
템플릿 코드는 `seamdet/tplate_data.py` 안에만 남아 있다. 처음 YOLO 라벨을 그것으로 만들었기 때문에, 그 데이터를 다시 만들 때만 쓴다.

- 시작(오른쪽) = 맞춘 선의 키포인트 k0, 끝(왼쪽) = k N-1이다. corner3는 V의 바깥 두 끝이다. 두 클래스 중 신뢰도가 높은 쪽을 쓰고(`conf` 0.5 이상), 좌표는 640×480 기준이다.
- 팔이 판을 가릴 때는 `SeamTracker`가 마지막 검출을 유지하고, 3번 연속 같은 위치가 보일 때만 옮긴다(0.5 s마다 검출).
- `meta/seam_features.json`에 `{"marker", "state", "detector": "yolo", "weights": "outputs/seamdet/seam2b_top/weights/last.pt"}`를 적는다. 실행은 이 `weights`를 그대로 쓴다.
- `record_lerobot.py`: 11/11 이전 데이터셋(`detector` 키 없음 = 템플릿 끝점)에 A·B를 켜고 이어 녹화하려 하면 멈춘다. 새 데이터셋을 쓴다.
- `rollout_lerobot.py`: 11/11 이전 데이터로 학습한 정책도 YOLO로 돈다. 표시 위치가 학습 때와 달라서 시작할 때 경고를 출력한다.
- `trim_episodes.py`: 처음 2 s 동안 YOLO가 용접선을 못 찾은 에피소드는 뺀다(`trim_report.json`의 `dropped`에 `no_seam`).

`real_tplate_v1` 29개 에피소드 첫 프레임에서 예전 템플릿과 YOLO를 비교했다(640×480 기준).

| 항목 | 값 |
|---|---|
| YOLO 검출 | 29/29 (신뢰도 0.981~0.984, 모두 `tplate_seam`) |
| 시작(오른쪽) 끝점 차 | 중앙값 19.2 px (최대 20.2), YOLO가 안쪽 |
| 끝(왼쪽) 끝점 차 | 중앙값 9.7 px (최대 10.5), YOLO가 안쪽 |
| `detect()` 시간 | 중앙값 6.4 ms |

차이는 판 위치와 상관없이 거의 일정하다. 템플릿 끝점은 세로판 윗변의 끝(바닥판 밖으로 튀어나옴)이고, YOLO 끝점은 용접선이 바닥판 옆변과 만나는 점이다.
그래서 11/11 이전 데이터셋(템플릿 끝점)과 새 데이터는 한 데이터셋에 섞지 않는다.

C 접근 모델(`config/seam_approach_tplate.json`)은 YOLO 끝점으로 `scripts/fit_seam_approach.py real_tplate_v1`을 다시 돌려 맞췄다(시연 28개).

| 항목 | 템플릿 | YOLO |
|---|---|---|
| 레이저 켠 자세 LOO 오차(관절별 °) | 2.4~6.9 | 2.4~6.9 (같음) |
| 시작 끝점 → 레이저 켠 점 오프셋(px) | (−24.3, −9.4) | **(−5.5, −8.5)** |
| GUI 참고 에피소드 1위의 시작점 거리 | ep19, 11 px | ep16, 6.5 px |

끝점이 일정하게 옮겨질 뿐이라 자세 예측 오차는 그대로다. 다만 레이저를 켠 점이 YOLO 시작점에 훨씬 가깝다(가로 24 → 6 px).
