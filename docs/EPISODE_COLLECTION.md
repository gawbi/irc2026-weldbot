# GUI로 실제 시연 에피소드 수집하기

웹 주소: `http://localhost:5000/collect`

## 시작

서버가 꺼져 있다면 터미널 두 개에서 각각 실행한다.

```bash
bash scripts/run_server.sh
```

```bash
bash scripts/run_flask.sh
```

실물 에피소드 수집에는 Isaac 실행이 필요하지 않다. 페이지를 여는 것만으로 팔은 움직이지 않는다. 카메라를 단독으로 사용하는 ffplay 창은 종료해야 웹 공유 캡처가 장치를 사용할 수 있다.

## 화면에서 진행하는 순서

1. 두 팔 USB·전원과 상단/손목 카메라를 연결한다.
2. **에피소드 녹화**에서 실제 작업물과 작업 설명을 선택한다.
3. 작업 자세에서 두 카메라의 장착·초점을 확인하고 체크한 뒤 **카메라 설정 확인·저장**을 누른다.
4. 시작 자세와 작업 공간을 확인하고 준비 체크박스를 선택한다. 텔레옵은 60 Hz 빠른 추종 하나만 쓴다(11-08 E90 삭제). 그리퍼가 보정 범위 바로 밖이면 시작 시 범위 안으로 옮긴다.
5. **녹화 시작** 또는 Space를 누르면 텔레옵 자동 연결 → 시작 자세 정렬 → 기본 3초 카운트 → 녹화 순으로 진행한다. 기존 텔레옵이 켜져 있으면 그대로 사용한다. 준비 중 취소 버튼이나 Esc로 녹화 시작을 취소할 수 있다.
6. 녹화와 별개로 팔만 조작하려면 녹화 버튼 옆의 **텔레옵 켜기/끄기**를 사용한다. 이 수동 텔레옵 버튼은 카메라 확인과 독립적이며 녹화 전 영상 검사는 유지한다.
7. 리더로 한 작업을 시연하고 **녹화 종료** 또는 Space를 누른다. 최대 시간이 지나도 자동 저장한다.
8. 에피소드 목록에서 **재생·검토**를 누른다. 슬라이더로 두 카메라의 원본 영상과 실측/전송 관절값을 확인한다.
9. 검토 메모를 쓰고 성공/실패를 직접 표시한다. 실패 데이터도 원본은 보존한다.
10. 다음 시연을 준비해 녹화한다. 모든 작업을 마치면 **텔레옵 정지**를 누른다.

**녹화 종료와 텔레옵 정지는 다르다.** 녹화 종료 후에도 리더 추종이 계속된다. 이 GUI에서 시작한 텔레옵의 정지는 기존 브리지의 SIGINT 정리 경로를 사용하며 현재 자세를 유지한다. 외부에서 시작한 텔레옵은 원래 터미널에서 종료한다. 브라우저를 닫아도 서버의 녹화·텔레옵은 계속되므로 종료 버튼을 사용한다. 각 녹화는 설정한 최대 시간(최대 600초)에 자동 종료한다.

## 저장 내용과 해상도

`datasets/teleop_raw/episode_날짜_시각_마이크로초/`에 저장한다.

- `manifest.json`: 작업 설명, 카메라 프로필, 프레임 수, 수집 오류, 시간 정렬 품질, 사람의 검토 결과.
- `frames.jsonl`: 실측 state 7개, 실제 전송 action 7개, 관절/명령 시각, 카메라 프레임 ID·촬영 시각·정렬 지표.
- `images/`: 해당 프레임 ID에 해당하는 상단·손목 원본 JPEG.

상단은 640×480, 손목은 더 넓은 가로 시야의 1280×720로 설정했다. 원본은 자르지 않는다. 11-08부터 학습 변환과 정책 입력도 원본 해상도·원본 방향 그대로 쓴다(`training_resize: "native"`, 회전 0). 변환 데이터는 동영상으로 저장한다(`--no-videos`면 PNG). 데이터 변환과 관측 전용 추론에 같은 전처리를 사용한다. 설정 변경 전 파일은 `backups/collection_gui/`에 보관한다. 기존 모델이 이 새 시야·전처리로 학습됐다는 의미는 아니다.

시작 램프, 오래된 영상, 미래 영상, 시간차 초과, 중복 상태 등은 유효 프레임으로 저장하지 않는다. 2초 동안 유효한 관측·명령 쌍을 저장하지 못하면 오류와 함께 녹화를 종료한다. 수집 중 통신이 끊기거나 텔레옵 세션이 바뀌어도 에피소드를 종료한다.

현재 장치에서는 상단이 약 15.8 fps, 손목이 약 30 fps로 관측됐다. 카메라 확인의 최소 수신 속도는 프로필의 `minimum_capture_fps=15`로 명시하며 GUI는 25 fps 미만에 낮은 FPS를 표시한다. 모든 시각·신선도 기준은 유지한다. 20 Hz 학습 변환은 실제 촬영 속도가 아니라 기록된 상태를 기준으로 한 재표본화이며, 일부 입력 영상이 반복될 수 있다.

종료 후 기존 exporter의 20 Hz resampling 검사로 프레임 수·시각 단조성·80 ms 초과 간격을 확인한다. 검사 실패 또는 수집 오류가 있는 에피소드는 성공 학습 승인할 수 없다. 성공 표시는 작업 완성의 자동 판정이 아니라 사람이 재생 후 남기는 검토다.

## 학습용 변환

같은 카메라 프로필에서 성공 검토한 실제 시연이 최소 5개 모이면 기존 변환기를 사용할 수 있다. 5개는 실행 경로 점검의 최소 개수이고 충분한 학습 성능을 보장하지 않는다. 출력 경로는 새 이름을 사용한다.

```bash
.venv/bin/python scripts/export_teleop_lerobot.py \
  --raw datasets/teleop_raw \
  --output datasets/real_gui_lerobot_v1 \
  --repo weldbot/real_gui_v1
```

실제 장치 수신·작업 수행·학습 성능 검증은 별도다. GUI 개발용 모의 시험에서 만든 데이터는 실제 시연 목록에 넣지 않는다.

## LeRobot 녹화 (`lerobot-record`, 11-08)

LeRobot 데이터셋(동영상)으로 바로 저장한다. 카메라는 ZMQ 퍼블리셔에서 받으므로(`lerobot_camera_weldbot_zmq`) 녹화 중에도 `http://127.0.0.1:8770` 카메라 화면을 볼 수 있다.

```bash
.venv/bin/python scripts/record_lerobot.py --task "작업 문장" --dataset real_corner3_v1 --episodes 30 --seconds 40 --reset 5
```

- 영상은 녹화 중에 동영상으로 인코딩한다(`streaming_encoding`). 끝난 뒤 인코딩하면 40초 에피소드마다 약 45초 동안 텔레옵이 멈춘다.
- 작업 문장은 나중에 일괄 변경: `.venv/bin/lerobot-edit-dataset --repo_id weldbot/real_corner3_v1 --root datasets/real_corner3_v1 --operation.type modify_tasks --operation.new_task "새 문장"`

- 시작 전에 WeldBot 텔레옵을 끄고, 팔로워 목표를 현재 자세로 맞추고(그리퍼는 범위 안으로), 팔로워를 리더 자세로 30°/s로 맞춘 뒤 시작한다(lerobot-record에는 시작 램프가 없다). 90° 넘게 다르면 시작하지 않는다.
- 팔로워 스텝당 이동 한도 30°(`max_relative_target`, 텔레옵 브리지 run-step과 같음), 종료 시 토크 유지. 5로 두면 그리퍼가 안 움직이고 팔이 최대 90° 늦게 따라온다(11-08 실측).
- 키: → 에피소드 조기 종료, ← 다시 찍기, Esc 종료. 이 노트북 화면 앞에서만 동작(SSH 불가).
- 같은 `--dataset`으로 다시 실행하면 이어서 녹화한다.

### 에피소드 삭제 (11-09 확인)

- `--new_root`를 `--root`와 같게 주는 제자리 삭제는 쓰지 않는다. 원본을 `<이름>_old`로 옮긴 뒤 옛 경로에서 영상을 찾다 실패해 빈 데이터셋만 남긴다(11-09 13:08, v2 14개 → 0개; `_old`에서 되살림). `--new_root`를 빼면 결과가 `~/.cache/huggingface/lerobot/<repo_id>`에 생긴다.
- 새 폴더(절대 경로)에 만든 뒤 개수·마지막 프레임을 확인하고 이름을 바꾼다. `modify_tasks`는 항상 제자리 변경.

```bash
R=$PWD/datasets
.venv/bin/lerobot-edit-dataset --repo_id weldbot/real_corner3_v2 --root $R/real_corner3_v2 \
  --new_root $R/real_corner3_v2_new --operation.type delete_episodes --operation.episode_indices "[13]"
# 에피소드·프레임 수 확인 후
mv datasets/real_corner3_v2 datasets/.real_corner3_v2_before_delete && mv datasets/real_corner3_v2_new datasets/real_corner3_v2
```
