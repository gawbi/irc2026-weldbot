# 엔드이펙터 (최종 방향)

2026-11-06부터 이 폴더의 설계를 엔드이펙터 기준으로 삼는다. 중간에 형상이 여러 번 바뀔 수 있지만
최종본은 이 구성(본체 + 조 + 브래킷)으로 간다. 이전 레이저 토치 홀더 계열(`troubleshooting` 브랜치 H1~H7,
A′ 안 `hardware/laser_tool/` + `config/laser_tool_assembly.json`)은 참고용이며 `enabled: false`로 꺼 두었다.
A′의 base(65.2 × 52 × 38.1 mm, 46.4 cm³)와 이 폴더의 01_body는 부피가 같고, A′의 OPTi3 토치 홀더·레버가
02_jaw·03_bracket_v6로 바뀌었다.

그리퍼(ID 7) 보정은 이 실물 기준으로 `config/arm_calibration.json`과 `so102_calibration.zip`에 들어 있다
(2026-11-07: homing 688, 닫힘 1555 → 열림 2000 tick). 재측정은 `scripts/calibrate_follower_gripper.py`.

![출력판 미리보기](plate_preview.png)

## 파일

| 파일 | 내용 |
|---|---|
| `01_body_print.3mf` | Bambu Studio 2.9.1 프로젝트 원본 (A1, 0.4 노즐, 0.20mm Standard, 인필 30%, 벽 2, 트리 서포트 자동, 텍스처 판) |
| `01_body_print.stl` | 본체: 서보 하우징. 65.2 × 52.0 × 48.6 mm, 46.4 cm³ |
| `02_jaw_print.stl` | 조: U자 요크. 64.6 × 48.0 × 34.1 mm, 12.4 cm³ |
| `03_bracket_v6_print.stl` | 브래킷 v6: 볼트 구멍이 있는 판 + 원통 클램프. 81.7 × 24.4 × 68.1 mm, 27.7 cm³ |
| `plate_preview.png` | 3MF 안의 출력판 썸네일 |

STL은 3MF 메시를 부품 좌표(출력판 배치 변환 전) 그대로 뽑은 것이다. 세 부품 모두 닫힌 단일 입체.

## 단면에서 잰 구멍 (메시 기준, 실측 아님)

- 본체: Ø3.4 구멍 4개(M3 관통), Ø10 구멍 1개
- 조: Ø13.8 구멍, Ø10.8 구멍 2개, Ø6.9 구멍
- 브래킷 v6: Ø3.4 구멍 여러 개(M3), Ø12.8 원형 2개, Ø22.6 원통 외곽

## 남은 일

- 조립 상태 좌표(손목 링크 기준 부품 위치)와 공구 끝점 정의 → `config/tools.json`, 시뮬 모델 반영
- 실물 출력 후 체결, 서보 간섭, 손목 카메라 시야 확인
