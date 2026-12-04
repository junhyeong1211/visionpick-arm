# VisionPick Arm

**Vision-Guided Pick & Place Robotic Arm**  
Arduino C++ · PCA9685 · HUSKYLENS 1 · Fusion 360 · PLA+ 3D Printing

> **개발 현황: 2026-12-04 — 카메라 9점 보정(평균 1.8 mm) 완료, 빨강 큐브 자동 인식 → 집기 → 이동 1차 성공 / 반복 성공률 시험·빨강·파랑 분류 미완료**  
> 개인 R&D 프로젝트 · 개발 기간 **2026-10-21 ~ 2026-12월(목표)** (최초 목표 11/30에서 연기)  
> 이제 사람이 좌표를 넣지 않아도 **HUSKYLENS가 큐브 위치를 찾고, 로봇이 스스로 집어 옮긴다.** 다음 단계는 반복 성공률 측정과 색별 분류다.

![2026-12-02 Plan A 배선 후 로봇팔](media/photos/2026-12-02_planA-wiringoverview.jpg)

## 1. 프로젝트 목표

30 × 30 × 30 mm 빨강/파랑 블록을 HUSKYLENS 내장 **Color Recognition**으로 인식하고, 영상 픽셀 좌표를 작업대 좌표로 보정한 뒤, Arduino C++로 **접근 → 파지 → 이동 → 놓기**를 자동 수행하는 **4축 로봇팔 + 1축 그리퍼**를 개발한다.

- **1차 목표:** 카메라 없이 고정 위치 블록 1개를 자동으로 집어 옮기기 → **달성 (11/25, 티칭 자세)**
- **2차 목표:** 좌표 입력 → IK → 관절 이동 → **달성 (12/02, 공중 이동 오차 10mm 이내)**
- **3차 목표:** 색상 인식 → 작업대 좌표 변환 → IK → 자동 Pick & Place → **1차 성공 (12/04, 빨강 1개)**
- **최종 목표:** 빨강·파랑 여러 개를 색별 위치로 분류
- **성능 검증 목표:** 동일 조건 20회 이상 반복, 성공률·위치 오차·사이클 시간·실패 원인 기록
- ROS 2·MoveIt 2·학습 기반 제어는 v1 범위가 아니다 (v2 후속 프로젝트).

## 2. 현재 개발 현황 (2026-12-04)

| 구분 | 상태 | 근거 | 남은 검증 |
|---|---|---|---|
| CAD·출력·조립 | 완료 | 실물 조립 (11/21) | 최종 STL 업로드, 전 범위 간섭 |
| 전원·배선 | **Plan A 검증** | WAGO 전원 분배, 합선·전압·발열 확인 ([EXP-019](docs/experiments.md), [wiring.md](docs/wiring.md)) | 임시 연결부 교체, 동시 부하 순간 전압 |
| 5채널 제어 | 완료 | PCA9685 (0x40, 50Hz) | — |
| 티칭 Pick & Place | 동작 확인 | 개발일지 #3 영상 (11/25~26) | 정량 반복 기록 |
| 관절 보정 (각도↔펄스) | J1~J4 완료 | 2점 + 독립 확인, 오차 0.5~1.6° ([EXP-015](docs/experiments.md)) | 전 범위 비선형성 |
| FK | **실물 검증** | 4자세 손목 위치 오차 ≤ 2.6 mm ([EXP-020](docs/experiments.md)) | — |
| IK | **Python·Arduino 검증** | 손계산·Python·Arduino 일치, 공중 좌표 이동 ([EXP-021](docs/experiments.md)) | 종이 위 그리기는 중단 ([EXP-022](docs/experiments.md)) |
| 좌표 Pick & Place | **동작** | `k` 명령, 출발 전 전체 경로 범위 검사 ([EXP-025](docs/experiments.md)) | 정량 반복 |
| 그리퍼 (J5) | **재설정** | 열림 1000 µs, 잡기 1120 µs (큐브 대비 여유 확보) ([EXP-025](docs/experiments.md)) | 열림 폭 실측, MG90S 교체(보류) |
| HUSKYLENS | **보정 완료** | 수직 촬영, 9점 보정 평균 1.8 mm / 최대 2.9 mm ([EXP-024](docs/experiments.md)) | 축별 픽셀 비율 차이 원인 |
| 자동 Pick & Place | **1차 성공** | 빨강 인식 → 집기 → (100, −119)에 놓기 ([EXP-025](docs/experiments.md)) | 20회 반복, 빨강·파랑 분류 |

**증거 수준:** 계산 / 사진 / 사용자 보고 / 측정 로그 / 반복 검증을 구분한다. 측정값이 없는 항목은 `미측정`으로 둔다.

## 3. 기계 구성

| 관절 | 기능 | 채택 모터 |
|---|---|---|
| J1 | 베이스 Yaw | MG996R 호환 서보 |
| J2 | 어깨 Pitch | FEETECH FT5330M (180°) |
| J3 | 팔꿈치 Pitch | MG996R 호환 서보 |
| J4 | 손목 Pitch | MG90S |
| J5 | 2핑거 그리퍼 개폐 | SG90 (기존 보유) |

- 링크 길이(축 중심 간): **L1=100 mm, L2=80 mm** (11/29 실측 일치) · J2 축 높이 95 mm · J1→J2 오프셋 35 mm · J4→TCP 61 mm. 자세한 값: [calibration.md](docs/calibration.md)
- J1: Base_Fixed Ø160 mm, 지지 기둥 Ø12 × h37 mm, Base_Rotating Ø110 mm, 사각 턴테이블 베어링(실물 참고 71.82 × 71.82 mm).
- J5: SG90 링크식 2지 그리퍼, 30 mm 내부 간격은 기존 **2D CAD 검산 결과**로 실물 파지 폭/파지력은 별도 검증 필요.
- 3D 프린팅: 사용자 보고상 **메이커스페이스 무료 이용(이번 제작 현금 지출 0원)**. 검정·금색 도색을 적용함.

## 4. 전원 및 제어

```text
6V 10A 어댑터 → 퓨즈 10A → 스위치 → WAGO 버스 → 서보 5개 (빨강·검정)
PC ─USB─ Arduino UNO ─I2C─ PCA9685 ─PWM(흰색 신호선만)─ 서보 5개
WAGO − ↔ PCA9685 GND (공통 GND, PCA V+는 비움)
HUSKYLENS ─I2C(0x32)─ Arduino UNO (SDA/SCL 공유, 5V·GND는 ICSP 헤더)
```

- 서보 전류는 PCA9685 기판을 지나지 않는다. PCA9685는 PWM 생성기다.
- 배선·검사 순서·전원 켜고 끄는 순서: [docs/wiring.md](docs/wiring.md)

### 제어 흐름

```text
HUSKYLENS 픽셀 (px, py) ─9점 보정식→ 작업대 좌표 (x, y mm)
  ─IK→ 관절각 (θ1~θ4) ─angleToPulse→ 펄스 (µs) ─PCA9685→ 서보
```

- 카메라: 작업 구역 위 고정, 수직 촬영. 팔은 보기 자세(J1 −60°)로 비킨 뒤 읽음 ([calibration.md](docs/calibration.md) 카메라 보정)

- IK: 펜/그리퍼 수직 아래 조건, 코사인 법칙으로 팔꿈치 → 어깨 → 손목 순서 ([EXP-021](docs/experiments.md))
- 각도 안전 범위를 벗어나는 좌표는 이동하지 않고 거부한다 ([calibration.md](docs/calibration.md))
- 관절 4개를 같은 비율로 동시에 보간, 직선은 1 mm마다 IK를 다시 계산

## 5. 다음 단계

1. 자동 집기 20회 이상 반복: 성공률, 놓인 위치 오차, 실패 원인 (EXP-026)
2. 빨강·파랑 분류 상태머신: 찾기 → 집기 → 색별 위치에 놓기 → 다시 찾기
3. 그리퍼 열림 폭 실측, 축별 픽셀 비율 차이 확인
4. 임시 전원 연결부 교체, 케이블 정리

## 6. 자료

| 분류 | 파일 |
|---|---|
| 설계 결정 | [docs/design-decisions.md](docs/design-decisions.md) |
| 실험 기록 | [docs/experiments.md](docs/experiments.md) |
| 관절 보정값 | [docs/calibration.md](docs/calibration.md) · [보정 데이터 CSV](docs/data/servo-calibration-2026-11-29.csv) |
| 배선 | [docs/wiring.md](docs/wiring.md) |
| FK 검증 데이터 | [docs/data/fk-verification-2026-12-02.csv](docs/data/fk-verification-2026-12-02.csv) |
| 카메라 9점 보정 데이터 | [docs/data/camera-calibration-2026-12-04.csv](docs/data/camera-calibration-2026-12-04.csv) |
| 펌웨어 | [01 HUSKYLENS 색 필터](firmware/01_huskylens_color_filter) · [02 티칭 Pick & Place v1.1](firmware/02_pick_place_v1_1) · [03 그리퍼 튜닝](firmware/03_gripper_tune) · [04 각도 테스트](firmware/04_angle_test) · [05 IK 이동·그리기](firmware/05_ik_move) · [06 카메라 확인](firmware/06_camera_check) · [07 카메라 집기](firmware/07_vision_pick) · [08 자동 집기](firmware/08_auto_pick) |
| 기구학 계산 (Python) | [tools/kinematics](tools/kinematics) |
| 카메라 보정 계산 (Python) | [tools/calibration/calib_fit.py](tools/calibration/calib_fit.py) |
| CAD | [cad/fusion](cad/fusion) · [내보내기 체크리스트](cad/EXPORT_CHECKLIST_2026-11-23.md) |

## 7. 포트폴리오·재현성 원칙

조립 사진, 서보 명령값, Fusion 기하값, 전원 실측, 파지 성공률은 각각 출처와 시험 조건을 기록한다. 실물 성능 수치가 없는 항목은 `미측정`으로 남기고, 최초 제작비에는 **새로 구매한 부품 / 기존 보유품 / 메이커스페이스 무료 출력**을 구분한다.
