# VisionPick Arm

> **TL;DR** — A 4-DOF robotic arm that finds red/blue cubes with a camera and sorts them by color.
> Designed, printed, wired and programmed solo in 47 days (2026-10-21 → 12-06).
> **Results:** color sort 10/10 · camera calibration 1.8 mm avg / 2.9 mm max · FK error ≤ 2.6 mm · joint calibration 0.5–1.6°.
> Season 2 (moving-object grasping with ROS 2): [visionpick-arm-s2](https://github.com/junhyeong1211/visionpick-arm-s2)

**Vision-Guided Pick & Place Robotic Arm**  
Arduino C++ · PCA9685 · HUSKYLENS 1 · Fusion 360 · PLA+ 3D Printing

> **시즌 1 완료 (2026-12-06):** 카메라가 빨강·파랑 큐브를 찾고, 로봇팔이 스스로 집어서 **색별 자리에 분류 — 10/10 성공**  
> 개인 R&D 프로젝트 · 개발 기간 **2026-10-21 ~ 2026-12-06 (47일)**  
> 설계(Fusion 360) → 3D 출력·조립 → 전원·배선 → 관절 보정 → FK/IK → 카메라 보정 → 자동 분류까지 직접 구현

<table>
  <tr>
    <td><img src="media/gif/2026-12-06_sort-demo-1.gif" width="380" alt="분류 시연 1"></td>
    <td><img src="media/gif/2026-12-06_sort-demo-2.gif" width="380" alt="분류 시연 2"></td>
  </tr>
  <tr>
    <td align="center">빨강·파랑 중 빨강을 집어 오른쪽 자리에</td>
    <td align="center">남은 파랑을 집어 왼쪽 자리에</td>
  </tr>
</table>

| Fusion 360 설계 | 실물 |
|---|---|
| <img src="media/photos/2026-12-06_cad-final-assembly.jpg" height="420" alt="CAD 최종 조립"> | <img src="media/photos/2026-11-21_arm-overview-clean.jpg" height="420" alt="완성된 로봇팔"> |

## 핵심 결과

| 항목 | 값 | 기록 |
|---|---|---|
| 색 분류 자동 Pick & Place | **10/10** (빨강 6, 파랑 4) | [EXP-026](docs/experiments.md) |
| 카메라 9점 보정 (픽셀 → mm) | 평균 **1.8 mm** / 최대 2.9 mm | [EXP-024](docs/experiments.md) |
| FK 손목 위치 오차 (4자세) | **≤ 2.6 mm** | [EXP-020](docs/experiments.md) |
| 관절 보정 오차 (각도 ↔ 펄스) | 0.5 ~ 1.6° | [EXP-015](docs/experiments.md) |

## 직접 한 일 · My contribution

- **기구 설계**: Fusion 360으로 4축 팔 + 그리퍼 설계, 출력, 도색, 조립 (Mechanical design to assembly)
- **기구학**: FK/IK를 Python으로 유도하고 Arduino로 포팅, 실물 오차 ≤ 2.6 mm 검증 (Kinematics)
- **비전 보정**: 9점 보정으로 픽셀 → mm 변환, 평균 1.8 mm (Camera calibration)
- **전원·제어 설계**: 서보 전원을 제어 보드에서 분리한 6V 10A 버스 + 퓨즈 (Power architecture)
- **펌웨어**: 단계별 펌웨어 01~09, 최종 색 분류 자동 모드 (Firmware)
- **실험 기록**: EXP-001~026, 모든 수치에 출처와 시험 조건 명시 (Test-driven documentation)

## 1. 프로젝트 목표

30 × 30 × 30 mm 빨강/파랑 블록을 HUSKYLENS 내장 **Color Recognition**으로 인식하고, 영상 픽셀 좌표를 작업대 좌표로 보정한 뒤, Arduino C++로 **접근 → 파지 → 이동 → 놓기**를 자동 수행하는 **4축 로봇팔 + 1축 그리퍼**를 개발한다.

| 목표 | 결과 |
|---|---|
| 1차: 카메라 없이 고정 위치 블록 1개 옮기기 | ✅ 11/25 (티칭 자세) |
| 2차: 좌표 입력 → IK → 관절 이동 | ✅ 12/02 (FK ≤ 2.6 mm, IK Python·Arduino 일치) |
| 3차: 색 인식 → 좌표 변환 → 자동 Pick & Place | ✅ 12/04 |
| 최종: 빨강·파랑 색별 분류 | ✅ 12/06 (10/10) |
| 성능 검증: 20회 이상 반복, 사이클 시간·위치 오차 | ◐ 10회 완료, 시간·오차는 미측정 (시즌 2 비교 시험으로 이관) |

- 인식은 HUSKYLENS **내장** 색 인식 기능을 사용했다 (직접 학습한 모델이 아님)
- ROS 2·MoveIt 2·피드백 제어는 시즌 1 범위가 아니다 → [시즌 1 회고 · 시즌 2 방향](docs/retrospective.md)

## 2. 동작 방식

```text
큐브를 집기 구역에 놓음
 → 보기 자세 (J1 −60°, 팔을 카메라 시야 밖으로)
 → HUSKYLENS: 색 ID + 픽셀 (10회 평균, 0.4초 간격 두 번 읽어 3 mm 이내면 "멈춤"으로 판단)
 → 9점 보정식: 픽셀 (px, py) → 작업대 (x, y mm)
 → IK: 관절각 (θ1 ~ θ4), 출발 전 전체 경로 범위 검사
 → angleToPulse → PCA9685 → 서보
 → 집기 → 빨강은 오른쪽, 파랑은 왼쪽 자리에 놓기 (먼 자리부터) → 다시 대기
```

![작업대 전경: 로봇팔, 위에 고정한 HUSKYLENS, 9점 보정 종이](media/photos/2026-12-06_setup-overview-top.jpg)

| HUSKYLENS 화면 (빨강 ID1 · 파랑 ID2) | 시리얼 로그 |
|---|---|
| ![HUSKYLENS 화면](media/photos/2026-12-06_huskylens-screen-id1-id2.jpg) | ![시리얼 로그](media/photos/2026-12-06_sort-serial-log.png) |

- 카메라: 작업 구역 (150, 0) 위 약 28 ~ 30 cm에 고정, 렌즈 수직 아래 (Eye-to-Hand)
- 9점 보정은 로봇이 직접 찍은 점을 기준으로 해서 종이 위치·회전 오차를 없앴다
- IK: 그리퍼 수직 아래 조건, 코사인 법칙으로 팔꿈치 → 어깨 → 손목 순서 ([EXP-021](docs/experiments.md))
- 이동: 관절 4개를 같은 비율로 동시 보간. 회전과 상하 이동을 나눠 책상 위 큐브를 쓸지 않게 함

## 3. 기계 구성

| 관절 | 기능 | 모터 |
|---|---|---|
| J1 | 베이스 Yaw | MG996R 호환 서보 |
| J2 | 어깨 Pitch | FEETECH FT5330M (180°) |
| J3 | 팔꿈치 Pitch | MG996R 호환 서보 |
| J4 | 손목 Pitch | MG90S |
| J5 | 2핑거 그리퍼 개폐 | SG90 (열림 1000 µs / 잡기 1150 µs) |

- 링크 길이(축 중심 간): **L1 = 100 mm, L2 = 80 mm** · J2 축 높이 95 mm · J1 → J2 오프셋 35 mm · J4 → TCP 61 mm ([calibration.md](docs/calibration.md))
- J1: Base_Fixed Ø160 mm, 지지 기둥 Ø12 × h37 mm, Base_Rotating Ø110 mm, 사각 턴테이블 베어링 (약 71.8 × 71.8 mm)
- J5: SG90 링크식 2지 그리퍼, 스펀지 패드. 놓기 직전 신호를 잠깐 끊어 스톨을 풀고 연다
- 3D 프린팅: 메이커스페이스 무료 이용, PLA+, 검정·금색 도색

| J5 그리퍼 (SG90 + 링크) | J3 팔꿈치 · J4 손목 | 출력·도색한 부품 |
|---|---|---|
| ![그리퍼](media/photos/2026-12-06_j5-gripper-closeup.jpg) | ![팔꿈치·손목](media/photos/2026-12-06_j3-j4-elbow-wrist-closeup.jpg) | ![부품](media/photos/2026-11_printed-parts-painted.jpg) |

## 4. 전원 및 제어

```text
6V 10A 어댑터 (+) → WAGO → 퓨즈 → WAGO → 스위치 → WAGO + 버스 → 서보 5개 (+)
6V 10A 어댑터 (−) → WAGO − 버스 → 서보 5개 (−), PCA9685 GND (공통 GND)
PC ─USB─ Arduino UNO ─I2C─ PCA9685 (0x40) ─PWM 신호선만─ 서보 5개
                      └─I2C─ HUSKYLENS (0x32, 전원은 UNO ICSP 5V/GND)
```

- 서보 전류는 PCA9685 기판을 지나지 않는다 (PCA9685는 PWM 신호만 생성)
- 켜는 순서: 어댑터 → USB → 시리얼 모니터 → 스위치 ON / 끄는 순서: `h` → 스위치 OFF → USB
- 자세한 배선·검사 순서: [docs/wiring.md](docs/wiring.md)

![전원부: 퓨즈·스위치·WAGO 분배](media/photos/2026-12-06_power-and-arm-overview.jpg)

## 5. 펌웨어

| 번호 | 내용 | 날짜 |
|---|---|---|
| [01](firmware/01_huskylens_color_filter) | HUSKYLENS 색 필터 | 10/22 |
| [02](firmware/02_pick_place_v1_1) | 티칭 Pick & Place v1.1 | 11/25 |
| [03](firmware/03_gripper_tune) | 그리퍼 튜닝 | 11/26 |
| [04](firmware/04_angle_test) | 관절 각도 ↔ 펄스 테스트 | 11/29 |
| [05](firmware/05_ik_move_1) | IK 좌표 이동·그리기·좌표 집기 (`c`, `m`, `k`) | 12/02 ~ 03 |
| [06](firmware/06_camera_check) | 카메라 인식 확인 | 12/04 |
| [07](firmware/07_vision_pick) | 카메라 집기 (`f`, `a`) | 12/04 |
| [08](firmware/08_auto_pick) | 빨강 자동 집기 (`x`) | 12/04 |
| [**09**](firmware/09_sort_pick) | **빨강·파랑 색 분류 자동 모드** (`x`, `r`, `y`) — 최종 | 12/06 |

## 6. 개발 과정

| 날짜 | 단계 |
|---|---|
| 10/21 ~ 10/22 | 3축 → 4축 + 그리퍼 구조 변경, HUSKYLENS 색 인식 시험 |
| 11/01 ~ 11/23 | Fusion 360 설계 (J1 베이스·베어링, J2 어깨, J5 링크 그리퍼), 출력·도색·조립 |
| 11/25 ~ 11/26 | 티칭 Pick & Place 첫 동작, 그리퍼 파지 값 |
| 11/29 | 관절 각도 ↔ 펄스 보정, 링크 실측 |
| 12/02 | Plan A 배선 (서보 전원 분리), FK 실물 검증, IK 이식 |
| 12/03 | 별 그리기 시도 → 중단, 좌표 집기로 전환 |
| 12/04 | HUSKYLENS 수직 장착, 9점 보정, 자동 집기 첫 성공 |
| 12/06 | 색 분류 10/10, 전원 이음부 WAGO 교체 → **시즌 1 완료** |

| 11/25 첫 티칭 Pick & Place | 12/06 색 분류 시작 (빨강·파랑 동시 인식) |
|---|---|
| <img src="media/photos/2026-11-25_first-teaching-pick.jpg" height="380" alt="첫 티칭 집기"> | <img src="media/photos/2026-12-06_sort-start-red-blue-detected.jpg" height="380" alt="색 분류 시작"> |

## 7. 자료

| 분류 | 파일 |
|---|---|
| 시즌 1 회고 | [docs/retrospective.md](docs/retrospective.md) |
| 설계 결정 | [docs/design-decisions.md](docs/design-decisions.md) |
| 실험 기록 (EXP-001 ~ 026) | [docs/experiments.md](docs/experiments.md) |
| 관절·그리퍼·카메라 보정값 | [docs/calibration.md](docs/calibration.md) |
| 배선 | [docs/wiring.md](docs/wiring.md) |
| 데이터 | [관절 보정 CSV](docs/data/servo-calibration-2026-11-29.csv) · [FK 검증 CSV](docs/data/fk-verification-2026-12-02.csv) · [카메라 9점 CSV](docs/data/camera-calibration-2026-12-04.csv) |
| 기구학 계산 (Python) | [tools/kinematics](tools/kinematics) |
| 카메라 보정 계산 (Python) | [tools/calibration/calib_fit.py](tools/calibration/calib_fit.py) |
| CAD | [cad/fusion](cad/fusion) · [내보내기 체크리스트](cad/EXPORT_CHECKLIST_2026-11-23.md) |

## 8. 한계와 다음 단계

- 취미용 서보라 위치·부하 피드백이 없다 (개루프). 데드밴드·유격 때문에 연속 경로(그리기)는 실패했다
- 그리퍼 수직 조건에서 바닥 높이 도달 반경이 약 145 ~ 178 mm로 좁다
- 2D 카메라 + 고정 높이 가정, 정지 물체만 집는다
- 사이클 시간·놓인 위치 오차는 미측정
- 시즌 2 진행 중 → [visionpick-arm-s2](https://github.com/junhyeong1211/visionpick-arm-s2)

→ **시즌 2:** 피드백 서보 + ROS 2 / MoveIt 2 기반으로 움직이는 물체를 다루는 과제로 확장. 시즌 1 팔은 비교 기준으로 유지한다. 자세한 내용: [docs/retrospective.md](docs/retrospective.md)

## 9. 기록 원칙

조립 사진, 서보 명령값, CAD 기하값, 전원 실측, 파지 성공률은 각각 출처와 시험 조건을 기록한다. 실물로 측정하지 않은 항목은 `미측정`으로 남기고, 계산·사진·사용자 보고·측정 로그·반복 검증을 구분한다.
