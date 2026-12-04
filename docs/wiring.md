# VisionPick Arm 배선 (Plan A)

마지막 업데이트: 2026-12-02 · 검증 기록: [experiments EXP-019](experiments.md)

서보 전원은 **WAGO 버스에서 직접**, PCA9685는 **신호와 공통 GND만** 담당한다. 서보 전류가 PCA9685 기판 패턴을 지나지 않게 하는 것이 목적이다.

![Plan A 배선 전경](../media/photos/2026-12-02_planA-wiringoverview.jpg)

## 전체 연결

```text
[전원]
6V 10A 어댑터 (+) ── 퓨즈 10A ── 스위치 ── WAGO +A ══ 브리지 ══ WAGO +B
6V 10A 어댑터 (−) ───────────────────────── WAGO −A ══ 브리지 ══ WAGO −B ── PCA9685 단자대 GND
                                                                          (PCA9685 단자대 V+ : 비움)
[제어]
PC ── USB ── Arduino UNO ── I2C ── PCA9685
             5V  → VCC
             GND → GND
             A4  → SDA
             A5  → SCL

[서보] (각 서보 ↔ 22AWG 3핀 연장선)
서보 주황(신호) ↔ 연장선 흰색  → PCA9685 CHn PWM 핀 (흰색 핀만 남긴 커넥터)
서보 빨강(+)   ↔ 연장선 빨강  → WAGO +
서보 갈색(−)   ↔ 연장선 검정  → WAGO −
```

## WAGO 칸 배치 (221-415 × 4)

| WAGO | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| +A | 입력 + (스위치 뒤) | 브리지 → +B | J1 빨강 | J2 빨강 | J3 빨강 |
| +B | 브리지 ← +A | J4 빨강 | J5 빨강 | 빈칸 | 빈칸 |
| −A | 입력 − (어댑터) | 브리지 → −B | J1 검정 | J2 검정 | J3 검정 |
| −B | 브리지 ← −A | J4 검정 | J5 검정 | PCA GND | 빈칸 |

- 규칙: **WAGO 하나에는 한 색만** (+A·+B 빨강, −A·−B 검정)
- J2(FT5330M, 전류 최대)는 입력과 같은 +A·−A에 연결
- 브리지는 J4·J5(소형 서보) 전류만 흐르므로 22AWG 사용

## 채널

| 관절 | 서보 | PCA 채널 | WAGO |
|---|---|---|---|
| J1 | MG996R | CH0 | A |
| J2 | FT5330M | CH1 | A |
| J3 | MG996R | CH2 | A |
| J4 | MG90S | CH3 | B |
| J5 | SG90 (→ MG90S 교체 예정) | CH4 | B |

## 연장선 가공

![연장선: 흰색 신호만 커넥터에 남김](../media/photos/2026-12-02_extension-lead-signal-only.jpg)

1. 암 커넥터에서 빨강·검정 핀을 빼거나, 커넥터 가까이에서 빨강·검정만 자른다 (흰색은 유지)
2. 빨강·검정 끝을 11mm 벗기고 꼬아서 WAGO에 꽂는다
3. 커넥터에 남은 빨강·검정 토막은 바짝 자르고 절연테이프로 덮는다 (PCA V+와 GND 합선 방지)
4. 연장선 색은 서보와 다름: **주황↔흰, 빨강↔빨강, 갈색↔검정**

## HUSKYLENS 연결 (2026-12-04)

PCA9685 오른쪽 헤더가 납땜되어 있지 않아 HUSKYLENS는 UNO에 직접 연결한다. I2C 주소가 달라(PCA 0x40, HUSKYLENS 0x32) 같은 SDA/SCL을 공유해도 된다.

| HUSKYLENS 선 | UNO | 확인 방법 |
|---|---|---|
| 초록 (T = SDA) | SDA (디지털 헤더 끝, AREF 바로 위) | — |
| 파랑 (R = SCL) | SCL (디지털 헤더 맨 끝) | — |
| 검정 (GND) | ICSP GND (아래 줄 한쪽 끝) | 전원 끈 상태에서 AREF 옆 GND와 도통 검사 |
| 빨강 (5V) | ICSP 5V (GND와 같은 줄 반대쪽 끝) | USB만 연결하고 GND 기준 4.7 ~ 5.1 V 측정 후 연결 |

- HUSKYLENS 설정: Protocol Type = I2C
- 서보용 6 V(WAGO)에서 전원을 따지 않는다 (HUSKYLENS는 3.3 ~ 5 V)
- 참고 그림: [`media/figures/2026-12-04_huskylens-icsp-wiring-guide.jpg`](../media/figures/2026-12-04_huskylens-icsp-wiring-guide.jpg)
- 나중에: PCA9685 오른쪽 헤더 납땜 후 그쪽으로 옮기면 배선이 단순해짐

## 전원 순서

| 켤 때 | 끌 때 |
|---|---|
| 어댑터 → USB → 스위치 ON | `h`(HOME) → 스위치 OFF → USB |

정전 등으로 갑자기 꺼졌다면: 스위치 OFF → 팔·카메라 충돌 확인 → 팔을 HOME 근처로 손으로 천천히 세움 → 위 순서로 다시 켬

서보 전원을 먼저 끄고 아두이노를 나중에 끈다. 반대로 하면 신호가 끊긴 순간 서보가 튈 수 있다.

## 검사 순서 (배선을 바꿀 때마다)

1. 서보 없이, 스위치 OFF: WAGO + ↔ − 통전 검사 → 소리 없어야 함
2. 스위치 ON: WAGO +/− 약 6.15V, PCA V+ ≈ 0V
3. 서보를 한 개씩 연결하며 HOME 확인

## 남은 일

- [ ] 어댑터↔퓨즈↔스위치 임시 연결을 WAGO 221-412/413으로 교체
- [ ] 메인 퓨즈 10A 확인 (새로 산 3A 퓨즈는 메인 사용 불가)
- [ ] 리셋·떨림 발생 시 PCA V+ ↔ WAGO +B 연결 (기판 2200µF를 버스에 연결)
- [ ] 보드·WAGO 고정과 케이블 정리 (WAGO 교체 후)
