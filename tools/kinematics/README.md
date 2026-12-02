# kinematics

VisionPick Arm FK/IK 계산 (Python 3, 표준 라이브러리만 사용).

| 파일 | 내용 |
|---|---|
| `fk_check.py` | 관절각(도) → 손목(J4 축)·TCP 위치(mm). FK 실물 검증 자세 5개 출력 |
| `ik_check.py` | TCP 좌표(mm) → 관절각(도), 펜 수직 조건. IK → FK 왕복 검사 |

```bash
python fk_check.py
python ik_check.py
```

- 좌표계: 원점 = J1 축이 작업면과 만나는 점, x 정면, y 왼쪽, z 위
- 치수: L1 100, L2 80, J2 축 높이 95, J1→J2 오프셋 35, TCP 61 (mm) — `docs/calibration.md`
- Arduino 구현: `firmware/05_ik_move` (같은 공식, 각도 안전 범위 검사 포함)
- 검증 기록: `docs/experiments.md` EXP-020, EXP-021
