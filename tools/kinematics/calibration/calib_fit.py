"""
calib_fit.py — HUSKYLENS 픽셀(px, py) → 로봇 좌표(x, y mm) 변환식 구하기 (9점 보정)

사용법
  1. 아래 DATA 표에 9점의 px, py를 채운다 (06_camera_check의 'a' 평균값).
  2. python calib_fit.py
  3. 출력된 계수 6개를 아두이노 코드에 붙여 넣는다.

변환식 (아핀 변환: 회전 + 크기 + 이동 + 약간의 기울어짐까지 흡수)
  x = A0*px + A1*py + A2
  y = B0*px + B1*py + B2
"""
import numpy as np

# (점 이름, 로봇 x mm, 로봇 y mm, 카메라 px, 카메라 py)  ← px, py를 채우기
DATA = [
    ("P1", 145, -30, None, None),
    ("P2", 145,   0, None, None),
    ("P3", 145,  30, None, None),
    ("P4", 155, -30, None, None),
    ("P5", 155,   0, None, None),
    ("P6", 155,  30, None, None),
    ("P7", 165, -30, None, None),
    ("P8", 165,   0, None, None),
    ("P9", 165,  30, None, None),
]

rows = [r for r in DATA if r[3] is not None and r[4] is not None]
if len(rows) < 3:
    raise SystemExit("px, py가 채워진 점이 3개 이상 필요해요.")

names = [r[0] for r in rows]
X = np.array([[r[3], r[4], 1.0] for r in rows])   # [px, py, 1]
tx = np.array([r[1] for r in rows], dtype=float)
ty = np.array([r[2] for r in rows], dtype=float)

A, *_ = np.linalg.lstsq(X, tx, rcond=None)          # 최소제곱법
B, *_ = np.linalg.lstsq(X, ty, rcond=None)

px_x, py_y = X @ A, X @ B
err = np.hypot(px_x - tx, py_y - ty)

print("점    실제(x, y)      계산(x, y)        오차(mm)")
for n, x, y, cx, cy, e in zip(names, tx, ty, px_x, py_y, err):
    print(f"{n:3s}  ({x:5.0f},{y:5.0f})   ({cx:6.1f},{cy:6.1f})   {e:5.1f}")
print(f"\n평균 오차 {err.mean():.1f} mm, 최대 오차 {err.max():.1f} mm")

# 한 점씩 빼고 나머지로 맞춘 뒤 그 점을 예측 (처음 보는 위치에서의 오차에 가까움)
if len(rows) >= 5:
    loo = []
    for i in range(len(rows)):
        m = np.arange(len(rows)) != i
        a, *_ = np.linalg.lstsq(X[m], tx[m], rcond=None)
        b, *_ = np.linalg.lstsq(X[m], ty[m], rcond=None)
        loo.append(np.hypot(X[i] @ a - tx[i], X[i] @ b - ty[i]))
    print(f"교차검증(한 점 빼고 예측) 평균 {np.mean(loo):.1f} mm, 최대 {np.max(loo):.1f} mm")

print("\n판단: 최대 오차 5mm 이하면 통과 (그리퍼 여유 기준).")
print("\n// ---- 아두이노에 붙여 넣기 ----")
print(f"const float CA[3] = {{{A[0]:.5f}, {A[1]:.5f}, {A[2]:.3f}}};  // x = CA0*px + CA1*py + CA2")
print(f"const float CB[3] = {{{B[0]:.5f}, {B[1]:.5f}, {B[2]:.3f}}};  // y = CB0*px + CB1*py + CB2")
