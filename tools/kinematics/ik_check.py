import math
from fk_check import fk, L1, L2, H, OFF, TCP

def ik(x, y, z):
    """TCP 목표(mm) → 각도(도). 그리퍼는 수직 아래. 안 되면 None"""
    t1 = math.degrees(math.atan2(y, x))
    r = math.hypot(x, y)
    rp = r - OFF
    zp = (z + TCP) - H
    d2 = rp**2 + zp**2
    c = (d2 - L1**2 - L2**2) / (2 * L1 * L2)
    if abs(c) > 1:
        return None
    t3 = -math.degrees(math.acos(c))
    t2 = math.degrees(
        math.atan2(zp, rp)
        + math.atan2(
            L2 * math.sin(math.radians(abs(t3))),
            L1 + L2 * math.cos(math.radians(abs(t3)))
        )
    )
    t4 = -90 - (t2 + t3)
    return t1, t2, t3, t4

tests = [(150, 0, 0), (130, 0, 0), (180, 0, 0), (155, 89.5, 0), (120, -70, 20)]
if __name__ == "__main__":
    for (x, y, z) in tests:
        s = ik(x, y, z)
        if s is None:
            print((x, y, z), "도달 불가"); continue
        _, _, _, fz, fx, fy = fk(*s)
        print(f"{(x, y, z)} → 각도 {[round(v, 1) for v in s]} → FK 되돌리기 ({fx:.1f}, {fy:.1f}, {fz:.1f})")
