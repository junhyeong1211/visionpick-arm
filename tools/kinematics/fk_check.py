import math

L1, L2 = 100, 80      # 위팔, 아래팔 (mm, 축 중심 ~ 축 중심)
H, OFF = 95, 35       # J2 축 높이, J1→J2 수평 오프셋
TCP = 61              # J4 → 그리퍼 TCP

def fk(t1, t2, t3, t4):
    """각도(도) → 손목(J4 축)과 TCP 위치(mm)"""
    a2 = math.radians(t2)              # 위팔 절대 각도
    a3 = math.radians(t2 + t3)         # 아래팔 절대 각도
    a4 = math.radians(t2 + t3 + t4)    # 그리퍼 절대 각도

    r_w = OFF + L1 * math.cos(a2) + L2 * math.cos(a3)
    z_w = H   + L1 * math.sin(a2) + L2 * math.sin(a3)

    r = r_w + TCP * math.cos(a4)
    z = z_w + TCP * math.sin(a4)

    x = r * math.cos(math.radians(t1))
    y = r * math.sin(math.radians(t1))
    return r_w, z_w, r, z, x, y

poses = {
    "P1 HOME":      (0, 90, -90,   0),
    "P2 손목숙임":  (0, 90, -90, -40),
    "P3":           (0, 60, -90, -30),
    "P4":           (0, 45, -100, -35),
    "P5 J1 30도":   (30, 45, -100, -35),
}

if __name__ == "__main__":
    for name, (t1, t2, t3, t4) in poses.items():
        r_w, z_w, r, z, x, y = fk(t1, t2, t3, t4)
        print(f"{name:12s} 손목 r={r_w:6.1f} z={z_w:6.1f} | TCP r={r:6.1f} z={z:6.1f} x={x:6.1f} y={y:6.1f}")
