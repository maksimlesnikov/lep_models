#!/usr/bin/env python3
import argparse
import math

H = 1.5            
BASE = 0.3         
TOP = 0.1          
ARM_Z = (1.2, 0.9)
ARM_HALF = 0.6     
GRAY = (0.55, 0.57, 0.60)
BLUE = (0.0, 0.2, 1.0)
PLATE_GRAY = (0.40, 0.42, 0.45)


def hw(z):
    return BASE - (BASE - TOP) * z / H


def f(v):
    return f"{v:.5f}"


def box(name, pose, size, rgb):
    x, y, z, r, p, w = pose
    sx, sy, sz = size
    return (f'<visual name="{name}"><pose>{f(x)} {f(y)} {f(z)} {f(r)} {f(p)} {f(w)}</pose>'
            f'<geometry><box><size>{f(sx)} {f(sy)} {f(sz)}</size></box></geometry>'
            f'<material><ambient>{rgb[0]} {rgb[1]} {rgb[2]} 1</ambient>'
            f'<diffuse>{rgb[0]} {rgb[1]} {rgb[2]} 1</diffuse></material></visual>')


def plane(name, pose, size, rgb):
    x, y, z, r, p, w = pose
    return (f'<visual name="{name}"><pose>{f(x)} {f(y)} {f(z)} {f(r)} {f(p)} {f(w)}</pose>'
            f'<geometry><plane><normal>1 0 0</normal><size>{f(size[0])} {f(size[1])}</size></plane></geometry>'
            f'<material><ambient>{rgb[0]} {rgb[1]} {rgb[2]} 1</ambient>'
            f'<diffuse>{rgb[0]} {rgb[1]} {rgb[2]} 1</diffuse></material></visual>')


def beam(name, p1, p2, t=0.025, rgb=GRAY):
    dx, dy, dz = (p2[i] - p1[i] for i in range(3))
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    yaw = math.atan2(dy, dx)
    pitch = math.acos(dz / length)
    mid = tuple((p1[i] + p2[i]) / 2 for i in range(3))
    return box(name, (*mid, 0, pitch, yaw), (t, t, length), rgb)


def build():
    v = []
    corners = [(1, 1), (1, -1), (-1, -1), (-1, 1)]
    for i, (sx, sy) in enumerate(corners):
        v.append(beam(f"leg{i}", (sx * hw(0.005), sy * hw(0.005), 0.005), (sx * TOP, sy * TOP, H)))

    for i, (sx, sy) in enumerate(corners):
        v.append(box(f"base{i}", (sx * BASE, sy * BASE, 0.005, 0, 0, 0), (0.1, 0.1, 0.01), GRAY))

    levels = [0.02, 0.3, 0.6, 0.9, 1.2, 1.5]
    for k, z in enumerate(levels):
        h = hw(z)
        for i in range(4):
            a, b = corners[i], corners[(i + 1) % 4]
            v.append(beam(f"ring{k}_{i}", (a[0] * h, a[1] * h, z), (b[0] * h, b[1] * h, z), t=0.02))
    for k in range(len(levels) - 1):
        z0, z1 = levels[k], levels[k + 1]
        h0, h1 = hw(z0), hw(z1)
        for i in range(4):
            a, b = corners[i], corners[(i + 1) % 4]
            if (k + i) % 2 == 0:
                p1, p2 = (a[0] * h0, a[1] * h0, z0), (b[0] * h1, b[1] * h1, z1)
            else:
                p1, p2 = (b[0] * h0, b[1] * h0, z0), (a[0] * h1, a[1] * h1, z1)
            v.append(beam(f"diag{k}_{i}", p1, p2, t=0.015))

    # дополнительные пояса в узлах крепления подкосов
    for k, z in enumerate([za - 0.15 for za in ARM_Z]):
        h = hw(z)
        for i in range(4):
            a, b = corners[i], corners[(i + 1) % 4]
            v.append(beam(f"tie{k}_{i}", (a[0] * h, a[1] * h, z), (b[0] * h, b[1] * h, z), t=0.02))

    v.append(box("top", (0, 0, H - 0.01, 0, 0, 0), (0.2, 0.2, 0.02), GRAY))

    for j, za in enumerate(ARM_Z):
        v.append(box(f"arm{j}", (0, 0, za, 0, 0, 0), (0.04, 2 * ARM_HALF, 0.03), GRAY))
        h = hw(za - 0.15)
        for s, side in ((1, "R"), (-1, "L")):
            v.append(beam(f"strut{j}{side}", (0, s * 0.45, za), (0, s * h, za - 0.15), t=0.015))

    theta = math.atan((BASE - TOP) / H)

    # соединительные пластины: крепление консоли и низ подкоса
    for j, za in enumerate(ARM_Z):
        for s, side in ((1, "R"), (-1, "L")):
            for tag, z in (("arm", za), ("strut", za - 0.15)):
                v.append(box(f"gusset_{tag}{j}{side}", (0, s * (hw(z) + 0.012), z, s * theta, 0, 0),
                             (0.09, 0.008, 0.07), PLATE_GRAY))
    n = (math.cos(theta), 0.0, math.sin(theta)) 
    face = (hw(0.6), 0.0, 0.6)
    c_gray = tuple(face[i] + 0.013 * n[i] for i in range(3))
    c_blue = tuple(face[i] + 0.019 * n[i] for i in range(3))
    v.append(box("plate_body", (*c_gray, 0, -theta, 0), (0.01, 0.2, 0.2), GRAY))
    # плоскость видна только спереди, поэтому торцы и обратная сторона остаются серыми
    v.append(plane("plate_front", (*c_blue, 0, -theta, 0), (0.2, 0.2), BLUE))
    return v


def make_tower(name):
    body = "\n      ".join(build())
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      {body}
    </link>
  </model>
</sdf>
"""


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="tower")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    with open(a.out, "w") as fh:
        fh.write(make_tower(a.name))
    print("written", a.out)
    print("Точки подвеса изоляторов (x y z) в системе опоры:")
    print("  1 верхний правый: 0  0.6", ARM_Z[0] - 0.015)
    print("  2 верхний левый:  0 -0.6", ARM_Z[0] - 0.015)
    print("  3 нижний левый:   0 -0.6", ARM_Z[1] - 0.015)
    print("  4 нижний правый:  0  0.6", ARM_Z[1] - 0.015)
