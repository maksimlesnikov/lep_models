#!/usr/bin/env python3
import argparse

COLORS = {
    "black": (0.05, 0.05, 0.05),
    "brown": (0.35, 0.18, 0.08),
    "red":   (0.85, 0.05, 0.05),
}
METAL = (0.6, 0.6, 0.6)


def material(rgb):
    r, g, b = rgb
    return (f"<material><ambient>{r} {g} {b} 1</ambient>"
            f"<diffuse>{r} {g} {b} 1</diffuse></material>")


def cyl(name, z, radius, length, rgb):
    return (f'<visual name="{name}"><pose>0 0 {z} 0 0 0</pose>'
            f'<geometry><cylinder><radius>{radius}</radius>'
            f'<length>{length}</length></cylinder></geometry>'
            f'{material(rgb)}</visual>')


def make_insulator(model_name, color):
    rgb = COLORS[color]
    parts = [
        cyl("cap_top", -0.005, 0.015, 0.01, METAL),
        cyl("core", -0.075, 0.02, 0.13, rgb),
    ]
    for i, z in enumerate([-0.030, -0.060, -0.090, -0.120], start=1):
        parts.append(cyl(f"disc{i}", z, 0.05, 0.015, rgb))
    parts.append(cyl("cap_bottom", -0.145, 0.015, 0.01, METAL))
    body = "\n      ".join(parts)
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{model_name}">
    <static>true</static>
    <link name="body">
      {body}
    </link>
  </model>
</sdf>
"""


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--color", choices=COLORS, default="black")
    p.add_argument("--name", default="insulator")
    p.add_argument("--out", required=True)
    a = p.parse_args()
    with open(a.out, "w") as f:
        f.write(make_insulator(a.name, a.color))
    print("written", a.out)
