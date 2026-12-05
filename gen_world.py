#!/usr/bin/env python3
"""Генератор мира ЛЭП: 3 опоры, 12 изоляторов, 2 пролёта по 4 провода.
Все модели вписываются прямо в world.sdf, он запускается без доп. файлов.
Запуск генератора: python3 gen_world.py [--seed N]"""
import argparse
import json
import math
import os
import random

from gen_tower import make_tower, ARM_Z, ARM_HALF
from gen_insulator import make_insulator, COLORS

# Размер зоны карты ArUco в метрах (система aruco_map, начало в точке (0, 0))
MAP_X = (0.0, 13.0)
MAP_Y = (0.0, 13.0)
MARGIN = 0.8          # консоли и изоляторы не должны выходить за карту
START = (0.0, 0.0)    # точка взлёта и посадки
START_CLEAR = 1.5     # минимальное расстояние от точки старта до опоры

STATES = {"black": "исправен", "brown": "износ", "red": "дефект"}

SAG = 0.05           
WIRE_RADIUS = 0.006  
SEGMENTS = 12        
WIRE_RGB = (0.25, 0.25, 0.30)

HERE = os.path.dirname(os.path.abspath(__file__))
ARM_T = 0.015       
INS_LEN = 0.15      


SLOTS = {
    1: (+ARM_HALF, ARM_Z[0]),
    2: (-ARM_HALF, ARM_Z[0]),
    3: (-ARM_HALF, ARM_Z[1]),
    4: (+ARM_HALF, ARM_Z[1]),
}


def f(v):
    return f"{v:.5f}"


def inside(x, y):
    return (MAP_X[0] + MARGIN <= x <= MAP_X[1] - MARGIN
            and MAP_Y[0] + MARGIN <= y <= MAP_Y[1] - MARGIN)


def random_positions(rng):
    """Случайная линия из 3 опор с соблюдением расстояний и границ карты."""
    for _ in range(100000):
        x1 = rng.uniform(MAP_X[0] + MARGIN, MAP_X[1] - MARGIN)
        y1 = rng.uniform(MAP_Y[0] + MARGIN, MAP_Y[1] - MARGIN)
        heading = rng.uniform(-math.pi, math.pi)
        length = rng.uniform(5.05, 9.95)      # от первой до последней опоры
        ux, uy = math.cos(heading), math.sin(heading)
        along = length * rng.uniform(0.35, 0.65)
        side = rng.uniform(-1.0, 1.0)         # излом линии на средней опоре
        pts = [(x1, y1),
               (x1 + ux * along - uy * side, y1 + uy * along + ux * side),
               (x1 + ux * length, y1 + uy * length)]
        if not all(inside(*p) for p in pts):
            continue
        if any(math.dist(p, START) < START_CLEAR for p in pts):
            continue
        if min(math.dist(pts[0], pts[1]), math.dist(pts[1], pts[2])) < 2.0:
            continue
        return pts
    raise RuntimeError("не удалось разместить опоры: проверьте размеры карты")


def tower_data(rng):
    pts = random_positions(rng)
    d1 = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
    d2 = math.atan2(pts[2][1] - pts[1][1], pts[2][0] - pts[1][0])
    mid = math.atan2(math.sin(d1) + math.sin(d2), math.cos(d1) + math.cos(d2))
    # все таблички смотрят в одну сторону вдоль линии (вперёд или назад)
    flip = math.pi if rng.random() < 0.5 else 0.0
    data = []
    for (x, y), yaw in zip(pts, (d1, mid, d2)):
        yaw += flip
        data.append({"x": x, "y": y, "yaw": math.atan2(math.sin(yaw), math.cos(yaw))})
    return data


def random_colors(rng):
    """Цвета 12 изоляторов; каждый из трёх цветов встречается хотя бы раз."""
    names = list(COLORS)
    while True:
        flat = [rng.choice(names) for _ in range(12)]
        if set(flat) == set(names):
            return [{slot: flat[i * 4 + slot - 1] for slot in (1, 2, 3, 4)} for i in range(3)]


def save_reference(towers, colors, seed):
    """Эталон для проверки. ROS-нода этот файл читать не должна."""
    ref = {"frame": "aruco_map", "seed": seed, "towers": [
        {"id": i + 1,
         "x": round(t["x"], 5), "y": round(t["y"], 5),
         "front_yaw_rad": round(t["yaw"], 5),
         "front_direction": [round(math.cos(t["yaw"]), 5), round(math.sin(t["yaw"]), 5)],
         "insulators": [{"number": n, "color": colors[i][n], "state": STATES[colors[i][n]]}
                        for n in (1, 2, 3, 4)]}
        for i, t in enumerate(towers)]}
    with open(os.path.join(HERE, "reference.json"), "w", encoding="utf-8") as fh:
        json.dump(ref, fh, ensure_ascii=False, indent=2)


def save_wires(towers):
    """Схема проводов для веб-приложения."""
    wires = [{"span": i + 1, "number": n,
              "from": [round(v, 5) for v in bottom_point(towers[i], n)[:2]],
              "to": [round(v, 5) for v in bottom_point(towers[i + 1], n)[:2]]}
             for i in range(len(towers) - 1) for n in (1, 2, 3, 4)]
    with open(os.path.join(HERE, "wires.json"), "w", encoding="utf-8") as fh:
        json.dump(wires, fh, indent=2)


def to_world(t, local):
    lx, ly, lz = local
    c, s = math.cos(t["yaw"]), math.sin(t["yaw"])
    return (t["x"] + c * lx - s * ly, t["y"] + s * lx + c * ly, lz)


def top_point(t, slot):
    y, za = SLOTS[slot]
    return to_world(t, (0.0, y, za - ARM_T))


def bottom_point(t, slot):
    x, y, z = top_point(t, slot)
    return (x, y, z - INS_LEN)


def inline_model(sdf_text, pose):
    """Достаёт <model>...</model> из полного SDF и добавляет ему pose."""
    start = sdf_text.index("<model")
    end = sdf_text.rindex("</model>") + len("</model>")
    model = sdf_text[start:end]
    i = model.index(">") + 1
    return model[:i] + f"<pose>{pose}</pose>" + model[i:]


def segment(name, p1, p2):
    dx, dy, dz = (p2[i] - p1[i] for i in range(3))
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    yaw = math.atan2(dy, dx)
    pitch = math.acos(dz / length)
    mid = [(p1[i] + p2[i]) / 2 for i in range(3)]
    r, g, b = WIRE_RGB
    return (f'<visual name="{name}"><pose>{f(mid[0])} {f(mid[1])} {f(mid[2])} 0 {f(pitch)} {f(yaw)}</pose>'
            f'<geometry><cylinder><radius>{WIRE_RADIUS}</radius><length>{f(length)}</length></cylinder></geometry>'
            f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>')


def wire_visuals(name, a, b, slot):
    p1, p2 = bottom_point(a, slot), bottom_point(b, slot)
    pts = []
    for k in range(SEGMENTS + 1):
        t = k / SEGMENTS
        x = p1[0] + (p2[0] - p1[0]) * t
        y = p1[1] + (p2[1] - p1[1]) * t
        z = p1[2] + (p2[2] - p1[2]) * t - SAG * 4 * t * (1 - t)
        pts.append((x, y, z))
    return [segment(f"{name}_s{k}", pts[k], pts[k + 1]) for k in range(SEGMENTS)]


def build_models(towers, colors):
    """SDF-модели опор, изоляторов и пролётов."""
    models = []
    for i, t in enumerate(towers):
        models.append(inline_model(
            make_tower(f"tower_{i+1}"),
            f'{f(t["x"])} {f(t["y"])} 0 0 0 {f(t["yaw"])}'))
        for slot in (1, 2, 3, 4):
            color = colors[i][slot]
            x, y, z = top_point(t, slot)
            models.append(inline_model(
                make_insulator(f"ins_{i+1}_{slot}", color),
                f'{f(x)} {f(y)} {f(z)} 0 0 {f(t["yaw"])}'))

    for i in range(len(towers) - 1):
        vis = []
        for slot in (1, 2, 3, 4):
            vis += wire_visuals(f"w{i+1}_{slot}", towers[i], towers[i + 1], slot)
        body = "\n      ".join(vis)
        models.append(f'<model name="span_{i+1}"><static>true</static><link name="link">\n      {body}\n    </link></model>')
    return models


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, help="повторить конкретный мир")
    args = ap.parse_args()
    seed = args.seed if args.seed is not None else random.SystemRandom().randrange(10**6)
    rng = random.Random(seed)
    towers = tower_data(rng)
    colors = random_colors(rng)
    save_reference(towers, colors, seed)
    save_wires(towers)

    with open(os.path.join(HERE, "tower.sdf"), "w") as fh:
        fh.write(make_tower("tower"))
    for c in COLORS:
        with open(os.path.join(HERE, f"insulator_{c}.sdf"), "w") as fh:
            fh.write(make_insulator("insulator", c))

    models = build_models(towers, colors)

    models_txt = "\n    ".join(models)
    world = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="lep_world">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material>
        </visual>
      </link>
    </model>
    {models_txt}
  </world>
</sdf>
"""
    with open(os.path.join(HERE, "world.sdf"), "w") as fh:
        fh.write(world)
    print("written", os.path.join(HERE, "world.sdf"))
    print("seed:", seed)


if __name__ == "__main__":
    main()
