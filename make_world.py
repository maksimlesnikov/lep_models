#!/usr/bin/env python3
"""Случайный мир ЛЭП для симулятора Клевера (Gazebo Classic)."""
import argparse
import os
import random
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import gen_world as g


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--template", required=True, help="исходный clover_aruco.world")
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int)
    a = ap.parse_args()
    seed = a.seed if a.seed is not None else random.SystemRandom().randrange(10**6)
    rng = random.Random(seed)
    towers = g.tower_data(rng)
    colors = g.random_colors(rng)
    g.save_reference(towers, colors, seed)
    g.save_wires(towers)
    with open(a.template) as fh:
        world = fh.read()
    world, n = re.subn(r"model://aruco_[A-Za-z0-9_]+", "model://aruco_lep_map_txt", world)
    if n != 1:
        sys.exit("в шаблоне мира не найдена карта ArUco")
    models = "\n    ".join(g.build_models(towers, colors))
    world = world.replace("</world>", "    " + models + "\n  </world>")
    with open(a.out, "w") as fh:
        fh.write(world)
    print("мир записан:", a.out, "seed:", seed)


if __name__ == "__main__":
    main()
