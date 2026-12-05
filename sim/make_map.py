#!/usr/bin/env python3
"""Карта ArUco 14 x 14 маркеров (0..13 м), шаг 1 м, начало в точке старта."""
import sys

with open(sys.argv[1], "w") as fh:
    fh.write("# id\tlength\tx\ty\tz\trot_z\trot_y\trot_x\n")
    for row in range(14):
        for col in range(14):
            fh.write(f"{row * 14 + col}\t0.33\t{col}.0\t{row}.0\t0\t0\t0\t0\n")
