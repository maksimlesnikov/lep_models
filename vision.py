"""Распознавание таблички опоры и цвета изоляторов (без ROS)."""
import math

import cv2
import numpy as np

# геометрия опоры из условия задачи
PLATE = 0.198
PLATE_Z = 0.6025
PLATE_OFFSET = 0.239                      # от оси опоры до таблички по горизонтали
TILT_Z = 0.131                            # вертикальная составляющая нормали таблички
SLOTS = {1: (0.6, 1.095), 2: (-0.6, 1.095), 3: (-0.6, 0.795), 4: (0.6, 0.795)}  # (вправо, высота)
STATES = {"black": "исправен", "brown": "износ", "red": "дефект"}


def find_plates(img):
    """Углы синих четырёхугольников: верх-лево, верх-право, низ-право, низ-лево."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (100, 150, 40), (130, 255, 255))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]
    h, w = mask.shape
    result = []
    for c in contours:
        x, y, bw, bh = cv2.boundingRect(c)
        if cv2.contourArea(c) < 40 or x <= 1 or y <= 1 or x + bw >= w - 1 or y + bh >= h - 1:
            continue
        hull = cv2.convexHull(c)
        quad = cv2.approxPolyDP(hull, 0.04 * cv2.arcLength(hull, True), True)
        if len(quad) != 4 or cv2.contourArea(c) < 0.75 * cv2.contourArea(hull):
            continue
        q = quad.reshape(4, 2).astype(np.float64)
        s, d = q.sum(1), q[:, 0] - q[:, 1]
        idx = [s.argmin(), d.argmax(), s.argmax(), d.argmin()]
        if len(set(idx)) == 4:
            ordered = q[idx]
            centre = ordered.mean(0)
            # расширение на полпикселя: контур проходит по центрам крайних пикселей
            ordered += 0.5 * np.sign(ordered - centre)
            result.append(ordered)
    return result


def tower_from_plate(corners, K, D, R, t):
    """(центр опоры xy, направление лицевой стороны xy) в aruco_map; R, t: камера -> карта."""
    s = PLATE / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)
    out = cv2.solvePnPGeneric(obj, corners, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    solutions = list(zip(out[1], out[2]))
    # запасной метод: IPPE вырождается, когда табличка видна строго по центру
    found, rvec, tvec = cv2.solvePnP(obj, corners, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if found:
        solutions.append((rvec, tvec))
    best = None
    for rvec, tvec in solutions:
        pos = R @ tvec.ravel() + t
        normal = R @ cv2.Rodrigues(rvec)[0][:, 2]
        if not (np.isfinite(pos).all() and np.isfinite(normal).all()):
            continue
        score = abs(normal[2] - TILT_Z) + abs(pos[2] - PLATE_Z)
        if best is None or score < best[0]:
            best = (score, pos, normal)
    if best is None:
        return None
    _, pos, normal = best
    horizontal = np.linalg.norm(normal[:2])
    if abs(pos[2] - PLATE_Z) > 0.25 or horizontal < 0.8:
        return None
    n = normal[:2] / horizontal
    return pos[:2] - n * PLATE_OFFSET, n


def insulator_colors(img, centre, n, K, D, R, t):
    """Цвета изоляторов опоры {номер: цвет}; n - направление лицевой стороны."""
    right = np.array([-n[1], n[0]])       # вправо для наблюдателя перед табличкой
    rvec = cv2.Rodrigues(R.T)[0]
    tvec = -R.T @ t
    found = {}
    for number, (side, z) in SLOTS.items():
        p = np.array([centre[0] + right[0] * side, centre[1] + right[1] * side, z])
        depth = (R.T @ (p - t))[2]
        if depth < 0.4:
            continue
        uv = cv2.projectPoints(p.reshape(1, 3), rvec, tvec, K, D)[0].ravel()
        r = max(2, int(K[0, 0] * 0.025 / depth))
        u, v = int(round(uv[0])), int(round(uv[1]))
        if not (r <= u < img.shape[1] - r and r <= v < img.shape[0] - r):
            continue
        b, g, red = np.median(img[v - r:v + r + 1, u - r:u + r + 1].reshape(-1, 3), axis=0)
        if red < 60 and g < 60 and b < 60:
            found[number] = "black"
        elif red > 40 and g < red * 0.28 and b < red * 0.28:
            found[number] = "red"
        elif red > 40 and 0.3 * red <= g <= 0.75 * red and b < g:
            found[number] = "brown"
    return found


def yaw_to(n):
    """Курс дрона, смотрящего на лицевую сторону."""
    return math.atan2(-n[1], -n[0])
