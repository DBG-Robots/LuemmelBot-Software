#!/usr/bin/env python3
"""Aus einer abgefahrenen Karte eine Bahndatei machen: wo der Roboter gestartet ist und wie die Wände stehen.

ros2 run luemmelbot_nav bahn_erkennen.py labyrinth -o labyrinth.yaml           nimmt /map vom laufenden SLAM
ros2 run luemmelbot_nav bahn_erkennen.py labyrinth -k karte.npy                 gespeicherte Wandpunkte (x, y)
Die Bahn selbst wird angegeben. Eingepasst werden ihre bekannten Wände, beim Labyrinth auch die Stellung der Trennwände.
"""
import argparse, math, random, sys

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import fftconvolve
from scipy.spatial import cKDTree

sys.path.append(sys.path[0])
import planer

CELL = .04


def live_map():
    """Die belegten Zellen der 2D-Karte als Punkte."""
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile
    rclpy.init()
    node = rclpy.create_node('bahn_erkennen')
    got = []
    node.create_subscription(OccupancyGrid, '/map', got.append, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=.5)
        if got:
            break
    rclpy.shutdown()
    if not got:
        raise SystemExit('Keine Karte auf /map. Läuft SLAM, und ist der Roboter schon ein Stück gefahren?')
    info = got[-1].info
    cells = np.array(got[-1].data, np.int8).reshape(info.height, info.width)
    j, i = np.nonzero(cells > 50)
    return (np.c_[i, j] + .5) * info.resolution + [info.origin.position.x, info.origin.position.y]


def candidates(name):
    """Alle Wandstellungen, die die Bahn haben kann, je mit der kleinsten Anordnungsnummer dafür."""
    if name != 'labyrinth':
        return [(None, None)]
    found = {}
    for seed in range(1, 200):
        rng = random.Random(seed)
        found.setdefault(tuple(rng.randrange(2) for _ in range(3)), seed)     # wie rmrc_courses.labyrinth
    return sorted((seed, rows) for rows, seed in found.items())


def raster(points, low, shape):
    grid = np.zeros(shape)
    i = ((points - low) / CELL).astype(int)
    i = i[((i >= 0) & (i < shape)).all(1)]
    grid[tuple(i.T)] = 1
    return grid


def turned(points, a):
    return points @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])


def place(points, walls):
    """x, y, Richtung, mit denen die Kartenpunkte am besten auf den Wänden liegen, und wie gut."""
    tree = cKDTree(walls)
    low = walls.min(0) - .2
    shape = tuple(((walls.max(0) + .2 - low) / CELL).astype(int) + 1)
    target = np.minimum(1, fftconvolve(raster(walls, low, shape), np.ones((3, 3)), 'same'))
    rough = []
    for a in np.radians(np.arange(0, 360, 3)):
        p = turned(points, a)
        corner = p.min(0)
        probe = raster(p, corner, tuple(((p.max(0) - corner) / CELL).astype(int) + 1))
        match = fftconvolve(target, probe[::-1, ::-1], 'full')
        peak = np.unravel_index(match.argmax(), match.shape)
        shift = low + (np.array(peak) - np.array(probe.shape) + 1) * CELL - corner
        rough.append((match[peak] / probe.sum(), a, shift))
    best = None
    for _, a, shift in sorted(rough, key=lambda r: -r[0])[:6]:
        fit = least_squares(lambda s: np.minimum(tree.query(turned(points, s[2]) + s[:2])[0], .1), [*shift, a], loss='cauchy', f_scale=.02,
                            diff_step=1e-6)
        placed = turned(points, fit.x[2]) + fit.x[:2]
        on_wall = (tree.query(placed)[0] < .04).mean()
        seen = (cKDTree(placed).query(walls)[0] < .06).mean()
        if best is None or on_wall + seen > best[0]:
            best = on_wall + seen, fit.x, on_wall, seen
    return best


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('bahn', choices=list(planer.rmrc.COURSES))
    p.add_argument('-k', '--karte', help='.npy mit Wandpunkten statt /map')
    p.add_argument('-o', '--out', help='Bahndatei, sonst nur ausgeben')
    a = p.parse_args()
    points = np.load(a.karte)[:, :2] if a.karte else live_map()
    points = np.unique((points / .03).round(), axis=0) * .03
    if len(points) < 100:
        raise SystemExit('Zu wenige Wandpunkte in der Karte.')
    results = []
    for seed, rows in candidates(a.bahn):
        _, lane = planer.build(a.bahn, '', seed)
        results.append((place(points, lane.edges), seed, rows, lane.edges))
    results.sort(key=lambda r: -r[0][0])
    (score, (x, y, yaw), on_wall, seen), seed, rows, walls = results[0]
    text = f'bahn: {a.bahn}\n'
    if rows is not None:
        text += f'anordnung: {seed}\ntrennwaende: [{", ".join("oben" if r else "unten" for r in rows)}]\n'
    text += f'start: {{x: {x:.3f}, y: {y:.3f}, richtung: {math.degrees(planer.norm(yaw)):.1f}}}\n'
    # alles außerhalb ignoriert das SLAM, Zuschauer etwa
    text += 'bereich: [%.2f, %.2f, %.2f, %.2f]\n' % (*(walls.min(0) - .2), *(walls.max(0) + .2))
    print(text, end='')
    print(f'# {100 * on_wall:.0f} % der Kartenpunkte liegen auf Wänden' +
          (f', zweitbeste Stellung {100 * results[1][0][0] / score:.0f} % so gut' if len(results) > 1 else ''))
    if on_wall < .7:
        print('# unsicher: mehr abfahren und die Bahnangabe prüfen')
    if a.out:
        with open(a.out, 'w') as f:
            f.write(text)


if __name__ == '__main__':
    main()
