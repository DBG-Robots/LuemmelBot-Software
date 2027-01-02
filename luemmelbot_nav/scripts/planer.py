#!/usr/bin/env python3
"""Planer und Fahrlogik: für jede Lage auf der Bahn ist der beste nächste Zug vorberechnet.

planer.py <Bahn> <Einstellung> <Seed> <0|1 Ziel>     rechnet den Weg und legt ihn ab
"""
import hashlib, math, os, random, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_prefix
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

sys.path.append(str(Path(get_package_prefix('luemmelbot_sim')) / 'lib/luemmelbot_sim'))     # Bahngeometrie, ohne Gazebo nutzbar
import rmrc_courses as rmrc

PLANS = Path.home() / '.cache/luemmelbot_nav'
HULL = ((.193, .1405), (.206, .054))      # Räder und Bug, halbe Länge und Breite
V, W = .18, .9                            # m/s, rad/s
GRIP, SLIP = .72, .1                      # wirklich gedreht wird etwa GRIP * Befehl - SLIP, am echten Roboter neu messen
WHEELS = [(u, v) for u in (.137, 0, -.137) for v in (.118, -.118)]     # drei Achsen
TOUCH = .095                              # Abstand Radachse zu K-Rail-Mitte, ab dem das Rad aufläuft
KANTE = .055                              # ab hier bis TOUCH stößt das Rad an
SKEW = .17                                # so schräg darf ein K-Rail angefahren werden, sin(10°)


def norm(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def overhead(item):
    """Die schrägen Balken der Crossover-K-Rails hängen über der Fahrfläche."""
    return item['kind'] == 'box' and item['size'][0] == .038


class Lane:
    """Wände und Fahrfläche einer Z-Bahn."""
    def __init__(self, course):
        self.surface = [i for i in course.items if i['collide'] and not i.get('wall') and not overhead(i)]
        edges = []
        for it in course.items:
            if it.get('wall') or overhead(it):
                n = max(2, int(it['size'][0] / .01))
                local = np.c_[np.linspace(-.5, .5, n) * it['size'][0], np.zeros(n), np.zeros(n)]
                edges.append((local @ np.array(it['R']).T + np.array(it['pos']))[:, :2])
        self.edges = np.vstack(edges)
        self.low, self.high = self.edges.min(0), self.edges.max(0)
        self.size = rmrc.SMALL if course.name in ('incline_center', 'ramps_crossover', 'elevated_ramps', 'sand_gravel') else rmrc.LARGE


class Maze(Lane):
    def __init__(self, course):
        tall = [i for i in course.items if i['collide'] and i['pos'][2] + (i['length'] if i['kind'] == 'cyl' else i['size'][2]) / 2 > .15]
        self.surface = [i for i in course.items if i['collide'] and i not in tall]
        self.size, self.edges = rmrc.LARGE, []
        for i in tall:
            if i['kind'] == 'cyl':
                w = np.linspace(0, 2 * math.pi, 60)
                self.edges.append(np.c_[i['radius'] * np.cos(w), i['radius'] * np.sin(w)] + i['pos'][:2])
            else:
                hx, hy = i['size'][0] / 2, i['size'][1] / 2
                for a, b in (((-hx, -hy), (hx, -hy)), ((hx, -hy), (hx, hy)), ((hx, hy), (-hx, hy)), ((-hx, hy), (-hx, -hy))):
                    n = max(2, int(math.dist(a, b) / .01))
                    self.edges.append(np.linspace(a, b, n) + i['pos'][:2])
        self.edges = np.vstack(self.edges)



class Policy:
    """Kürzester Weg zum Ziel aus jeder Lage (x, y, Richtung), Drehen auf Rohren ist teuer."""
    def __init__(self, lane, goal, tubes=(), rails=(), full=False):
        self.rail = None
        small = lane.size is rmrc.SMALL
        self.steps = (.02, .06) if small else (.04,)
        self.d = np.array([.01, .0015, math.radians(1.5)] if small else [.01, .005, math.radians(5)] if not full else [.01, .01, math.radians(5)])
        lo, hi = lane.low if hasattr(lane, 'low') else lane.edges.min(0), lane.high if hasattr(lane, 'high') else lane.edges.max(0)
        m = .14
        self.lo = np.array([lo[0] + m, lo[1] + m, -math.pi if full else -math.radians(60 if small else 90)])
        n = [int((hi[0] - lo[0] - 2 * m) / self.d[0]) + 1, int((hi[1] - lo[1] - 2 * m) / self.d[1]) + 1,
             72 if full else int(round(-2 * self.lo[2] / self.d[2])) + 1]
        self.n, self.full, self.fine = n, full, small
        # im Labyrinth liegen die K-Rails kreuz und quer: senkrecht geht dort nirgends, also zügig drüber
        self.v, self.hit, self.spin = (.26, 6, 1.5) if full else (V, 60, 4)
        nx, ny, nt = n
        name = hashlib.md5(lane.edges.round(3).tobytes() + repr((goal, HULL, self.steps, n, len(tubes), [(list(r['pos']), r['size'][0]) for r in rails], SKEW, KANTE, WHEELS, 9)).encode()).hexdigest()[:12]
        PLANS.mkdir(parents=True, exist_ok=True)
        store = PLANS / f'plan_{name}.npz'
        if not store.exists():
            part = store.with_suffix('.part.npz')
            np.savez(part, **self.solve(lane, goal, tubes, rails))
            part.replace(store)
        data = np.load(store)
        self.dist, self.next, self.near, self.rail = data['dist'], data['next'], data['near'], data['rail']

    def solve(self, lane, goal, tubes, rails):
        nx, ny, nt = self.n
        X, Y, T = (self.lo[i] + self.d[i] * np.arange(self.n[i]) for i in range(3))
        room, pipe, slant = np.empty((nx, ny, nt), np.float32), np.zeros((nx, ny, nt), bool), np.zeros((nx, ny, nt), np.float32)
        tube_pts = [(np.array(t['pos'])[:2] + np.linspace(-.5, .5, 12)[:, None] * t['length'] * np.array(t['R'])[:2, 2], np.array(t['R'])[:2, 2]) for t in tubes]
        edges, Yf = lane.edges.astype(np.float32), Y.astype(np.float32)

        def clearance(k):       # je Richtung eine Scheibe, numpy rechnet sie auf mehreren Kernen gleichzeitig
            c, s = math.cos(T[k]), math.sin(T[k])
            for i, x in enumerate(X.astype(np.float32)):
                close = edges[np.abs(edges[:, 0] - x) < .35]     # weiter weg stößt nichts an
                if not len(close):
                    room[i, :, k] = .1
                    continue
                px, py = close[:, 0] - x, close[:, 1][None] - Yf[:, None]
                u, v = np.abs(c * px + s * py), np.abs(c * py - s * px)
                room[i, :, k] = np.minimum(*(np.maximum(u - hx, v - hy).min(1) for hx, hy in HULL))
                for pts, axis in tube_pts:
                    px, py = pts[:, 0] - x, pts[:, 1][None] - Y[:, None]
                    on = ((np.abs(c * px + s * py) < .2) & (np.abs(c * py - s * px) < .14)).any(1)
                    pipe[i, on, k] = True
                    slant[i, on, k] = np.maximum(slant[i, on, k], abs(c * axis[0] + s * axis[1]))

        with ThreadPoolExecutor(os.cpu_count()) as pool:
            list(pool.map(clearance, range(nt)))
        # K-Rails senkrecht anfahren: rail = ein Rad liegt an, skew = wie schräg dazu, hit = dasselbe beim Auffahren vorwärts und rückwärts
        rail, skew = np.zeros((nx, ny, nt), bool), np.zeros((nx, ny, nt), np.float32)
        hit = {1: skew.copy(), -1: skew.copy()}
        for r in rails:
            axis = np.array(r['R'])[:2, 0]
            half = r['size'][0] / 2 * np.linalg.norm(axis)
            axis = axis / np.linalg.norm(axis)
            for k, a in enumerate(T):
                c, s = math.cos(a), math.sin(a)
                for u, v in WHEELS:
                    px = X[:, None] + c * u - s * v - r['pos'][0]
                    py = Y[None, :] + s * u + c * v - r['pos'][1]
                    along = np.clip(px * axis[0] + py * axis[1], -half, half)
                    dist = np.hypot(px - along * axis[0], py - along * axis[1])
                    on = dist < TOUCH
                    off = abs(c * axis[0] + s * axis[1])
                    rail[:, :, k] |= on
                    skew[:, :, k] = np.maximum(skew[:, :, k], np.where(on, off, 0))
                    side = (py * axis[0] - px * axis[1]) * (s * axis[0] - c * axis[1])
                    for sign in (1, -1):
                        rising = on & (dist > KANTE) & (sign * side < 0)
                        hit[sign][:, :, k] = np.maximum(hit[sign][:, :, k], np.where(rising, off, 0))
        ok = room >= 0
        # im Labyrinth ist Platz genug, um der Unsicherheit der SLAM-Lage aus dem Weg zu gehen
        tight = np.where(room > .05, 1, np.where(room > .025, 1.6, 3)) if self.full else np.where(room > .012, 1, np.where(room > .004, 1.3, 1.6))
        idx = np.arange(nx * ny * nt).reshape(nx, ny, nt)
        I, J, K = np.meshgrid(np.arange(nx), np.arange(ny), np.arange(nt), indexing='ij')
        rows, cols, costs = [], [], []
        for sign, step in ((s, l) for s in (1, -1) for l in self.steps):
            di, dj = (np.rint(sign * step * f(T) / self.d[q]).astype(int) for q, f in ((0, np.cos), (1, np.sin)))
            i2, j2 = I + di[K], J + dj[K]
            good = ok & (i2 >= 0) & (i2 < nx) & (j2 >= 0) & (j2 < ny)
            i2, j2 = np.clip(i2, 0, nx - 1), np.clip(j2, 0, ny - 1)
            good &= ok[i2, j2, K] & ok[(I + i2) // 2, (J + j2) // 2, K]
            good &= (i2 != I) | (j2 != J)
            rows.append(idx[good]); cols.append(idx[i2, j2, K][good])
            costs.append((step * tight * (1 + 5 * slant) * (1 + self.hit * np.maximum(hit[sign] - SKEW, 0) + self.hit / 30 * np.maximum(skew - SKEW, 0)) * (1 if sign == 1 else 1.02))[good])
        for sign in (1, -1):
            k2 = K + sign
            good = ok.copy()
            if self.full:
                k2 %= nt
            else:
                good &= (k2 >= 0) & (k2 < nt)
                k2 = np.clip(k2, 0, nt - 1)
            good &= ok[I, J, k2]
            rows.append(idx[good]); cols.append(idx[I, J, k2][good])
            costs.append((.3 * self.d[2] * tight * np.where(pipe, 12, np.where(rail, self.spin, 1)))[good])
        graph = coo_matrix((np.concatenate(costs), (np.concatenate(cols), np.concatenate(rows))), shape=(idx.size,) * 2).tocsr()     # umgedreht
        # am Ende reicht es, vor der Stirnwand anzukommen: wo in der Bahn und wie herum ist egal
        aims = idx[(np.abs(X - goal[0]) < .025)[:, None, None] & (np.abs(Y - goal[1]) < lane.size['width'] / 2)[None, :, None] & ok]
        dist, pred, _ = dijkstra(graph, indices=aims, min_only=True, return_predecessors=True)
        dist = dist.reshape(nx, ny, nt)
        near = distance_transform_edt(~np.isfinite(dist), sampling=(1, self.d[1] / self.d[0], 1.2), return_distances=False, return_indices=True)
        return dict(dist=dist.astype(np.float32), rail=rail, next=pred.astype(np.int32), near=idx[tuple(near)].astype(np.int32))

    def pose(self, a):
        i = np.unravel_index(a, self.n)
        return [self.lo[k] + self.d[k] * i[k] for k in range(3)]

    def corridor(self, x, y, a):
        """In einer Gasse, die kaum breiter als der Roboter ist: Lage der Mitte quer zu ihm und Drehung bis zu ihrer Richtung.
        Dort hält man sich besser an die beiden Wände als an den Plan."""
        axis = round(a / (math.pi / 2)) * (math.pi / 2)
        if abs(norm(axis - a)) > .35:
            return None
        rel = self.walls - (x, y)
        along = rel @ (math.cos(axis), math.sin(axis))
        across = rel @ (-math.sin(axis), math.cos(axis))
        sides = []
        for part in (along < 0, along > 0):         # Wände neben dem Heck und neben dem Bug
            near = part & (np.abs(along) < .2) & (np.abs(across) < .25)
            left, right = across[near & (across > 0)], across[near & (across < 0)]
            if not len(left) or not len(right) or left.min() - right.max() > .36:
                return None
            sides.append((left.min() + right.max()) / 2)
        return sum(sides) / 2, norm(axis - a)

    def segment(self, pose):
        """Weg ab hier bis zum nächsten Wechsel zwischen vor und zurück, als Lagen (x, y, Richtung), dazu vor oder zurück."""
        a, sign = self.node(pose), 0
        out = [self.pose(a)]
        for _ in range(400):
            b = self.next[a]
            if b < 0:
                break
            p, q = self.pose(a), self.pose(b)
            along = (q[0] - p[0]) * math.cos(p[2]) + (q[1] - p[1]) * math.sin(p[2])
            if along:
                s = 1 if along > 0 else -1
                if sign and s != sign:
                    break
                sign = s
            out.append(q)
            a = b
        return np.array(out), sign, float(self.dist.flat[self.node(pose)])

    def node(self, pose):
        i = [int(round((pose[0] - self.lo[0]) / self.d[0])), int(round((pose[1] - self.lo[1]) / self.d[1])),
             int(round(norm(pose[2]) / self.d[2] - self.lo[2] / self.d[2]))]
        if self.full:
            i[2] %= self.n[2]
        i = [max(0, min(n - 1, v)) for v, n in zip(i, self.n)]
        return self.near[tuple(i)]

    def command(self, pose):
        """Zusammengefasste nächste Züge bis zum Richtungswechsel: Fahrt, Drehung, Restweg."""
        a = self.node(pose)
        left = float(self.dist.flat[a])
        way, turn, sign, spin = 0.0, 0.0, 0, 0
        for _ in range(9 if self.d[2] > .05 else 16):
            if way > .2 or abs(turn) > .4:
                break
            b = self.next[a]
            if b < 0:
                break
            ka, kb = a % self.n[2], b % self.n[2]
            if not self.full and self.rail.flat[b] and (way if ka != kb else turn):     # am K-Rail erst drehen, dann gerade fahren
                break
            if ka != kb:
                d = (kb - ka + self.n[2] // 2) % self.n[2] - self.n[2] // 2 if self.full else kb - ka
                if spin and d != spin:
                    break
                spin = d
                turn += d * self.d[2]
            else:
                ia, ib = np.unravel_index(a, self.n), np.unravel_index(b, self.n)
                t = self.lo[2] + self.d[2] * ka
                s = 1 if (ib[0] - ia[0]) * self.d[0] * math.cos(t) + (ib[1] - ia[1]) * self.d[1] * math.sin(t) > 0 else -1
                if sign and s != sign:
                    break
                sign = s
                way += math.hypot((ib[0] - ia[0]) * self.d[0], (ib[1] - ia[1]) * self.d[1])
            a = b
        # Abweichung zur Rasterlage nachführen
        i = np.unravel_index(self.node(pose), self.n)
        turn += .6 * norm(self.lo[2] + self.d[2] * i[2] - pose[2])
        seconds = max(way / self.v, abs(turn) / W, .05)
        v, w = sign * way / seconds, turn / seconds
        if not way:
            w = math.copysign(max(.5, abs(w)), w)
        return v, w, left


class Estimate:
    """Geschätzte Lage: 10 Hz, 0,1 s alt, fester Fehler je Lauf und Rauschen. fein: gefiltert, wie es die engen Bahnen brauchen."""
    def __init__(self, rng, fine=False):
        b, self.noise = ((.004, .004, .008), (.0015, .0015, .003)) if fine else ((.008, .008, .015), (.006, .006, .012))
        self.rng, self.bias, self.buffer, self.now, self.n = rng, tuple(rng.gauss(0, s) for s in b), [], None, 0

    def update(self, pose):
        if self.n % 5 == 0:
            s = [b + self.rng.gauss(0, d) for b, d in zip(self.bias, self.noise)]
            self.buffer.append((pose[0] + s[0], pose[1] + s[1], pose[3] + s[2]))
            self.now = self.buffer[max(0, len(self.buffer) - 2)]
        self.n += 1
        return self.now



def steer(w):
    """Drehbefehl, mit dem der Roboter wirklich w dreht: beim Skid-Steering rutschen die Räder (in der Sim gemessen)."""
    return math.copysign(min((abs(w) + SLIP * min(1, abs(w) / .2)) / GRIP, 2.5), w)     # kleine Korrekturen bleiben klein


class Driver:
    """Fährt mit einer Policy ans Ziel und rüttelt sich frei, wenn es hängt. step() kommt mit 50 Hz."""
    def __init__(self, policy, noise):
        self.policy, self.noise = policy, Estimate(random.Random(), policy.fine) if noise else None
        self.held, self.until, self.best, self.since = 0, 0.0, math.inf, None
        self.retries, self.shake, self.rest = 0, None, math.inf
        self.route, self.at, self.sign, self.deadline = None, 0, 0, 0.0

    def step(self, t, pose):
        """pose wie in Gazebo: x, y, z, Gierwinkel. Rückgabe: v, w als Fahrbefehl."""
        v, w = self.move(t, pose)
        return v, steer(w)

    def move(self, t, pose):
        """Gewünschte Bewegung: v, w."""
        est = self.noise.update(pose) if self.noise else (pose[0], pose[1], pose[3])
        if self.since is None:
            self.since = t
        if self.shake:
            move, end = self.shake
            if t < end:
                return move
            self.shake, self.route = None, None
            self.best, self.since = self.policy.command(est)[2], t
        v, w = self.follow(t, est)
        if self.rest < .02:
            return 0.0, 0.0
        if self.rest < self.best - .008:
            self.best, self.since = self.rest, t
        elif t - self.since > 3.0:
            self.retries += 1
            if self.policy.rail.flat[self.policy.node(est)]:      # auf dem K-Rail nicht drehen
                s = 1 if v >= 0 else -1
                moves = [((-s * V, 0.0), .6), ((1.8 * s * V, 0.0), .7)][(self.retries - 1) % 2]
            elif abs(v) > .03:
                moves = [((-v, 0.0), .5), ((-v, .6), .5), ((-v, -.6), .5), ((2 * v, w), .6)][(self.retries - 1) % 4]
            else:
                moves = [((V, w), .35), ((-V, w), .45), ((0.0, -w), .4), ((0.0, 1.6 * w), .6)][(self.retries - 1) % 4]
            self.shake = moves[0], t + moves[1]
            return moves[0]
        return v, w

    def follow(self, t, est):
        """Ein festgelegtes Wegstück ganz nachfahren. Sonst kippt der Plan mit jedem Millimeter zwischen zwei Manövern."""
        p = self.policy
        x, y, a = est
        if self.route is not None:
            ahead = self.route[self.at:self.at + 20]
            off = np.hypot(ahead[:, 0] - x, ahead[:, 1] - y) + .15 * np.abs((ahead[:, 2] - a + math.pi) % (2 * math.pi) - math.pi)
            self.at += int(off.argmin())
            done = self.at >= len(self.route) - 1
            if done or off.min() > .08 or t > self.deadline:
                self.route = None
        if self.route is None:
            self.route, self.sign, self.rest = p.segment((x, y, 0, a))
            self.at, self.deadline = 0, t + 4.0
        else:
            self.rest = float(p.dist.flat[p.node((x, y, 0, a))])
        # nächste Lage, die ein Stück voraus liegt: 6 cm oder 12 Grad
        ahead = self.route[self.at:]
        far = (np.hypot(ahead[:, 0] - x, ahead[:, 1] - y) > .06) | (np.abs((ahead[:, 2] - a + math.pi) % (2 * math.pi) - math.pi) > .2)
        tx, ty, ta = ahead[int(far.argmax()) if far.any() else -1]
        along = (tx - x) * math.cos(a) + (ty - y) * math.sin(a)
        across = (ty - y) * math.cos(a) - (tx - x) * math.sin(a)
        turn = norm(ta - a)
        drive = self.sign if abs(along) > .012 and abs(turn) < .6 else 0
        w = 3 * turn + (12 * across * drive if drive else 0)
        w = max(-W, min(W, w))
        v = drive * p.v * max(.4, 1 - abs(turn))
    def segment(self, pose):
        """Weg ab hier bis zum nächsten Wechsel zwischen vor und zurück, als Lagen (x, y, Richtung), dazu vor oder zurück."""
        a, sign = self.node(pose), 0
        out = [self.pose(a)]
        for _ in range(400):
            b = self.next[a]
            if b < 0:
                break
            p, q = self.pose(a), self.pose(b)
            along = (q[0] - p[0]) * math.cos(p[2]) + (q[1] - p[1]) * math.sin(p[2])
            if along:
                s = 1 if along > 0 else -1
                if sign and s != sign:
                    break
                sign = s
            out.append(q)
            a = b
        return np.array(out), sign, float(self.dist.flat[self.node(pose)])

    def node(self, pose):
        i = [int(round((pose[0] - self.lo[0]) / self.d[0])), int(round((pose[1] - self.lo[1]) / self.d[1])),
             int(round(norm(pose[2]) / self.d[2] - self.lo[2] / self.d[2]))]
        if self.full:
            i[2] %= self.n[2]
        i = [max(0, min(n - 1, v)) for v, n in zip(i, self.n)]
        return self.near[tuple(i)]

    def command(self, pose):
        """Zusammengefasste nächste Züge bis zum Richtungswechsel: Fahrt, Drehung, Restweg."""
        a = self.node(pose)
        left = float(self.dist.flat[a])
        way, turn, sign, spin = 0.0, 0.0, 0, 0
        for _ in range(9 if self.d[2] > .05 else 16):
            if way > .2 or abs(turn) > .4:
                break
            b = self.next[a]
            if b < 0:
                break
            ka, kb = a % self.n[2], b % self.n[2]
            if not self.full and self.rail.flat[b] and (way if ka != kb else turn):     # am K-Rail erst drehen, dann gerade fahren
                break
            if ka != kb:
                d = (kb - ka + self.n[2] // 2) % self.n[2] - self.n[2] // 2 if self.full else kb - ka
                if spin and d != spin:
                    break
                spin = d
                turn += d * self.d[2]
            else:
                ia, ib = np.unravel_index(a, self.n), np.unravel_index(b, self.n)
                t = self.lo[2] + self.d[2] * ka
                s = 1 if (ib[0] - ia[0]) * self.d[0] * math.cos(t) + (ib[1] - ia[1]) * self.d[1] * math.sin(t) > 0 else -1
                if sign and s != sign:
                    break
                sign = s
                way += math.hypot((ib[0] - ia[0]) * self.d[0], (ib[1] - ia[1]) * self.d[1])
            a = b
        # Abweichung zur Rasterlage nachführen
        i = np.unravel_index(self.node(pose), self.n)
        turn += .6 * norm(self.lo[2] + self.d[2] * i[2] - pose[2])
        seconds = max(way / self.v, abs(turn) / W, .05)
        v, w = sign * way / seconds, turn / seconds
        if not way:
            w = math.copysign(max(.5, abs(w)), w)
        return v, w, left


class Estimate:
    """Geschätzte Lage: 10 Hz, 0,1 s alt, fester Fehler je Lauf und Rauschen. fein: gefiltert, wie es die engen Bahnen brauchen."""
    def __init__(self, rng, fine=False):
        b, self.noise = ((.004, .004, .008), (.0015, .0015, .003)) if fine else ((.008, .008, .015), (.006, .006, .012))
        self.rng, self.bias, self.buffer, self.now, self.n = rng, tuple(rng.gauss(0, s) for s in b), [], None, 0

    def update(self, pose):
        if self.n % 5 == 0:
            s = [b + self.rng.gauss(0, d) for b, d in zip(self.bias, self.noise)]
            self.buffer.append((pose[0] + s[0], pose[1] + s[1], pose[3] + s[2]))
            self.now = self.buffer[max(0, len(self.buffer) - 2)]
        self.n += 1
        return self.now



def steer(w):
    """Drehbefehl, mit dem der Roboter wirklich w dreht: beim Skid-Steering rutschen die Räder (in der Sim gemessen)."""
    return math.copysign(min((abs(w) + SLIP * min(1, abs(w) / .2)) / GRIP, 2.5), w)     # kleine Korrekturen bleiben klein


class Driver:
    """Fährt mit einer Policy ans Ziel und rüttelt sich frei, wenn es hängt. step() kommt mit 50 Hz."""
    def __init__(self, policy, noise):
        self.policy, self.noise = policy, Estimate(random.Random(), policy.fine) if noise else None
        self.held, self.until, self.best, self.since = 0, 0.0, math.inf, None
        self.retries, self.shake, self.rest = 0, None, math.inf
        self.route, self.at, self.sign, self.deadline = None, 0, 0, 0.0

    def step(self, t, pose):
        """pose wie in Gazebo: x, y, z, Gierwinkel. Rückgabe: v, w als Fahrbefehl."""
        v, w = self.move(t, pose)
        return v, steer(w)

    def move(self, t, pose):
        """Gewünschte Bewegung: v, w."""
        est = self.noise.update(pose) if self.noise else (pose[0], pose[1], pose[3])
        if self.since is None:
            self.since = t
        if self.shake:
            move, end = self.shake
            if t < end:
                return move
            self.shake, self.route = None, None
            self.best, self.since = self.policy.command(est)[2], t
        v, w = self.follow(t, est)
        if self.rest < .02:
            return 0.0, 0.0
        if self.rest < self.best - .008:
            self.best, self.since = self.rest, t
        elif t - self.since > 3.0:
            self.retries += 1
            if self.policy.rail.flat[self.policy.node(est)]:      # auf dem K-Rail nicht drehen
                s = 1 if v >= 0 else -1
                moves = [((-s * V, 0.0), .6), ((1.8 * s * V, 0.0), .7)][(self.retries - 1) % 2]
            elif abs(v) > .03:
                moves = [((-v, 0.0), .5), ((-v, .6), .5), ((-v, -.6), .5), ((2 * v, w), .6)][(self.retries - 1) % 4]
            else:
                moves = [((V, w), .35), ((-V, w), .45), ((0.0, -w), .4), ((0.0, 1.6 * w), .6)][(self.retries - 1) % 4]
            self.shake = moves[0], t + moves[1]
            return moves[0]
        return v, w

    def follow(self, t, est):
        """Ein festgelegtes Wegstück ganz nachfahren. Sonst kippt der Plan mit jedem Millimeter zwischen zwei Manövern."""
        p = self.policy
        x, y, a = est
        if self.route is not None:
            ahead = self.route[self.at:self.at + 20]
            off = np.hypot(ahead[:, 0] - x, ahead[:, 1] - y) + .15 * np.abs((ahead[:, 2] - a + math.pi) % (2 * math.pi) - math.pi)
            self.at += int(off.argmin())
            done = self.at >= len(self.route) - 1
            if done or off.min() > .08 or t > self.deadline:
                self.route = None
        if self.route is None:
            self.route, self.sign, self.rest = p.segment((x, y, 0, a))
            self.at, self.deadline = 0, t + 4.0
        else:
            self.rest = float(p.dist.flat[p.node((x, y, 0, a))])
        # nächste Lage, die ein Stück voraus liegt: 6 cm oder 12 Grad
        ahead = self.route[self.at:]
        far = (np.hypot(ahead[:, 0] - x, ahead[:, 1] - y) > .06) | (np.abs((ahead[:, 2] - a + math.pi) % (2 * math.pi) - math.pi) > .2)
        tx, ty, ta = ahead[int(far.argmax()) if far.any() else -1]
        along = (tx - x) * math.cos(a) + (ty - y) * math.sin(a)
        across = (ty - y) * math.cos(a) - (tx - x) * math.sin(a)
        turn = norm(ta - a)
        drive = self.sign if abs(along) > .012 and abs(turn) < .6 else 0
        w = 3 * turn + (12 * across * drive if drive else 0)
        w = max(-W, min(W, w))
        v = drive * p.v * max(.4, 1 - abs(turn))
        middle = p.corridor(x, y, a) if drive else None
        if middle is not None:
            off, turn = middle
            if abs(norm(ta - a - turn)) < .35:     # der Plan will hier geradeaus
                w, v = max(-W, min(W, 3 * turn + 8 * off * drive)), drive * p.v
        if not drive:
            if abs(turn) < .04:     # nichts mehr zu tun an diesem Stück
                self.route = None
            w = math.copysign(max(.4, abs(w)), w)
        return v, w

    def path(self, pose):
        """Geplanter Weg ab hier als x, y."""
        p = self.policy
        a, out = p.node(pose), []
        for _ in range(3000):
            i = np.unravel_index(a, p.n)
            out.append((p.lo[0] + p.d[0] * i[0], p.lo[1] + p.d[1] * i[1]))
            a = p.next[a]
            if a < 0:
                break
        return out


def ends(course, lane):
    """Erste und letzte Lage einer Runde, Fahrzeug längs zur Bahn."""
    if course.name == 'labyrinth':
        C = rmrc.DIM['maze_cell']
        return (.40, .5 * C, None), (6 * C - .25, .5 * C, None)
    if course.name == 'incline_center':          # gekippt, in der Draufsicht kürzer
        x, y = course.route[-1]
        return (course.spawn['x'], course.spawn['y'], None), (x, y, None)
    W, far = lane.size['width'], lane.size['length'] - lane.size['overlap'] / 2
    x = far - .206 - .02
    if lane.size is rmrc.LARGE:
        y = .2 if course.name == 'k_rails' else W / 2
        x -= .01
    else:
        y = W / 2
    return (-x, y, None), (x, -y, None)



def arrived(pose, goal, lane, slack=.05):
    return abs(pose[0] - goal[0]) < slack and abs(pose[1] - goal[1]) < lane.size['width'] / 2



def build(name, setting, seed):
    course = rmrc.generate(name, setting, seed)
    lane = Maze(course) if name == 'labyrinth' else Lane(course)
    return course, lane


def plan(course, lane, goal):
    tubes = [i for i in course.items if i['kind'] == 'tube']
    rails = [i for i in course.items if i.get('rail')]
    return Policy(lane, ends(course, lane)[goal], tubes, rails, course.name == 'labyrinth')


if __name__ == '__main__':
    name, setting, seed, goal = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    plan(*build(name, setting, seed), goal)
