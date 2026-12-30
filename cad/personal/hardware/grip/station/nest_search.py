"""Finds the layout stored as NEST in station.py. Random orders into free rectangles, one 610 x 1220 sheet, 3 mm per cut."""

import random
import sys

import station as s

W, H, K = 610.0, 1220.0, 3.0


def pieces():
    out = []
    for i, _, n, a, b, _, stock, _, _ in s.cut_list():
        if stock == "ply 12":
            out += [(i, float(a), float(b))] * n
    return out


def place(order, rng):
    free, out = [(0.0, 0.0, W + K, H + K)], []
    for i, a, b in order:
        best = None
        for x, y, w, h in free:
            for p, q in ((a, b), (b, a)):
                if p + K <= w + 1e-6 and q + K <= h + 1e-6:
                    score = (y + q, x) if rng.random() < 0.8 else (min(w - p, h - q), y)
                    if best is None or score < best[0]:
                        best = score, x, y, p, q
        if best is None:
            return out, False
        _, x, y, p, q = best
        out.append((i, x, y, p, q))
        cut = []
        for fx, fy, fw, fh in free:
            if x >= fx + fw or x + p + K <= fx or y >= fy + fh or y + q + K <= fy:
                cut.append((fx, fy, fw, fh))
                continue
            if x > fx:
                cut.append((fx, fy, x - fx, fh))
            if x + p + K < fx + fw:
                cut.append((x + p + K, fy, fx + fw - x - p - K, fh))
            if y > fy:
                cut.append((fx, fy, fw, y - fy))
            if y + q + K < fy + fh:
                cut.append((fx, y + q + K, fw, fy + fh - y - q - K))
        free = [r for r in set(cut) if not any(r != t and r[0] >= t[0] and r[1] >= t[1] and r[0] + r[2] <= t[0] + t[2] and r[1] + r[3] <= t[1] + t[3] for t in cut)]
    return out, True


def search(seed, tries=4000):
    rng, todo, best = random.Random(seed), pieces(), []
    todo.sort(key=lambda q: -max(q[1:]))
    for _ in range(tries):
        order = sorted(todo, key=lambda q: -(q[1] * q[2]) ** 0.5 * rng.uniform(0.6, 1.4) - max(q[1:]) * rng.uniform(0, 0.6))
        out, ok = place(order, rng)
        if ok:
            return out, True
        if len(out) > len(best):
            best = out
    return best, False


if __name__ == "__main__":
    n = sum(a * b for _, a, b in pieces())
    print("area used", round(n / W / H, 3), file=sys.stderr)
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(4) as pool:
        for out, ok in pool.map(search, range(4)):
            print(ok, len(out), len(pieces()))
            if ok:
                print([(i, *(round(v, 1) for v in q)) for i, *q in out])
                break
