"""Fit, thread path, screws, force and stroke checks, plus the whole rack with rack.patch applied. Writes report.json.

    python check.py          # about 1 to 2 min, at most three processes

The rack, power and budget folders are copied to a temporary folder and patched there. Nothing outside this folder is changed.
The changed drum, guard and cradle in stl/ and step/ are copied out of that patched build.
"""

import json
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from itertools import combinations
from pathlib import Path

import trimesh

HERE = Path(__file__).resolve().parent
PERSONAL = HERE.parents[2]
NEEDS = ("shopping/budget", "hardware/grip/rack", "hardware/grip/equalizer", "hardware/grip/power", "hardware/grip/bench_fit", "hardware/grip/economy/bom.csv", "hardware/layout/budget.json", "hardware/layout/lines.csv",
         "hardware/assembly/postures.json", "hardware/splay/module.json")
CHANGED = ("small_drum", "small_guard", "small_cradle")


def patched_copy(root):
    """Copy what the rack needs and apply the patch, unless it is already in."""
    here = root / "cad/personal"
    for n in NEEDS:
        src, dst = PERSONAL / n, here / n
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copytree(src, dst) if src.is_dir() else shutil.copy(src, dst)
    dst = here / "hardware/grip/short_lanes"
    dst.mkdir()
    for n in ("spread.py", "travel.json"):
        shutil.copy(HERE / n, dst)
    if "SHAFT_DX" not in (here / "hardware/grip/rack/rack.py").read_text():
        subprocess.run(["patch", "-p1", "-s", "-i", str(HERE / "rack.patch")], cwd=root, check=True, timeout=20)
    return here / "hardware/grip"


def tool(folder, *args, seconds=240):
    r = subprocess.run([sys.executable, *args], cwd=folder, capture_output=True, text=True, timeout=seconds)
    return r.returncode, (r.stdout + r.stderr)[-1500:]


def rack_job(grip):
    code, log = tool(grip / "rack", "build.py")
    assert code == 0, log
    code, log = tool(grip / "rack", "check.py")
    assert code == 0, log
    rep = json.loads((grip / "rack/report.json").read_text())
    for n in CHANGED:
        for d in ("stl", "step"):
            src = grip / f"rack/{d}/{n}.{d}"
            old_file = HERE / d / src.name
            # Open Cascade inserts a fresh FILE_NAME time even on an identical rebuild.
            if d == "step" and old_file.exists():
                def payload(path):
                    return [r for r in path.read_bytes().splitlines() if not r.startswith(b"FILE_NAME(")]
                if payload(src) == payload(old_file):
                    continue
            shutil.copy(src, old_file)
    old = json.loads((HERE.parent / "rack/rack.json").read_text())
    new = json.loads((grip / "rack/rack.json").read_text())
    same = {k: [q["shaft_xy"] for q in old["lanes"]] == [q["shaft_xy"] for q in new["lanes"]] if k == "shafts" else old[k] == new[k] for k in ("shafts", "ports", "sled", "beam_slots")}
    same["drill_csv"] = (HERE.parent / "rack/drill.csv").read_text() == (grip / "rack/drill.csv").read_text()
    return dict(exit=code, failed=rep["failed"], known_misses=rep["known_misses"], fit=rep["fit"], sled=rep["sled"], horn_screw_N_at_12N=rep["loads"]["two-arm horn, two M2, N each at 12 N"],
                drum=new["drums"]["small"], unchanged=same)


def power_job(grip):
    rc, why=tool(grip / "power", "power.py", seconds=60)
    assert rc==0, why
    code, log = tool(grip / "power", "power.py", "--check", seconds=60)
    tests, log2 = tool(grip / "power", "-m", "pytest", "-q", "test_power.py", seconds=60)
    assert code == 0 and tests == 0, log+log2
    r = json.loads((grip / "power/report.json").read_text())
    return dict(exit=code, tests_exit=tests, failed=[k for k, v in r["checks"].items() if not v], fuse_hold_a={k: round(v["hold_a"], 3) for k, v in r["fuses"].items() if len(v["feeds"]) > 1},
                small_servo_stall_share={c: round(v["torque_share_of_stall"], 3) for c, v in r["channels"].items() if c.endswith("side") or c == "thumb_flex"},
                brick_two_large_starting_a=round(r["brick"]["holding, two large start"]["input_a"], 3))


def unit_job():
    """The spread lane in every state it can reach. Screws are drawn at thread-core size, so a cut thread is not an overlap."""
    import spread as sp
    import travel as tr
    r = sp.r
    vol = lambda a, b: sum(v.Volume() for v in a.intersect(b).solids().vals())  # noqa: E731
    bad, gaps = [], {}
    states = {"rest": {}, "rest stop, hand shuttle on the front wall": dict(pull=-sp.REST), "working": dict(pull=6, take_up=1.5), "worst case": dict(pull=9, take_up=4.8),
              "puller on the rear wall": dict(pull=12, take_up=7.0), "loop parted, cartridge at the rear": dict(back=sp.SLIDE - sp.REST)}
    for name, st in states.items():
        parts = sp.unit(**st)
        box = {k: s.val().BoundingBox() for k, s in parts.items()}
        for a, b in combinations(parts, 2):
            p, q = box[a], box[b]
            if min(p.xmax, q.xmax) <= max(p.xmin, q.xmin) or min(p.ymax, q.ymax) <= max(p.ymin, q.ymin) or min(p.zmax, q.zmax) <= max(p.zmin, q.zmin):
                continue
            v = vol(parts[a], parts[b])
            if v > 0.01:
                bad.append([name, a, b, round(v, 3)])
        # a 1.0 mm rod, twice the braid, through hood, tray wall, cartridge wall, ring, spring and puller to the knot pocket
        c, u = parts["spread_cartridge"].val().BoundingBox(), parts["spread_puller"].val().BoundingBox()
        rod = r.ycyl(0, sp.AX, -60, u.ymax, 0.5)
        front = r.ycyl(0, sp.AX, parts["spread_shuttle"].val().BoundingBox().ymax - 5, r.BAY_L + 20, 0.5)
        for w, k in ((rod, "drum line"), (front, "hand line")):
            bad += [[name, k, n, round(v, 3)] for n, s in parts.items() if (v := vol(w, s)) > 0.001]
        gaps[name] = dict(cartridge_to_rear_wall=round(c.ymin - sp.IN0, 2), shuttle_to_front_wall=round(sp.IN1 - parts["spread_shuttle"].val().BoundingBox().ymax, 2))
    s, f = sp.SPRING, sp.force
    solid = s["solid"] * (1 + s["solid_tol"])
    lo = lambda ring: s["rate"] * 0.9 * (s["free"] - s["free_tol"] - (sp.SET + sp.RING_NOMINAL - ring))  # noqa: E731
    hi = lambda ring: s["rate"] * 1.1 * (s["free"] + s["free_tol"] - (sp.SET + sp.RING_NOMINAL - ring))  # noqa: E731
    travel = json.loads((HERE / "travel.json").read_text())
    q = {(k["case"], k["line"]): k for k in travel["rows"]}
    slider = max(k["need_mm"] - k["take_up_mm"] for k in travel["rows"] if "auto_min_sweep_deg" in k)
    checks = {
        "no overlap and a clear thread path in six states": not bad,
        "rings supplied per lane add up to the longest stack": sum(x * sp.PARTS[f"preload_ring_{x}".replace(".", "p")][2] / 4 for x in sp.RINGS) >= sp.RING_MAX,
        "softest spring in tolerance reaches the preload with the rings supplied": lo(sp.RING_MAX) >= sp.PRELOAD_OK[0],
        "stiffest spring in tolerance comes down to it with no ring": hi(0) <= sp.PRELOAD_OK[1],
        "puller stops before the spring is solid, 5 mm or more in hand": sp.SET + sp.RING_NOMINAL - sp.RING_MAX - sp.TAKE_UP - solid > 5,
        "take-up limit covers the worst case with 2 mm more": sp.TAKE_UP - max(k["take_up_mm"] for k in travel["rows"]) >= 2,
        "stiffest spring at its limit stays under the 12 N ceiling": f(sp.TAKE_UP, sp.PRELOAD_OK[1], s["rate"] * 1.1) < 12,
        "normal pull leaves the 9.6 to 12 N loop window open": all(1.25 * k["pull_N"] <= 9.6 for k in q.values() if k["case"] != "adverse"),
        "sliders have room for the worst case": sp.SLIDE - sp.REST - slider >= 3,
        # the first 1.5 mm of slack and 0.8 mm of play and link give do not move it
        "a parted cartridge never reaches the rear wall, even on a full 180 degree pull": tr.RADIUS * 3.1416 - 2.3 <= sp.SLIDE - sp.REST,
        "travel.py uses this spring": (sp.PRELOAD, s["rate"], sp.TAKE_UP) == (tr.PRELOAD, tr.RATE, tr.LIMIT),
        "1 mm left at 150 degrees in every case, manual lock": all(k["spare_150_mm"] >= 1 for k in q.values()),
        "1 mm left at 120 degrees, nominal and full wrap": all(k["spare_120_mm"] >= 1 for k in q.values() if k["case"] != "adverse"),
    }
    screws = [dict(use="cover M2x6", into=round(6 - sp.COVER_T, 2), pilot=5.5), dict(use="lid M3x8", into=8 - 2.4, pilot=11.2), dict(use="loop post M2x10", into=round(10 - (sp.Z1 - sp.AX), 2), pilot=round(sp.AX - sp.Z0 - 0.8, 2)),
              dict(use="hood and tray M3x20, 6 beam, nut", past_nut=round(20 - 2.5 - 3 - 6 - 2.4, 2)), dict(use="tray front M3x12, 6 beam, nut", past_nut=round(12 - 3 - 6 - 2.4, 2))]
    checks["screws fit"] = all(4 <= k["into"] <= k["pilot"] - 0.3 for k in screws if "into" in k) and all(k["past_nut"] >= 0 for k in screws if "past_nut" in k)
    side = 2 * (sp.W - sp.BORE) * (sp.Z1 - sp.AX)
    loads = {"cartridge side walls at 12 N, MPa": round(12 / side, 2), "rear wall under the spring at 12 N, bending, MPa": round(12 * 2 * sp.BORE / 8 * 6 / (10 * sp.REAR**2), 2),
             "loop post M2 as a 1.5 mm cantilever at 12 N, MPa": round(12 * 1.5 * 32 / (3.1416 * 1.57**3), 0)}
    return dict(overlaps=bad, gaps_mm=gaps, spring_preload_range_N={f"{k:g} mm of rings": [round(lo(k), 2), round(hi(k), 2)] for k in (0.0, 1.0, 2.0, 3.0, 4.0)}, screws=screws, loads=loads, checks=checks)


def mesh_job():
    out = {}
    for p in sorted((HERE / "stl").glob("*.stl")):
        m = trimesh.load(p)
        out[p.stem] = dict(watertight=bool(m.is_watertight), min_z=round(float(m.bounds[0][2]), 3), size_mm=[round(float(v), 1) for v in m.extents])
    return out


def main():
    with tempfile.TemporaryDirectory(prefix="short_lanes_") as t, ThreadPoolExecutor(3) as pool:
        grip = patched_copy(Path(t))
        rack, power, unit = pool.submit(rack_job, grip), pool.submit(power_job, grip), pool.submit(unit_job)
        rep = dict(status="CAD and calculation only. Nothing printed, loaded or powered.", unit=unit.result(), rack_with_patch=rack.result(), power_with_patch=power.result())
    rep["meshes"] = mesh_job()
    fails = [k for k, v in rep["unit"]["checks"].items() if not v]
    fails += [f"rack: {k}" for k in rep["rack_with_patch"]["failed"]] + [f"rack changed: {k}" for k, v in rep["rack_with_patch"]["unchanged"].items() if not v]
    fails += [f"power: {k}" for k in rep["power_with_patch"]["failed"]] + (["power tests"] if rep["power_with_patch"]["tests_exit"] else [])
    fails += [f"mesh {k}" for k, m in rep["meshes"].items() if not m["watertight"] or abs(m["min_z"]) > 0.01]
    rep["failed"] = fails
    (HERE / "report.json").write_text(json.dumps(rep, indent=1) + "\n")
    print(json.dumps({k: rep[k] for k in ("unit", "rack_with_patch", "power_with_patch", "failed")}, indent=0))
    raise SystemExit(bool(fails))


if __name__ == "__main__":
    main()
