"""Adds up costs.csv and checks it against the station lists. Run: python check_cost.py"""

import ast, csv, json
from decimal import Decimal as D
from pathlib import Path

G = Path(__file__).resolve().parent.parent
rows = lambda p: list(csv.DictReader(open(p, encoding="utf-8")))
cost, order = (
    rows(G / "station_cost/costs.csv"),
    {r["id"]: r for r in rows(G / "order/parts.csv")},
)
add = lambda k, tools: sum(D(r[k]) for r in cost if (r["group"] == "Tools") == tools)

# screw counts and covered-hand base still what the prices assume
f = {r["item"]: r["quantity"] for r in rows(G / "station/fasteners.csv")}
want = {
    "4x16 pan": 4,
    "4x20 csk": 7,
    "4x25 csk": 14,
    "4x30 csk": 44,
    "4x50 csk": 4,
    "4x60 csk": 5,
    "M3x12 button": 20,
    "M3x20 button": 10,
    "M6x20 bolt": 2,
}
assert {k: int(f[k]) for k in want} == want
hand = [
    D(c) / 100 for c in json.loads((G / "order/totals.json").read_text())["hand_only"]
]
base = [
    sum(
        D(r[k])
        for r in order.values()
        if r["group"] in ("Pin and lip", "Index trial", "Rest of hand", "White skin")
    )
    for k in ("low_usd", "high_usd")
]
assert base == hand

# tube: station plus the later desk out of H7's 10 m
tube = sum(int(r["rough_cut_mm"]) for r in rows(G / "upright/routes.csv"))
assert tube + 5570 < 10000

# does the cutting layout fit a retail "2 x 4 ft" panel, 23.75 x 47.75 in actual?
tree = ast.parse((G / "station/station.py").read_text())
nest = next(
    ast.literal_eval(n.value)
    for n in tree.body
    if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "NEST"
)
need = max(x + w for _, x, y, w, h in nest), max(y + h for _, x, y, w, h in nest)
half = 23.75 * 25.4, 47.75 * 25.4
over = [p for p, x, y, w, h in nest if y + h > half[1]]
assert need[0] > half[0] and need[1] > half[1]  # original layout only
assert need[0] < 2 * half[0] and over == [
    "A8"
]  # 4 x 4 ft: one 24 x 120 strip moves to the spare half

compact = ast.parse((G / "station_cost/small_sheet/layout.py").read_text())
dims = next(
    ast.literal_eval(n.value)
    for n in compact.body
    if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "SHEET"
)
assert all(a <= b for a, b in zip(dims, half, strict=True))
# prints: first_wheel once, idler_batch twice
P = [
    json.loads((G / f"fixture/plates/{n}.json").read_text())
    for n in ("first_wheel", "idler_batch", "idler_batch")
]
forks, wheels = (
    sum(s.startswith(k) for p in P for s in p["parts"]) for k in ("fork", "wheel")
)
assert forks == wheels == 11

lo, hi, tlo, thi = (
    add("stocked_usd", 0),
    add("buy_all_usd", 0),
    add("stocked_usd", 1),
    add("buy_all_usd", 1),
)
print(
    f"station   {lo} to {hi}\ntools     {tlo} to {thi}\nboth      {lo + tlo} to {hi + thi}"
)
print(
    f"hand      {hand[0]} to {hand[1]}\nhand + station {hand[0] + lo} to {hand[1] + hi}, with tools {hand[0] + lo + tlo} to {hand[1] + hi + thi}"
)
print(
    f"tube {tube} mm, layout {need[0]} x {need[1]} mm against {half[0]:.1f} x {half[1]:.1f}, prints {forks} pairs {sum(p['grams_total'] for p in P):.1f} g"
)
