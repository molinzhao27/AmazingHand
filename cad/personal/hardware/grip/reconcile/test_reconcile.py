"""python -m pytest -q hardware/grip/reconcile   (from cad/personal, about 20 s)"""

import copy

import pytest

from hardware.grip.reconcile import check as c

PROJECTS = c.rows("delivery/projects.csv")


def plan(path, **change):
    """The real list with one row changed, or dropped with copies=0."""
    out = copy.deepcopy(PROJECTS)
    (row,) = [r for r in out if r["path"] == path]
    row.update({k: str(v) for k, v in change.items()})
    return [r for r in out if r["copies"] != "0"]


def test_files_agree():
    r = c.audit()
    assert not r["errors"], r["errors"]
    assert len(r["builds"]) == 8


@pytest.mark.parametrize(
    "path, change, expect",
    [
        (
            "equalizer/plates/body_mirrored.3mf",
            {"copies": 0},
            "1 x splitter mirrored base missing",
        ),
        (
            "equalizer/plates/moving_standard.3mf",
            {"copies": 4},
            "1 x splitter standard tray printed twice",
        ),
        ("rack_print/plates/08_beams.3mf", {"copies": 1}, "1 x beam_a missing"),
        (
            "delivery/plates/links.3mf",
            {"option": "always"},
            "1 x middle_proximal printed twice",
        ),
        ("delivery/plates/thumb_hoods.3mf", {"copies": 0}, "2 x line_hood missing"),
        (
            "spread_tune/plates/soft_lane_first.3mf",
            {"copies": 3},
            "1 x link_base missing",
        ),
        ("kit/plates/carriers.3mf", {"sha256": "0"}, "file changed since projects.csv"),
    ],
)
def test_planted_plan_faults(path, change, expect):
    errors = c.audit(plan(path, **change), metal=False)["errors"]
    assert any(expect in e for e in errors), errors


def test_wrong_hand_inside_a_right_name(monkeypatch):
    """A standard tray saved under the mirrored plate's name must not pass."""
    real = c.objects
    monkeypatch.setattr(
        c, "objects", lambda p: real(c.GRIP / "equalizer/plates/moving_standard.3mf")
    )
    gaps = {
        part: gap
        for _, part, _, gap in c.bodies.__wrapped__(
            "equalizer/plates/moving_mirrored.3mf"
        )
    }
    assert all((gap > 1) != part.endswith("cap") for part, gap in gaps.items()), gaps


def test_planted_fastener_fault(monkeypatch):
    real = c.rows
    monkeypatch.setattr(
        c,
        "rows",
        lambda p: [
            r | {"count": "28"} if r.get("fastener") == "M3x20" else r for r in real(p)
        ],
    )
    assert any(
        e.startswith("M3x20: joints need 32") for e in c.audit(metal=False)["errors"]
    )


def test_option_membership_and_consumable_counts():
    for name, why in (
        ("refill/plates/splitter_tongues.3mf", "short selected widths"),
        ("refill/plates/spread_tongues.3mf", "short selected widths"),
        ("fixture/plates/first_wheel.3mf", "upright-only"),
    ):
        errors = c.audit(plan(name, copies=0), metal=False)["errors"]
        assert any(why in msg for msg in errors), errors
