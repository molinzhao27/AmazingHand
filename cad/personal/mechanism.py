"""Dimensional bridge between the external hand, the physical hinges, and the bench tests."""

from dataclasses import dataclass
import numpy as np
from rig import Hand, NAMES, transform, rx


@dataclass
class Digit:
    name: str
    frame: np.ndarray
    lengths: list
    widths: list
    rest: list
    curl: list
    seat_deg: float

    def parameters(self):
        return self.lengths, self.widths, self.rest


def dimensions(hand=None):
    h = hand or Hand()
    base, closed = (h.pose(p) for p in ("rest", "curl"))
    frames = h.frames("rest")
    specs = {}
    for i, n in enumerate(NAMES):
        j = int(n == "thumb")
        rest = base[n][2 + j :]
        assert base[n][: 2 + j] == closed[n][: 2 + j], (
            "The palm holds the digit bases fixed"
        )
        lengths = np.round(h.lengths[n][j:], 4).tolist()
        # These are digit.py envelope inputs. The actual PETG is 2.4 mm
        # narrower and 1.2 mm shorter. Reserve extra room around joints
        # for the textile and the printed core's noncircular cross section.
        w = h.widths[n]
        if j:
            widths = [0.74 * w[1], 0.745 * w[2]]
        else:
            widths = [min(17.8, 0.85 * w[0]), 0.795 * w[1], 0.86 * w[2]]
        widths = np.round(widths, 1).tolist()
        # Pitch the socket *around its existing hinge axis*. The active
        # phalanges keep the same world poses, but nuts sit below the skin.
        pitch = {"index": 10, "thumb": -12}.get(n, 0)
        if n in ("index", "thumb"):
            widths = [min(15.6 - 0.45 * k, v) for k, v in enumerate(widths)]
        frame = frames[i, j] @ transform(rx(rest[0] + pitch))
        rest = list(rest)
        rest[0] += pitch
        curl = list(closed[n][2 + j :])
        curl[0] += pitch
        specs[n] = Digit(n, frame, lengths, widths, rest, curl, pitch)
    return specs


if __name__ == "__main__":
    import sys, subprocess
    from rig import HERE

    sys.path.insert(0, str(HERE / "digits"))
    from digits.check_digit import check, VARIANTS

    for n, d in dimensions().items():
        VARIANTS[n] = d.parameters()
    if len(sys.argv) > 1:
        sys.exit(0 if check(sys.argv[1]) else 1)
    children = [
        subprocess.Popen(
            [sys.executable, __file__, n],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        for n in NAMES
    ]
    results = []
    for job in children:
        try:
            s, _ = job.communicate(timeout=240)
        except subprocess.TimeoutExpired:
            job.kill()
            s = "Test exceeded 240 seconds"
        print(s)
        results.append(job.returncode == 0)
    sys.exit(0 if all(results) else 1)
