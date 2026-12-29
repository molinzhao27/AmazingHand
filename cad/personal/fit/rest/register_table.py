"""Register the photos to each other through the wood grain of the table (needs the private photos, which are not in
this repo). Writes registration.json: matched table points only, no image content.

  python register_table.py --photo open_dorsal=A.jpg --photo open_palm=B.jpg --photo relaxed=C.jpg ...
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

KEEP = 60


def table_mask(im):
    """Dark table only: bright things (skin, plate, on-screen labels) are removed with a wide margin."""
    v = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)[..., 2]
    bright = cv2.morphologyEx((v > 175).astype("u1"), cv2.MORPH_OPEN, np.ones((9, 9)))
    m = (v < 165).astype("u1")
    m[cv2.dilate(bright, np.ones((45, 45))) > 0] = 0
    m[:200] = 0
    m[1560:] = 0  # the table's carved edge is a different plane
    return m * 255


def spread(p, k):
    """Farthest-point subset, so the kept matches cover the table."""
    idx = [0]
    d = np.linalg.norm(p - p[0], axis=1)
    while len(idx) < min(k, len(p)):
        idx.append(int(d.argmax()))
        d = np.minimum(d, np.linalg.norm(p - p[idx[-1]], axis=1))
    return idx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--photo", action="append", required=True, metavar="VIEW=FILE")
    ap.add_argument("--ref", default="open_dorsal")
    a = ap.parse_args()
    files = dict(s.split("=", 1) for s in a.photo)
    sift = cv2.SIFT_create(12000, contrastThreshold=0.01)
    feat = {}
    for k, f in files.items():
        im = cv2.imread(f)
        feat[k] = sift.detectAndCompute(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), table_mask(im))
        size = [im.shape[1], im.shape[0]]
    out = dict(ref=a.ref, image_size_px=size, views={})
    kr, dr = feat[a.ref]
    for k, (kp, de) in feat.items():
        if k == a.ref:
            continue
        good = [m for m, n in cv2.BFMatcher().knnMatch(dr, de, k=2) if m.distance < 0.78 * n.distance]
        p = np.float32([kr[m.queryIdx].pt for m in good])
        q = np.float32([kp[m.trainIdx].pt for m in good])
        H, s = cv2.findHomography(p, q, cv2.RANSAC, 2.5)
        s = s.ravel() > 0
        p, q = p[s], q[s]
        rms = float(np.sqrt((np.linalg.norm(cv2.perspectiveTransform(p[:, None], H)[:, 0] - q, axis=1) ** 2).mean()))
        i = spread(p, KEEP)
        out["views"][k] = dict(inliers=int(s.sum()), matches=len(good), homography_rms_px=round(rms, 2),
                               ref_px=p[i].round(1).tolist(), px=q[i].round(1).tolist())
        print(k, len(good), int(s.sum()), round(rms, 2))
    s = json.dumps(out, indent=1)
    import re
    s = re.sub(r"\[\s+([\d.\-]+),\s+([\d.\-]+)\s+\]", r"[\1, \2]", s)
    Path(__file__).with_name("registration.json").write_text(s + "\n")


if __name__ == "__main__":
    main()
