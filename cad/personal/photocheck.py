"""Compare projections to visible hand contours without publishing the originals.
Supply a directory with IMG_6876.JPG through IMG_6881.JPG. No EXIF is needed.
"""

from pathlib import Path
import argparse, json
import cv2
import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree
from rig import Hand, HERE, rx, ry, rz
from surface import Skin

# initial wrist u,v, image scale at that location, rotation around X,Y,Z
VIEWS = {
    6876: ("spread", [433, 1457, 4.94, 0, 0, -2], (0, 825, 458, 1430)),
    6877: ("spread", [489, 1472, 3.85, 0, 0, -2], (95, 820, 675, 1440)),
    6878: ("spread", [364, 1415, 3.62, 0, 0, -2], (18, 690, 674, 1383)),
    6879: ("easy", [481, 1576, 4.16, -8, 74, -7.5], (199, 675, 783, 1510)),
    6880: ("spread", [523, 1415, 3.5, 0, 180, 6], (220, 885, 688, 1389)),
    6881: ("rest", [613, 1565, 4.17, -10, 72, 0], (225, 775, 836, 1524)),
}


def observe(folder, num):
    name = folder / f"IMG_{num}.JPG"
    im = cv2.imread(str(name))
    if im is None:
        raise FileNotFoundError(name)
    if im.shape[:2] != (2000, 921):
        raise ValueError("Expected original portrait framing (921 x 2000)")
    b, g, r = cv2.split(im.astype("f4"))
    skin = ((r > 184) & (r > g + 11) & (r > b + 14) & (g > 103) & (b > 71)).astype(
        "uint8"
    )
    x0, x1, y0, y1 = VIEWS[num][2]
    ok = np.zeros_like(skin)
    ok[y0:y1, x0:x1] = 1
    # Exclude superimposed measurement labels and lines from scoring.
    for n, pts in {
        6877: [(140, 1020, 214, 1125), (135, 1120, 250, 1163), (166, 1130, 201, 1390)],
        6878: [(48, 976, 116, 1135), (69, 1110, 100, 1202), (311, 670, 433, 752)],
        6880: [(400, 670, 557, 739)],
    }.items():
        if num == n:
            for a, b, c, d in pts:
                ok[b:d, a:c] = 0
    skin[:y0] = 0
    skin[:, 0:x0] = 0
    skin[:, x1:] = 0
    skin[y1:] = 0
    kernel = np.ones((7, 7), np.uint8)
    skin = cv2.morphologyEx(skin, cv2.MORPH_CLOSE, kernel)
    contour = max(
        cv2.findContours(skin, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0],
        key=cv2.contourArea,
    )
    image = np.zeros_like(skin)
    cv2.drawContours(image, [contour], -1, 1, -1)
    return image, ok


def project(v, p):
    u, w, s, ax, ay, az = p
    q = v @ (rz(az) @ rx(ax) @ ry(ay)).T
    center = np.array([460, 1000])
    # Focal length is a nuisance assumption for this uncalibrated phone view.
    return center + (
        (q[:, :2] * [s, -s] + ([u, w] - center)) / (1 - s * q[:, 2:] / 1608)
    )


def silhouette(mesh, p, scale=1):
    im = np.zeros((round(2000 * scale), round(921 * scale)), np.uint8)
    a = np.rint(project(mesh.vertices, p) * scale).astype(np.int32)
    # Integer coordinates, fill individual triangles to handle overlapping fingers.
    for f in a[mesh.faces]:
        cv2.fillConvexPoly(im, f, 1)
    return im


def align(mesh, ref, ok, p0):
    # Fit camera parameters only. No independent rescaling of width and length.
    small = mesh.simplify_quadric_decimation(face_count=2350)
    ref = cv2.resize(ref, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_NEAREST)
    ok = cv2.resize(ok, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_NEAREST)

    def err(dp):
        trial = p0 + dp
        im = silhouette(small, trial, 0.5)
        return (
            np.sum((im ^ ref) & ok) / np.sum((im | ref) & ok)
            + np.dot(dp / prior, dp / prior) * 0.00065
        )

    prior = np.array([26, 23, 0.115, 13, 12, 6])
    p0 = np.array(p0)
    result = minimize(
        err,
        np.zeros(6),
        method="Powell",
        bounds=list(zip(-2.45 * prior, 2.45 * prior)),
        options={"xtol": 0.007, "ftol": 0.00015, "maxiter": 16, "maxfev": 760},
    )
    return p0 + result.x


def edge(binary, ok):
    contour = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    valid = cv2.erode(ok, np.ones((17, 17), np.uint8))
    pt = np.concatenate(contour).reshape(-1, 2)
    return pt[valid[pt[:, 1], pt[:, 0]] != 0]


def error(im, ref, ok, p):
    iou = np.sum((im & ref) & ok) / np.sum((im | ref) & ok)
    a = edge(im, ok)
    b = edge(ref, ok)
    distance = np.r_[cKDTree(a).query(b)[0], cKDTree(b).query(a)[0]]
    return dict(
        area_iou=round(float(iou), 4),
        median_px=round(float(np.median(distance)), 2),
        p90_px=round(float(np.quantile(distance, 0.9)), 2),
    )


def plot(num, im, ref, ok, folder):
    # Synthetic contours only. Does not save source pixels.
    out = np.full((2000, 921, 3), (252, 250, 247), np.uint8)
    for i, c in ((ref, (206, 221, 224)), (im, (165, 134, 27))):
        cs = cv2.findContours(i, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        if i is ref:
            cv2.drawContours(out, cs, -1, c, -1)
        cv2.drawContours(out, cs, -1, (77, 81, 94) if i is ref else c, 4, cv2.LINE_AA)
    out[ok == 0] = (242, 241, 239)
    x0, x1, y0, y1 = VIEWS[num][2]
    cv2.imwrite(
        str(folder / f"{num}.png"), out[y0 - 12 : y1 + 12, max(0, x0 - 12) : x1 + 12]
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--out", type=Path, default=HERE / "out")
    cli.add_argument("--refit", action="store_true")
    cli.add_argument("--views", nargs="+", type=int, default=list(VIEWS))
    args = cli.parse_args()
    out = args.out
    out.mkdir(exist_ok=True, parents=True)
    camera = out / "fits.json"
    data = json.loads(camera.read_text()) if camera.exists() else {}
    skins = {v: Skin.read(Hand(v), out / f"{v}.npz") for v in ("photo", "slim")}
    for num in args.views:
        pose, p0, _ = VIEWS[num]
        ref, ok = observe(args.folder, num)
        key = str(num)
        if args.refit or key not in data:
            p = align(skins["photo"].at(pose), ref, ok, p0)
        else:
            p = np.array(data[key]["camera"])
        row = {"camera": p.round(4).tolist(), "pose": pose}
        for v, skin in skins.items():
            im = silhouette(skin.at(pose), p)
            row[v] = error(im, ref, ok, p)
            if v == "slim":
                plot(num, im, ref, ok, out)
        print(num, row, flush=True)
        data[key] = row
        camera.write_text(json.dumps(data, indent=2) + "\n")


if __name__ == "__main__":
    main()
