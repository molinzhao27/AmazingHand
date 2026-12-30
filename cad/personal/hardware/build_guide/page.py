"""Page furniture and callouts for the guide. Points, Letter portrait."""

from pathlib import Path

import numpy as np
from reportlab.lib.colors import HexColor
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from reportlab.platypus import Paragraph

W, H, M = 612.0, 792.0, 43.0  # Letter, 15 mm margins
MM = 72 / 25.4
INK, SOFT, RULE = "#1d262b", "#5a676e", "#c4ccd0"
CURL, SPREAD, RETURN = "#c25f06", "#00756f", "#7d3f98"
REG, BOLD = "Helvetica", "Helvetica-Bold"
FONTS = Path("/System/Library/Fonts/Supplemental")
if (FONTS / "Arial.ttf").exists():  # embedded, so every viewer shows the same page
    pdfmetrics.registerFont(TTFont("Arial", FONTS / "Arial.ttf"))
    pdfmetrics.registerFont(TTFont("Arial-Bold", FONTS / "Arial Bold.ttf"))
    pdfmetrics.registerFontFamily("Arial", normal="Arial", bold="Arial-Bold", italic="Arial", boldItalic="Arial-Bold")
    REG, BOLD = "Arial", "Arial-Bold"


class Guide:
    def __init__(self, path, title, foot):
        self.c = canvas.Canvas(str(path), pagesize=(W, H), pageCompression=1, invariant=1, initialFontName=REG)
        self.c.setTitle(title)
        self.c.setAuthor("AmazingHand")
        self.c.setSubject("Unpowered assembly of the slim right hand with ten motions")
        self.foot, self.n, self.started = foot, 0, False

    def page(self, title, sub=None):
        if self.started:
            self.c.showPage()
        self.started = True
        self.n += 1
        c = self.c
        if title:
            self.text(M, H - M - 17, title, 21, BOLD)
            if sub:
                self.para(M, H - M - 27, W - 2 * M, sub, 10, SOFT)
        c.setStrokeColor(HexColor(RULE))
        c.setLineWidth(0.6)
        c.line(M, M + 11, W - M, M + 11)
        self.text(M, M, self.foot, 7.5, color=SOFT)
        self.text(W - M, M, str(self.n), 9, BOLD, align="r")

    def save(self):
        self.c.showPage()
        self.c.save()

    # ---- type
    def text(self, x, y, s, size=9, font=REG, color=INK, align="l"):
        c = self.c
        c.setFillColor(HexColor(color))
        c.setFont(font, size)
        {"l": c.drawString, "r": c.drawRightString, "c": c.drawCentredString}[align](x, y, s)

    def para(self, x, top, w, s, size=9.5, color=INK, lead=None):
        """Wrapped text with its top edge at `top`. Returns the y below it."""
        p = Paragraph(s, ParagraphStyle("p", fontName=REG, fontSize=size, leading=lead or size * 1.28,
                                        textColor=HexColor(color)))
        _, h = p.wrap(w, 9999)
        p.drawOn(self.c, x, top - h)
        return top - h

    def head(self, x, top, s, color=INK, size=11.5):
        self.text(x, top - size, s, size, BOLD, color)
        return top - size - 5

    def steps(self, x, top, w, items, start=1, size=9.5, gap=4.5):
        """Numbered actions. Returns the y below and the next number."""
        for i, s in enumerate(items, start):
            self.text(x + 13, top - size * 1.0, str(i), size + 0.5, BOLD, align="r")
            top = self.para(x + 20, top, w - 20, s, size) - gap
        return top, start + len(items)

    def table(self, x, top, widths, rows, size=8.6, header=True, align=None, pad=3.0):
        c = self.c
        align = align or "l" * len(widths)
        for k, row in enumerate(rows):
            bold = header and k == 0
            cells = []
            for s, w in zip(row, widths):
                p = Paragraph(str(s), ParagraphStyle(
                    "t", fontName=BOLD if bold else REG, fontSize=size - 0.4 * bold, leading=size * 1.2,
                    textColor=HexColor(SOFT if bold else INK), alignment={"l": 0, "c": 1, "r": 2}[align[len(cells)]]))
                cells.append((p, p.wrap(w - 6, 999)[1]))
            h = max(q for _, q in cells) + 2 * pad
            cx = x
            for (p, ph), w in zip(cells, widths):
                p.drawOn(c, cx + 3, top - pad - ph)
                cx += w
            top -= h
            c.setStrokeColor(HexColor(INK if bold else RULE))
            c.setLineWidth(0.8 if bold else 0.4)
            c.line(x, top, x + sum(widths), top)
        return top

    def panel(self, x, top, w, title, body, size=9, tint="#f3efe6", bar="#c25f06"):
        """Short boxed note. body is a list of paragraphs."""
        ps = [Paragraph(s, ParagraphStyle("b", fontName=REG, fontSize=size, leading=size * 1.27,
                                          textColor=HexColor(INK))) for s in body]
        hs = [p.wrap(w - 22, 999)[1] for p in ps]
        h = 24 + sum(hs) + 4 * len(hs)
        c = self.c
        c.setFillColor(HexColor(tint))
        c.rect(x, top - h, w, h, stroke=0, fill=1)
        c.setFillColor(HexColor(bar))
        c.rect(x, top - h, 3, h, stroke=0, fill=1)
        self.text(x + 12, top - 15, title, 10, BOLD)
        y = top - 20
        for p, q in zip(ps, hs):
            p.drawOn(c, x + 12, y - q)
            y -= q + 4
        return top - h

    # ---- drawing
    def line(self, pts, color=INK, w=0.7, dash=None):
        c = self.c
        c.saveState()
        c.setStrokeColor(HexColor(color))
        c.setLineWidth(w)
        c.setLineCap(1)
        c.setLineJoin(1)
        if dash:
            c.setLineCap(0)
            c.setDash(*dash)
        p = c.beginPath()
        p.moveTo(*pts[0])
        for q in pts[1:]:
            p.lineTo(*q)
        c.drawPath(p)
        c.restoreState()

    def arrow(self, a, b, color=INK, w=1.6, head=6.5):
        a, b = np.asarray(a, float), np.asarray(b, float)
        d = (b - a) / np.linalg.norm(b - a)
        s = np.array([-d[1], d[0]])
        self.line([a, b - d * head * 0.8], color, w)
        self.poly([b, b - d * head + s * head * 0.42, b - d * head - s * head * 0.42], color)

    def poly(self, outer, fill=None, holes=(), stroke=None, w=0.5):
        c = self.c
        c.saveState()
        p = c.beginPath()
        for ring in (outer, *holes):
            p.moveTo(*ring[0])
            for q in ring[1:]:
                p.lineTo(*q)
            p.close()
        if fill:
            c.setFillColor(HexColor(fill))
        if stroke:
            c.setStrokeColor(HexColor(stroke))
            c.setLineWidth(w)
        c.drawPath(p, stroke=int(bool(stroke)), fill=int(bool(fill)), fillMode=0)
        c.restoreState()

    def dot(self, p, color=INK, r=1.5):
        self.c.setFillColor(HexColor(color))
        self.c.circle(p[0], p[1], r, stroke=0, fill=1)

    def balloon(self, p, s, target=None, color=INK, r=8.2):
        """Numbered key with a leader that ends in a dot on the part."""
        p = np.asarray(p, float)
        if target is not None:
            t = np.asarray(target, float)
            self.line([p, t], color, 0.6)
            self.dot(t, color, 1.4)
        c = self.c
        c.setStrokeColor(HexColor(color))
        c.setFillColor(HexColor("#ffffff"))
        c.setLineWidth(1)
        c.circle(p[0], p[1], r, stroke=1, fill=1)
        self.text(p[0], p[1] - 3.2, str(s), 9, BOLD, color, "c")

    def label(self, p, s, target=None, color=INK, align="l", size=8.6, font=REG):
        """One or more lines of text beside a leader that ends in a dot on the part."""
        rows = s.split("\n")
        face = lambda i: BOLD if font == BOLD or (i == 0 and len(rows) > 1) else REG
        if target is not None:
            wide = max(self.c.stringWidth(r, face(i), size) for i, r in enumerate(rows))
            x0 = p[0] - {"l": 0, "r": wide, "c": wide / 2}[align]
            if target[0] > x0 + wide:
                a = (x0 + self.c.stringWidth(rows[0], face(0), size) + 3, p[1] + 3)
            elif target[0] < x0:
                a = (x0 - 3, p[1] + 3)
            else:
                a = (target[0], p[1] + size if target[1] > p[1] else p[1] - 3 - (len(rows) - 1) * size * 1.2)
            self.line([a, target], color, 0.6)
            self.dot(target, color, 1.4)
        for i, r in enumerate(rows):
            self.text(p[0], p[1] - i * size * 1.2, r, size, face(i), color, align)

    def dim(self, a, b, s, off=0, size=8.4, side="above"):
        """Dimension between two page points, drawn parallel to them at distance off."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        d = (b - a) / np.linalg.norm(b - a)
        n = np.array([-d[1], d[0]]) * off
        for p in (a, b):
            if off:
                self.line([p + n * 0.12, p + n + n / abs(off) * 3], SOFT, 0.4)
        a, b = a + n, b + n
        self.line([a, b], SOFT, 0.6)
        for p, k in ((a, 1), (b, -1)):
            e = k * d
            s2 = np.array([-d[1], d[0]])
            self.poly([p, p + e * 5 + s2 * 1.6, p + e * 5 - s2 * 1.6], SOFT)
        m = (a + b) / 2
        c = self.c
        c.saveState()
        c.translate(*m)
        ang = np.degrees(np.arctan2(d[1], d[0]))
        c.rotate(ang if -90 < ang <= 90 else ang + 180)
        w = c.stringWidth(s, BOLD, size)
        c.setFillColor(HexColor("#ffffff"))
        c.rect(-w / 2 - 2, -size * 0.45, w + 4, size * 0.95, stroke=0, fill=1)
        c.setFillColor(HexColor(INK))
        c.setFont(BOLD, size)
        c.drawCentredString(0, -size * 0.33, s)
        c.restoreState()

    def picture(self, view, png, x, y, scale):
        """Place a render with its lower left corner at x, y. scale is points per model mm."""
        path, box = png
        w, h = (box[2:] - box[:2]) * scale
        self.c.drawImage(str(path), x, y, w, h)
        f = lambda p: tuple((view.flat(p) - box[:2]) * scale + (x, y))
        f.size = (w, h)
        return f


class Cut:
    """Vector section drawing. u and v are hand-frame unit vectors along the page."""

    def __init__(self, g, origin, u, v, x, y, scale, window=None):
        self.g, self.s = g, scale
        self.T = np.eye(4)
        self.T[:3, :3] = np.column_stack([u, v, np.cross(u, v)])
        self.T[:3, 3] = origin
        self.at0 = np.array([x, y], float)
        self.inv = np.linalg.inv(self.T)
        self.window = window

    def uv(self, p):
        return np.asarray(p, float) * self.s + self.at0

    def at(self, p):
        """Hand-frame points to the page."""
        p = np.asarray(p, float)
        return (p @ self.inv[:3, :3].T + self.inv[:3, 3])[..., :2] * self.s + self.at0

    def __enter__(self):
        c = self.g.c
        c.saveState()
        if self.window:
            a, b = self.uv(self.window[:2]), self.uv(self.window[2:])
            p = c.beginPath()
            p.rect(*a, *(b - a))
            c.clipPath(p, stroke=0, fill=0)
        return self

    def __exit__(self, *e):
        self.g.c.restoreState()

    def add(self, name, fill, pose=None, w=0.6):
        import model

        for outer, holes in model.section(name, self.T, pose):
            self.g.poly(self.uv(outer), fill, [self.uv(h) for h in holes], INK, w)
