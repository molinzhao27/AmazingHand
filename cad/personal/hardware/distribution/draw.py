"""Schematic sheets and the fault plot. Part values and net names come from the netlist, so the drawing cannot drift from it."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle

plt.rcParams.update({"font.family": "DejaVu Sans", "svg.hashsalt": "distribution", "svg.fonttype": "path"})
INK, RED, BLUE, GREEN, AMBER, GREY = "#111827", "#b91c1c", "#1d4ed8", "#15803d", "#b45309", "#6b7280"


class Sheet:
    def __init__(self, w, h, title, note):
        self.fig = plt.figure(figsize=(w / 10, h / 10))
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set(xlim=(0, w), ylim=(0, h))
        self.ax.axis("off")
        self.drawn = set()
        self.text(3, h - 4, title, 15, weight="bold", ha="left")
        self.text(3, h - 7.6, note, 9.5, color=GREY, ha="left")

    def text(self, x, y, s, size=8.5, **k):
        k = {"ha": "center", "va": "center", "color": INK, **k}
        self.ax.text(x, y, s, fontsize=size, **k)

    def wire(self, *pts, color=INK, lw=1.2):
        self.ax.plot(*zip(*pts), color=color, lw=lw, solid_capstyle="round", solid_joinstyle="round", zorder=1)

    def dot(self, x, y, color=INK):
        self.ax.plot(x, y, "o", color=color, ms=4, zorder=3)

    def tag(self, x, y, name, side="left", color=BLUE):
        self.text(x + (-0.6 if side == "left" else 0.6), y, name, 8.5, ha="right" if side == "left" else "left", color=color, weight="bold")

    def gnd(self, x, y):
        self.wire((x, y), (x, y - 1))
        for i, w in enumerate((1.3, 0.8, 0.3)):
            self.wire((x - w, y - 1 - 0.5 * i), (x + w, y - 1 - 0.5 * i))

    def box(self, x, y, w, h, ref, lines, fill="#f8fafc", edge=INK):
        self.ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.6", fc=fill, ec=edge, lw=1.2, zorder=2))
        self.text(x + w / 2, y + h / 2, "\n".join([ref] + lines), 8.5, zorder=4, linespacing=1.25)
        self.drawn.add(ref.split()[0])

    def res(self, x, y, ref, value, vertical=True, side=1):
        """4 units long, centred on x, y."""
        w, h = (1.4, 4) if vertical else (4, 1.4)
        self.ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, fc="white", ec=INK, lw=1.2, zorder=2))
        if vertical:
            self.text(x + 1.3 * side, y, f"{ref}\n{value}", 8, ha="left" if side > 0 else "right")
        else:
            self.text(x, y + 2.1, f"{ref} {value}", 8)
        self.drawn.add(ref)

    def cap(self, x, y, ref, value, side=1):
        for d in (0.4, -0.4):
            self.wire((x - 1.5, y + d), (x + 1.5, y + d), lw=2)
        self.text(x + 2 * side, y, f"{ref}\n{value}", 8, ha="left" if side > 0 else "right")
        self.drawn.add(ref)

    def diode(self, x, y, ref, value, way="right", dx=0, dy=1.9, ha="center"):
        v = {"right": (1, 0), "up": (0, 1)}[way]
        a, b = 1.1, 0.9
        px, py = -v[1], v[0]
        tri = [(x - a * v[0] + b * px, y - a * v[1] + b * py), (x - a * v[0] - b * px, y - a * v[1] - b * py), (x + a * v[0], y + a * v[1])]
        self.ax.add_patch(plt.Polygon(tri, fc=INK, ec=INK, zorder=3))
        self.wire((x + a * v[0] + b * px, y + a * v[1] + b * py), (x + a * v[0] - b * px, y + a * v[1] - b * py), lw=2)
        self.text(x + dx, y + dy, f"{ref} {value}".strip(), 8, ha=ha)
        self.drawn.add(ref)

    def nmos(self, x, y, ref, value, label_dx=1.2, ha="left"):
        """Drain at (x, y+2), source at (x, y-2), gate at (x-3, y)."""
        self.wire((x - 3, y), (x - 1.6, y))
        self.wire((x - 1.6, y - 1.4), (x - 1.6, y + 1.4), lw=2)
        self.wire((x - 1, y - 1.6), (x - 1, y + 1.6), lw=2)
        self.wire((x, y + 2), (x, y + 1.1), (x - 1, y + 1.1))
        self.wire((x, y - 2), (x, y - 1.1), (x - 1, y - 1.1))
        self.text(x + label_dx, y, f"{ref}\n{value}", 8, ha=ha)
        self.drawn.add(ref)

    def save(self, path):
        svg = not str(path).endswith("png")
        self.fig.savefig(path, format="svg" if svg else "png", metadata={"Date": None} if svg else None, facecolor="white", dpi=110)
        plt.close(self.fig)


def value(parts, ref):
    return parts[ref]["value"].split(" 1/")[0]


def control_sheet(parts):
    v = lambda r: value(parts, r)
    s = Sheet(150, 92, "Sheet 1: input, STOP, run latch, two 6 V banks", "HOLD: not reviewed, not built. RET is one unbroken return. Blue names continue on other parts of the sheets.")
    y = 74
    s.box(3, y - 5, 13, 10, "J0", ["12 V in", "pins 1, 4 = +", "pins 2, 3 = return"], "#fff7ed")
    s.wire((16, y + 2), (22, y + 2), color=RED, lw=2.2)
    s.wire((16, y - 3), (19, y - 3)); s.gnd(19, y - 3)
    s.box(22, y, 8, 4, "F0", [v("F0")], "#fef3c7")
    s.wire((30, y + 2), (44, y + 2), color=RED, lw=2.2); s.dot(35, y + 2, RED)
    s.wire((35, y + 2), (35, y - 4)); s.diode(35, y - 2, "D4", "SMBJ15A", "up", dx=1.6, dy=0, ha="left"); s.gnd(35, y - 4)
    s.box(44, y - 0.5, 10, 5, "S1", ["STOP"], "#fee2e2", RED)
    s.wire((54, y + 2), (74, y + 2), color=RED, lw=2.2); s.dot(60, y + 2, RED); s.text(66, y + 3.4, "VIN_S", 8.5, color=BLUE, weight="bold")
    s.box(74, y - 0.5, 14, 5, "K1", ["RUN contact, 16 A"], "#fee2e2", RED)
    s.wire((88, y + 2), (146, y + 2), color=RED, lw=2.2); s.text(94, y + 3.4, "V12_RUN", 8.5, color=BLUE, weight="bold")

    # control rail
    c = 60
    s.wire((60, y + 2), (60, c), (62.9, c)); s.diode(64, c, "D1", "SS14"); s.wire((65.1, c), (82, c)); s.text(74, c + 1.2, "V12_CTL", 8.5, color=BLUE, weight="bold")
    s.dot(77, c)
    s.box(72, c - 9, 10, 6, "K1 coil", ["275 ohm"], "#fee2e2", RED); s.wire((77, c), (77, c - 3)); s.wire((77, c - 9), (77, c - 13))
    s.wire((82, c), (86, c), (86, c - 11), (77, c - 11)); s.dot(77, c - 11); s.diode(86, c - 6, "D3", "SS14", "up", dx=1.6, dy=0, ha="left")
    s.nmos(77, c - 15, "Q1", "DMN3023L"); s.gnd(77, c - 17)
    s.wire((74, c - 15), (66, c - 15)); s.text(70, c - 13.8, "RUN", 8.5, color=BLUE, weight="bold")
    # start one-shot
    s.wire((12, c), (12, c - 2)); s.tag(12.6, c + 1.2, "V12_CTL", "right")
    s.res(12, c - 4, "R1", v("R1")); s.wire((12, c - 6), (12, c - 9)); s.dot(12, c - 8)
    s.res(12, c - 11, "R2", v("R2")); s.gnd(12, c - 13)
    s.wire((12, c - 8), (24, c - 8)); s.text(20, c - 6.8, "NC", 8)
    s.box(24, c - 13, 10, 7, "S2", ["START", "changeover"], "#dcfce7", GREEN)
    s.wire((29, c - 13), (29, c - 16.6)); s.text(30, c - 14.4, "COM", 8, ha="left"); s.cap(29, c - 17, "C1", "10 uF"); s.wire((29, c - 17.4), (29, c - 19)); s.gnd(29, c - 19)
    s.wire((34, c - 8), (46.9, c - 8)); s.text(36, c - 6.8, "NO", 8); s.dot(41, c - 8)
    s.wire((41, c - 8), (41, c - 11)); s.res(41, c - 13, "R3", v("R3")); s.gnd(41, c - 15)
    s.diode(48, c - 8, "D2", "BAT54C"); s.wire((49.1, c - 8), (54, c - 8), (54, c - 15), (66, c - 15)); s.dot(54, c - 15)
    s.wire((41, c - 22), (46.9, c - 22)); s.tag(41, c - 22, "OK"); s.diode(48, c - 22, "D2", "other half", dy=-1.9)
    s.wire((49.1, c - 22), (54, c - 22), (54, c - 15)); s.dot(60, c - 15)
    s.wire((60, c - 15), (60, c - 17)); s.res(60, c - 19, "R4", v("R4")); s.gnd(60, c - 21)

    # logic rail
    x = 6
    s.tag(11, 24, "V12_RUN"); s.wire((11, 24), (15, 24)); s.box(15, 21, 11, 6, "U1", ["TPS70950", "5 V"], "#e0e7ff"); s.wire((26, 24), (42, 24)); s.text(30, 25.3, "V5", 8.5, color=BLUE, weight="bold")
    s.wire((42, 24), (42, 22)); s.res(42, 20, "R5", v("R5")); s.wire((42, 18), (42, 14)); s.dot(42, 15)
    s.wire((42, 15), (54, 15)); s.tag(54, 15, "OK", "right"); s.cap(42, 13.6, "C4", v("C4"), -1); s.wire((42, 13.2), (42, 12)); s.gnd(42, 12)
    s.text(5, 8.2, "OK is pulled low by any of 24 open-drain outputs: bank window (UA2, UB2) and servo window (U102 to U1002).", 9, ha="left")
    s.text(5, 5.4, "RUN = START pulse or OK. It holds K1 in and enables both banks. When OK falls, outputs go off, so OK stays low.", 9, ha="left")
    s.text(5, 2.6, "A held START gives one pulse only. Not drawn: C2, C3 and small bypass capacitors, listed in bom.csv.", 9, ha="left", color=GREY)

    # one bank, drawn once
    bx = 100
    s.ax.add_patch(Rectangle((94, 10), 53, 60, fc="none", ec=GREY, lw=1, ls="--"))
    s.text(102, 67.6, "Bank A. Bank B is identical, with B in the part names.", 9, ha="left", color=GREY)
    s.wire((bx, y + 2), (bx, 64.5), color=RED, lw=2.2); s.dot(bx, y + 2, RED)
    s.box(bx - 4, 60.5, 8, 4, "FA", ["7.5 A"], "#fef3c7"); s.wire((bx, 60.5), (bx, 58), color=RED, lw=2.2)
    s.box(bx - 4, 50, 15, 8, "UA1", ["Pololu 5673", "6 V module"], "#e0e7ff")
    s.wire((bx + 11, 54), (144, 54), color=RED, lw=2.2); s.text(140, 55.4, "BUSA", 8.5, color=BLUE, weight="bold")
    s.dot(bx + 14, 54, RED); s.wire((bx + 14, 54), (bx + 14, 48)); s.cap(bx + 14, 47.6, "CA2", "100 uF", -1); s.wire((bx + 14, 47.2), (bx + 14, 46)); s.gnd(bx + 14, 46)
    # window
    s.dot(122, 54, RED); s.wire((122, 54), (122, 50)); s.box(116.5, 40, 13, 10, "UA2", ["TPS3700 window", "low < 5.3 V", "high > 6.6 V"], "#dcfce7", GREEN)
    s.wire((129.5, 45), (133, 45)); s.tag(133, 45, "OK", "right"); s.drawn |= {"RA1H", "RA1L", "RA2H", "RA2L"}
    s.text(123, 38.4, "dividers RA1 (124k/10k), RA2 (154k/10k)", 7.5, color=GREY)
    # enable
    s.wire((141, 54), (141, 33)); s.dot(141, 54, RED)
    s.box(135, 26, 11, 7, "QA1", ["BSS84", "P-channel"], "#fae8ff")
    s.wire((135, 29.5), (126, 29.5)); s.dot(131, 29.5); s.wire((131, 29.5), (131, 32.5), ); s.res(131, 34.5, "RA3", "100k", side=-1); s.wire((131, 36.5), (141, 36.5)); s.dot(141, 36.5)
    s.wire((126, 29.5), (126, 26)); s.nmos(126, 24, "QA2", "DMN3023L"); s.gnd(126, 22); s.wire((123, 24), (118, 24)); s.tag(118, 24, "RUN")
    s.wire((141, 26), (141, 22.5)); s.res(141, 20.5, "RA4H", "35.7k", side=-1); s.wire((141, 18.5), (141, 16.5)); s.dot(141, 17.5); s.wire((141, 17.5), (143, 17.5)); s.tag(142.4, 17.5, "ENA", "right")
    s.res(141, 14.5, "RA4L", "10k", side=-1); s.gnd(141, 12.5)
    s.text(97, 14, "ENA rests at 0 V. Only RUN\nplus a good bus lifts it, and\n0 V also clears the eFuse latch.", 8.5, ha="left")
    return s


def channel_sheet(parts):
    v = lambda r: value(parts, r)
    s = Sheet(150, 78, "Sheet 2: one servo channel (channel 1 shown, ten identical)", "Channel 2 uses 201, 202... and channel 10 uses 1001, 1002... All parts here sit on the channel's own piece of board except the servo.")
    y = 60
    s.tag(6, y, "BUSA"); s.wire((6, y), (36, y), color=RED, lw=2.2); s.dot(10, y, RED); s.dot(20, y, RED)
    s.wire((10, y), (10, y - 8.6)); s.cap(10, y - 9, "C101", "1 uF"); s.wire((10, y - 9.4), (10, y - 11)); s.gnd(10, y - 11)
    s.wire((20, y), (20, y - 4)); s.res(20, y - 6, "R101H", v("R101H")); s.wire((20, y - 8), (20, y - 12)); s.dot(20, y - 10); s.wire((20, y - 10), (36, y - 10)); s.text(31, y - 8.9, "OVLO", 8)
    s.res(20, y - 14, "R101L", v("R101L")); s.gnd(20, y - 16)
    s.wire((30, y - 5), (36, y - 5)); s.tag(30.4, y - 5, "ENA")
    s.box(36, y - 17, 20, 21, "U101", ["TPS259474L eFuse", "trips 1.10 to 1.49 A", "after 11 to 32 ms,", "latches off,", "blocks reverse current"], "#dcfce7", GREEN)
    for x, r, name, kind in ((39, "R102", v("R102"), "ILM"), (46, "C102", "22 nF", "ITIMER"), (53, "C103", "3.3 nF", "DVDT")):
        s.text(x - 0.5, y - 18.2, kind, 7.5, ha="right")
        if r[0] == "R":
            s.wire((x, y - 17), (x, y - 20)); s.res(x, y - 22, r, name, side=-1); s.gnd(x, y - 24)
        else:
            s.wire((x, y - 17), (x, y - 21.6)); s.cap(x, y - 22, r, name, 1 if x > 50 else -1); s.wire((x, y - 22.4), (x, y - 24)); s.gnd(x, y - 24)
    s.wire((56, y), (128, y), color=RED, lw=2.2); s.text(60, y + 1.5, "CH1", 8.5, color=BLUE, weight="bold")
    for x, r, name in ((63, "C104", "470 uF"), (71, "D101", "SS14"), (80.5, "R103", v("R103"))):
        s.dot(x, y, RED)
        if r[0] == "C":
            s.wire((x, y), (x, y - 8.6)); s.cap(x, y - 9, r, name); s.wire((x, y - 9.4), (x, y - 12)); s.gnd(x, y - 12)
        elif r[0] == "D":
            s.wire((x, y), (x, y - 12)); s.diode(x, y - 9, r, name, "up", dx=1.5, dy=0, ha="left"); s.gnd(x, y - 12)
        else:
            s.wire((x, y), (x, y - 7)); s.res(x, y - 9, r, name); s.wire((x, y - 11), (x, y - 12)); s.gnd(x, y - 12)
    # monitor
    s.dot(91, y, RED); s.wire((91, y), (91, y - 6)); s.box(85, y - 17, 14, 11, "U102", ["TPS3700 window", "low < 4.8 V", "high > 7.1 V", "powered from V5"], "#dcfce7", GREEN)
    s.wire((92, y - 17), (92, y - 21)); s.tag(92.6, y - 20.4, "OK", "right"); s.text(74, y - 18.6, "dividers R104, R105", 7.5, ha="left", color=GREY)
    s.drawn |= {"R104H", "R104L", "R105H", "R105L"}
    # clamp
    s.dot(108, y, RED); s.wire((108, y), (108, y - 6)); s.box(102, y - 17, 13, 11, "U103", ["TPS3700", "braking clamp", "on above 6.6 V", "off below 6.5 V"], "#ffedd5", AMBER)
    s.text(100.6, y - 18.6, "divider R106,\npull-up R107", 7.5, ha="left", va="top", color=GREY); s.drawn |= {"R106H", "R106L", "R107"}
    s.dot(122, y, RED); s.wire((122, y), (122, y - 4)); s.res(122, y - 6, "R108", "2.2 ohm 5 W"); s.wire((122, y - 8), (122, y - 10.5)); s.nmos(122, y - 12.5, "Q101", "DMN3023L"); s.gnd(122, y - 14.5); s.wire((115, y - 12.5), (119, y - 12.5))
    # output
    s.box(128, y - 2, 7, 4, "F1", ["2 A"], "#fef3c7"); s.wire((135, y), (141, y), (141, 32), color=RED, lw=2.2); s.text(142, 46, "P1", 8.5, color=BLUE, weight="bold", ha="left")
    s.box(121, 18, 26, 14, "J1", ["servo plug", "middle contact = V+", "outer two: prove by meter"], "#fff7ed")
    s.wire((121, 28), (114, 28)); s.res(112, 28, "R109", "100 ohm", vertical=False); s.wire((110, 28), (104, 28)); s.tag(104, 28, "DATA")
    s.wire((121, 21), (114, 21)); s.gnd(114, 21); s.text(117.5, 22.2, "RET", 8.5, color=BLUE, weight="bold")
    for i, line in enumerate((
            "Braking: the eFuse blocks current back to the bus, so U103 switches R108 across the servo rail to burn it.",
            "The motor can return at most 4.8 W (its voltage squared over four times its winding resistance). R108 takes 17 W or more.",
            "The published pin tables disagree on which outer contact is ground. If they are swapped, R109 holds the current to about 60 mA.",
            "U101's PG pin is not used: it also drops during normal braking. PGTH is grounded. U102 watches the real servo voltage instead.",
            "Nothing on this sheet limits finger or tendon force.")):
        s.text(4, 14 - 2.8 * i, line, 9.5, ha="left", color=RED if i == 4 else INK, weight="bold" if i == 4 else "normal")
    return s


def fault_plot(traces, path):
    cases = [("eFuse_only_brownout", "eFuses alone: 12 V returns and servos restart", RED), ("brownout_600ms", "With the run latch: stays off until START", GREEN),
             ("overload", "1.8 A overload on servo 1: whole rack off", GREEN), ("braking", "Hardest braking on servo 1: clamp holds 6.6 V", GREEN)]
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.2), sharey=True)
    for ax, (name, title, color) in zip(axes.flat, cases):
        t = traces[name]
        ax.plot([r[0] for r in t], [r[1] for r in t], color=GREY, lw=1.2, label="12 V supply")
        ax.plot([r[0] for r in t], [r[4] for r in t], color=BLUE, lw=2, label="servo 1 rail")
        ax.plot([r[0] for r in t], [r[6] for r in t], color=AMBER, lw=1.4, ls="--", label="bank B servo rail")
        ax.axhline(7.4, color=RED, lw=0.9, ls=":")
        ax.text(0.01, 7.55, "servo maximum 7.4 V", fontsize=8, color=RED)
        ax.set_title(title, fontsize=10.5, color=color, loc="left", weight="bold")
        ax.set(ylim=(0, 13), xlim=(0, t[-1][0]))
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(alpha=0.25)
    for ax in axes[1]:
        ax.set_xlabel("seconds (fault starts at 0.9 s)")
    for ax in axes[:, 0]:
        ax.set_ylabel("volts")
    axes[0, 0].legend(fontsize=8.5, loc="lower left", bbox_to_anchor=(0, 0.02), frameon=False)
    fig.suptitle("Simulated, not measured", fontsize=11, color=GREY, x=0.99, ha="right")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
