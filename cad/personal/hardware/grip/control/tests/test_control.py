"""Wiring, calibration-table, simulator and emulator checks. Never opens a serial port.

python3 tests/test_control.py -v                run everything
python3 tests/test_control.py -v Table Plan Simulator    one part. build.sh runs the parts side by side
HAND_LONG=1 adds the 90 s wait for a full accepted move through the text link.
"""

import csv
import json
import os
import re
import shutil
import subprocess
import sys
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import hand  # noqa: E402
import plan  # noqa: E402

MAIN = HERE / "firmware/main"
POWER = HERE.parent / "power"
BUILD = HERE / ".build"
TOOLS = HERE / ".tools"


def one(pattern):
    found = sorted(TOOLS.glob(pattern))
    return found[-1] if found else None


QEMU = one("espressif/tools/qemu-xtensa/*/qemu/bin/qemu-system-xtensa")
NM = one("espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin/xtensa-esp32-elf-nm")
IDF_PYTHON = one("espressif/python_env/*/bin/python")
needs_idf = unittest.skipUnless(QEMU and NM and IDF_PYTHON, "SKIPPED: run ./build.sh setup")
# Blank chip fuses at revision 3, as in ESP-IDF v5.5.7 tools/idf_py_actions/qemu_ext.py
EFUSE = bytes(13) + b"\x80" + bytes(8) + b"\x10" + bytes(101)


def build(src, out, bench, target="build"):
    r = subprocess.run([str(HERE / "build.sh"), "idf", str(src), str(out), str(bench), target],
                       capture_output=True, text=True, timeout=600)
    log = r.stdout + r.stderr
    errors = [x for x in log.splitlines() if "error:" in x]
    return r.returncode, "\n".join(errors or [log[-2000:]])


def symbols(out):
    return subprocess.run([str(NM), "-C", str(out / "hand.elf")], capture_output=True, text=True, check=True, timeout=60).stdout


class Emulator(hand.Process):
    def __init__(self, out, watchdog=False):
        flash, fuse = out / "qemu_flash.bin", out / "qemu_efuse.bin"
        subprocess.run([str(IDF_PYTHON), "-m", "esptool", "--chip=esp32", "merge_bin", f"--output={flash}",
                        "--fill-flash-size=4MB", "@flash_args"], cwd=out, check=True, capture_output=True, timeout=60)
        fuse.write_bytes(EFUSE)
        args = [str(QEMU), "-M", "esp32", "-m", "4M", "-display", "none", "-monitor", "none", "-serial", "stdio",
                "-nic", "none", "-drive", f"file={flash},if=mtd,format=raw",
                "-drive", f"file={fuse},if=none,format=raw,id=efuse",
                "-global", "driver=nvram.esp32.efuse,property=drive,value=efuse"]
        if not watchdog:
            args += ["-global", "driver=timer.esp32.timg,property=wdt_disable,value=true"]
        super().__init__(args)


class Table(unittest.TestCase):
    def test_pins_and_banks_match_the_power_design(self):
        rows = {r["signal"]: r for r in csv.DictReader((POWER / "pins.csv").read_text(encoding="utf-8").splitlines())}
        text = (MAIN / "channels.h").read_text(encoding="utf-8")
        found = re.findall(r'\{"(\w+)", (\d+), ([01]), Role::(\w+)\}', text)
        self.assertEqual(len(found), 10)
        for name, gpio, bank, role in found:
            self.assertEqual((gpio, "AB"[int(bank)]), (rows[name]["gpio"], rows[name]["bank"]), name)
            want = "Thumb" if name.startswith("thumb") else "Spread" if name.endswith("_side") else "Flex"
            self.assertEqual(role, want, name)
        aux = dict(re.findall(r"PIN_(\w+) = (\d+)", text))
        self.assertEqual(aux, {k: rows[k]["gpio"] for k in aux})
        self.assertEqual(len(aux), 5)

    def test_numbers_match_the_power_design(self):
        d = json.loads((POWER / "design.json").read_text(encoding="utf-8"))
        text = (MAIN / "controller.h").read_text(encoding="utf-8")
        self.assertIn(f"RAIL_LOW_MV = {d['sense']['trip_low_v'] * 1000:.0f}, RAIL_HIGH_MV = {d['sense']['trip_high_v'] * 1000:.0f}", text)
        ratio = (d["sense"]["top_ohm"] + d["sense"]["bottom_ohm"]) / d["sense"]["bottom_ohm"]
        board = (MAIN / "main.cpp").read_text(encoding="utf-8")
        self.assertIn("mv * 43 / 10", board)
        self.assertEqual(ratio, 4.3)
        self.assertIn("freq_hz = 50", board)
        self.assertEqual((d["pwm"]["hz"], d["pwm"]["bits"]), (50, 14))

    def test_shipped_calibration_is_empty(self):
        text = (MAIN / "calibration.h").read_text(encoding="utf-8")
        table = text[text.index("LIMITS[N] = {"):text.index("};", text.index("LIMITS[N] = {"))]
        self.assertEqual(re.findall(r"/\* (\w+) +\*/ (\w+),", table),
                         [(n, "UNSET") for n in re.findall(r'\{"(\w+)"', (MAIN / "channels.h").read_text(encoding="utf-8"))])


class Plan(unittest.TestCase):
    """The project's fist on the real controller.cpp, with a made-up clock."""

    def test_fist_at_rehearsal_speed_is_refused_before_the_cutoff(self):
        moves = plan.fist()
        self.assertEqual((len(moves) - 1, moves.count("hold")), (14, 1))
        self.assertIn("1600, 200, true", (MAIN / "rehearsal.h").read_text(encoding="utf-8"))  # the 200 us/s below
        fits, words = plan.check(moves, 200, 0)
        self.assertFalse(fits)
        self.assertRegex(words, r"even with no hold\. Move \d+ refused, then opens with power on")

    def test_a_faster_script_fits_with_a_limited_hold(self):
        fits, words = plan.check(plan.fist(), 1000, 0)
        self.assertTrue(fits, words)
        self.assertTrue(0 < float(re.search(r"longest hold ([\d.]+)", words)[1]) < 30)

    def test_command_line_says_so_and_fails(self):
        r = subprocess.run([sys.executable, str(HERE / "plan.py"), "--speed", "200", "--gap", "0"],
                           capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 1, r.stderr)
        self.assertIn("DOES NOT FIT, even with no hold", r.stdout)


class Link:
    """The same session against the desktop simulator and against the real firmware image in the emulator."""

    def start(self):
        raise NotImplementedError

    def setUp(self):
        self.h = hand.Hand(self.start())
        self.addCleanup(self.h.link.close)
        self.reach("DISARMED", 30)

    def reach(self, state, seconds=5.0, fault="NONE"):
        ok = self.h.wait(lambda: (self.h.state.get("state"), self.h.state.get("fault")) == (state, fault), seconds)
        self.assertTrue(ok, f"wanted {state} {fault}, have {self.h.state}")

    def ready(self):
        self.assertEqual(self.h.ask("arm"), "ok")
        self.reach("WAIT_START")
        self.assertEqual(self.h.ask("sim 5500 5500"), "ok")
        self.reach("READY")

    def pulses(self):
        return [int(v) for v in self.h.state["US"].split(",")]

    def test_session(self):
        h = self.h
        self.assertEqual((h.state["MODE"], h.state["PERMIT"]), ("DRY", "0"))
        self.assertEqual(h.ask("enable index_flex slack"), "no not-ready")
        self.assertEqual(h.ask("sim 5500 5500"), "no wrong-state")
        self.ready()
        self.assertEqual(h.ask("enable index_side unlocked"), "no spread-lock")
        self.assertEqual(h.ask("enable index_flex slack"), "ok")
        self.assertEqual(h.ask("enable middle_flex slack"), "no busy")
        self.assertTrue(h.wait(lambda: self.pulses() == [1500] + [0] * 9 and h.state["IDLE"] == "11", 4), h.state)
        self.assertEqual(h.ask("move index_flex 1550"), "no cooling")  # no 90 s since reset
        old = h.state["session"]
        h.stop()
        self.reach("FAULT", fault="EMERGENCY")
        self.assertEqual((h.state["PERMIT"], sum(self.pulses())), ("0", 0))
        self.assertNotEqual(h.state["session"], old)
        self.assertEqual(h.ask("arm"), "no wrong-state")
        self.assertEqual(h.ask("reset"), "ok")
        self.reach("DISARMED")
        self.ready()
        self.assertEqual(sum(self.pulses()), 0)
        self.assertEqual(h.ask("sim 5500 0"), "ok")
        self.reach("FAULT", fault="RAIL_LOW")
        h.ask("reset")
        self.reach("DISARMED")
        self.ready()
        h.beating = False
        self.reach("FAULT", fault="HOST_QUIET")

    @unittest.skipUnless(os.environ.get("HAND_LONG"), "set HAND_LONG=1 for the 90 s version")
    def test_accepted_move(self):
        h = self.h
        time.sleep(88)
        self.ready()
        self.assertEqual(h.ask("enable index_flex slack"), "ok")
        self.assertTrue(h.wait(lambda: h.state["IDLE"] == "11" and self.pulses()[0], 4), h.state)
        self.assertEqual(h.ask("enable middle_flex slack"), "ok")
        self.assertTrue(h.wait(lambda: h.state["IDLE"] == "11" and self.pulses()[1], 4), h.state)
        self.assertEqual(h.ask("move index_flex 1550"), "ok")
        self.assertEqual(h.ask("move middle_flex 1550"), "no busy")
        self.assertTrue(h.wait(lambda: self.pulses() == [1550, 1500] + [0] * 8, 3), h.state)
        self.assertTrue(h.wait(lambda: h.state["IDLE"] == "11", 3), h.state)
        self.assertEqual(h.ask("move middle_flex 1550"), "ok")
        self.assertTrue(h.wait(lambda: self.pulses() == [1550] * 2 + [0] * 8, 3), h.state)


class Simulator(Link, unittest.TestCase):
    def start(self):
        return hand.Process([str(BUILD / "sim")])


@needs_idf
class Firmware(Link, unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        code, log = build(HERE / "firmware", BUILD / "dry", 0)
        if code:
            raise AssertionError(log)

    def start(self):
        return Emulator(BUILD / "dry")

    def test_dry_build_has_no_output_code(self):
        names = symbols(BUILD / "dry")
        live = re.findall(r"\b(?:ledc_|adc_oneshot_|esp_wifi_init|esp_bt_controller)\w*", names)
        self.assertEqual(live, [])
        self.assertTrue("gpio_set_level" in names and "REHEARSAL" in names)


@needs_idf
class Variants(unittest.TestCase):
    """Bench and broken builds, from a scratch copy. Compiled or emulated only. The numbers in them are made up."""

    def test_variants(self):
        src, out = BUILD / "variant-src", BUILD / "variant"
        shutil.rmtree(src, ignore_errors=True)
        shutil.copytree(HERE / "firmware", src)
        table, board = src / "main/calibration.h", src / "main/main.cpp"
        empty, normal = table.read_text(encoding="utf-8"), board.read_text(encoding="utf-8")

        with self.subTest("one filled row compiles for the bench"):
            table.write_text(empty.replace("/* index_flex  */ UNSET", "{1400, 1500, 1600, 200, true, false}"), encoding="utf-8")
            code, log = build(src, out, 1)
            self.assertEqual(code, 0, log)
            names = symbols(out)
            for want in ("ledc_channel_config", "ledc_update_duty", "adc_oneshot_read", "LIMITS"):
                self.assertTrue(want in names, want)
            self.assertFalse("REHEARSAL" in names)
        with self.subTest("bench image on a blank emulated chip: no ADC calibration, so no permit"):
            h = hand.Hand(Emulator(out))
            try:
                self.assertTrue(h.wait(lambda: h.state.get("fault") == "HARDWARE", 30), h.state)
                self.assertEqual((h.state["MODE"], h.state["PERMIT"]), ("BENCH", "0"))
            finally:
                h.link.close()
        for label, row in {
            "empty table": "UNSET",
            "row not checked": "{1400, 1500, 1600, 200, false, false}",
            "lock flag on a flex row": "{1400, 1500, 1600, 200, true, true}",
        }.items():
            with self.subTest("bench build refused: " + label):
                table.write_text(empty.replace("/* index_flex  */ UNSET", "/* index_flex  */ " + row), encoding="utf-8")
                code, log = build(src, out, 1, "__idf_main")
                self.assertNotEqual(code, 0)
                self.assertIn("calibration.h needs at least one checked row", log)
        with self.subTest("a stuck loop restarts the chip and stays latched off"):
            table.write_text(empty, encoding="utf-8")
            stuck = "if (clean && now_ms() > 3000) for (;;) {}\n    Inputs in = {};"
            self.assertEqual(normal.count("Inputs in = {};"), 1)
            board.write_text(normal.replace("Inputs in = {};", stuck), encoding="utf-8")
            code, log = build(src, out, 0)
            self.assertEqual(code, 0, log)
            h = hand.Hand(Emulator(out, watchdog=True))
            try:
                self.assertTrue(h.wait(lambda: h.state.get("state") == "DISARMED", 30), h.state)
                self.assertTrue(h.wait(lambda: h.state.get("fault") == "BAD_RESET", 30), h.state)
                self.assertEqual(h.state["PERMIT"], "0")
            finally:
                h.link.close()


if __name__ == "__main__":
    unittest.main()
