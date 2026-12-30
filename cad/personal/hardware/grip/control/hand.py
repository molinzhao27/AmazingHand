"""Operator terminal for the hand controller. Python 3 standard library only, except --port, which needs pyserial.

python3 hand.py                 # desktop simulator (./build.sh host first). Moves nothing
python3 hand.py --port NAME     # a board you name yourself. Never scans for ports

Commands:  arm | sim 5500 5500 (dry run only: stands in for pressing START) | enable index_flex slack
           move index_flex 1520 | move index_flex rest | disarm | reset | status | quit
An empty line, Ctrl-C or closing the terminal is an emergency stop. It cuts servo power and can drop a held object.
Every number is a commanded pulse in microseconds. The servos report nothing back.
"""

import argparse
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SIM = HERE / ".build/sim"
VERBS = {"arm", "sim", "enable", "move", "disarm", "reset", "hb"}


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c << 1 ^ 0x07) & 0xFF if c & 0x80 else c << 1
    return c


def frame(text):
    return f"{text}*{crc8(text.encode()):02X}\n".encode()


def unframe(raw):
    """Text of a good line, or None. The chip's own boot messages have no checksum and are skipped."""
    text, star, tail = raw.strip().rpartition(b"*")
    if not star or tail != b"%02X" % crc8(text):
        return None
    return text.decode("ascii", "replace")


class Process:
    """A program that speaks the hand protocol on stdin and stdout."""

    def __init__(self, args):
        self.p = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self.readline = self.p.stdout.readline

    def write(self, data):
        self.p.stdin.write(data)
        self.p.stdin.flush()

    def close(self):
        self.p.kill()
        self.p.wait()


def serial_port(name):
    import serial  # pip install pyserial

    s = serial.Serial(None, 115200, timeout=None)
    s.port = name
    s.dtr = s.rts = False  # a reset on opening is harmless: the controller boots with the power off
    s.open()
    return s


class Hand:
    def __init__(self, link, on_change=lambda s: None):
        self.link, self.on_change = link, on_change
        self.state, self.replies = {}, {}
        self.seq, self.session = 0, None
        self.beating = self.open = True
        self.lock = threading.Lock()
        self.news = threading.Condition()
        for job in (self._read, self._beat):
            threading.Thread(target=job, daemon=True).start()

    def _read(self):
        try:
            while raw := self.link.readline():
                self._line(unframe(raw))
        except (OSError, ValueError):
            pass
        with self.news:
            self.open = False
            self.news.notify_all()

    def _line(self, text):
        if not text:
            return
        kind, *w = text.split(" ")
        with self.news:
            if kind == "A":
                self.replies[int(w[0])] = " ".join(w[1:])
            elif kind == "S":
                new = dict(p.split("=") for p in w[3:]) | {"session": int(w[0]), "state": w[1], "fault": w[2]}
                changed = (new["state"], new["fault"]) != (self.state.get("state"), self.state.get("fault"))
                self.state = new
                if changed:
                    self.on_change(new)
            self.news.notify_all()

    def _beat(self):
        while self.open:
            if self.beating and self.state:
                try:
                    self._send("hb")
                except (OSError, ValueError):
                    return
            time.sleep(0.1)

    def _send(self, cmd):
        with self.lock:
            if self.session != self.state["session"]:
                self.session, self.seq = self.state["session"], 0
                self.replies.clear()
            self.seq += 1
            self.link.write(frame(f"{self.session} {self.seq} {cmd}"))
            return self.seq

    def wait(self, test, seconds):
        with self.news:
            return self.news.wait_for(lambda: test() or not self.open, seconds) and self.open

    def ask(self, cmd, seconds=1.0):
        """Send once. Never retried: a late answer must not become a second movement."""
        if not self.state:
            return "no status yet"
        seq = self._send(cmd)
        return self.replies.get(seq) if self.wait(lambda: seq in self.replies, seconds) else "no answer"

    def stop(self):
        self.link.write(b"!")


def show(s):
    print(f"  [{s['state']}{'' if s['fault'] == 'NONE' else ' ' + s['fault']}] {s['MODE']} permit {s['PERMIT']}"
          f"  A {int(s['A']) / 1000:.2f} V  B {int(s['B']) / 1000:.2f} V")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port of the board. Leave out for the simulator")
    a = ap.parse_args()
    if not a.port and not SIM.exists():
        sys.exit("Run ./build.sh host first.")
    hand = Hand(serial_port(a.port) if a.port else Process([str(SIM)]), show)
    print(__doc__.split("\n\n")[2])
    try:
        if not hand.wait(lambda: hand.state, 5):
            sys.exit("No valid status from the controller.")
        while hand.open:
            cmd = " ".join(input("hand> ").split())
            if cmd == "quit":
                break
            if not cmd:
                hand.stop()
                print("  stopped")
            elif cmd == "status":
                show(hand.state)
                print("  pulse us   ", hand.state["US"], "\n  hold left s", hand.state["HOLD_LEFT_S"])
            elif cmd.split()[0] in VERBS:
                print(" ", hand.ask(cmd))
            else:
                print("  unknown. Nothing sent.")
    except (EOFError, KeyboardInterrupt):
        print("\n  stopped")
    finally:
        if hand.open:
            hand.stop()
            time.sleep(0.1)
        hand.link.close()


if __name__ == "__main__":
    main()
