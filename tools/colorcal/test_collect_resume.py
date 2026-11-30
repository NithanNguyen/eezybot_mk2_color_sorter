#!/usr/bin/env python3
"""Kiem thu thu tiep mau con thieu va tu khoi phuc khi mat phan hoi (thiet bi mo phong, khong can ESP32).
    python3 tools/colorcal/test_collect_resume.py
"""
import builtins
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import colorcal as cc  # noqa: E402

LABELS = ["green", "red", "white", "empty"]


class Faulty(cc.SimSerial):
    """faults: moi phan tu ap cho mot lenh MEAS: 'mute' | 'reboot' | 'io' | 'garbled' | None."""
    faults = []

    def write(self, data):
        f = self.faults.pop(0) if data.startswith(b"MEAS") and self.faults else None
        if f == "io":
            raise OSError("device disconnected")
        if f == "mute":
            return
        if f == "reboot":                       # mat lenh, LED ve muc cua model cu
            self.led = 7
            self.out += ["rst:0x1 (POWERON_RESET),boot:0x13", "# READY robot-0.4 sensor=1 model=nvs"]
            return
        if f == "garbled":
            self.out.append("MEAS,12.0,??")
            return
        super().write(data)


def count(ws, name="train"):
    rows = cc.read_rows(ws / "data" / "color" / (name + ".csv"))
    return {l: sum(r["label"] == l for r in rows) for l in LABELS}


def run(ws, argv, faults=(), quit_at=None):
    Faulty.faults = list(faults)
    if quit_at is None:
        return cc.main(["--sim", "--yes", "--ws", str(ws)] + argv)
    real = builtins.input

    def fake(prompt=""):
        return "q" if quit_at in prompt else ""
    builtins.input = fake
    try:
        return cc.main(["--sim", "--ws", str(ws)] + argv)
    finally:
        builtins.input = real


def main():
    cc.SimSerial = Faulty
    with tempfile.TemporaryDirectory() as td:
        ws = Path(td)
        # 1. dung giua chung o mau trang thu 7 (giong su co thuc te)
        run(ws, ["wizard"], quit_at="[white 7/30]")
        assert count(ws) == {"green": 30, "red": 30, "white": 6, "empty": 0}, count(ws)
        before = (ws / "data/color/train.csv").read_text()
        # 2. chay lai: chi thu phan thieu, giu nguyen du lieu cu, qua cac loi tam thoi
        run(ws, ["wizard"], faults=[None, "mute", None, "reboot", None, "io", None, "garbled"])
        assert count(ws) == {l: 30 for l in LABELS}, count(ws)
        assert (ws / "data/color/train.csv").read_text().startswith(before)
        assert {r["led"] for r in cc.read_rows(ws / "data/color/train.csv")} == {cc.LED_DEFAULT}
        assert (ws / "reports/color/eval_test.json").exists()
        # 3. chay lai khi da du: khong them mau
        full = (ws / "data/color/train.csv").read_text()
        run(ws, ["collect", "--set", "train", "--n", "30"])
        assert (ws / "data/color/train.csv").read_text() == full
        # 4. loi lien tuc o che do tu dong: thoat, du lieu da ghi van con
        try:
            run(ws, ["collect", "--set", "x", "--n", "5", "--labels", "red"], faults=[None, None] + ["mute"] * 50)
            raise AssertionError("phai thoat")
        except SystemExit:
            pass
        assert count(ws, "x")["red"] == 2
    print("TEST COLLECT RESUME: DAT")


if __name__ == "__main__":
    main()
