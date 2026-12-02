"""Kiem thu AUTO BOOT cua src/robot/sorter.cpp tren PC (khong can ESP32). Can g++.
    python3 tools/sorter/test_autoboot.py
Stub: tools/sorter/stub (Preferences trong bo nho, ColorClassifier gia), tools/motion/stub (Arduino)."""
import subprocess, sys, tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory() as td:
    decl = Path(td) / "millis_decl.h"
    decl.write_text("#include <cstdint>\nuint32_t millis();\n")
    exe = Path(td) / "host_sorter_test"
    subprocess.check_call(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                           "-I", str(ROOT / "tools/sorter/stub"), "-I", str(ROOT / "tools/motion/stub"),
                           "-I", str(ROOT / "lib/ColorClassifier"), "-I", str(ROOT / "src/robot"),
                           "-include", str(decl), str(ROOT / "src/robot/sorter.cpp"),
                           str(ROOT / "tools/sorter/host_sorter_test.cpp"), "-o", str(exe)])
    sys.exit(subprocess.run([str(exe)]).returncode)
