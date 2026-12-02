<div align="center">

# EEZYbotARM Mk2 — Colour-Sorting Robot Arm

**MuJoCo simulation and ESP32 firmware for a 3-DOF EEZYbotARM Mk2 that sorts bottle caps by colour,
sharing one parameter set, one kinematics model and one double-S trajectory generator.**

![Python](https://img.shields.io/badge/Python-3.8-3776AB?logo=python&logoColor=white)
![MuJoCo](https://img.shields.io/badge/MuJoCo-3.2.3-1f6feb)
![Ruckig](https://img.shields.io/badge/Ruckig-0.12.2-6e7781)
![PlatformIO](https://img.shields.io/badge/PlatformIO-espressif32-f5822a?logo=platformio&logoColor=white)
![ESP32](https://img.shields.io/badge/ESP32-DevKitC--32D-e7352c?logo=espressif&logoColor=white)

<p align="center">
  <a href="https://youtu.be/EzIfi_X_p9Y" target="_blank">
    <img src="https://img.youtube.com/vi/EzIfi_X_p9Y/maxresdefault.jpg" alt="Video Demo" width="80%" />
  </a>
</p>

<p align="center">
  <a href="https://youtu.be/kBk7JNnpAJI" target="_blank">
    <img src="https://img.youtube.com/vi/kBk7JNnpAJI/hqdefault.jpg" alt="Video Demo 2" width="60%" />
  </a>
</p>

</div>

Course project for CE212 (Automatic Control): forward/inverse kinematics of an articulated 3-DOF arm and smooth
pick-and-place trajectories, developed first in simulation and then ported to C++ on the ESP32. The arm reads a cap's
colour on a GY-33 (TCS34725) station, delivers green, red and white caps to a 3-compartment bin, and sends unknown
objects to a reject zone.

> [!NOTE]
> The results table below comes from simulation. Several parameters in `simulation/params.py` are tagged `[GIA-DINH]`
> (assumed); measured ones are tagged `[DO-THAT]`. Details: [calibration-and-limitations.md](simulation/assets/docs/calibration-and-limitations.md).

## Repository layout

| Folder | Content | Toolchain | Guide |
|---|---|---|---|
| [`simulation/`](simulation) | MuJoCo model with closed parallelogram loops and the real gripper, closed-form FK/IK, pen-drawing benchmark (M0 vs M2), full sorting cycle | Python 3.8 | [simulation/README.md](simulation/README.md) |
| [`firmware/`](firmware) | PlatformIO project: arm motion task (20 ms), colour classifier, sorting sequencer, servo and colour calibration tools, PC parity tests | C++ / Arduino-ESP32 | [firmware/README.md](firmware/README.md) |

```
eezybot_mk2_sim/
├── simulation/
│   ├── params.py              # single source of geometry, joint limits, servo map, trajectory limits, sorting points
│   ├── mk2_kinematics.py      # closed-form FK/IK and servo mapping (reference for the firmware)
│   ├── trajectories.py        # M0 linear and M2 double-S (Ruckig) trajectories
│   ├── run_sim.py, run_sort.py
│   ├── tools/export_arm_config.py   # params.py -> firmware/include/arm_config.h
│   ├── model/  data/color/  results/  assets/docs/
└── firmware/
    ├── platformio.ini         # envs robot (default), robot_dry, servo_center, calib, servo_test
    ├── include/arm_config.h   # GENERATED from simulation/params.py, do not edit
    ├── lib/                   # Kinematics, Trajectory (DoubleS1D), Motion, ServoPwm, GY33, ColorClassifier
    ├── src/  tools/  docs/  data/color/  reports/color/
```

## How the two parts stay consistent

```mermaid
flowchart LR
  P["simulation/params.py"] -->|tools/export_arm_config.py| H["firmware/include/arm_config.h"]
  H --> FW["firmware/lib: Kinematics, DoubleS1D, ArmMotion"]
  C["firmware/data/color/<br/>model.json, test.csv"] -->|copied| S["simulation/color_sim.py"]
  FW -.->|PC parity tests| R["simulation: mk2_kinematics.py,<br/>Ruckig, results/sort/log.csv"]
```

| Firmware test (run from `firmware/`) | Compared against | Pass criterion |
|---|---|---|
| `tools/kinematics/test_kinematics_parity.py` | `mk2_kinematics.py` on about 180 000 FK, Jacobian, servo-map and IK commands | `0 khac biet` (no difference) |
| `tools/trajectory/test_doubles_parity.py` | Ruckig on 2029 cases | `0 khac biet` and exit code 0 |
| `tools/motion/test_motion_parity.py` | `simulation/results/sort/log.csv`, tick by tick (20 ms) | Same ticks and phases, angles within 0.005° |

The tests locate the simulation at `../simulation` by default and accept `--sim <path>`.
`python tools/export_arm_config.py --check` (run from `simulation/`) reports whether the header matches `params.py`.

## Hardware

| Item | Part |
|---|---|
| Controller | ESP32-DevKitC-32D (ESP32-WROOM-32D), PlatformIO `board = esp32dev` |
| Actuators | 3 × MG996R (base, shoulder, elbow), 1 × SG90 (gripper) |
| Colour sensor | GY-33 (TCS34725) in MCU_IIC mode, I²C address 0x5A |
| Mechanics | EEZYbotARM Mk2 STL ([Thingiverse thing:1454048](https://www.thingiverse.com/thing:1454048)) with a custom gripper |

Pin assignment: [firmware/README.md § Đấu dây](firmware/README.md#đấu-dây) and `firmware/include/board_pins.h`.

## Results (simulation)

**Drawing benchmark** — star + circle, R = 20 mm, T = 3.60 s for both methods, metrics on the ink trace (mm):

| Method | Mean overshoot | Mean vertex error | Roundness | Max straightness error | Ink coverage |
|---|---|---|---|---|---|
| M0 — linear, constant speed | −0.81 | 0.85 | 1.02 | 1.19 | 100 % |
| M2 — double-S (Ruckig) | −0.44 | 0.50 | 0.55 | 1.17 | 100 % |

> Negative overshoot means the stroke cuts the corner. Definitions: [methods.md](simulation/assets/docs/methods.md#4-drawing-metrics).

<img src="simulation/assets/simulation_results/pen_trace.png" width="720" alt="Ink trace of M0 and M2 versus the ideal figure">

**Colour sorting** — 9 caps (3 red, 3 green, 3 white), seed 0:

| Metric | Value |
|---|---|
| Caps delivered to the correct compartment | 9 / 9 (also 9 / 9 for seeds 1–3; 11 / 11 with 2 foreign objects) |
| Classifier on the firmware test set | 100 / 100 (calibration 2026-11-30) |
| Cycle time (cap placed → arm back home) | mean 8.77 s (min 8.62, max 8.88), including about 2.3 s for the 3-reading confirmation |

> The simulated sensor replays real readings from `data/color/test.csv`; TCS34725 optics are not simulated.
> Details: [sorting-task.md](simulation/assets/docs/sorting-task.md).

## Requirements

| Part | Requirement |
|---|---|
| Simulation | Ubuntu 20.04 x86_64, Python 3.8, packages pinned in `simulation/requirements.txt` |
| Firmware | PlatformIO (`espressif32`, Arduino framework); `g++` for the PC parity tests |
| Firmware tools | `pip3 install -r firmware/tools/colorcal/requirements.txt` (pyserial) |

> [!WARNING]
> The simulation pins are the last releases with Python 3.8 wheels (mujoco 3.2.4 requires Python ≥ 3.9), so do not
> upgrade them individually. `platformio.ini` sets `upload_port = /dev/ttyUSB0`; change it if the board enumerates elsewhere.

## Quick start

```bash
git clone https://github.com/NithanNguyen/eezybot_mk2_sim.git && cd eezybot_mk2_sim
python3 -m venv ~/venvs/mk2 && source ~/venvs/mk2/bin/activate && pip install -r simulation/requirements.txt
cd simulation && python run_sort.py --view --foreign 2            # simulated sorting cycle
cd ../firmware && pio run -e robot_dry -t upload                  # firmware without servo output
```

Open `firmware/` (not the repository root) as the PlatformIO project in VS Code. Before the first powered run
(`pio run -e robot -t upload`), follow the calibration and first-run guides listed below.

## Documentation

| Topic | Document |
|---|---|
| Install, STL download, model rebuild | [installation.md](simulation/assets/docs/installation.md) |
| Viewer, kinematics check, drawing experiment | [simulation-guide.md](simulation/assets/docs/simulation-guide.md) |
| Model construction, kinematics, trajectories, metrics, ESP32 porting | [methods.md](simulation/assets/docs/methods.md) |
| Sorting scene, cycle and results | [sorting-task.md](simulation/assets/docs/sorting-task.md) |
| Servo calibration (VI) | [hieu_chuan_servo.md](firmware/docs/hieu_chuan_servo.md), [hieu_chuan_lai.md](firmware/docs/hieu_chuan_lai.md) |
| First powered run, `AUTO BOOT` (VI) | [chay_lan_dau.md](firmware/docs/chay_lan_dau.md) |
| Colour calibration report | [report.md](firmware/reports/color/report.md) |
| Troubleshooting, references | [troubleshooting.md](simulation/assets/docs/troubleshooting.md), [references.md](simulation/assets/docs/references.md) |

## Credits and license

- Arm STL: daGHIZmo, *EEZYbotARM Mk2*, [Thingiverse thing:1454048](https://www.thingiverse.com/thing:1454048), licensed **CC BY-NC**; the meshes in `simulation/model/meshes/EBAmk2_*` are derived from these files.
- Simulation: [MuJoCo](https://mujoco.readthedocs.io); time-optimal trajectories: [Ruckig](https://github.com/pantor/ruckig) (Berscheid & Kröger, RSS 2021).
- Colour features: T. Gevers, A. Smeulders, *Color-based object recognition*, Pattern Recognition 32 (1999).
- The firmware was developed in the separate repository `eezybot_mk2_robot` and merged here with its full commit history.

No license file is provided for the code in this repository yet.

Author: [Nithan Nguyen](https://github.com/NithanNguyen)
