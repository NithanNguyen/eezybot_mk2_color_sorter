# Bottle-cap colour-sorting task (`run_sort.py`)

The pick-and-place task of the project runs on `model/mk2_sort.xml`. This model is built together with the other two
by `build_model.py` + `sort_scene.py` ([installation.md §4](installation.md#4-build-the-model-from-stl)).

## Contents

- [1. Objects](#1-objects)
- [2. Layout](#2-layout)
- [3. Cycle (per cap)](#3-cycle-per-cap)
- [4. Running and checking](#4-running-and-checking)
- [5. Output files](#5-output-files)
- [6. Task-specific limitations](#6-task-specific-limitations)

---

## 1. Objects

Dimensions are the project owner's requirements (2026-10-23; rack raised to 65 mm on 2026-11-30) unless noted otherwise.

| Object | MuJoCo model |
|---|---|
| Sensor station rack | Top plate 60 × 60 × 3 mm with a central Ø23 hole, top face at z = 65 mm (`SHELF_HEIGHT`). Four regular hexagonal standoffs (5 mm across corners), 62 mm tall, flush with the four corners. The plate is assembled from 16 convex pieces around the hole. The real plate is cardboard since 2026-11-30 (acrylic before); its material only matters for the sensor, which is not simulated, but its real thickness sets `SHELF_HEIGHT` |
| GY-33 module | Box 25 × 25 × 12 mm, centred under the hole, top face touching the underside of the top plate (z = 62 mm). Mount not modelled |
| Bottle caps | 3 green + 3 red + 3 white. Hollow cylinder Ø30 × 13 mm, 1 mm wall, 2.5 g, placed **upside down**. Plus 2 blue "foreign objects", used only with `--foreign` |
| Target bin | One block with 3 compartments, 3 mm walls and floor. Outside 177 × 66 × 50 mm, each compartment 55 × 60 mm inside. Dimensions chosen by the simulation `[CHON]` |
| Reject area | Flat 80 × 80 mm area drawn on the table `[CHON]` |
| Gripper | Adds **colliding pads** along the clamping faces of both fingers, following the three thickness layers of the finger (`sort_scene.finger_pads`). Other arm and gripper parts still have no collision geometry |

## 2. Layout

Frame: origin on the base rotation axis at table level, x forward, y left, z up. The rack faces the arm, the reject area is on the left, the bin on the right.
Values tagged `[TINH]` are recomputed by `python tools/check_sort_layout.py`.

| Object | Position | Rationale |
|---|---|---|
| Rack | Centre (279; 0) | Gripping needs the "cap" point (cap centre) at z = 81 mm. At this height the arm reaches radii 276…346.5 mm, so 279 is 3 mm inside the inner edge (`check_sort_layout.py` [3]); the grip pose has 0.79° margin to the nearest servo command limit ([4]) |
| 3-compartment bin | Long axis radial, at −30°, centre r = 266 mm. Compartment 3 (white) r = 208, compartment 2 (green) r = 266, compartment 1 (red, farthest) r = 324 | Release at z = 116 mm; the reach band at this height is 193…353 mm. Radial placement means the base turns to a single angle (limit ±45°) |
| Reject area | Centre r = 310 mm, at +30° → (268.5; 155.0) | Release at z = 66 mm; reach band 292.5…335 mm (r = 285 before 2026-11-30 left the band) |

**Why the rack is 65 mm high and the grip point is at z = 81 mm.**
- The servo recalibration of 2026-11-30 measured the mechanical stops of the real arm: shoulder J2 = 2030 µs and elbow J3 = 830 µs, i.e. θ₂ ≥ 28.2° and φ ≥ −57.1° (`THETA2_LIM`, `PHI_LIM`, `[DO-THAT]`). The elbow command bound `CTRL_ELBOW_DEG` = −55.3° (J3 = 850 µs) keeps 20 µs from that stop.
- With these bounds the arm can no longer lower the cap point to the old 43 mm rack (the old bound −62.5° came from the STL collision check only), so the rack was raised to 65 mm and `CAP_GRASP_Z` = `SHELF_HEIGHT` + 16 = 81 mm.
- An upside-down cap on the rack occupies z = 65…78 mm. The finger is 15 mm thick and the "cap" point is at mid-thickness, so the lower finger pad (3.3 mm thick) spans z = 73.5…76.8 mm, fully on the cap body, and the lower finger edge is 8.5 mm above the rack in the commanded pose (`check_sort_layout.py` [2]).
- If the real rack top is not at 65 mm (for example because the cardboard is not 3 mm thick), change `SHELF_THICKNESS` or `SHELF_LEG_HEIGHT`, run `python tools/check_sort_layout.py`, rebuild the model and re-export `arm_config.h`.

## 3. Cycle (per cap)

1. Arm at Home (servos 90/90/90), gripper open 40°. After `CAP_PLACE_DELAY_S` = 1 s, a "person" places one cap on the station. Cap order is random, set by `--seed`.
2. The station is checked every `POLL_MS` = 500 ms (firmware `src/robot/sorter.h`). The firmware takes a full measurement at each check; the simulation reads channel C only for the presence test and then takes the full measurement.
   - When |C − C_empty| ≥ C_margin (cap present), wait `settle_ms` = 300 ms (≥ 200 ms as required).
   - Then average 5 RGBC readings, 120 ms apart. Total measurement time about 0.78 s.
   - **Stability gate** (firmware commit `a184696`): the cap is sorted only after `STABLE_N` = 3 consecutive measurements give the same label with channel C within 3 % of the previous one. Until then `# CHO ON DINH k/3` is printed; a `NO_CAP` reading resets the count. The decision therefore comes about 3 × 0.78 ≈ 2.3 s after the cap is detected.
3. Classify with `color_sim.classify()`, a copy of `colormath::classify()` (`lib/ColorClassifier/ColorMath.h`), computed in float32 like the ESP32.
   - The class is the nearest class centre in the (r, g) plane.
   - d > d_max → reject, printing `# ERR UNKNOWN_COLOR ...` like the firmware.
   - |C − C_empty| < C_margin → no cap, keep waiting.
   - d_max = max(max_k(d̄_k + 3σ_k), 0.5·D_min/2) is computed by the firmware tool `colorcal.py` and stored in `model.json` (0.0241 for the 2026-11-30 calibration).
4. Move to 40 mm above the grip point, descend vertically, grip, lift vertically.
   - The grip command is 15°, below the cap-contact angle 21.27° by more than `SERVO_ERR_SAT_DEG`, so the SG90 clamps at saturated torque.
5. Move to the point where **the cap bottom is 50 mm above the top of the bin** ("cap" point z = 50 + 50 + 16 = 116 mm) and open.
   - For the reject area, the cap bottom is 50 mm above the table (z = 66 mm). The arm first goes above the area at z = 121 mm, then descends vertically.
6. Return Home and wait for the next cap.

Trajectories (command every 20 ms → IK → servos):
- **Between stations:** phase-synchronised double-S in joint space (Ruckig `Synchronization.Phase`): q(t) = q₀ + σ(t)·(q₁ − q₀), so the joints follow a straight line in joint space and share one profile σ(t), starting and stopping together. Joint limits 0.536 rad/s, 5.36 rad/s², 107 rad/s³ are converted from 150 mm/s, 1500 mm/s², 30000 mm/s³ at a 280 mm radius. That conversion is exact only for one joint turning alone, so `joint_move()` then measures the tool's peak v, a, j along the joint trajectory and stretches time uniformly by k = max(1, v/150, √(a/1500), ∛(j/30000)). The tool never exceeds 150 mm/s (before this change: up to 178 mm/s).
- **Descend and lift:** vertical straight line, double-S along arc length with 150 / 1500 / 30000.
- Both kinds are one 1-D double-S profile σ(t) plus a mapping (joint: q₀ + σ·Δq; line: IK(p₀ + σ·Δp)), which is how the firmware is meant to implement them. The limits 150 / 1500 / 30000 come from `params.py` (`TRAJ_V`, `TRAJ_A`, `TRAJ_J`) and are exported to the firmware by `tools/export_arm_config.py`.

**Sensor in simulation.** MuJoCo does not simulate the TCS34725 optics, so each measurement **replays one real reading** from `data/color/test.csv` with the label of the object currently on the station.
- Caps and foreign objects: sampled without replacement.
- Empty station: sampled with replacement.
- The three confirmation measurements of one placement replay **the same** `test.csv` row, because the cap does not move `[GIA-DINH]`. The gate therefore always passes in simulation and only adds its time.
- `data/color/model.json` and `test.csv` are copied unchanged from the `eezybot_mk2_robot` repository (commit `07889a8`, calibration 2026-11-30 on the cardboard rack top).

## 4. Running and checking

**Check 1 — classifier matches the firmware:**

```bash
python color_sim.py
```

Expected: the matrix matches `reports/color/eval_test.json` in the firmware repository (100/100).

```
  green  [20  0  0  0  0]
  red    [ 0 20  0  0  0]
  white  [ 0  0 20  0  0]
  empty  [ 0  0  0  0 20]
  other  [ 0  0  0 20  0]
Dung 100/100 = 100.0%
```

**Check 2 — run the cycle:**

```bash
python run_sort.py              # 9 caps, seed 0; 90.5 s simulated time (wall time depends on the machine)
python run_sort.py --view       # live view; at most real time (slower machines run slower)
python run_sort.py --foreign 2  # add 2 foreign objects -> must go to the reject area with "# ERR UNKNOWN_COLOR"
```

Expected output (`python run_sort.py`, abridged; run 2026-12-01 with MuJoCo 4.0.1, the pinned 3.2.3 may differ in the last digits):

```
Tu the (diem 'cap' = tam nap khi kep, mm) -> goc servo (do), du tru toi gioi han gan nhat:
  tram: diem kep         p = [279.   0.  81.]  servo = [89.8  51.7  35.49]  du tru = 0.79 do
  tram: phia tren        p = [279.   0. 121.]  servo = [89.8  64.76 49.3 ]  du tru = 14.60 do
  ngan 3 (white): tha    p = [ 180.1 -104.   116. ]  servo = [29.74 87.97 39.35]  du tru = 4.65 do
  ngan 2 (green): tha    p = [ 230.4 -133.   116. ]  servo = [29.79 67.52 45.25]  du tru = 10.55 do
  ngan 1 (red): tha      p = [ 280.6 -162.   116. ]  servo = [29.83 48.09 57.39]  du tru = 14.92 do
  vut bo: phia tren      p = [268.5 155.  121. ]  servo = [149.82  54.25  55.48]  du tru = 15.09 do
  vut bo: tha            p = [268.5 155.   66. ]  servo = [149.82  38.48  39.91]  du tru = 5.21 do
Thu tu dat nap (seed 0): red, red, green, white, red, white, white, green, green
[t=   3.28 s] CLS,RED,RED,0.005428,0.376565,0.320481,150.400,128.000,121.000,419.800,0
[t=   3.28 s] # CHO ON DINH 1/3 (RED, C=420)
[t=   4.06 s] CLS,RED,RED,0.005428,0.376565,0.320481,150.400,128.000,121.000,419.800,0
[t=   4.06 s] # CHO ON DINH 2/3 (RED, C=420)
[t=   4.84 s] CLS,RED,RED,0.005428,0.376565,0.320481,150.400,128.000,121.000,419.800,0
[t=   4.84 s] # SORT RED (lan 1)  [nap 1: cap_red_1, dong test.csv 31]
           gap: z diem kep (thuc) = 78.9 mm, kep 20.29 do, luc kep 5.40 N, nhac nap 40.2 mm, truot max 0.17 mm; day nap luc tha 98.9 mm; nap nam o: red -> DUNG dich
...
[t=  90.46 s] Tram trong, het nap -> dung.

Toc do servo lon nhat = [1.07 0.9  0.93] rad/s (MG996R khong tai 5.51 rad/s @4.8V) -> OK
Van toc dau cong tac lon nhat (lenh, sai phan 20 ms) = 150.0 mm/s (gioi han 150 mm/s) -> OK
Khe ho nho nhat tren quy dao LENH (FK; diem thap nhat = day nap khi mang nap, mep duoi ngon khi kep rong):
  Home -> tren tram (kep rong)           mat ban 113.5 mm, ke + nap 35.5 mm
  tram -> ngan 1 (mang nap)              mat ban 100.0 mm, ke 39.4 mm, hop dich 50.0 mm
  ve Home (kep rong)                     mat ban 108.5 mm, hop dich 58.5 mm, ke 87.3 mm
  tram -> ngan 2 (mang nap)              mat ban 100.0 mm, ke 38.4 mm, hop dich 50.0 mm
  tram -> ngan 3 (mang nap)              mat ban 100.0 mm, ke 40.0 mm, hop dich 50.0 mm
So chu ky lenh co tam kep cham ke/hop/ban: 0
Thoi gian 1 chu ky (dat nap -> tay ve Home): TB 8.77 s, min 8.62, max 8.88
Thoi gian tu luc dat nap toi luc ra quyet dinh: TB 2.34 s
Ma tran: mau that (hang) x noi nap nam sau chu trinh (cot: ngan 1 do, ngan 2 xanh, ngan 3 trang, vut bo, ngoai)
  green  [0 3 0 0 0]
  red    [3 0 0 0 0]
  white  [0 0 3 0 0]
Nap toi dung dich da chon (co hoc gap-tha): 9/9; nap toi dung noi theo mau that (toan chu trinh): 9/9
```

`--seed 1`, `--seed 2` and `--seed 3` were also tested: all give 9/9. `--foreign 2` gives 11/11: each foreign object produces three `# ERR UNKNOWN_COLOR nearest=WHITE dist=0.063..0.064 dmax=0.0241` lines (one per confirmation reading) and ends up in the reject area.

Passes when:
- The last line shows `9/9` on both sides.
- `So chu ky lenh co tam kep cham ke/hop/ban: 0`: the fingers never touch the rack, bin or table.
- Every `truot max` (max slip) value is < 1 mm: caps do not slip in the gripper.
- Servo speed shows `-> OK`.

**Layout check** (no MuJoCo needed): `python tools/check_sort_layout.py` reprints every `[TINH]` value:
- cap-contact angle, gap when open;
- which finger layer holds the cap body;
- reach band versus height, for the old and new elbow bounds;
- servo angles and margin to the limits at each pose.

## 5. Output files

Files in `results/sort/`:

| File | Content |
|---|---|
| `summary.txt` | The full output above, including `CLS,...` / `# SORT ...` / `# ERR ...` lines matching the firmware Serial output |
| `caps.csv` | Per cap: true colour, `test.csv` line used, R/G/B/C, r/g, d, label, target, final location, actual grip z, grip angle and force, slip, timestamps |
| `log.csv` | 20 ms commands: phase, 3 servo commands, actual angles, gripper command and angle, "cap" point and cap position, finger-environment contact flag |
| `sort_matrix.png` | Matrix of true colour × final cap location |
| `sort_timeline.png` | Commands of the 3 arm servos and the gripper servo over time |
| `scene_end_top.png`, `scene_end_persp.png` | Final scene renders (need OpenGL) |

## 6. Task-specific limitations

State these in the report.
- **Sag while gripping.** The commanded grip point is at z = 81 mm, but MuJoCo gives an actual z of about 78.9 mm (≈ 2.1 mm sag).
  - Cause: finite-gain P servos with `SERVO_ERR_SAT_DEG` = 5° `[GIA-DINH]`.
  - The lower finger edge is then about 6.4 mm above the rack top.
  - Measure the actual z at this pose on the real arm. If the finger touches the rack, increase `CAP_GRASP_Z` (up to about 82 mm so the lower pad still holds the cap).
- **Friction coefficient** `CONTACT_FRICTION` = 0.4 is assumed, not measured. The simulated grip force is about 5.4 N (both fingers) while the cap weighs only 0.025 N, so grasp results are insensitive to this value.
- **Cap collision shape** is 12 R2 capsules around the rim + 1 box on the top face (the visual is still a hollow cap).
  - The first version used a single cylinder. When 3 caps fell into the same compartment, cylinder–cylinder contact bounced caps out: 45/54 drops landed in the right compartment, and the simulation was sometimes unstable.
  - With capsules, the same test gives 54/54.
  - The cap keeps the exact mass and inertia of a hollow cylinder.
- The model sets `jacobian="dense"`: with 11 free caps (nv = 82), the `auto` mode of MuJoCo 3.2.3 switches to a sparse Jacobian and stops with `mj_makeConstraint: constraint Jacobian mis-allocation`.
- **The person placing caps** is simulated by instantly placing the cap at rest, exactly at the hole centre. Each `test.csv` row is already a 5-reading average, so the channel-C presence reading is less noisy than a single real reading.
  - Readings taken while a hand is still placing or lifting the cap (the reason for the firmware stability gate) are therefore not simulated: the gate only adds its 2 × 0.78 s of extra measurement time.
- **Arm collision checking.** Only the fingers have collision geometry.
  - Clearance between the cap and the gripper links, gears and base is checked geometrically (≥ 5 mm, `nap D30` line in [installation.md §4](installation.md#4-build-the-model-from-stl)).
  - Clearance between the lowest point (cap bottom when carrying, lower finger edge when empty) and the rack/bin is computed on the commanded trajectory. The arm body and servos are not checked against objects.
