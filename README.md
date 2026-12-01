# YBR-SUNFLOWER 🌻

<div align="center">

![YBR-SUNFLOWER team logo](other/Pic/team_logo.png)

### WRO 2026 · Future Engineers · Self-Driving Cars

**Thailand · Yothinburana School · Science–Mathematics English Program**

</div>

---

## Summary Video

[![Summary Video](other/Pic/Thumbnail.PNG)](https://youtu.be/jpLe8aEb0Hc?si=lhUIN5FycaKAekj2)

---

## Project at a Glance

YBR-SUNFLOWER is developing a self-driving robotic car for the **World Robot Olympiad (WRO) 2026 Future Engineers** category. The robot is designed to navigate an unfamiliar track autonomously, interpret its surroundings, steer around traffic signs, and perform the required maneuvers using onboard computation and sensors. Our engineering work brings together mechanical design, electrical integration, perception, planning, control, and practical testing.

This repository shares the robot's design, source code, calculations, simulations, engineering decisions, and available verification evidence. The technical material is organized into **five engineering records** and one record about the extra task in [`engineering_journal/`](engineering_journal/).

| Project detail | Overview |
|:---|:---|
| Competition | WRO 2026, Future Engineers |
| Team | YBR-SUNFLOWER, Yothinburana School, Thailand |
| Robot | Four-wheeled autonomous car with controlled steering and driven wheels |
| Main controller | Raspberry Pi 5 (8 GB) |
| Perception | LiDAR and fisheye camera |
| Current stage | V2.4 International Final robot, tested on the field |
| Engineering modeling | Offline MATLAB electrical-system calculations and simulations, with published source code and figures |

---

## Explore Our Engineering Work

The six linked journals cover the project from overall system architecture to fabrication and reproduction. **Read the status and evidence labels within each journal:** a simulation, a supplier specification, a proposed test, and a physical measurement are different kinds of evidence.

| Engineering record | What it covers |
|:---|:---|
| **[0 Project Overview](engineering_journal/0-overview.md)** | Project scope, operating challenges, subsystem relationships, engineering progress, and evidence map. |
| **[1 Mobility and Mechanical Design](engineering_journal/1-mech.md)** | Chassis, drivetrain, steering geometry, mechanical iterations, CAD, fabrication, assembly, and verification plans. |
| **[2 Power and Sensor Architecture](engineering_journal/2-elec.md)** | Power distribution, schematics, wiring, component selection, electronic interfaces, sensor considerations, electrical measurements, and MATLAB modeling. |
| **[3 Software Architecture and Obstacle Strategy](engineering_journal/3-software.md)** | Onboard Python architecture, perception, localization, motion planning, obstacle handling, control, parking, and simulation/testing interfaces. |
| **[4 Build and Reproduction Guide](engineering_journal/4-build.md)** | Bill of materials, printed parts, physical assembly, electrical checks, software setup, configuration, startup procedures, and verification checklists. |
| **[5 Extra Task companion](engineering_journal/5-extra_task.md)** | Analysis of the altered sign-height scenario, including sign classification, passing-side selection, software adaptations, and supporting tests. |

For direct access to implementation and assets, see [Raspberry Pi source](src/Raspberrypi/), [3D-printable CAD models](models/CAD/), [schematics](schemes/), and the [MATLAB source scripts](engineering_journal/matlab/figures/).

---

## Our Team

![YBR-SUNFLOWER team photograph](t-photos/t_pic.jpg)

Team photographs: [`t-photos/`](t-photos/).

| Member | Primary responsibility | Supporting responsibilities |
|---|---|---|
| **Peradon Nimsongprasert (Tun)** | Robot construction and software development | Testing, debugging, and optimization |
| **Chanakarn Yimsakul (Indy)** | Engineering documentation and technical writing | Development records and software support |
| **Thanphisit Sakulvitulthai (Peach)** | Hardware development and electrical systems | Assembly, tests, and documentation |

**Mentor:** Mr. Punnapon Tanasnitikul

All team members contribute to the engineering process through collaborative design reviews, integration, testing, and documentation. The repository is intended to communicate how the robot is constructed and how technical decisions are evaluated, not simply to display a final result.

---

## Our Robot

<p align="center">
  <img
    width="700"
    src="v-photos/GIF/G02.gif"
    alt="Sunflower robot GIF"
  />
</p>

Our robot combines a Raspberry Pi computer, range and vision sensors, a geared drive motor with encoder feedback, and servo-controlled steering. The computer processes observations and coordinates the car's motion through the onboard software and electrical interfaces. Full component specifications, circuit diagrams, pin assignments, mechanical dimensions, tuning parameters, and available validation results are recorded in the engineering journals.

## Software and how to run it

| Code module | Hardware it talks to | Job |
|---|---|---|
| `classes/lidar_manager.py` | RPLIDAR S2L (UART, 1 Mbit/s) | Reads 360° scans |
| `classes/compass_manager.py` | BNO055 (I²C 0x28) | Heading |
| `camera_manager.py, classes/vision_manager.py, classes/object_solver.py` | OV5647 camera (CSI) | Finds red/green signs and their distance |
| `classes/navigation_manager.py, classes/field_map.py` | (LiDAR + IMU data) | Particle-filter localization |
| `classes/racing_line.py, classes/pure_pursuit.py, classes/goal_planner.py, classes/dubins.py` | — | Path and steering decisions |
| `classes/motor_manager.py` | DFR0592 (I²C 0x11) → CHP-20GP-180 motor; DFR0604 (I²C 0x10) → S0017M servo | Drive and steering output |
| `classes/start_button.py` | DFR0785-R on GPIO16 | Waits for the start press |
| `tasks/qualification, tasks/final, lidar_park/` | all of the above | The Open round, the Obstacle round, and parking |

Run everything on the Raspberry Pi, from the Python project folder:

```bash
cd src/Raspberrypi
uv sync          # first time only: installs the exact versions in uv.lock
```

| Round | Command |
|---|---|
| Open Challenge | `uv run python main.py qualification` |
| Obstacle Challenge | `uv run python main.py final` |

The robot initializes its sensors and then waits for the start button before it moves.

For testing only (not for competition runs): add `--debug` for the live visualization, or use `--dry-run` to check the task without touching hardware.

### Standard Views

| Front | Left | Top |
|---|---|---|
| <img src="v-photos/Ver2_(Current)/front.jpg" width="300" alt="Version 2 front view"> | <img src="v-photos/Ver2_(Current)/left.jpg" width="300" alt="Version 2 left view"> | <img src="v-photos/Ver2_(Current)/top.jpg" width="300" alt="Version 2 top view"> |

| Rear | Right | Bottom |
|---|---|---|
| <img src="v-photos/Ver2_(Current)/rear.jpg" width="300" alt="Version 2 rear view"> | <img src="v-photos/Ver2_(Current)/right.jpg" width="300" alt="Version 2 right view"> | <img src="v-photos/Ver2_(Current)/bottom.jpg" width="300" alt="Version 2 bottom view"> |

Robot photographs: [`v-photos/`](v-photos/).

### Versions

| Version | Short description | Status |
|:---|:---|:---|
| **[1.0](history/history_README.md)** | Robot used in the **WRO Thailand 2026 Future Engineers National Final**. | Completed |
| **2.0** | Redesigned robot for the **WRO 2026 Future Engineers International Final**. | Completed |

| Ver 1.0 | Ver 2.0 |
|---|---|
| <img src="v-photos/Ver1/ver1_pic.png" width="500" alt="Version 1 national-final robot"> | <img src="v-photos/Ver2_(Current)/photoshoot1.jpg" width="500" alt="Version 2 robot during international-final development"> |

Note : 1.0 = V1.1–V1.3, 2.0 = V2.1–V2.4 (see 1-mech §2.1)

### Version 1 — National Final Robot Design

The first version of our robot was designed without LiDAR in mind. Since this was our first time designing this type of robot, we used our senior team's previous robot as a reference and explored which design elements could be adapted to suit our needs.

We initially chose an Arduino for motor and servo control because we were concerned that assigning these tasks to the Raspberry Pi might place too much computational load on it. This concern was based on an issue our senior team had encountered. However, after taking inspiration from other teams at the previous year's competition, we decided to adopt the Raspberry Pi for our system.

After completing the first prototype, we decided to integrate a LiDAR sensor. At the time, the RPLiDAR C1 was the only model available to us. Its compact size made it a suitable choice for our robot.

However, the initial layout introduced one major limitation: parts of the robot obstructed the LiDAR's rear field of view, preventing it from detecting the area behind the robot. Although the LiDAR remained usable, this restricted rear-side perception and affected the robot's parking performance.

### Version 2 — Current Robot Design

By the second version, we had gained more experience and a clearer understanding of our design requirements. We therefore carried out a major redesign, building the robot around a design philosophy that we believed would best suit our needs.

Our main principle was to design the robot around the LiDAR sensor and aim for an unobstructed 360-degree horizontal scan field. To achieve this, we arranged the other components below the intended scan plane, while leaving installed mounting geometry and physical scan coverage subject to verification.

---

## Performance Videos

| Challenge | LINK |
|---|---|
| Open Challenge | https://youtu.be/SlxmnO9ZnVM?si=7TLQcImkOCNDJs5n |
| Obstacle Challenge | https://youtu.be/5n_M14UXSpM?si=iSTkrHQxrhAiyLdt |

Video records: [final challenge video index](video/final.md) and [run-test index](video/runtest.md). 

---

## MATLAB Modeling — MathWorks Modeling Award (Future Engineers)

We used **MATLAB** to answer engineering questions that decide whether our robot runs reliably: *Is the power system safe across the whole battery range? Does the drivetrain really drive as fast as the motor data says? Which racing line survives the narrow corridors at the International Final?* Ten MATLAB models answer these questions. **Two of them changed the robot or checked its software against real measurements:**

- **Model 10** chose the Open Challenge racing-line setting now running on the robot (`wall_margin_mm` 320 → **260**).
- **Model 09** confirmed, with a tape measurement, the speed constant that the robot's navigation filter uses (**482 mm/s per 100 command units**).

The full guide, with equations, inputs and step-by-step instructions, is the **[MATLAB Modeling Guide](engineering_journal/matlab/README.md)**.

### 1. The problem

Our car is driven by a Raspberry Pi 5 running Python. A RPLIDAR S2L, a fisheye camera and a BNO055 IMU provide sensing. A 4S LiHV battery (15.2 V nominal) feeds a DFR1202 5 V regulator for the computer and sensors, and a DFR1208 12 V regulator for the drive motor. Three questions were hard to answer by trial and error on the field:

| Question | Why it matters for WRO | Model(s) |
|---|---|---|
| Can the power system stay inside every component's limits as the battery runs down? | A brown-out or motor-supply dropout during a round ends the run | 01–08 |
| How fast does the robot really drive at a given speed command? | The navigation filter predicts motion between LiDAR scans from this number | 09 |
| Where must the Open Challenge racing line run so the robot clears **both** walls when corridors are only 600 mm (±100 mm) wide? | At the International Final, inner walls can be moved to make narrow corridors | 10 |

### 2. Our solution and how MATLAB was used

MATLAB suits these questions because each one is a set of equations over a range of inputs: battery voltage, motor operating point, wall distance. We used **base MATLAB** for:

- vectorised parameter sweeps
- `interp1` (including `'pchip'`) for battery curves
- a time-stepped battery simulation
- point-to-boundary geometry for the racing line
- `tiledlayout` / `exportgraphics` for publication figures

Every script keeps **supplier data, measurements and assumptions in separate, labelled input sections**. Each one also saves its inputs to a `.mat` file next to the figure.

| # | Model | Script | Figure | Type |
|:---:|---|---|---|---|
| 01 | Electrical load budget per rail | [script](engineering_journal/matlab/figures/figure01_electrical_load_budget.m) | [plot](engineering_journal/matlab/visualization/01_assumed_load_budget.png) | Supplier data + assumed loads |
| 02 | Regulator input-range screening | [script](engineering_journal/matlab/figures/figure02_converter_input_range.m) | [plot](engineering_journal/matlab/visualization/02_input_range_screen.png) | Supplier limits |
| 03 | Battery-side current vs. voltage | [script](engineering_journal/matlab/figures/figure03_battery_side_current.m) | [plot](engineering_journal/matlab/visualization/03_estimated_input_current.png) | Calculation |
| 04 | Battery OCV vs. state of charge | [script](engineering_journal/matlab/figures/figure04_battery_ocv_soc.m) | [plot](engineering_journal/matlab/visualization/04_assumed_voltage_vs_soc.png) | Illustrative curve |
| 05 | Battery terminal voltage over time | [script](engineering_journal/matlab/figures/figure05_battery_voltage_time.m) | [plot](engineering_journal/matlab/visualization/05_voltage_vs_time_scenarios.png) | Simulation |
| 06 | State of charge and current over time | [script](engineering_journal/matlab/figures/figure06_soc_and_current.m) | [plot](engineering_journal/matlab/visualization/06_soc_and_current.png) | Simulation |
| 07 | 12 V regulator input headroom | [script](engineering_journal/matlab/figures/figure07_12v_input_headroom.m) | [plot](engineering_journal/matlab/visualization/07_12v_input_headroom.png) | Simulation |
| 08 | Pi 5 V supply-path sensitivity | [script](engineering_journal/matlab/figures/figure08_5v_wiring_sensitivity.m) | [plot](engineering_journal/matlab/visualization/08_transient_timeline.png) | Sensitivity model |
| **09** | **Drive speed: motor model vs. tape test** | [script](engineering_journal/matlab/figures/figure09_drive_speed_validation.m) | [plot](engineering_journal/matlab/visualization/09_drive_speed_validation.png) | **Model validated by measurement** |
| **10** | **Racing-line clearance in narrow corridors** | [script](engineering_journal/matlab/figures/figure10_corridor_clearance.m) | [plot](engineering_journal/matlab/visualization/10_corridor_clearance.png) | **Model → robot setting** |

![MATLAB Figure 10: racing-line clearance in narrow corridors](engineering_journal/matlab/visualization/10_corridor_clearance.png)

*Figure 10. Left: one quarter of the field, with the old (320 mm) and new (260 mm) racing lines and the inner wall for 1000 mm and 600 mm corridors. Right: the smallest gap between the robot body and each wall. Red bars are the worst gaps from our Python driving simulator.*

| Figure 09 — Drive-speed model vs. tape test | Figure 07 — 12 V regulator input headroom |
|:---:|:---:|
| ![MATLAB Figure 09: drive speed validation](engineering_journal/matlab/visualization/09_drive_speed_validation.png) | ![MATLAB Figure 07: 12 V converter input headroom](engineering_journal/matlab/visualization/07_12v_input_headroom.png) |

### 3. Testing, deployment and how we evaluated the results

| Model | How we checked it | Result | What changed on the robot |
|---|---|---|---|
| **10 — corridor clearance** | Compared with our Python driving simulator (`test_driving.py`), with all corridors set to 600 mm | MATLAB predicts a 36 mm gap at 320 mm and 121 mm at 260 mm. The simulator gives 1–14 mm and 83–97 mm. Real tracking costs about 30 mm, so we require a **50 mm design gap**. With 600 mm corridors, that allows wall margins up to **310 mm**; our old value of 320 mm was just outside | **`wall_margin_mm` changed from 320 to 260** in [`tasks/qualification/config.toml`](src/Raspberrypi/tasks/qualification/config.toml). On the normal field the simulator still finishes cleanly, about 0.5 s slower per lap |
| **09 — drive speed** | Tape and stopwatch: 870 mm in 3.01 s at speed command 60 | The motor model predicts **267–306 mm/s**. We measured **289 mm/s**, inside the band. Gearing alone explains +12.5 % from V1.3 to V2.4; we measured +24 % (tyres and the new motor board add the rest) | Confirms `mm_per_s_at_full = 482` in both round configs. That constant drives the motion model of the robot's localisation filter |
| **07 — 12 V headroom** | Compared with supplier limits and our multimeter readings (12.1 V and 5.1 V at the regulator outputs) | The battery's 15.2 V nominal voltage is only **0.20 V** above the DFR1208's 15 V minimum input | Battery rule: **start every round with ≥ 16.0 V** on the robot's voltmeter |
| **01–06, 08** | Cross-checks between models (shared load budget, shared battery equations, built-in `assert` checks) | Results agree with each other | Guided which loads and measurement points we check first |

MATLAB runs **offline on our laptops**; the robot runs Python. The results reach the robot as **configuration values and operating rules**, listed in the right-hand column above. The battery curves in Models 04–07 are illustrative, not a measured discharge test. Recording a voltage-vs-time log during practice runs is our next validation step.

### 4. Key achievements, lessons and reflections

- **The model found a problem that testing on our normal practice mat could not show.** The narrow-corridor case only appears when the inner walls are moved. MATLAB showed it in seconds, and before the change the simulator showed only 1–14 mm of clearance.
- **A simple physics model plus one measurement is powerful.** Model 09 needed only datasheet values, our gear ratio and a tape measure to confirm the number our localisation filter depends on.
- **Nominal values hide limits.** A 15.2 V battery looks fine for a 12 V regulator until you read the regulator's *input* range (Model 07).
- **Keep the model and the robot code the same.** Model 10 copies the racing-line geometry from our Python `racing_line.py`. When the two disagree, the model is no longer about our robot.

**Product feedback for MathWorks:**

1. An export option that bundles a figure with its input values, units, evidence labels (supplier / measured / assumed) and the script version. This would make modeling results easier to trace on GitHub.
2. A simple way to overlay measured CSV data (for example a voltmeter log) on a simulated curve and report the error automatically. This would make the step from "simulation" to "validated model" quicker for student teams.

### 5. Run the models yourself

1. Open MATLAB R2020a or newer. Set the Current Folder to [`engineering_journal/matlab/figures/`](engineering_journal/matlab/figures/).
2. Run any script, for example `run('figure10_corridor_clearance.m')`. Each script is standalone and needs only base MATLAB.
3. The PNG and a model-specific `.mat` file (for example `10_simulation_inputs.mat`) are written to [`visualization/`](engineering_journal/matlab/visualization/). Scripts never overwrite each other's files.
4. The Command Window prints the key numbers, so you can compare them with the tables above.

More detail: [MATLAB Modeling Guide](engineering_journal/matlab/README.md) · [Power and Sensor Architecture](engineering_journal/2-elec.md) · [Mobility and Mechanical Design](engineering_journal/1-mech.md) · [Software Architecture](engineering_journal/3-software.md)

---

## Project Files

The technical records explain **why** decisions were made; the source and supporting materials show **what** was designed, implemented, or modeled. The evidence labels indicate what has been tested and what remains to be verified.

| Resource | Location |
|:---|:---|
| Engineering records | [`engineering_journal/`](engineering_journal/) |
| Competition records | [`history/history_README.md`](history/history_README.md) |
| Robot CAD/STL models and previews | [`models/`](models/) |
| MATLAB source scripts | [`engineering_journal/matlab/figures`](engineering_journal/matlab/figures) |
| Published MATLAB visualizations | [`engineering_journal/matlab/visualization/`](engineering_journal/matlab/visualization/) |
| Supporting resources | [`other/`](other/) |
| Circuit and wiring diagrams | [`schemes/`](schemes/) |
| Raspberry Pi source and configuration | [`src/Raspberrypi/`](src/Raspberrypi/) |
| Team photographs | [`t-photos/`](t-photos/) |
| Robot photographs | [`v-photos/`](v-photos/) |
| Demonstration and test-video index | [`video/`](video/) |
| License | [`LICENSE.md`](LICENSE.md) |
| Repository introduction and navigation | [`README.md`](README.md) |

---

## Use of Artificial Intelligence

Our team has used generative AI tools in **documentation and offline engineering-analysis work**. This assistance includes editing grammar and clarity, organizing technical explanations, and helping create or refine some of the **MATLAB scripts, plots, and descriptions** published for the MathWorks Modeling Award. The MATLAB models contain explicit assumptions and source references; their outputs must be interpreted according to the evidence limitations stated above.

The **onboard competition robot runs Raspberry Pi/Python software** for sensing, navigation, planning, and control. The published MATLAB scripts are **offline calculations and simulations**, not onboard control programs. AI-generated text, analysis, or code does not independently validate hardware performance or constitute a successful competition run.

The introductory segment of our project-explanation video also uses **AI-cloned voice narration prepared by a team member**; this is a presentation element, not part of autonomous robot operation.

The team retains responsibility for the design decisions, published code, technical claims, testing, and verification. AI-assisted material should be reviewed against source code, component specifications, and physical observations before being relied upon as engineering evidence.

---

## Official References

- [WRO International Association — 2026 season rules and resources](https://wro-association.org/competition/2026-season/) — Future Engineers rules, competition resources, and documentation requirements.
- [WRO official Questions & Answers](https://wro-association.org/competition/questions-answers/) — official clarifications that may affect the international competition.
- [MathWorks — World Robot Olympiad student competition resources](https://www.mathworks.com/academia/student-competitions/world-robot-olympiad.html) — MATLAB/Simulink resources for WRO teams.
- [WRO International Association — main website](https://wro-association.org/) — organization and event information.
