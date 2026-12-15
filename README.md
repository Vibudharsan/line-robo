# Pitlane — Line Follower + Maze Solver (Meshmerize)

Arduino Nano line-following maze-solving robot. A **trial** run explores and maps the
course, then a **main** run replays the shortest route at speed. Includes the robot
firmware, bring-up diagnostics, a desktop test suite, a live telemetry / maze
visualizer, the chassis CAD, and a log of test runs.

**Hardware:** Arduino Nano (ATmega328P) · TB6612FNG motor driver · 8-channel analog
IR array on A0–A7 · N20 6 V gear motors, 43.5 mm wheels · 2S LiPo → LM2596 buck at
6.0 V · start/stop button on D2, optional mode button on D11, LED on D12 · optional
Bluetooth UART at 9600 baud. Full dimensions: `Pitlane_Bot_Dimensions_and_Specs.pdf`.

## Layout

```
LFR+MACE SOLVER/
├── code/
│   ├── Meshmerize/                    Main sketch — white line on black (300 RPM motors)
│   ├── Meshmerize_Alt/                ALT sketch — 30 mm white line, 600–1000 RPM motors (see TESTS.md)
│   ├── 300 rpm black on white/        Meshmerize logic adapted for black tape on white tile
│   ├── test/                          Desktop C++ tests (with Arduino/EEPROM mocks) + Node simulations
│   ├── build/verified-*/              Known-good .hex builds with SHA-256 checksums
│   └── board.ps1                      Build / upload / test helper (Windows, arduino-cli)
├── firmware/                          Commissioning sketches: bringup, motor_check, sensor_check
├── tools/maze_visualizer.py           Live Bluetooth/USB maze mapper & sensor visualizer (Windows, tkinter)
├── design/Pitlane/                    OpenSCAD model, DWG drawings, wiring diagrams
├── tests/                             Track maps, run logs and bot maps from test sessions
└── Launch_Maze_Visualizer*.bat        Shortcuts to start the visualizer
```

Each sketch folder is self-contained: open the `.ino` in the Arduino IDE and click
Upload. `Robot.cpp` holds `setup()`/`loop()`, line following and turns;
`Settings.h` holds tuning; `CourseMap` / `Route` hold mapping and path planning.

## Getting started

1. **Commission the hardware** with the sketches in `firmware/`:
   - `sensor_check` — USB only, motor driver disabled; verifies the IR array.
   - `motor_check` — wheels raised; `a`, `b`, `f` pulse each motor / both.
   - `bringup` — jog wheels, basic following.
2. **Flash a maze sketch** (`code/Meshmerize`, `code/Meshmerize_Alt`, or
   `code/300 rpm black on white`). Check `Settings.h` first (e.g. `motorRPM` on ALT).
3. **Calibrate:** with motor power disconnected, open Serial Monitor at 9600 baud and
   send `p`. Tap D2 over the line colour, then over the background. A centred line reads
   `Line L->R 00011000 error 0 READY`.
4. **Run:** D2 starts/stops. Trial maps the course; after a successful trial the robot
   switches to main and replays the optimised route. Hold D2 for 5 s to clear the route
   and calibration.

Useful serial commands: `?` status and last fault · `p` sensor view · `t` live
telemetry · `l` saved log · `v` resend saved plan (ALT) · `m` raised-wheel motor menu.

## Tests

From VS Code, open `code/Meshmerize.code-workspace` and run the task
**Test firmware and course planner**, or directly:

```powershell
powershell -File code/board.ps1 -Action Test     # needs MinGW g++
powershell -File code/board.ps1 -Action Build    # needs arduino-cli (-Action Setup installs it)
```

On Linux/macOS the C++ tests build with plain g++:

```sh
cd "LFR+MACE SOLVER/code"
g++ -std=c++11 -O2 -Wall -Wextra -Itest/mock test/robot_test.cpp  Meshmerize/CourseMap.cpp -o /tmp/robot_test  && /tmp/robot_test
g++ -std=c++11 -O2 -Wall -Wextra -Itest/mock test/course_test.cpp Meshmerize/CourseMap.cpp -o /tmp/course_test && /tmp/course_test
```

## Visualizer

`Launch_Maze_Visualizer.bat` (or `_Alt.bat`) runs `tools/maze_visualizer.py`. It uses
only the Python standard library and tkinter, and talks to the robot over a Windows COM
port. It plots live telemetry, the mapped maze, and the saved route.

## Not in the repo

Test-run videos (`*.mp4`), build intermediates, the generated CAD meshes in `design/Pitlane/.cache/`
(regenerate from `Pitlane.scad`), and the project zip archive are git-ignored.
