# wheel-sim — Real-Time Tire & Vehicle Dynamics in C++

A small, physics-first vehicle dynamics sandbox written in modern C++20 with [raylib](https://www.raylib.com/) / [raylib-cpp](https://github.com/RobLoach/raylib-cpp).
It simulates tire–road interaction from first principles (slip-based tire forces, wheel spin dynamics, load transfer) and visualizes the result live in a top-down 2D view: force vectors, slip values and procedurally drawn skid marks.

The project contains two executables that build on each other:

| Target      | What it simulates |
|-------------|-------------------|
| `one_wheel` | A single free wheel on a plane: 8-state rigid body (planar position, heading, spin angle and their rates) driven by drive, yaw and brake torques. A clean testbed for the tire model. |
| `car`       | A full 4-wheel planar vehicle: chassis yaw/translation, four independently spinning wheels, Ackermann steering, longitudinal and lateral load transfer, engine power limit, brakes, handbrake and selectable RWD / FWD / AWD. |

<p align="center">
  <img src="docs/car_drift.gif" alt="Handbrake turn-in and countersteer in a RWD car, with tire force vectors and skid marks" width="800">
</p>

## Screenshots

| Power-oversteer donuts (RWD) | Drift with countersteer |
|---|---|
| ![Donuts](docs/car_donut.png) | ![Drift](docs/car_drift.png) |
| Rear-right tire spinning (κ ≈ 10, in red) while the car rotates; skid marks fade with slip intensity. | Rear tires at 50–70° slip angle, front wheels countersteering; orange lines show each tire's force vector. |

| Single wheel: lateral slide | Single wheel: brake lock-up |
|---|---|
| ![Wheel slide](docs/one_wheel_slide.png) | ![Wheel brake](docs/one_wheel_brake.png) |
| The wheel starts with a large sideways velocity; the tire force (orange) opposes the slip. | Brake torque exceeds μ·Fz·r, so the wheel locks (ω = 0) and slides. |

Legend: blue — velocity, orange — tire force, red/green — wheel axes, red tires / HUD rows — tire is sliding.

---

## Physics highlights

All quantities are in SI units (m, kg, s, N, rad).

### Tire model
- **Simplified Pacejka "Magic Formula"**: `F = μ · Fz · sin(C · atan(B · s))`, with a force peak and a fall-off at large slip (sliding friction lower than peak grip).
- **Combined slip**: longitudinal slip `κ = (ω·r − vx) / |vx|` and lateral slip `tan α = vy / |vx|` are combined into a single slip magnitude, and the resulting force is distributed along the slip direction — so braking or accelerating while cornering correctly reduces lateral grip (friction circle behaviour).
- **Low-speed regularization** (`vEps`) to avoid the singularity of slip definitions at standstill.
- **Rolling resistance** with a smooth `tanh` sign function to prevent chatter around ω ≈ 0.
- **Self-aligning moment** via pneumatic trail (single-wheel model).

### Wheel & brake dynamics
- Each wheel has its own spin equation `J·ω̇ = T_drive − r·Fx − T_roll`.
- Brakes are modelled as **dry friction**: if the brake impulse in a step is larger than the current spin, the wheel **locks** (ω = 0) instead of numerically reversing direction — enabling realistic lock-ups and skids.

### Vehicle model (`car`)
- Planar rigid body (X, Y, ψ, and their velocities) with 4 tires positioned relative to the CG.
- **Ackermann steering geometry** (inner wheel steers more), **rate-limited** steering and speed-dependent steering reduction.
- **Load transfer**: longitudinal (braking/acceleration pitch) and lateral (cornering roll) based on CG height, using low-pass filtered accelerations to avoid algebraic loops and load chatter.
- **Powertrain**: constant torque up to a power limit, then constant power (`T = P / ω`); configurable front/rear torque split (RWD / FWD / AWD switchable at runtime).
- **Brake bias** front/rear, separate **handbrake** on the rear axle (for drifting / J-turns).
- **Aerodynamic drag** `F = k · v²`.

### Numerical integration
- **Semi-implicit (symplectic) Euler** integration.
- The wheel-spin equation is very stiff (small inertia, large tire stiffness), so the simulation runs with a **fixed internal substep of 0.1 ms** (~170 substeps per rendered frame at 60 FPS), decoupled from the render frame rate.
- Frame-time clamping protects the simulation from huge time steps (e.g. while the window is dragged).

### Visualization
- Camera following the vehicle, metric grid (5 m) and world axes.
- Live **force vectors** per tire, velocity vector of the CG.
- **Skid marks** recorded per wheel whenever slip exceeds the threshold near the force peak; darkness proportional to slip intensity, stored in bounded ring buffers.
- HUD with speed, yaw rate, per-wheel slip ratio, slip angle and normal load.

---

## Building

Requirements: a C++20 compiler (GCC 11+ / Clang 14+ / MSVC 2022), CMake ≥ 3.22, and an internet connection on the first configure (dependencies are fetched automatically).

```bash
git clone <repo-url> wheel-sim
cd wheel-sim
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

If raylib is installed system-wide it is used; otherwise raylib 6.2 and raylib-cpp are downloaded via CMake `FetchContent`.

On Linux, raylib needs the usual X11/OpenGL development packages, e.g. on Debian/Ubuntu:

```bash
sudo apt install build-essential cmake ninja-build libgl1-mesa-dev libx11-dev libxrandr-dev libxi-dev libxcursor-dev libxinerama-dev
```

Run:

```bash
./build/one_wheel
./build/car
```

Both programs start in fullscreen; press `Esc` to quit.

---

## Controls

### `car`
| Key | Action |
|-----|--------|
| `W` / `S` | Throttle / reverse |
| `A` / `D` | Steer left / right |
| `Space` | Brake |
| `Left Shift` | Handbrake (rear wheels) |
| `1` / `2` / `3` | RWD / FWD / AWD |
| `F` | Toggle tire force vectors |
| `C` | Clear skid marks |
| `R` | Reset car |
| Mouse wheel | Zoom |

### `one_wheel`
| Key | Action |
|-----|--------|
| `W` / `S` | Drive torque forward / backward |
| `A` / `D` | Torque about the vertical axis |
| `Space` | Brake (strong enough to lock the wheel) |
| `C` | Clear skid marks |

Things worth trying in `car`: full-throttle launch in RWD vs. AWD, a handbrake turn at ~50 km/h, braking hard mid-corner (watch the front tires lock and the car understeer), or lifting off mid-corner to provoke lift-off oversteer.

---

## Project structure

```
wheel-sim/
├── CMakeLists.txt   # build config, fetches raylib + raylib-cpp
├── one_wheel.cpp    # single-wheel model + visualization
├── car.cpp          # 4-wheel vehicle model + visualization
└── docs/            # screenshots and GIF used in this README
```

`car.cpp` keeps the physics (`TireParams`, `tireForces`, `CarParams`, `Car`) clearly separated from rendering and input handling, so the model can be reused or unit-tested independently of raylib.

---

## Possible extensions

- Full Pacejka '89/'02 coefficients and relaxation length (transient tire behaviour)
- Suspension / roll stiffness distribution instead of rigid load transfer
- Differential models (open, locked, LSD) and a gearbox
- Fixed-step simulation thread with interpolated rendering
- Telemetry plots and parameter tuning UI (e.g. Dear ImGui)

## Tech stack

C++20 · CMake · raylib · raylib-cpp
