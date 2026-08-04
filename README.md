# agx_helhest

AGX Dynamics scratch scenes, built while learning the API against the
[Overall structure](https://www.algoryx.se/documentation/complete/agx/tags/latest/doc/UserManual/source/overall_structure.html)
page of the User Manual.

Every demo runs two ways: in the OSG viewer, and **headless** with a scripted
sequence that prints a trace to stdout. The headless mode is what makes these
testable without a display — it is how each scene below was verified.

## Running

```sh
./run.sh                            # list the demos
./run.sh helhest_junior             # viewer
./run.sh helhest_junior --headless  # scripted, prints odometry
./run.sh agx_structure_demo --headless --duration 40
```

`run.sh` works from either side of the container boundary: on the Arch host it
enters the `agx-env` distrobox first, and inside the container it just sources
`setup_env.bash` and runs. To do it by hand:

```sh
distrobox enter agx-env
source /opt/Algoryx/AGX-2.42.1.0/setup_env.bash
python3 demos/rover_drive.agxPy --headless
```

`agxViewer demos/rover_drive.agxPy` also works, since each file exposes the
`buildScene()` entry point the viewer looks for.

## Demos

### `helhest_junior.agxPy`

**Helhest Junior** — the robot the sim-to-real work actually uses. Three-wheeled
skid-steer, 106.2 kg, two front wheels on a common axle and one on the centre
line at the back. No steering rack anywhere, so turning is pure scrub.

```sh
./run.sh helhest_junior             # viewer, arrow keys
./run.sh helhest_junior --headless
```

| Key | Action |
| --- | --- |
| `↑` / `↓` | forward / reverse |
| `←` / `→` | turn left / right |
| *(release all)* | brake |
| `Home` | reset to start |

There is **no URDF for Junior**. The source of truth is `HelhestJuniorConfig` in
ostrich's `examples/helhest_junior/common.py`, documented in that directory's
`robot_parameters.md`. Those numbers are transcribed into `JuniorSpec` here, and
`check_against_spec()` re-derives the published totals from them at startup — so
a bad edit aborts instead of quietly simulating a different robot.

`robot_parameters.md` is careful about provenance, and this model follows it:

| | |
| --- | --- |
| Geometry, masses | 📏 measured on the real robot — trusted |
| Inertia tensors | 🧮 assumed, uniform density |
| Friction, motor gains | 🎛️ calibration knobs, not measurements |

The inertia assumption is reproduced exactly rather than approximated: each
shape gets a density of `mass / volume` and AGX derives the tensor, which is the
same uniform-density idealization the document describes. The friction values
here are the *file defaults* — the sim-to-real experiments override them (see
`experiments/1_sim_to_real_box/README.md`). Front and rear wheels carry
different friction (0.7 / 0.4), so they need separate materials despite being
geometrically identical.

The headless run re-derives the spec numbers and prints them:

```
  total mass   106.20 kg   (spec 106.2)
  chassis       89.70 kg   (spec 89.7)
  robot CoM x  -0.1977 m   (spec -0.198)
  wheels       r=0.35 m  5.5 kg each   track 0.73  wheelbase 0.75
```

#### Steering

A three-wheel skid-steer loses most of its commanded yaw to scrub — the rear
wheel has to slide sideways through every turn — so the no-slip estimate
`2 * STEER_SPEED / TRACK` is wildly optimistic. Measured in-place yaw:

| `STEER_SPEED` | yaw | no-slip | efficiency |
| --- | --- | --- | --- |
| 0.4 | 15 °/s | 63 | 24% |
| 0.8 | 41 | 126 | 33% |
| **1.1** | **66** | 173 | 38% |
| 2.0 | 186 | 314 | 59% |

Efficiency *climbs* with the differential, so raising `STEER_SPEED` is the cheap
fix if it feels sluggish. The other lever is the rear wheel's friction —
dropping it 0.4 → 0.2 buys about 40% more yaw — but that is a calibrated
sim-to-real parameter, so it stays at the documented default in `JuniorSpec`
rather than being tuned for feel.

There is a catch: yaw is far cheaper when the wheels are already rolling, and
the transition is a cliff, not a slope. At 3.0 m/s:

| differential | yaw | ratio vs no-slip | turn radius | |
| --- | --- | --- | --- | --- |
| 0.40 | 18 °/s | 0.29 | 9.5 m | sluggish |
| 0.60 | 51 | 0.55 | 3.3 m | grips, turns well |
| 0.70 | 118 | 1.07 | 0.8 m | breaking away |
| 0.80 | 218 | 1.73 | 0.1 m | spun out |

A ratio above 1.0 means the robot is yawing *faster* than the wheels command —
the rear wheel has lost lateral grip. So a differential big enough to pivot
nicely at a standstill will spin the robot out at speed. `steer_authority()`
scales the differential down with forward speed to sit just below the cliff:
full 1.10 at rest, 0.605 at top speed.

**The course includes a 16 cm step**, because `robot_parameters.md` records that
the real Junior has been tested climbing a 16 cm box. The sim clears it at
6.53 s — you can watch the chassis rise from 0.350 m to 0.510 m across the step
line and settle back. That is the one obstacle here with a real-world
counterpart to check against; the rest (slalom pillars, ramp, half-buried slabs,
loose rocks) are just there to drive.

### `rover_drive.agxPy`

A four-wheel skid-steer rover you drive from the keyboard, on a course with
ramps, slalom pillars and shovable crates.

| Key | Action |
| --- | --- |
| `↑` / `↓` | forward / reverse |
| `←` / `→` | turn left / right |
| *(release all)* | brake |
| `Home` | reset to start |

Keypad arrows work too. Driving is on the arrow keys **on purpose**: agxViewer
has already claimed most letter keys (`w` toggles wireframe, `e` starts the
simulation), so a WASD binding fights the viewer. The listener returns `False`
for every key it does not own, so the viewer still receives them.

There is no steering joint. Each wheel is an `agxCollide.Cylinder` on an
`agx.Hinge` to the chassis, and all four `Motor1D`s are speed-controlled;
steering is purely differential:

```python
left  = -(throttle * TOP_SPEED - steer * STEER_SPEED) / WHEEL_RADIUS
right = -(throttle * TOP_SPEED + steer * STEER_SPEED) / WHEEL_RADIUS
```

The negation matters: `Motor1D` drives body2 relative to body1, and the wheel is
body2, so an unnegated positive throttle drives the rover *backwards*.

`--headless` runs an autopilot around a square lap and prints position, heading,
speed and total wheel torque once a second. The spin-in-place leg is the useful
sanity check — heading advances while position holds to within a centimetre.

### `agx_structure_demo.agxPy`

A tour of the namespaces, with each station exercising one module.

| Station | Namespace | What it shows |
| --- | --- | --- |
| 1 | `agxCollide` | Box/Sphere/Cylinder shapes wrapped in `Geometry`, several per body |
| 2 | `agx` | STATIC `RigidBody` with children in its local frame |
| 3 | `agx` + `agxUtil` | `HingeFrame` → `Hinge` to the static world, `Motor1D`, `setEnableCollisions` |
| 4 | `agx.Material` | Explicit `ContactMaterial` table (friction / restitution / Young's) |
| 5 | `agxCollide` | A **sensor** geometry — raises events, generates no constraints |
| 6 | `agxSDK` | `ContactEventListener` + `StringPropertyFilter`, PRE/POST step listeners |

Spheres spawn at the top of a railed ramp — created *during* the run, from
inside a step listener — roll down into a motor-driven paddle wheel that meters
them onto a falling runway, and a sensor volume at the far end scores each one.
`--headless` delivers 24/24 in 32 s. Watch the `wheel_rpm` column: around
t=16 s the wheel stalls with torque pinned at its limit as the queue loads it,
then recovers. That is the motor's force range working, not a glitch.

## Environment

AGX needs Ubuntu, and this machine is Arch, so AGX 2.42.1.0 lives in a
rootless-podman distrobox:

| | |
| --- | --- |
| Container | `agx-env` (distrobox / rootless podman) |
| Base image | `ubuntu:26.04` |
| AGX install | `/opt/Algoryx/AGX-2.42.1.0` (inside the container only) |
| License | `~/agx-license.lic` on the host, shared via the mounted home |

Known wart: AGX prints `License was refreshed, but .../agx.lfx could not be
updated!` on every run, because the container user cannot write to `/opt`. It
re-validates online each time, so it works, but it will fail offline. Fix by
chowning that file inside the container or setting
`AGX_LICENSE_FILE=$HOME/agx-license.lic`.

Reference material worth knowing about, inside the container:

- `/opt/Algoryx/AGX-2.42.1.0/data/python/tutorials/` — the Python tutorials
  these scenes are modelled on (`tutorial7` for sensors and contact filters,
  `tutorial6` for keyboard events)
- `/opt/Algoryx/AGX-2.42.1.0/data/python/` — ~100 larger examples, including
  `wheel_loader`, `excavator_drivetrain` and `camera_follow`
- `/opt/Algoryx/AGX-2.42.1.0/tutorials/` — the same ground in C++
- `agxROS2` is bundled, if these ever need to talk to the ROS 2 stack
