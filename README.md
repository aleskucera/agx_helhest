# agx_helhest

AGX Dynamics scratch scenes, built while learning the API against the
[Overall structure](https://www.algoryx.se/documentation/complete/agx/tags/latest/doc/UserManual/source/overall_structure.html)
page of the User Manual.

Every demo runs two ways: in the OSG viewer, and **headless** with a scripted
sequence that prints a trace to stdout. The headless mode is what makes these
testable without a display — it is how each scene below was verified.

## Running

```sh
./run.sh                           # list the demos
./run.sh helhest_drive             # viewer
./run.sh helhest_drive --headless  # scripted, prints odometry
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

### `helhest_drive.agxPy`

The real robot, loaded straight from `helhest.urdf` via `agxModel.UrdfReader` —
no hand-built approximation. Link masses, inertia tensors and joint frames come
from `helhest_description`, so the twin tracks the robot if the xacro is
regenerated. Same arrow-key controls as `rover_drive` below.

```sh
./run.sh helhest_drive --headless
./run.sh helhest_drive --urdf /path/to/other.urdf     # or $HELHEST_URDF
```

The URDF is read from `~/projects/ostrich/examples/assets/helhest.urdf` by
default. It is deliberately *not* copied into this repo — the description
package is the source of truth, and a copy would drift.

What the URDF says, confirmed on load: 13 links, 66.0 kg total, wheels 0.36 m in
radius, track 0.72 m, rear wheel 0.697 m behind the axle.

helhest has **three driven wheels, not four** — left, right, and one at the back
on the centre line, all `continuous` about Y, all with velocity command
interfaces in `ros2_control`. There is no steering joint anywhere, so turning is
pure skid and the rear wheel scrubs sideways through every turn. The rear wheel
gets no differential:

```python
left  = (throttle * TOP_SPEED - steer * STEER_SPEED) / WHEEL_RADIUS
right = (throttle * TOP_SPEED + steer * STEER_SPEED) / WHEEL_RADIUS
rear  = (throttle * TOP_SPEED) / WHEEL_RADIUS
```

Two things worth knowing if you extend this:

- **No sign flip on the motor speeds**, unlike `rover_drive`. `UrdfReader`
  orders the hinge's two bodies opposite to a hand-built
  `agx.Hinge(frame, parent, child)`, so positive motor speed already drives
  forwards. Both signs were established from the headless trace, not assumed.
- **`Assembly.setPosition()` does not reposition links already in the
  simulation.** It moves the assembly frame only. `reset()` therefore captures
  each link's pose relative to `base_link` at load and restores from that, so
  no joint is left violated.

`--headless` drives a lap and prints odometry. Ride height is the useful check:
it holds 0.360 m, exactly the nominal wheel radius, so the robot is neither
sinking nor bouncing.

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
