# MateROV

MateROV is a Python control and visualization system developed for the OLQW Mate Competition. It translates standard Xbox/PlayStation controller input into normalized six-thruster commands, applies a pilot-selectable power profile, and sends the resulting commands to a live 3D rigid-body simulator.

The project is designed around one important principle: pilot interface and hardware communications should remain separate. I built the control path so the program can run with the mixer in isolation, feed a hardware target later, or display the exact forces in a simulator without changing the pilot interface.

## The Signifiance of the Project

The implementation demonstrates the software workflow used in a real ROV control stack:

- Controller state is normalized and deadband-filtered.
- Operator inputs are converted from four desired motions: surge, sway, heave, and yaw.
- A thruster allocation matrix maps those motions to six motor outputs.
- Combined commands are checked for saturation and scaled safely.
- A speed profile can reduce the final output without changing the control algorithm.
- A subprocess-based simulator visualizes how the allocated thrust produces motion.
- There is plenty of room for costumization and continuing the project further with additional features and implementations.

## Control Workflow

```text
Xbox / PS5 controller
        |
        v
Pygame SDL input + deadzone filtering
        |
        v
Normalized 4-axis intent
surge  sway  heave  yaw
        |
        v
Thruster allocation pseudoinverse
        |
        v
Six normalized motor commands
Front Left / Front Right / Rear Left / Rear Right / Vertical Left / Vertical Right
        |
        v
Speed multiplier + JSON transport
        |
        v
Pygame rigid-body visualization 
(later being presented by the movement of the physical ROV)
```

### 1. Input and interpretation

`thrusters/controller.py` detects supported Xbox and PlayStation controllers, refreshes the connection when one is lost, and reads a standardized control layout:

| Pilot input | ROV motion |
| --- | --- |
| Left stick X | Sway (left/right) |
| Left stick Y | Surge (forward/reverse) |
| Right stick X | Yaw (clockwise/counter-clockwise) |
| Left trigger | Heave down |
| Right trigger | Heave up |

Stick values are normalized to `-1.0` through `1.0`. Values inside a `0.08` deadzone are removed to prevent drift. Trigger values are normalized to `0.0` through `1.0`, and the difference between them produces the vertical-axis command.

The controller loop runs at 50 Hz and emits one compact JSON object per update. If the controller disconnects or cannot be found, it safely sends zero motion instead of retaining stale input.

### 2. Thruster allocation

`thrusters/motor_mixing.py` contains the core of the vehicle control model. I define a Thruster Allocation Matrix (TAM) for four desired motions and six horizontal/vertical thrusters, then use a Moore-Penrose pseudoinverse to solve for the normalized motor commands.

```text
desired motion (4 axes)  ->  pseudoinverse TAM  ->  thruster output (6 motors)
```

The mixer:

1. Applies per-axis gains so a full deflection on a single axis uses the full available motor range.
2. Calculates all six outputs.
3. Uniformly scales a combined command if one or more motors would exceed `-1.0` or `1.0`.
4. Returns rounded values suitable for controllers, logs, or JSON transport.

This is a matrix-based allocation strategy rather than a collection of individual motor conditions. It keeps the control software readable and makes the mounting geometry explicit and easier to tune.

### 3. Speed modes

`features/speed_mode.py` listens for keyboard changes on a background thread:

- `Q` — Precision: `0.1`
- `W` — Standard: `0.5`
- `E` — Full: `1.0`

The current mode starts at standard and is protected with a lock before `app.py` applies it to every motor command. This lets the operator limit total thrust for close work or enable full response for transit.

### 4. JSON process boundary

`app.py` owns the main control loop. It creates the mixer and speed listener, consumes the controller generator, applies the mixer and speed multiplier, and prints one six-motor JSON object for each control update.

The six-motor message is intentionally machine-readable:

```json
{"Front_Left":0.7071,"Front_Right":0.7071,"Rear_Left":-0.7071,"Rear_Right":-0.7071,"Vert_Left":0.0,"Vert_Right":0.0}
```

Using JSON lines also creates a simple integration boundary: a separate simulator, test harness, logging process, or future vehicle interface can receive the same normalized command format.

### 5. Rigid-body simulation

`simulation/simulator.py` launches `app.py` as a subprocess and reads only valid six-motor JSON lines from its stdout. It then:

- Applies each command to a 3D thruster mount and force direction.
- Computes net body-frame force and torque.
- Rotates forces into world coordinates with a quaternion.
- Applies linear and angular drag.
- Advances the vehicle with a fixed 40 Hz physics timestep.
- Renders the hull, thrusters, force arrows, position, heading, and motor telemetry at up to 60 frames per second.

Green arrows indicate positive output and orange arrows indicate reverse thrust. Press `R` to reset the model, `Esc` or close the window to stop the application.

## Running the Project

### Requirements

- Windows
- Python 3.10 or newer
- An Xbox or PlayStation controller

Install dependencies:

```powershell
py -m pip install -r requirements.txt
```

### Launch the simulator

```powershell
py simulation\simulator.py
```

The simulator starts `app.py` automatically. Make sure the controller is connected, or connect it after startup; the controller reader rescans once per second when no supported controller is attached.

### Run the control app without the visualization

```powershell
py app.py
```

In this mode, the application prints normalized control data and six-motor JSON commands to the console.

### Test the mixer directly

```powershell
py thrusters\motor_mixing.py
```

This prints a representative combined command and makes it possible to verify allocation behavior without a controller or graphical window.

## Repository Structure

```text
MateROV/
├── app.py                  # Main control-loop orchestration
├── thrusters/
│   ├── controller.py       # Controller discovery and normalized input
│   └── motor_mixing.py     # TAM, pseudoinverse, gain and saturation logic
├── features/
│   └── speed_mode.py       # Thread-safe keyboard speed profiles
├── simulation/
│   └── simulator.py        # 3D rigid-body model and Pygame visualization
├── assets/
│   ├── rov_no-mesh.obj     # ROV visual asset
│   └── pool.fbx            # Pool visual asset
└── requirements.txt        # NumPy, Pygame, and keyboard dependencies
```

## Engineering Details

- Uses NumPy for vector and matrix operations.
- Uses Pygame/SDL for controller discovery and cross-application input.
- Uses `pynput` so mode changes do not block the control loop.
- Keeps thruster commands normalized between `-1.0` and `1.0`.
- Handles disconnects, malformed JSON, invalid motor values, broken pipes, and process shutdown explicitly.
- Uses fixed 40 Hz physics steps with capped frame accumulation so the visual model remains stable after slower rendering frames.
- Separates transport, allocation, safety limits, input, and visualization to keep the system maintainable.

This project is actively structured as a real-world control prototype: the pilot-facing interface is simple, while allocation, saturation, transport, and simulation responsibilities remain independently testable.