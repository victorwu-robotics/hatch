# Hatch (孵) 🐣 Architecture Document

## A Derived Architecture

> *"I need to control a robot. What must exist for that to happen?"*

This document does not describe a system that was designed in advance.
It traces a chain of needs — each one demanding the next — until a
complete platform emerges.

Every component in Hatch exists because a need required it. Every principle
was discovered, not decreed. This is what it means to be a **derived architecture**.

---

![Hatch Architecture Overview](images/hatch_top_level_architecture.png)

## Part Zero: Survival

### Need: I must still be here after the arm moves

Static is safe. Moving is dangerous. The arm can strike, crush, or drag
whatever is within its reach, including me. Before I describe a scene,
before I see anything, before I command anything, I need to know I can
make it stop.

Survival is not a feature added to a working system. It is the precondition
of there being anyone left to accumulate the system.

### Principle #0: Return to Static

Stillness is the state to return to; motion is the exception. A stop is
mandatory, and it must be reachable without deliberation. It is not a
command among commands — it does not queue behind the motion it is stopping.

Correctness belongs to the command. Safety belongs to the situation. A
controller that computes the right pose has not thereby made the situation
safe.

### Component: the stop chain

`RobotInterface.stop()` declares the stop. `SimulatedRobot.stop()` halts
the virtual arm. `RealRobot.stop()` forwards to the driver.
`URRobotDriver.stop_motion()` is the hardware call.
`RobotManager.stop_robot()` is the entry point.

Read from source, not exercised on hardware: **this chain has no caller.**
Nothing in the application calls `stop_robot()`, and the only Stop control
in the UI is Stop Camera. `ur_rtde_bridge.py:403` calls `stopScript()`,
which ends the control script, not `stopJ()`/`stopL()`, which end the motion.

The principle is written first because it is needed first, not because the
code has caught up. Part Eight records the gap.

---

## Part One: The Scene

### Need: I must describe my robot and its world

Before anything moves, before anything is visualized, before any control
panel exists — there must be a description of what is in the scene.

A robot is not one thing. It is a chain of links connected by joints.
It carries tools. It sits on a table or a mobile base. It has sensors
mounted to its wrist. All of these things exist in spatial relationship
to each other.

We need a format that can describe:
- Links (rigid bodies with geometry)
- Joints (connections between links, some fixed, some moving)
- Their positions relative to each other
- Their visual appearance (meshes)

The URDF format does this. It is the robotics community's standard for
robot description. We adopt it — not because ROS uses it, but because
it solves the need.

### Principle #1: Everything in URDF

All components — robots, sensors, tools, fixtures, tables, AGVs — are
described by URDF. The URDF is the single source of truth for the entire
scene. There is no separate world file, no launch file, no external
configuration for how things are positioned. Fixed joints from `world`
position every object. One format, one parser, one truth.

### Need: My scene has many parts from different sources

A robot arm comes from one manufacturer. A laser scanner from another.
A UGV base from a third. Each has its own meshes, its own coordinate
frames, its own URDF definition. I need to compose them into one scene.

The xacro format provides composition: include files, define variables,
instantiate macros. We don't need all of xacro — just enough to assemble
a scene from modular parts.

### Component: URDFPreprocessor
```
User provides .urdf or .xacro file
↓
URDFPreprocessor resolves <xacro:include> files
↓
Resolves package:// paths to find mesh files
↓
Substitutes ${variables}
↓
Expands <xacro:macro> calls
↓
Outputs plain URDF XML
↓
KinematicModel parses it
```

The preprocessor is invisible to the user. They load any `.urdf` or `.xacro`
file, and Hatch figures out the rest. No separate build step. No external tool.

### Need: I need to move the arm in front of me first

There is one arm in front of me and I am the one moving it. The table, the
scanner, the fixture are all placed in relation to it. My work starts with
this arm answering me.

### Principle #2: Individuals Before Groups

A team of robots is only as reliable as each individual. Hatch focuses on
**one robot, one session**. Multi-robot coordination is composition, not core.

### Need: My scene needs to refer to mesh files portably

The URDF references mesh files for visualization. These files live alongside
the URDF in a package structure. The paths must work on any machine, not just
the author's.

The `package://` URI scheme solves this: `package://package_name/relative/path`.
Hatch searches for `package_name` in configured directories and follows the
relative path inside it.

The user organizes their files following ROS package conventions:
```
~/hatch/assets/
├── scenes/my_scene/urdf/scene.urdf ← The file loaded in Hatch
├── robots/ur10/urdf/ur10.urdf ← Included by scene.urdf
├── robots/ur10/meshes/base_link.stl ← Referenced by ur10.urdf
├── sensors/keyence/... ← Included by scene.urdf
└── ugv/bunker/... ← Included by scene.urdf
```

---

## Part Two: Understanding the Robot

### Need: I must know where everything is

The URDF describes links and joints. But joints move. At any moment, I need
to know: where is the TCP relative to the world? Where is the camera relative
to the robot base? Where is link_3 relative to link_1?

This is the transform problem. Every robotics framework must solve it.

### Component: KinematicModel
```
URDF file
↓
KinematicModel parses links and joints
↓
Detects the true kinematic root
↓
Computes forward kinematics on state changes
↓
Provides transforms for every link in world coordinates
```

The model is pure data. No visualization. No control logic. It answers
one question: given joint angles, where is everything?

### Why ElementTree?

Hatch parses URDF using only Python's built-in `xml.etree.ElementTree`. It does
not depend on any external URDF parsing library — not `urdfdom`, not
`urdf_parser_py`, not `yourdfpy`. Just the standard library.

This is not an oversight. It is a deliberate choice with three justifications:

**Zero version conflicts.** URDF parsing libraries have complex dependency
chains and frequently break across Python or ROS versions. ElementTree has
been stable in the Python standard library for decades. It will still work
exactly the same way ten years from now.

**One less moving part.** Every external library is a commitment — to its
release cycle, its API changes, its own dependencies. Hatch already requires
NumPy, VTK, and SciPy. Adding a URDF parser for a format that is fundamentally
XML is unnecessary weight.

**Understanding what we depend on.** If ElementTree misparses a URDF, the
problem is in the XML, not in a library whose internals we haven't read.
Hatch's URDF parsing is straightforward XML traversal — a few hundred lines
that anyone can read and understand completely. There is no hidden behavior.
There is no magic.

The tradeoff is that Hatch does not support every edge case of the full URDF
specification. But the URDF files produced by robot manufacturers and
ROS-Industrial packages use a practical subset that ElementTree handles
without issue. If a URDF genuinely requires a full spec-compliant parser,
it can be pre-processed externally before loading into Hatch.

This choice reflects the same principle that governs every dependency in
Hatch: *"If this dependency disappeared tomorrow, could I rebuild it from
first principles?"* For ElementTree, the answer is yes — in an afternoon.
For a dedicated URDF library with years of accumulated edge-case handling,
the answer would be no.

### The True Kinematic Root

Not all URDFs use `base_link` as the kinematic root. Universal Robots
insert a `base_inertia` link with a 180° fixed joint between `base_link`
and the first moving joint. Using `base_link` for kinematics produces
wrong results.

`KinematicModel` detects the true root automatically: find the first joint
of type `revolute`, `continuous`, or `prismatic`. Its parent link is the
kinematic root. All forward kinematics are computed from this frame.

**Example: Universal Robots UR10**
```
world
└── base_link (mounting point, first link)
└── base_inertia (fixed joint, 180° rotation about Z)
└── shoulder_pan_joint (FIRST MOVING JOINT)
```

The true root here is `base_inertia`, not `base_link`. The 180° rotation means
the entire chain is flipped relative to `base_link`.

The full transform chain (`world` → `base_link` → `base_inertia` → ...) is
**preserved for visualization**. The solver works in the true-root frame; the
display shows the arm where it actually stands. Two frames, both kept.

### Need: I need to ask where any part of the arm is, and have the answer at once

I am watching the arm and I want to know where the tool is relative to the
workpiece, where the camera is relative to the base, where one link is
relative to another. I ask about a different pair each time, and I ask
while it is moving.

The answer must be ready when I ask, and it must be the answer for this
instant. When the arm is still, nothing has changed and nothing should be
recomputed.

### Principle #3: Space = TransformRegistry

All relative poses in one place. Lazy evaluation — transforms computed only
when requested. Cache invalidation on change. Callbacks notify interested
parties when transforms change.

### Component: TransformRegistry
```
KinematicModel computes link transforms in world frame
↓
StateHandler converts to parent-relative transforms
↓
TransformRegistry stores them with lazy caching
↓
On query: compute world transform by walking up the tree
↓
On update: invalidate cache for the frame and all descendants
↓
Callbacks notify KinematicDisplay to re-render
```

### Need: I need to see the arm where it actually is

Numbers on a panel tell me a joint angle. They do not tell me the elbow is
about to swing into the fixture. I need to see the whole arm in the space
it occupies, at the pose it is actually in, moving as it moves.

The picture must be read from the arm's own state, so that what I see and
what the model reports cannot disagree.

### Principle #4: Visualizer as Mind-Prying Tool

Visualization is a service that reads, not controls. The 3D view is a
window into the robot's internal state — not a separate simulation.

### Component: KinematicDisplay + VisualizerEngine
```
KinematicModel provides link transforms and mesh paths
↓
MeshLoader loads mesh files into VTK PolyData
↓
KinematicDisplay creates VTK actors for each link
↓
TransformRegistry callbacks update actor positions
↓
VisualizerEngine renders at 60Hz when dirty
```

The display does not control anything. It observes the TransformRegistry
and reflects what it sees. The engine's render loop sleeps when nothing
moves.

---

## Part Three: Making the Robot Move

### Need: I must command the robot to move

Seeing the robot is not enough. I need to move its joints. I need to move
its TCP to a specific position. I need to do this whether the robot is
real hardware or a simulation.

### Principle #5: Movements as Models

Trajectories, commands, and goals are data, not side effects. Movements
can be anticipated, monitored, and replayed.

### Component: RobotInterface, SimulatedRobot, RealRobot
```
CommandHandler receives a command
↓
Routes to active robot (SimulatedRobot or RealRobot)
↓
Robot executes the command:
SimulatedRobot: solve IK locally, update internal state
RealRobot: send command via RTDE to hardware
↓
Robot publishes ROBOT_STATE with new joint positions
```

### Need: I need to be able to reach my arm as soon as possible, not via a long toolchain

I am standing at the arm and I want to move it now. I also want to
understand what stands between my intention and its motion. Every layer I
must build, generate, or wait for is a layer I cannot read.

### Principle #6: Change Code and Run

I change the code and I run it. No build step, no generated message
definitions, no compiled extension stands between the edit and the arm,
so what I read is what moves it.

Pure Python is the means that keeps this true, not the end. No C++
extensions except VTK bindings. Qt is permitted only in the UI layer and
for hardware driver signal bridging — never in core services.

### Need: I need everything I read to be showing the arm's latest move

When the arm moves, the model, the transforms and the picture all have to
follow. I read them to decide what to do next, so they must all be showing
the same move.

There must be one place that applies a move. If two paths can each write
the arm's state, then which one I end up seeing depends on which wrote
last, and nothing tells me that is what happened.

### Component: StateHandler
```
Robot publishes ROBOT_STATE
↓
StateHandler receives it (the ONLY subscriber that modifies state)
↓
Updates KinematicModel with new joint positions
↓
KinematicModel recomputes forward kinematics
↓
StateHandler updates TransformRegistry with new transforms
↓
TransformRegistry callbacks fire
↓
KinematicDisplay sets _needs_render = True
↓
VisualizerEngine renders on next timer tick
```

### Mode State Machine

Hatch has three modes, not two. The mode dropdown in the UI shows `Simulate` and `Real`, but internally there is a third state: `SIMULATE_REAL_IK`.
```
                    ┌─────────────────┐
                    │  SIMULATE_LOCAL │
                    │  (local IK,     │
                    │   virtual only) │
                    └──┬───────────┬──┘
                       │           ▴    
                    connect        │
                (real robot)   disconnect
                       │           │
                       ▼           │
                    ┌──┴───────────┴──┐
                    │ SIMULATE_REAL_IK│
                    │ (real IK,       │
                    │  virtual only)  │
                    └────────┬────────┘
                             │
                       switch to REAL
                             │
                             ▼
                    ┌─────────────────┐
                    │      REAL       │
                    │ (real IK,       │
                    │  real movement) │
                    └─────────────────┘
                             │
                    switch to SIMULATE
                             │
                             └────► sync virtual robot to real position
                                   (prevents jump when returning to sim)
```

| Mode | What It Means | Safety |
|------|-------------|--------|
| `SIMULATE_LOCAL` | Local IK solver, virtual robot only | Cannot move real robot |
| `SIMULATE_REAL_IK` | Real robot's IK solver, virtual robot only | Validates IK accuracy before motion |
| `REAL` | Real IK solver, real robot moves | Hardware moves — use with caution |

**Transitions:**

- `SIMULATE_LOCAL` → `SIMULATE_REAL_IK`: Connect to real robot (RTDE available)
- `SIMULATE_REAL_IK` → `SIMULATE_LOCAL`: Disconnect from real robot
- `SIMULATE_REAL_IK` → `REAL`: User switches to Real mode
- `REAL` → `SIMULATE_LOCAL`: User switches to Simulate mode (virtual robot syncs to real position)

**Key safety property:** You cannot enter `REAL` mode without first passing through `SIMULATE_REAL_IK`. This ensures you verify the real robot's IK accuracy before commanding motion.

A single owner of state updates. No duplicate registrations. No missed
updates. No race conditions.

---

## Part Four: Communication

### Need: I need to watch the arm from several places at once, and to add a place of my own

The joint sliders, the TCP readout and the 3D view are all watching the
same move. Each of them should be told when something changes, rather than
having to keep asking.

I will want to add my own watcher — a logger, a scanner, a monitor that
stops the arm. Adding it must not mean editing the driver or the panels,
and the driver must not have to know it is there.

Everything that happens passes through one place, in the order it happened.
That order is what I read when I am trying to understand what the arm did.

### Principle #7: Event-Driven, No Polling

Components communicate via events. No `while` loops waiting for data.
No busy-waiting. No timer used to find out whether something has changed —
the events already say so.

Three purposes do justify a timer, and none of them is finding out:

- **a frame boundary** — many changes batched into one redraw;
- **input shaping** — debouncing or coalescing a human's continuous input;
- **a device clock** — a sensor delivers at its own rate.

Each runs only while its activity lasts: it starts when the activity begins
and stops when it settles.

The test is whether the timer learns anything. A dirty flag set by a callback
has already delivered the news, so the timer only chooses when to act. A timer
that re-reads state to discover a change is substituting for an event, and is
refused.

### Principle #8: Time = StateChannel

All events in one place. Publish/subscribe with history. Order of arrival
preserves sequence. Decoupled communication.

### Component: StateChannel
```
JointControlPanel publishes JOINT_COMMAND
↓
StateChannel delivers to all subscribers
↓
CommandHandler receives, routes to robot
↓
Robot publishes ROBOT_STATE
↓
StateChannel delivers to all subscribers
↓
StateHandler updates model (one subscriber)
↓
JointControlPanel updates sliders (another subscriber)
↓
CartesianControlPanel updates display (another subscriber)
↓
KinematicDisplay updates via TransformRegistry callbacks (indirect)
```

### Need: I only have one arm to be controlled by one computer

One arm, one computer, one operator. The arm's state and my code are on the
same machine. I need them to share that machine directly.

### Principle #9: Single Process, Single Memory Space

No serialization between components. Direct data access. No network
overhead. No distributed complexity. Events carry Python objects —
no message definitions, no code generation, no serialization.

---

## Part Five: The User Interface

### Need: I need controls to interact with the robot

Joints need sliders. Cartesian movement needs position controls.
Connection to hardware needs IP input and status display. These
are presentation concerns — they should not contain business logic.

### Principle #10: UI Separate from Services

UI components publish events. They do not call managers directly
except for commands (user-initiated actions). They do not hold
business logic. They do not update models or registries. They are
pure presentation.

### Component: UI Panels
```
JointControlPanel:
User drags slider → publishes JOINT_COMMAND
Subscribes to ROBOT_STATE → updates joint angles display

CartesianControlPanel:
User drags slider → publishes CARTESIAN_COMMAND
Subscribes to ROBOT_STATE → updates current TCP display

RobotConnectionPanel:
User clicks Connect → calls RobotManager.connect_robot()
Subscribes to CONNECTION_ESTABLISHED → shows green status
Subscribes to CONNECTION_LOST → shows red status
Subscribes to MODE_SWITCHED → updates mode display
```

### Need: I should not be confused by other arms in the scene but the one I am commanding

When I move a control, I need to know which arm will move. If the scene
holds another arm, it must be plain that it is scenery, not something my
controls might reach. The need is felt here at the controls; the answer
belongs at load, before any of this exists.

### Principle #11: One Arm Per Scene

A scene may contain many assets. Exactly one of them is an arm I command.
A scene presenting a second arm chain is refused at load, and the refusal
names both chains.

This is narrower than the need: it refuses a second arm's *presence*, while
the need only asks about *command*. A cell with two arms where one is being
commissioned is legitimate, and this will not load it. General presence
with one commanded arm is the extension; see `one_arm_per_scene_note.md`.

### Need: I need one place I can read to find out what exists and how it is joined

I am trying to understand this platform. If the pieces create each other
wherever they happen to need each other, there is no page I can read that
tells me what is running.

I need one place that makes the pieces and joins them, and then does
nothing else. When I add a piece of my own, that place is where I put it,
and reading it tells me what I have disturbed.

### Component: MainWindow
```
MainWindow.init:
Create TransformRegistry
Create StateChannel
Create VisualizerEngine
Create MeshLoader
Create RobotManager
Create SimulatedRobot, RealRobot
Create CommandHandler
Create CameraManager
Create UIBuilder
Subscribe to ROBOT_LOADED → create MotionContainer
Subscribe to ERROR_OCCURRED → show dialog
```

`MainWindow` orchestrates. It does not update models, modify transforms,
or handle commands. It creates components and connects them. Then it
steps back.

---

## Part Six: The Render Loop

### Need: I need the picture to keep up with the arm, and the machine to be quiet when the arm is still

I am watching the arm while I move it. If the picture lags behind the
motion I am judging a pose that has already passed, and if it stutters I
cannot tell a smooth move from a jerky one.

When the arm is still I am reading, typing, or running something else on
the same machine. Nothing should be recomputed or redrawn just because
time has passed.

### Component: VisualizerEngine Render Timer
```
QTimer fires at 60Hz
↓
Check _needs_render flag on each display
↓
If no display needs rendering: return immediately (CPU sleeps)
↓
If any display needs rendering: call Render()
↓
Clear all _needs_render flags
```

The clock runs whether or not anything is moving. What the flag decides is
whether a frame is drawn: it is set only by TransformRegistry callbacks,
which fire only when transforms actually change, so a stationary arm costs
one boolean read per display per tick and no redraw.

The clock is a poll, so this component does not yet satisfy #7. The intended
shape is a clock that starts when a transform changes and stops once nothing
is dirty, which removes the poll rather than excusing it. That design, the
invariant it needs, and a second poll found beside it are recorded in
`render_loop_design_note.md`.

---

## Part Seven: Extension Points

### Need: I must add my own functionality

The platform cannot anticipate every use case. Users need to add
logging, safety monitoring, custom control strategies, sensor
processing. The same APIs that built the built-in panels must be
available to extensions.

### Public APIs

| API | Purpose |
|-----|---------|
| `StateChannel.subscribe()` | React to robot state, connection events, errors |
| `StateChannel.publish()` | Send commands, report detections, trigger actions |
| `TransformRegistry.get_transform()` | Query spatial relationships |
| `TransformRegistry.register_callback()` | React to transform changes |
| `EventType` enum | All events the system understands |

Extensions follow the same principles as built-in components:
observe, don't control; publish, don't call; clean up after yourself.

### Dynamic Objects (Future)

The `TransformRegistry` supports `FrameStatus.DYNAMIC` — frames whose
transforms change during operation. Currently this serves robot joints.
In future versions, it will also serve runtime-discovered objects from
cameras and sensors.

This is a designed extension point, not current capability. The
`FrameStatus.DYNAMIC` value and the callback system exist. The
perception pipeline does not.

---

## Part Eight: Limitations

Hatch is an honest platform. These areas are not yet addressed.

### Motion Stop

The stop chain exists, from `RobotInterface.stop()` through
`RobotManager.stop_robot()`, but nothing calls it and there is no stop
control in the UI. `ur_rtde_bridge.py:403` calls `stopScript()`, which ends
the control script, rather than `stopJ()`/`stopL()`, which end the motion.
Five docstrings along the chain call this an emergency stop; it is not one.

Read from source; not exercised on hardware. Principle #0 is stated in
Part Zero and is not yet enforced.

### Robot Topology

Hatch assumes a serial kinematic chain. The arm chain detection, inverse 
kinematics solver, and transform registration all expect a single sequence 
of links from base to tool. Parallel robots, branching chains, and closed 
loops are not supported in the current version.

### Error Handling

Errors are published as `ERROR_OCCURRED` events and displayed in dialogs.
There is no error severity classification, no structured recovery path,
and some driver-level errors are silently caught. Users should monitor
console output during development.

### Configuration Management

Values like RTDE frequency, grid size, and render FPS are hardcoded as
defaults. There is no configuration file, no persistence between sessions,
and no way to override defaults without modifying source. Configuration
will be addressed when pain points emerge during regular use.

### Sensor Calibration

Camera extrinsics are assumed to match the URDF; there is no hand-eye
calibration and no way to refine them.

For the tool, the override mechanism exists — `set_tool_transform`, honoured by
the IK adapter and tested — but nothing produces the value: no calibration
procedure, no persistence, no UI. For applications requiring precise spatial
accuracy, pre-calibrate your URDF transforms before loading.

The designed approach is recorded in `sensing_funnel_design.md`.

### Testing

Automated tests cover the kinematic kernel, the simulated driver and the
Cartesian panel: 229 tests, runnable headlessly with numpy, scipy and pytest.

```bash
python -m pytest core/kinematics drivers ui/panels -q
```

Measured: 228 passed, 1 skipped where PyQt5 is available; 226 passed, 3 skipped
where it is not. The panel tests read the source with `ast` and bind its methods
to stubs, so they need no display; two Qt-signal tests skip without PyQt5, and
one IK test skips on an arm with no shoulder hole.

Not covered: the joint panel, `TransformRegistry`, and the visualizer.
`core/world_state/test_state_channel.py` exists but does not import — it
references a `StateChangedEvent` that no longer exists.

Running bare `pytest` at the repository root does not work: seven modules fail
to collect and an eighth errors at setup. Three are vendored ROS description
tests under `assets/`; two are stale repo tests (`test_state_channel.py`,
`test_preprocessor.py`); two need optional dependencies (`sympy`, `cv2`); and
`wrist_discret_test.py` is a scratch script whose helper `test_arm(name, ...)`
pytest mistakes for a test. Collection must be scoped; see HANDOFF-3.

---

## The Core Services

| Service             | Principle | Responsibility                                                |
| ------------------- | --------- | ------------------------------------------------------------- |
| `TransformRegistry` | #3        | Store and compute relative transforms. Lazy evaluation. Callbacks for change notification. |
| `StateChannel`      | #8        | Publish/subscribe event bus with optional history.            |
| `MeshLoader`        | #4, #10    | Load and cache mesh files (STL, OBJ, PLY, DAE). Pure service, no actors. |
| `RobotManager`      | #1, #11   | Load URDF, manage robot lifecycle, own robot instances. No Qt signals. |
| `StateHandler`      | #5        | Subscribe to ROBOT_STATE. Update kinematic model and transform registry. Single owner of runtime state updates. |
| `CommandHandler`    | #7, #5    | Route commands (joint, cartesian, mode switch) to active robot. |
| `SimulatedRobot`    | #5        | Execute commands in simulation. Solve IK. Publish state. Pure Python. |
| `RealRobot`         | —         | Bridge to hardware via RTDE. Qt used internally for thread-safe driver communication. |

---

## The UI Layer (Pure Presentation)

| Component               | Responsibility                                                                                |
| ----------------------- | --------------------------------------------------------------------------------------------- |
| `MainWindow`            | Create services and engine. Wire components. Subscribe only to window-level events (errors).  |
| `UIBuilder`             | Create all menus, panels, docks.                                                              |
| `JointControlPanel`     | Display sliders for each joint. Publish `JOINT_COMMAND`. Subscribe to `ROBOT_STATE` for display. |
| `CartesianControlPanel` | Display sliders for X,Y,Z,RX,RY,RZ. Publish `CARTESIAN_COMMAND`. Subscribe to `ROBOT_STATE` for display. |
| `RobotConnectionPanel`  | IP input, Connect button, Mode selector. Calls `RobotManager` for commands. Subscribes to `CONNECTION_ESTABLISHED`, `CONNECTION_LOST`, `MODE_SWITCHED` for display. |
| `MotionContainer`       | Combine connection panel + Joint/Cartesian control tabs.                                      |
| `RobotsMenu`            | Show current robot (read-only). Subscribe to `ROBOT_LOADED`.                                  |
| `FileMenu`              | Load URDF, Save Screenshot, Exit.                                                             |

---

## The Twelve Principles (Summary)

| # | Principle | Discovered From |
|---|-----------|-----------------|
| 0 | Return to Static | Need: I must still be here after the arm moves |
| 1 | Everything in URDF | Need: I must describe my robot and its world |
| 2 | Individuals Before Groups | Need: I need to move the arm in front of me first |
| 3 | Space = TransformRegistry | Need: I need to ask where any part of the arm is, and have the answer at once |
| 4 | Visualizer as Mind-Prying Tool | Need: I need to see the arm where it actually is |
| 5 | Movements as Models | Need: I must command the robot to move |
| 6 | Change Code and Run | Need: I need to reach my arm as soon as possible, not via a long toolchain |
| 7 | Event-Driven, No Polling | Need: I need to watch the arm from several places at once, and to add a place of my own |
| 8 | Time = StateChannel | Need: I need to watch the arm from several places at once, and to add a place of my own |
| 9 | Single Process, Single Memory Space | Need: I only have one arm to be controlled by one computer |
| 10 | UI Separate from Services | Need: I need controls to interact with the robot |
| 11 | One Arm Per Scene | Need: I should not be confused by other arms in the scene but the one I am commanding |

Each principle was not chosen. It was demanded by a need that arose
during the derivation. This is what makes the architecture honest.

---

## The Full Event Flow (Concise)
```
User moves slider
↓
UI Panel publishes COMMAND event
↓
StateChannel distributes event
↓
CommandHandler receives, routes to active robot
↓
Robot executes command, publishes ROBOT_STATE
↓
StateHandler receives ROBOT_STATE (single owner)
↓
StateHandler updates KinematicModel → recomputes FK
↓
StateHandler updates TransformRegistry → new link transforms
↓
TransformRegistry notifies callbacks
↓
KinematicDisplay sets _needs_render = True
↓
VisualizerEngine 60Hz timer checks flag → renders if dirty
↓
ROBOT_STATE also received by UI panels
↓
UI panels update slider positions and value labels
```

**No direct calls between UI and model. Single owner of state updates.
Every redraw either draws now or marks dirty; marking dirty is what
guarantees a frame will be drawn.**

---

## Data Flow Diagram

![Hatch Data Flow](images/hatch_data_flow_diagram.png)

---

## Directory Structure
```
hatch/
├── core/
│ ├── urdf_preprocessor.py # Scene composition from .xacro files
│ ├── mesh_loader.py # Pure mesh loading service
│ ├── robot_manager.py # Robot lifecycle (no Qt)
│ ├── command_handler.py # Command routing
│ ├── state_handler.py # Single owner of model + registry updates
│ ├── mode.py # Mode enum
│ ├── kinematics/
│ │ ├── kinematic_model.py # URDF parsing, FK, true root detection
│ │ ├── ik_solver.py # IK solver wrapper with base compensation
│ │ ├── unified_ik_solver.py # One analytical IK, URDF-driven
│ │ └── geometric_extraction.py # Axes and offsets; refuses out-of-class
│ └── world_state/
│ ├── transform_registry.py
│ ├── state_channel.py
│ └── event_types.py
│
├── drivers/
│ ├── robot_interface.py # Plain ABC (no Qt)
│ ├── base_robot_arm.py # Driver-internal ABC (no Qt)
│ ├── simulated_robot.py # Pure Python simulation
│ ├── real_robot.py # Hardware bridge (Qt for signal handling)
│ ├── ur_rtde_bridge.py # RTDE driver (Qt signal holder)
│ └── camera/ # Camera and scanner capture drivers
│
├── displays/
│ └── kinematic_display.py # VTK visualization
│
├── viz/
│ └── visualizer_engine.py # VTK render window, grid, camera
│
├── ui/
│ ├── main_window.py # Application entry point
│ ├── ui_builder.py # Menu and dock construction
│ ├── menus/
│ └── panels/
│
├── assets/
│ ├── scenes/ # Scene-defining URDF files
│ ├── robots/ # Robot URDFs and meshes
│ ├── sensors/ # Sensor URDFs and meshes
│ └── tools/ # End-effector URDFs and meshes
│
└── docs/
├── architecture.md # This document
└── user_guide.md # Getting started guide
```
---

## Closing

It was not designed. It was derived — a need demanded a principle, the
principle demanded a component, and the next need arose from what that
component could not do. This document traces that chain.

---

*Hatch (孵) 🐣 From first principles, everything grows*


