# Hatch Constitution

> *"A platform is not defined by what it can do. It is defined by what it
> will not do — and why."*

This file is the operational contract for Hatch. It is short on purpose.
It is allowed to be terse. It is not allowed to be wrong.

Every commit that changes behavior must check this file first. If the change
affects a rule in this file, the rule must be updated in the same commit.

---

## Part 1 — The Twelve Principles

Each principle was discovered from a need, not chosen from convention.
See `architecture.md` for the need that demanded each.

| # | Principle | In one sentence |
|---|-----------|-----------------|
| 0 | Return to Static | Stillness is the state to return to; a stop is mandatory and never queues. |
| 1 | Everything in URDF | The URDF is the single source of truth for the scene. |
| 2 | Individuals Before Groups | One arm answers me before anything larger is asked for. |
| 3 | Space = TransformRegistry | All relative poses in one place, lazily evaluated. |
| 4 | Visualizer as Mind-Prying Tool | The 3D view reads state; it does not control. |
| 5 | Movements as Models | Trajectories and commands are data, not side effects. |
| 6 | Change Code and Run | Edit and run; no build step between the code and the arm. |
| 7 | Event-Driven, No Polling | Components communicate via events; no timer finds out what an event already says. |
| 8 | Time = StateChannel | All events in one place, publish/subscribe, ordered by arrival. |
| 9 | Single Process, Single Memory Space | No serialization, no distributed nodes, no network overhead. |
| 10 | UI Separate from Services | UI publishes and subscribes. It holds no business logic. |
| 11 | One Arm Per Scene | Many assets, one commanded arm; a second arm chain is refused at load. |

---

## Part 2 — The Purist's Question

Before adding any dependency, formalism, or abstraction, ask:

1. Do I understand this fully, or only how to use it?
2. Is there a simpler representation that is more human-understandable?
3. Am I solving a problem I actually have, or someone else's problem?
4. If this disappeared tomorrow, could I rebuild it from first principles?

If any answer is "no," the addition does not belong in Hatch.

---

## Part 3 — Repository Structure
hatch/
├── core/ Services: no Qt, no UI, no visualization.
│ ├── kinematics/ URDF parsing, FK, IK.
│ └── world_state/ TransformRegistry, StateChannel, EventTypes.
├── drivers/ Robot hardware bridges and simulation.
├── displays/ VTK visualizations. Read-only observers of state.
├── viz/ VTK render window, camera, grid. The render engine.
├── ui/ Qt widgets. Presentation only. Publishes events.
├── utils/ Shared utilities: PackageResolver, XacroExpander.
├── assets/ Default shipped assets (see Part 4).
├── docs/ All documentation, including this file.
└── tests/ Automated tests (when they exist).


**Dependency rule:**
- `ui/` may import from `core/`, `displays/`, `drivers/`, `utils/`.
- `displays/` may import from `core/`, `viz/`, `utils/`.
- `drivers/` may import from `core/`, `utils/`.
- `core/` may import from `utils/` only. Never from `ui/`, `displays/`, `drivers/`.
- `utils/` may not import from `core/` or anything above it.

If you need an exception, the exception is a design smell. Document it here.

### Event payload contracts

Every `EventType` in `core/world_state/event_types.py` must document its
payload schema as a comment next to the constant. Example:

    ROBOT_LOADED = "robot_loaded"
    # Payload: { asset_id: str, urdf_path: str, kinematic_model: KinematicModel }

Publishers must emit exactly these keys. Subscribers must read exactly these
keys. No string literals for keys; use the documented names.

## Part 3.5 — The Kinematic Boundary

Every kinematic computation in Hatch — forward or inverse, extraction or evaluation — operates on **exactly one thing**: the 6R chain of the arm.

The 6R chain has exactly two boundaries:

- **The true root** — the parent link of the first movable revolute joint.
- **The flange** — the child link of the last movable revolute joint.

Everything before the true root (the world frame, mounting plates, pedestals, fixed base transforms) and everything after the flange (fixtures, tools, sensors, TCPs, grippers, camera mounts) is a **fixed transform the user defines and the controller composes**.

Hatch's kinematic layer does not read these outer transforms, does not produce them, and does not depend on them. They are not part of the model, not part of the geometry, and not part of the solver.

### 1. The contract

| Layer | Transformation | Owner |
|---|---|---|
| World → true root | Fixed transform | User / controller |
| True root → flange | The 6R chain | **Hatch** |
| Flange → TCP | Fixed transform | User / controller |

The solver's interface is exactly the middle row:

- **FK:** `q → T_flange_in_true_root`
- **IK:** `T_flange_in_true_root → q`

A user who wants TCP-level control composes the outer two transforms themselves:

```
T_TCP_in_world = T_world_in_true_root · T_flange_in_true_root · T_TCP_in_flange
```

and passes only `T_flange_in_true_root` to the solver. The solver never sees the TCP. The solver never sees the world.

**Where the boundary sits.**

- **The true root** is the parent link of the first movable revolute joint.

- **The flange** is the **tool mount link** — the link at which tools attach. This is the end of the fixed-joint chain that follows the last movable revolute joint. It is a property of the arm's mechanical description, not of any specific tool.

The distinction matters. The **last movable revolute joint's child** is a kinematic reference point — where the sixth joint's frame sits. The **tool mount link** is a physical mounting surface — where a tool bolts on. On many industrial arms these are separated by one or more fixed joints (a mounting plate, a short adapter), and the distance between them is the arm's short **`d₆`** — the flange offset. The IK derivation uses the flange offset, not the distance to the kinematic reference point, because the tangency condition in the derivation is about where the tool attaches, not about where the joint frame happens to sit.

The tool itself is **beyond** the flange. A user who attaches a gripper, a welder, or a camera changes `T_TCP_in_flange`; the flange, the flange offset, and the 6R chain are unchanged. This is what makes the solver reusable across tools.

In most URDFs, the tool mount link is the child of a fixed joint named `tool` or `flange`, or the last revolute joint's child directly if the URDF has no fixed joints past J6. The `KinematicModel` identifies it once, when the model is loaded, and exposes it via `get_flange()`.

### 2. Why this is a rule, not a convention

Three reasons:

**1. The 6R chain is the only thing the solver can solve.** Any analytical IK derivation for a 6R arm is a derivation about the six joint axes. The tool and the mounting are not part of the derivation. Feeding them into the solver adds nothing and removes the solver's ability to be reused across tools.

**2. It decouples tool changes from solver changes.** A user who swaps a gripper for a camera changes one fixed transform (flange → TCP). The solver, the geometry, and the joint limits are untouched. This is what makes the solver reusable.

**3. It makes the boundary testable.** The solver's correctness is a statement about the 6R chain. It can be tested by checking `FK(IK(T)) == T` for `T` in the flange frame. If the solver also carried the tool, the test would need to be parameterized by the tool, and the solver would be correct or incorrect relative to a tool choice, not relative to the robot.

### 3. What the rule forbids

- **No world-frame IK.** The solver does not take poses in the world frame.
- **No TCP-frame IK.** The solver does not take poses in the TCP frame. The flange is the boundary.
- **No implicit tool compensation in the solver.** If the solver needs a distance, it is the distance from P5 to the **flange**, never the distance from P5 to the TCP. The name of the field is `flange_offset`, not `tool_offset`.
- **No kinematic computation outside the true-root → flange boundary.** A function that takes a world pose or a TCP pose is not a kinematic function; it belongs in the controller layer.

### 4. The three layers

The boundary separates three concerns. They live in three layers, and the layering is what makes the rule enforceable rather than aspirational.

**Scene Model.** The URDF describes a whole scene — world, mounting, arm, fixtures, tool. The scene model reads the entire URDF, knows about every link and every joint, and answers scene-level questions: *"Where is link X in the world frame?"* It is correct for the scene model to know about the tool, because the tool is in the scene. This is Principle #1 ("Everything in URDF") in operation.

**Arm Chain Extraction.** Given the scene, the extractor identifies the 6R chain between the true root and the flange, and produces the geometric quantities the solver needs (axes as lines in space, wrist center, offsets, limits). The extractor reads the scene, but it produces an object that lives only at the boundary — it does not pass the tool or the world through to the solver.

**Solver.** Given the arm geometry and a flange pose in the true-root frame, the solver returns joint angles. It does not read the URDF, does not know what a tool is, does not know what a world frame is. Its inputs and outputs are entirely within the boundary.

| Layer | Reads | Produces | Knows about tool? |
|---|---|---|---|
| Scene Model | Whole URDF | Link transforms, scene graph | Yes — it is in the scene |
| Arm Chain Extraction | Scene Model | `ArmGeometry` (true root → flange) | No — it selects the chain |
| Solver | `ArmGeometry` + flange pose | Joint angles | No |

The layering is not a preference. It is what allows the scene model to be a general URDF reader — with fixtures, tools, sensors, and all — without violating the boundary. The scene model is allowed to know about the tool because it is not the solver. The solver is not allowed to know about the tool because it is the solver.

### 5. The API obligation

The scene model must expose the two boundary links so the extractor can find them without walking the scene graph itself:

- `get_true_root()` → the parent link of the first movable revolute joint.
- `get_flange()` → the child link of the last movable revolute joint.

The scene model may *also* expose convenience methods that reach past the flange — `tool_mount_link`, `get_tcp_pose()`, `forward_kinematics(q)` returning TCP — because those are legitimate scene-level questions. The obligation is only that the two boundary links are available, and that the extractor uses them rather than inferring the boundary from the URDF's fixed-joint structure.

The extraction layer must be the only place in the kinematic stack that reads the URDF's joint chain to determine what the arm is. Downstream code (the solver, and anything built on the solver) sees only `ArmGeometry`, never the URDF.

### 6. How this rule interacts with other parts

- **Part 1, Principle #1 ("Everything in URDF"):** the URDF is the source of truth for the scene model. The arm chain is a *selection* from the scene, not a replacement for it.
- **Part 3 (dependency rule):** the boundary convention is what makes `core/kinematics/` a self-contained module. It has no dependency on world-frame or tool-frame code, because it does not operate in those frames.
- **Part 7 (forbidden):** this section adds one concrete prohibition: **no kinematic computation outside the true-root → flange boundary.** A function that takes a world pose or a TCP pose is not a kinematic function; it belongs in the controller layer.

---

## Part 3.6 — What the URDF Describes

The scene is authored; runtime discoveries are not. These two tables say which
is which. Moved here from `philosophy.md`, which now answers only *why*.

### What Goes in the URDF

| Category | Examples | How It's Defined |
|----------|----------|------------------|
| Robot arm | UR10, UR5 | Links and joints (revolute, continuous) |
| Robot base position | Where the robot sits | Fixed joints from `world` to `base_link` |
| Fixed offsets | `base_inertia` 180° rotation | Fixed joints with rotation |
| Tools | Gripper, welding torch | Fixed joint to wrist, with mesh |
| Sensors | Camera, lidar, laser scanner | Fixed joint to mount point, with geometry |
| Environment | Table, conveyor, safety cage | Fixed joints from `world` with collision geometry |
| Mobile base | AGV, UGV | The robot base is at the end of a mobile platform chain |

### What Does NOT Go in the URDF

| Category | Why Not | Where It Goes Instead |
|----------|---------|----------------------|
| Detected obstacles | Discovered at runtime, not authored | `TransformRegistry` as DYNAMIC frames |
| People | Not design intent | `TransformRegistry` as DYNAMIC frames |
| Other moving robots | Separate agent, not part of this scene | Future: inter-robot communication |
| Point clouds from sensors | Raw sensor data, not scene definition | Sensor pipeline |
| Calibrated camera extrinsics | Refined at runtime | `TransformRegistry` override (future) |
| Calibrated tool working point | Refined at runtime | `KinematicModel.set_tool_transform` — exists; nothing produces the value yet |

---

## Part 4 — Asset Resolution

### The default assets location

`~/hatch/assets/` is where Hatch's own curated assets live. It is **always
searched**, regardless of `HATCH_PACKAGE_PATH`.

### The user override

`HATCH_PACKAGE_PATH` is a colon-separated (Unix) or semicolon-separated
(Windows) list of directories to search **in addition to** `~/hatch/assets/`.

Resolution order:
1. `~/hatch/assets/` (always)
2. Each directory in `HATCH_PACKAGE_PATH`, in order.

If `HATCH_PACKAGE_PATH` is unset, only `~/hatch/assets/` is searched.

### The URI form

Hatch accepts both `package://<name>/...` and `package://<category>/<name>/...`.
The resolver searches recursively and finds packages by name.

URI form is a consequence of where the user pointed the resolver, not a rule
Hatch imposes.

### The default assets (Tier 1)

Curated, tested, and guaranteed to load:
- Robots: UR10, FR arms, [third arm TBD]
- Sensors: Intel RealSense D435

Everything else in `assets/` is either:
- **Experimental** — present, may not work.
- **Example** — used by docs, not shipped.

---

## Part 5 — Naming Conventions

### Files
- Python modules: `snake_case.py`
- Markdown docs: `snake_case.md` in `docs/`
- URDF files: `<robot_name>.urdf` for singles, `<robot_name>.urdf.xacro` for
  composed scenes.

### Frames
- `<asset_id>_<link_name>` for registered frames. Example:
  `ur10_nominal_base_link`.

### Commits

`<scope>: <one-line summary>`

`<why this change was needed>`
- Principles: #`<n>`, #<`n>`
- Docs: `<files updated>`
- Smoke test: `<what was loaded, what passed>`


The `Smoke test:` line is mandatory for any commit that changes code.

---

## Part 6 — The Smoke Test

Before any commit that touches code, run:

```bash
python -c "import core.robot_manager; import core.kinematics.kinematic_model; print('imports ok')"
python -m ui.main_window
```

The smoke test must verify:

The import check prints imports ok.

python -m ui.main_window launches without a stack trace.

Loading assets/robots/ur_description/urdf/ur10_nominal.urdf completes
and the joint sliders appear in the Motion Control dock.

Loading assets/scenes/my_arm.urdf.xacro completes and the joint
sliders appear.

No ERROR or WARNING lines appear in the console, except the known
URIKSolver base_offset warning (tracked separately).

If any of these fail, the commit is not ready.

This is the single rule that catches the most bugs. Every merge wound in the
2026-09 session was caught by this test.

## Part 7 — Forbidden in This Repository

Quaternions in the public API. Rotation vectors only.

A timer that asks whether something has changed, in any layer.

Configuration file formats before pain points are proven.

Multi-robot coordination (Principle #2).

Motion planning (unless added as an extension, per philosophy.md).

Silent fallbacks. Every fallback logs at WARNING or higher.

Silent early returns from event handlers. If a required payload key is
missing, log a WARNING with the event name and the missing key.

String literals for event payload keys in publisher or subscriber code.
Keys are part of the event contract and must be documented in
event_types.py.

Committing code that references an undefined name.

Committing a function signature change without updating every call site.

## Part 8 — Required

Every source file has a header docstring stating its purpose and the
principle(s) it serves.

Every new public function has a /docs/api entry (once /docs/api exists).

Every change to behavior updates this file if a rule is affected.

Every commit updates CHANGELOG-harness.md.

Every fallback logs why it fell back, with enough context to identify the
specific input.

## Part 9 — Known Gaps

Hatch is honest about what it does not do. These are tracked, not forgotten:

Error handling: no severity levels, no structured recovery.

Configuration management: no config file format yet.

Sensor calibration: no hand-eye, no TCP, no intrinsics.

Automated tests: the kinematic kernel, the simulated driver and the Cartesian
panel are covered; the joint panel, `TransformRegistry` and the visualizer are
not. Collection must be scoped — see `architecture.md` Part Eight.

Robot topology: serial chains only; no parallel or closed-loop robots.

URI prefix handling: package://robots/... works, but the prefix is a
historical artifact; may be normalized in the future.

IK solver: URIKSolver.__init__ keyword mismatch (base_offset) tracked
as the next harness task.

## Part 10 — How This Document Changes

This document is not sacred. It changes when a rule is proven wrong.

When you change this document:

Change one rule at a time.

Explain why in the commit message.

Update the affected code and docs in the same commit.

A constitution that is not enforced is worse than no constitution — it
teaches the reader to ignore rules. Enforce or delete.

## Part 11 — Worked Examples

Example 1: Fixing the ROBOT_LOADED payload mismatch (2026-09-29)
Symptom: After loading a robot, joint sliders did not appear.
The 3D view rendered the robot correctly.

Diagnosis:

core/robot_manager.py published ROBOT_LOADED with key 'model'.

ui/main_window.py:_on_robot_loaded read key 'kinematic_model'.

The subscriber's guard if model is None: return skipped
MotionContainer creation without logging anything.

The mismatch was invisible because nothing failed; the handler
just returned early.

Fix: Change the publisher to emit 'kinematic_model' (matching
the semantic name used by the subscriber and the class KinematicModel).

Principle served: #7 (Event-Driven), #8 (Time = StateChannel).

Rule derived: Event payload keys are a contract. Document them in
event_types.py. Forbid silent early returns from event handlers.

Hatch (孵) 🐣 — built to understand, built to see.


