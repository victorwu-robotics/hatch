# Rescued from philosophy.md — staging file, delete once placed

When `philosophy_v2.md` replaces `philosophy.md`, four things leave philosophy
because they answer another document's question. They existed **nowhere else**.
This file holds them verbatim so the move is not a deletion. Each section says
where it belongs. Nothing here is applied.

---

## R1. To `CONSTITUTION.md` — the scene-composition rules

These are rules, not motive, so they belong with the other refusals. The last
row of the second table has been split in two: the old single row conflated a
future registry override with a tool mechanism that already exists.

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

## R2. To `architecture.md`, `### The True Kinematic Root`

Architecture already states the detection rule in prose. What it lacks is the
worked example and step 4 — the sentence that says the full chain is kept for
visualization. That sentence is why the display can show the arm on its offset
base while the solver works in the true-root frame. Do not lose it.

### The True Kinematic Root

The URDF standard implicitly assumes `base_link` is the kinematic root. Many real robots violate this assumption.

**Example: Universal Robots UR10**
```
world
└── base_link (mounting point, first link)
└── base_inertia (fixed joint, 180° rotation about Z)
└── shoulder_pan_joint (FIRST MOVING JOINT)
```

The true kinematic root is the parent of the first moving joint — `base_inertia`, not `base_link`. The 180° rotation means the entire kinematic chain is flipped relative to `base_link`. Using `base_link` as the kinematic root produces wrong inverse kinematics.

Hatch detects the true root automatically:

1. Traverse all joints. Find the first one with type `revolute`, `continuous`, or `prismatic`.
2. Its parent link is the true kinematic root.
3. All kinematics are computed relative to this root.
4. The full transform chain (`world` → `base_link` → `base_inertia` → ...) is preserved for visualization.

---

## R3. To `architecture.md`, `### Sensor Calibration` under Limitations

**This one is urgent.** The corrected text was Appendix B.3 in philosophy,
applied and pushed in `b16da50`. Deleting Appendix B removes it, while
architecture still says there is "no mechanism to override URDF transforms with
calibrated values". The repo would go from two documents disagreeing to one
document stating a falsehood unopposed. Replace architecture's paragraph with
this, in the same commit that installs `philosophy_v2.md`:

> Camera extrinsics are assumed to match the URDF; there is no hand-eye
> calibration and no way to refine them.
>
> For the tool, the override mechanism exists — `set_tool_transform`, honoured
> by the IK adapter and tested — but nothing produces the value: no calibration
> procedure, no persistence, no UI. For applications requiring precise spatial
> accuracy, pre-calibrate your URDF transforms before loading.
>
> The designed approach is recorded in `sensing_funnel_design.md`.

---

## R4. The closing duplication — resolve on architecture's side

Both documents currently end with the same quote and the same mission
sentence. The reasoned split: the quote about what a platform will not do, and
the mission of making one robot's mind transparent, are both statements of
*why* — they stay in philosophy. The claim "It was not designed. It was
derived" is architecture's own claim and stays there. So when you amend
architecture, drop the duplicated quote and mission sentence from its Closing
and let it end on the derivation.
