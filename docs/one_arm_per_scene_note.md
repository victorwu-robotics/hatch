# One arm per scene — the decision, and the code that does not yet honour it

Decision recorded. Nothing applied. The second half of this note is an
obligation, not a finding: the loading code must be made consistent with the
claim before the claim is published.

## The decision

The need, in the user's words:

> I should not be confused by other arms in the scene but the one I am
> commanding.

Two readings were on the table. **(a)** any number of arms may be present in
the scene, one is commanded. **(b)** a second arm chain is refused at load.

**(b) is chosen now. (a) is deferred to the extension stage.** The need is
general; the principle is deliberately narrower than the need, and says so.
(b) is narrower than the need in a way that costs something: it refuses a
second arm's *presence*, while the need only asks about *command*. A cell
with two arms where one is being commissioned is legitimate, and (b) will
not load it. That is the reason to reach (a) early, not a reason to publish
the current behaviour as a rule.

## The present behaviour is undefined — not "first in order"

Considered and rejected: documenting the current behaviour as the rule, i.e.
"more than one arm is permitted, but only the first in scene order takes
command". **That sentence is false.** There is no single rule to state. There
are three tiebreakers on three paths and they do not agree.

1. **Within one file** — first movable joint in document order. *Measured.*
2. **Across loads** — last loaded wins.
   `ui/main_window.py:201-222` calls `simulated_robot.set_kinematic_model(model)`
   on every `ROBOT_LOADED`, unconditionally. *Read.* The opposite of (1), and
   this is the path the UI uses.
3. **The old panel is never torn down.** `_setup_motion_container` builds a
   new `MotionContainer` and a new dock per load; `removeDockWidget` appears
   nowhere in `main_window.py`. Two assets, two live "Motion Control" docks.
   The older one still publishes to the same channel while the command sink
   points at the newer model. *Read.* The old `StateHandler` is also never
   unsubscribed from `ROBOT_STATE`, so both models keep taking state updates
   — *derived*, not measured.

Underneath all three: `drivers/simulated_robot.py:102` is
`move_joints(positions: List[float])`. **No addressee.** A panel publishes a
bare `JOINT_COMMAND` onto a shared channel. Which arm moves is therefore not
a property of the scene URDF at all — it is a property of load history and of
which window was clicked.

**Nor is this confined to two arms.** `core/robot_manager.py:270-277`
publishes `ROBOT_LOADED` for every successful `load_robot`, with no
discrimination between arm, tool, sensor or scene, and `_on_robot_loaded`
guards only on `model is None`. Opening any second file rebinds the sink and
adds a dock — including a file with no movable joints at all. *Read; the
consequence for a tool file is derived, not measured.*

So the honest statement available today is not a rule but a hazard:

> Hatch does not define which arm takes command when a scene contains more
> than one arm chain. Such a scene is undefined behaviour.

The difference matters. Documenting a **rule** is a promise: document order
becomes public API and cannot later be fixed without breaking whoever relied
on it — exactly what `mesh_path_resolution_note.md` refuses, an implicit
search path made load-bearing. Documenting a **hazard** is honest today and
leaves the fix open.

The mission test agrees. A beginner would have to already know "first in the
file wins" before their first jog to be safe. A refusal teaches itself.

## What was measured

A scene holding two complete arm chains (UR10 + FR5, each anchored to a common
`world` link) was loaded through the real `KinematicModel`, not a
reimplementation.

**It loads. No refusal is raised.** Twelve movable joints.

Then the same scene was built twice, differing only in include order, and the
same six-element joint vector was passed to `update_state` — the form the jog
panel sends:

| include order | arm that received the vector | `true_root` (IK reference) |
|---|---|---|
| UR10 then FR5 | UR10 | `ur_base_link_inertia` |
| FR5 then UR10 | FR5 | `fr_base_link` |

Same scene content, same command, **different arm moves**. The tiebreaker is
document order, and it is silent. This is the mesh-path failure class exactly:
*order as a silent tiebreaker*. This table is evidence of a defect, **not** a
specification to be documented.

**A correction to my earlier claim.** I recorded the positional-binding hazard
as *latent* because tools, sensors and scenes contain zero movable joints
today. That is still true of attachments. It is **not** latent for a second
arm — with two arms in one file it is live, and the measurement above is it
firing.

Also measured: a name-keyed dict addresses the second arm correctly today
(`fr_j1`, `fr_j2` set and returned through `compute_fk`, 23 links). So **(a)
needs no new kinematic model** — previously derived from reading, now measured.
A dormant arm is scenery, like a tool.

## What was read, not executed

`RobotManager` needs `vtk` and the window needs Qt, both absent here, so these
are read from source:

- **No arm-count guard exists** anywhere in `core/` or `ui/`.
- `core/robot_manager.py:148-150` — a duplicate `asset_id` is auto-suffixed
  (`ur10_1`). Asset-generic and correct for tools; it is also what lets a
  second arm through without a word.
- `core/robot_manager.py:245-247` and `:265-266` — `current_asset_id` is set
  unconditionally on every load.
- `core/kinematics/kinematic_model.py:383-388` — `_find_first_moving_joint`
  returns the first movable joint in document order. Line 337 makes it the
  `true_root`, so the IK reference inherits the order dependence.
- `kinematic_model.py:462-469` and `:622-625` — an array binds positionally
  over every non-fixed joint, guarded only by `if i < len(q)`. A short vector
  is accepted, not refused.

The loud refusals in `unified_ik_solver.py` (`UnsupportedArmError`) are the
behaviour to imitate. Hatch already knows how to refuse out-of-class geometry;
it does not yet refuse out-of-class *scenes*.

## The shape the refusal must take

**Enumerate, then refuse — naming the chains.** Not "take the first".

Checked at load or selection, **outside** the kinematic model and outside the
solver. The model's job is to describe a chain it was handed; deciding which
chain the operator is commanding is not its job.

This shape is chosen so that (a) later is one branch replaced: enumerate,
then *select* instead of refuse. Nothing else moves.

The rebind and the stale dock are a **separate defect** from arm count and
survive (b): they fire on any second file. Fixing arm count does not fix them.

## Why the claim and the loader are one piece of work

`CONSTITUTION.md:379` — *"A constitution that is not enforced is worse than no
constitution — it teaches the reader to ignore rules."* The same holds for an
architecture. Publishing "one arm per scene" while the loader accepts two
teaches the reader that the documents are aspirations.

## The tests that prove it

1. A scene with two arm chains is **refused, and the message names both
   chains**. A fix that silently picks one passes a count assertion and fails
   this one.
2. A scene with one arm plus static geometry loads **unchanged** — the
   non-degeneracy guard. This is every scene in `assets/` today.
3. Swapping include order in a two-arm scene must not change which arm is
   commanded, because the scene must not load at all.
4. A short joint vector is refused rather than partially applied.
5. Loading a second asset must not leave a second live motion panel, and must
   not rebind the command sink of the first. This one is about assets, not
   arms, and (b) does not cover it.

Run the full 229 plus these. The GUI check is the user's.

## Deliberately not decided

Where a future selection is *declared* — scene attribute, load argument, or UI
choice. Deciding it now would design (a) while claiming to defer it.
