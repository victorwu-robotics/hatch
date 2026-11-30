# Frame visibility — a stale-pose defect, and a name that understates the panel

Two defects reported by the user. Mechanism read from source, not exercised
on hardware or in the GUI. Nothing applied.

## What was reported

1. The panel is called *Joint Frames* but shows **all** frames, links
   included. It should be a frame panel, not a joint panel.
2. Choosing a frame in the panel does not bring its readout and its axes up
   to date. They stay as they were until a frame change triggers an update.

## The mechanism

Three facts, in `displays/joint_frame_display.py`:

- **`:87-89`** — `attach()` reads the registry and positions every axes actor
  **once, at load time**, then hides it.
- **`:191-196`** — `_on_transform_updated` repositions an actor only when the
  changed frame matches *and* `info['visible']` is true. Hidden frames are
  skipped.
- **`:134-140`** — `set_joint_visible(name, True)` sets visibility and calls
  `Render()`. It **never repositions the actor**.

Together: a frame shown after the arm has moved is drawn at its **load-time
pose**, and stays there until that particular frame's transform changes while
it is visible. `set_tcp_visible` at **`:142-147`** has the same hole.

Skipping hidden frames is correct economy and should stay. The defect is only
the missing position-on-show.

## What is not broken

- `set_scale` (`:149-157`) and `set_thickness` (`:159-169`) modify existing
  actors rather than recreating them, so positions survive both.
- The readout does refresh, within 100 ms, because the panel polls. Its lag is
  bounded and small. The axes lag is unbounded — it waits for motion. The two
  were reported together; only the axes are seriously wrong.

## A correction to `render_loop_design_note.md`

That note said the panel's event subscription already covers the need and the
100 ms timer is redundant. **As deployed that is false.**
`ui/main_window.py:227` constructs `JointFramePanel(self.robot_manager._joint_display)`
with no `state_channel`, so the subscription at panel `:29` never happens. The
poll is the only refresh path in the running application.

Removing the poll before wiring the event would freeze every readout in the
panel. The order below is therefore not a preference.

## The fix, in this order

**1. Position on show.** In `set_joint_visible` and `set_tcp_visible`, when
turning a frame on, read the registry and place the actor before drawing. A
few lines, in the display, where visibility changes. Not a refresh call in the
panel: the panel should not have to know that the display holds actor
positions.

**2. Refresh the newly-shown label.** `_on_toggle` (panel `:128-133`) makes the
label visible but leaves its text empty until the next poll. One refresh call
so the number arrives with the checkbox.

**3. Wire `state_channel`** at the construction site, and confirm the readouts
follow motion with the poll disabled.

**4. Remove the 100 ms poll** (panel `:23-25`). Only after 3.

**5. Rename, last, with no behaviour change in the same commit.** It touches
33 sites; landing it together with the fixes makes a regression impossible to
attribute. This is a judgement call — doing it first means the fixes are
written in the new names — but attributability is worth more here.

## The rename

The code already agrees with the user. The panel docstring says "pose data for
all frames"; the display comment says "Build frame list from ALL links (not
just arm chain)"; `get_joint_names()` returns `J:` / `L:` prefixes. Only the
name still claims otherwise. Keep the prefixes — they carry real information.

Proposed: `ui/panels/frame_panel.py` / `FramePanel`,
`displays/frame_display.py` / `FrameDisplay`, dock and panel titles "Frames",
`robot_manager._frame_display`, `get_frame_names()`, `set_frame_visible()`,
`self.frame_axes`.

**33 reference sites across 7 files:** the two files themselves,
`core/robot_manager.py`, `ui/main_window.py`, `drivers/real_robot.py`, and the
two diagram scripts `docs/hatch_architecture_diagram.py` and
`docs/hatch_diagrams.py`.

**The trap.** `drivers/real_robot.py:183` defines its own unrelated
`get_joint_names()`. It is a name collision, not a reference to this panel. A
global rename would change the driver's public API. This is not a `sed` job;
each site needs reading.

## The rule this exposes

`set_joint_visible` draws immediately using **last-known** data. So the rule
proposed in `render_loop_design_note.md` — every redraw either draws now or
marks dirty — is incomplete. Drawing now is only correct if it reads current
state first.

Candidate wording, for the architecture document, not applied:

> Every redraw either draws now or marks dirty; marking dirty guarantees a
> frame will be drawn; and a redraw reads current state, not last-known state.

Same failure class as the stale-pose measurement in
`sensing_funnel_design.md:248` — 50 mm/s for 40 ms is 2.00 mm — triggered here
by a checkbox instead of a clock.

## The tests that prove it

1. Move the arm with a frame hidden, then show it. Its actor is at the current
   pose, not the load-time pose. A fix that only refreshes the label passes a
   readout assertion and fails this one.
2. The same for the TCP frame.
3. With the poll removed and the event wired, a readout follows motion.
4. With the arm still and the panel open, no periodic refresh runs.
5. `RealRobot.get_joint_names()` is unchanged after the rename.

The GUI checks are the user's. 1 and 2 can be asserted on actor transforms
with a stub renderer, the way `ui/panels/test_cartesian_control_panel.py`
already binds panel methods to stubs; `set_joint_visible` calls
`GetRenderWindow().Render()`, which a bare `vtkRenderer` cannot serve.

## Not decided

Whether the panel keeps a per-frame refresh or refreshes all visible labels on
any state event. The current code refreshes all visible labels, which is
simpler and cheap at these counts.
