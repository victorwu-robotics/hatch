# The render loop — a proposed change, and the invariant it needs

Proposed by the user, not implemented. Nothing applied to the code.

## The proposal

The clock should start when a transform changes and stop once everything has
settled, instead of running at 60Hz for the lifetime of the application. Then
there is no poll while the arm is still, and #7 needs no exception.

## The invariant that makes it safe

**Whoever marks dirty must also guarantee the clock is running.** Both acts
belong to the setter, the only party that knows a change happened.

If starting the clock lives anywhere else, a change arriving just after the
"nothing dirty" check stops the clock, and the picture freezes while the arm
keeps moving. That is the worst failure for the need in Part Six. With the
invariant, stopping is safe however the two interleave.

"Settled" is then a tick where no display is dirty. The cost is one extra tick,
16 ms, after the last change. That is the whole hysteresis.

## Why a frame boundary is needed at all

One `Render()` redraws the whole window, and many transforms change during a
single move. Drawing at each change would draw the arm half-updated,
repeatedly. So a clock is still needed *while moving* — it just should not
exist while still. Derived from the code's structure, not measured.

## What was measured

`viz/visualizer_engine.py:454-473` — `QTimer` at 16 ms, a loop reading
`_needs_render`, one `Render()`, flags cleared. It does poll.

**The flag has exactly three setters:**

- `displays/kinematic_display.py:410`
- `displays/kinematic_display.py:443`
- `displays/pointcloud/camera_pipeline.py:177`

Everything else already draws immediately and waits for no tick: nine
`self.render()` calls inside `visualizer_engine.py` (grid, background, camera
presets, axes) and four direct `Render()` calls in
`displays/joint_frame_display.py` for visibility toggles. So nothing relies on
the always-on clock as a fallback, and three setters is the complete list of
what must learn to start it.

**The pattern already exists in Hatch.** `camera_pipeline.py:128` starts its
timer at 33 ms when streaming begins and `:135` stops it when streaming ends.
The proposal is that existing discipline applied to the render clock, not a
new idea.

## A second poll, found beside it

`ui/panels/joint_frame_panel.py:23-25` starts a 100 ms timer calling
`_refresh_poses`, and `:29` also subscribes to `ROBOT_STATE` to call the same
method. So the panel refreshes on every state event *and* ten times a second
regardless. `_refresh_poses` builds a scipy `Rotation` per visible label, so
this is real work while the arm is stationary.

This is a plain violation of #7 in the UI layer, unrelated to the render
clock. **But the subscription is never wired:** `ui/main_window.py:227`
constructs the panel without a `state_channel`, so the poll is the only
refresh path in the running application. Removing it before wiring the event
would freeze every readout. See `frame_visibility_note.md` for the order, and
for a separate stale-pose defect in the same panel.

## The rule that replaces "Single render path"

There is no single render path, and there should not be one:

- a one-off change — hide a frame, change the background — draws once, now;
- continuous motion changes many transforms per frame, so it runs a clock for
  as long as it lasts.

The rule a reader can apply: **every redraw either draws now or marks dirty,
and marking dirty guarantees a frame will be drawn.** True today because the
clock always runs; true after the change because of the invariant. The rule
survives the change, which is why it belongs in the document now.

## The tests that prove it

1. With the arm still, the clock is not running. A test that only asserts "no
   redraw when still" passes against today's code and misses the point.
2. A transform change with the clock stopped produces a frame.
3. A change arriving immediately after the settle check still produces a
   frame — the invariant, and the case a naive implementation fails.
4. A burst of changes within one tick produces one redraw, not one per change.

## Not decided

Whether the display holds a reference to the engine or receives a
`request_render` callable at registration. The callable keeps the dependency
one-way, but that is a code decision, not an architectural one.
