# Mesh path resolution — a measured defect, and a proposed fix

Found while asking how to stop requiring `package://`. Nothing applied.
Two experiments run against the real code, not a reimplementation.

## What was measured

`KinematicModel._resolve_mesh_path` already handles absolute, `file://`,
relative, and a package-dir search. **`package://` is not required today.**
But relative resolution uses the *top-level* file's directory, never the
*declaring* file's.

**Test 1 — `.urdf` scene.** An included asset declares `meshes/part.stl`.
A different file with the same relative name exists beside the scene.
Resolved to the scene's file. Content check returned `SCENE_WRONG` when the
asset declared `ARM_CORRECT`. No warning.

**Test 2 — `.xacro` scene, the format actually used.**
`core/robot_manager.py:164` writes the expansion to
`/tmp/hatch_preprocessed.urdf`, so `urdf_path.parent` is `/tmp`. The
"relative to URDF" fallback is effectively dead; resolution falls through to
a first-match search over package dirs. Same wrong file, silently.

So Hatch has already replaced an explicit namespace with an **implicit search
path** — order-dependent, undeclared, quiet when ambiguous. Worse than
`package://`, not better. And a `.urdf` scene and a `.xacro` scene resolve the
same reference differently.

## Why `package://` exists

A flat global namespace removes the need to know which file a reference came
from. Relative paths require exactly that knowledge. The expander **has** it:
`utils/xacro_expander.py:306-309` parses `resolved`, then calls
`_process_element(included_root, resolved.parent)`. The declaring directory is
in scope at the splice and is then discarded.

Same discarded provenance the asset-boundary rule needs. One missing fact,
two consequences.

## Proposed fix, in this order

**C — make ambiguity loud.** `_find_existing` returns the first candidate that
exists. If a relative name matches in more than one root, refuse and list the
candidates. Few lines, no behaviour change otherwise. Make the failure honest
before making it correct.

**A — resolve at expansion time.** In `_process_element`, which already
receives `current_dir`, rewrite a non-URI mesh filename to absolute against the
*declaring* file. No new attribute, no XML namespace, no side-car map.
Caveat: the expanded artifact then holds absolute paths — acceptable for a
throwaway in `/tmp`, never to be saved into `assets/`.

**B — stop the `/tmp` masquerade.** Unique name inside the scene directory, or
pass the original scene path as a separate base directory. The fixed filename
`hatch_preprocessed.urdf` also collides between runs.

**Keep `package://` working.** Vendor URDFs use it and must load unmodified —
each asset's URDF is authoritative about itself. "Drop" means *stop requiring
it*. Then the document can say: your own URDF need never mention a package;
put the mesh beside the file that declares it. Today that sentence is false.

## The test that proves it

Two files, same relative name, different roots; assert the declaring file's
mesh is chosen. A naive fix passes the single-file case and fails this one.
Second assertion: a `.urdf` scene and a `.xacro` scene must resolve identically.
Touches the expander, so run the full 229 plus the new cases; GUI check is the
user's.

## Open question, unanswered

C alone first — a loud refusal, no behaviour change — or the whole design at
once? Also unrecorded: whether the user wants this fixed at all before the
documents are settled.
