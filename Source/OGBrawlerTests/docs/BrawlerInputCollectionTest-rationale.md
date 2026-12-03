<!-- SPDX-License-Identifier: BUSL-1.1 -->
# `BrawlerInputCollectionTest.cpp` — rationale

The tests of og-brawler's `OGBrawler/InputMapping/BrawlerInputCollection.h` (og-brawler-bevy task 17a, 2026-12-02):
whether the input code moved down from Unreal's `UOGBrawlerInputCollectionComponent` still gives the same `PlayerInput`,
byte for byte, and the mouse-aim projection. Tagged `[InputPackaging]`, so they run under `[@og]`.

## 1. The table and its golden

`BrawlerInputCollection.TheMovedCodeMatchesThePreMoveComponentByteForByte` drives a script of 84 frames and compares 168
rows with `kPreMoveRows`, which were recorded from the **pre-move** code.

* **How the golden was recorded.** The component as it stood at the start of task 17a (og-brawler-unreal `611b43a`) was
  compiled outside Unreal in a scratch harness (the initiative workspace, `impl/tasks/17a/harness/`): its header byte for
  byte and its `.cpp` verbatim except the engine-only parts (the translator, the bindings, the controls legend, and the
  engine queries of `refreshGameThreadCaches`, which the frame supplies as data with its control flow and cursor-latch
  lines kept). Small shims stand in for the engine types. Two runs gave the same 168 rows; no `ensure` failed.
* **The script** is the harness's own, copied: `ScriptFrame`, `makeInputCollectionScript` and `inputBytesOf` are the
  harness's code lines, verbatim (a checker in the workspace confirms it). Each frame holds the routing settings, the
  device events of the frame, the engine's answers (camera forward, primary cursor, mouse aim) and how many sim steps run.
* **One row per output.** `"<frame> v - <bytes>"` is the render echo (`buildLatestVisualizationInput`) after the
  character's tick; `"<frame> s <tick> <bytes>"` is one sim step (`buildPlayerInput`), whose result is then pushed into the
  delay line, as og-sim does after the provider returns. `<bytes>` is the aim, the attacks, the move stick, the move
  direction (float bits, hex), the triggered action and the flags byte. Ticks start at 100.
* **`runScript` does what Unreal's component does, in its order:** the routing globals set from the frame; the bound flag;
  the handlers in binding order (Move, MoveStick, Aim, BlockLook, HoldGuard, LeftAttack, RightAttack), with Unreal's Y
  conventions applied (move keys and left stick (X, −Y), right stick as it arrives) and the D-pad state present (the
  harness's pawn always has a controller); then the character's tick (camera forward; in look mode a zero aim, otherwise
  the primary cursor to the latch and the mouse aim); the staging with the frame's stamp; the echo; the publish; the
  steps. Settings come from `loadRoutingSettings` at each call, as in Unreal, so a transposed field there fails the table.

The script's phases:

1. Before the first character tick: the live defaults, and a step before any publish (the neutral input).
2. Not bound: the neutral input whatever the devices say.
3. CameraRelative, keyboard and mouse: moves, attack edges, a frame with two steps and one with none, a frame that does
   not publish, a yawed camera, a mouse aim of zero.
4. CameraRelative with the legacy swap: the right stick moves, the left stick (with the keys) aims.
5. AimRelative (the shipped default), keyboard and mouse: the mouse drives the aim and the keys move relative to it; the
   left-handed quarter arc S → S+A → A + left attack (the Hadouken, `triggeredActionId` 1); the back shortcut, S held and
   the right attack tapped (`triggeredActionId` 1); the guard alone roots (flags 01) and walks while moving; camera look
   (the toggle zeroes the mouse aim and aims along the camera).
6. MoveRelativeAim on a gamepad: the left stick moves, the right stick aims relative to the move.
7. The gamepad/mouse latch: resting drift does not latch, a cursor move of under 8 pixels (`kCursorLatchMinPixels`)
   keeps the gamepad and a longer one clears it, the D-pad latches through the move keys and the keys alone clear it;
   a couch player (no primary cursor) keeps the latch.
8. AimRelativeSwapped on a gamepad: the right stick moves and the left stick aims; released, the aim holds; the back-stick
   stop zone; the single-stick fallback, which with the guard roots (flags 01).
9. The move stick no longer feeding the aim, in AimRelativeSwapped and AimRelative, and back.

The case also checks that the published sample carries the stamp `stageSample` was given, and pins the golden's coverage:
all four schemes, two triggered actions, three guard roots, and the attack edges (left alone 6, right alone 3, both 1).

## 2. The controls

* **In-test:** `BrawlerInputCollection.TheTableFailsWhenTheMoveStickNoLongerFeedsTheAim` runs the same script with the
  move-stick-feeds-aim setting off in every frame and requires a difference from the golden.
* **Seen failing in task 17a (source poisons, each rebuilt and run, then restored):** the sample's default camera forward
  changed from `simFrame::kForward` to `simFrame::kRight` (a moved constant; the table fails at row 0, the echo before
  the first tick), and `loadRoutingSettings` handing the move-stick-feeds-aim setting as `false` (a routing setting off;
  the table fails at row 30).

## 3. The mouse-aim projection

Over the engine-free `SimAimFrame`:

* **Flat ground:** a ray from 10 above the plane point to (3, 0, −4) gives the aim (0.6, 0, −0.8), with no ground and with
  a flat ground (world up), which `tiltedPlaneUp` treats as no tilt.
* **A 20° slope:** the ground's up tilted 20° about the forward axis, a plane point off the origin, and a ray to a point
  of the slope: the aim is unit length, lies in the slope plane (orthogonal to the slope's up), points at that point, and
  climbs; the same ray on flat ground gives a level aim, at least 0.1 away.
* **A near-parallel ray** (1e-6 down per unit across, under `dInput::aimPlane::kParallelTolerance`) is rejected: the aim
  is zero. A ray 0.01 down per unit across is accepted, so the reject is the tolerance, not any shallow ray.
* **No cursor ray** (og-brawler-bevy task 79): `BrawlerInputCollection.ACursorRayNotFoundGivesNoMouseAimAndTheCameraForwardAim`
  passes the flat-ground ray to `mouseAimFromCursorRay`. Found, it gives (0.6, 0, −0.8); not found, the same ray gives
  a zero aim. A bound collection with a camera forward tilted down then aims along the mouse aim, and with the zero aim
  along the camera's flat forward, `simFrame::kForward`. Seen failing in task 79: with the not-found check removed from
  `mouseAimFromCursorRay`, the zero-aim check and the forward-aim check fail.

Unreal's frame policy (`UeAimFrame`, in the component's `.cpp`) is not reachable from this module; its arithmetic is the
same calls in the same order as before the move.
