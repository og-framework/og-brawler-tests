<!-- SPDX-License-Identifier: BUSL-1.1 -->
# `BrawlerCameraDirectorTest.cpp` — rationale

Tests for og-brawler's `OGBrawler/Presentation/BrawlerCameraDirector.h` and `OrbitCameraView.h` (og-brawler-bevy task 48).
All cases carry `[CharacterViz][CameraDirector]`, so `[@og]` runs them; the survey case is hidden.

## 1. The scripts and their hashes

`runScript` steps a `Director<GlmCameraMath>` 240 frames at 1/60 s and 16:9. Each listed brawler walks a fixed path
(`walkPosition`). It holds look (`blockLook`) and moves the mouse in frames 30–89, and holds look and pushes the aim stick
in frames 120–159; `dAttackCameraBehaviour::integrate` reads the mouse and the stick only while look is held. From frame
100 it has an 11° ground under it, reported unsupported in frames 140–199 (inside the aim window and after it).
`integrate` reads the ground's up and `supported` (as `groundUp`, `groundSupported` and
`targetUp = cameraTargetUp(groundUp, supported)`) whether look is held or not:
* **Look held (140–159):** `targetUp` is the frame-up pull's target (`rotateUpToward(…, input.targetUp, …)`); unsupported
  makes it `kCameraUp` instead of the ground's normalized up (`cameraTargetUp`: 11° is neither flat nor past
  `kCameraFollowMaxSlopeDeg`).
* **Look released (160–199):** `lookOffYawGoal` sets the turn. The 11° ground is under `kSlopeYawMinSlopeDeg` (15°), so
  the up-slope turn (`turnsUpSlope`) never fires in this script; `turnsToIsoYaw` is true only while the ground is
  supported. So in this window the look-off goal is "no turn", and the dwell resets, where in frames 100–119 and 200–239
  (released, supported) the goal is the iso yaw, eased toward once `slopeYawDwellSeconds` (0.2 s) has passed. The window
  pins that an unsupported brawler's camera does not turn toward the iso yaw.

Every frame's output
(whether there is a view; mode, blend and re-seed flags; eye; rotation; both FOVs; boom length) goes into an FNV-1a hash
of its bits. Four rosters:

* **Solo**: brawler 1 throughout.
* **Shared with two** and **with four**: brawlers 1–2 or 1–4 throughout, so the shared camera starts at the origin and
  follows the group.
* **Solo→Shared→Solo**: brawler 2 is listed in frames 60–149, a co-op join and leave.

The pinned values came from the hidden `BrawlerCameraDirector.GoldenSurvey` (run it with `[CameraDirectorSurvey]`) on the
task-48 tree. Each of the four roster goldens also runs the script with one setting one float step off (`std::nextafter`) and checks
the hash moves: `orbit.boomLengthAtTargetPitch` for the solo views, `iso.follow.posLerp` for the shared ones. A step in
`fovDeg` is not used: review 62 n1 found a one-ulp FOV change absorbed by the arithmetic after it.

The Solo script also runs with `invertMouseX` true (`GoldenSoloWithInvertedMouseX`), so both signs of the mouse's yaw are
pinned, and `GoldenSolo` checks that the scripted look moves the solo camera: the boom at frame 89 is shorter than at
frame 29 (the mouse pitched the camera below the target pitch; `dAttackCameraBehaviour::boomLength` is longest at and above
it, so frames 30–59, which pitch it steeper, leave the boom at full length), and the rotation at frame 159 differs from
frame 119 (the stick turned it). The
look input only shows in Solo views: in a Shared view the solo rigs still step, but the output is the shared camera's.

**What the goldens pin in the solo input path** (task 48 rework 1, against review 48's mutants of
`BrawlerCameraDirector.h`): the aim stick's Y negation and the invert-mouse-X sign (G-01), `lookHeld` from `blockLook`,
the ground's `supported` bit, and `soloBoom`'s arm length read at the state's pitch. Each of these, mutated, fails at
least one `[CameraDirector]` case; the impl notes list which.

A hash fails without saying where. To find the frame, print `views` from a failing script with the survey case.

## 2. The co-op cases

On the Solo→Shared→Solo script: the join switches to Shared on frame 60, the second brawler's first frame, with a blend
that ends after 0.25 s; the leave on frame 150 switches to Solo, re-seeds once, and blends. A refused join lists no
second brawler, so the refused-join case is the solo script: Solo, no blend, no re-seed on every frame.

## 3. The geometry cases

* **The solo eye** on the first frame equals `orbitCameraView::eyePose` of `soloBoom` of the seed.
* **Four corners.** `eyePose` against a hand-computed spring arm (`handSpringArm`, Unreal axes then `simOfUe`); copied
  from og-brawler-bevy's `OgbCamera.TheEyeIsUnrealsSpringArmEndAtFourCorners`, with its tolerances.
* **The two policies** (Unreal test target only, `__has_include("Math/UnrealMathUtility.h")`): `frameGroup` with
  `cameraMathUImpl::UnrealCameraMath` and with `GlmCameraMath` on one to four points, four rotators and both follow
  states, compared bit for bit, plus `GlmCameraMath::quatOfRotator` against `FRotator::Quaternion` to 1e-15.
