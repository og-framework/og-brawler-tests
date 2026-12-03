<!-- SPDX-License-Identifier: BUSL-1.1 -->
# HudDrawListTest — rationale

Source: `HudDrawListTest.cpp`. This file has no guards document: nothing in it carries a `⛔` tag.

## 1. What this file is for

The test of og-brawler-bevy task 37a (2026-12-03): og-brawler's engine-free HUD draw list (`HudDrawList.h`, reasoning in
og-brawler's `HudDrawList-rationale.md`). It pins the draw list of scripted HUD states by hash, so the Bevy client
(task 37b) can recompute the same hashes, and it proves the builders draw what Unreal's HUD drew before task 37a.

Tags: `[CharacterViz]` puts every case in the `[@og]` whitelist (this task may not edit the whitelist file);
`[HudDrawList]` selects the cases on their own.

## 2. The measures

* **`FixedAdvanceMeasure`**: 7 px a byte and 13 px a line, both times the scale. It stands in for a font, so the
  pinned values depend on the layout code only.
* **`RecordingMeasure`**: the same sizes, and it notes every measure call with the number of commands the list held
  when it was made, like Unreal's `HudTextMeasure` when recording. `canvasCallsOf` merges those notes into the drawn
  commands the way Unreal's `drawHudList` does, which gives the sequence of canvas calls (measures included) Unreal
  makes for that list.

The `static_assert`s check that a measure returning a pair is not a `TextMeasure` and the fixed-advance one is.

## 3. The cases

* **`HudDrawList.TheScriptedStatesHashToThePinnedValues`**: five `MatchHud` states, each pinned by its command count,
  its list hash (`hashOf`) and a hash of its measure calls (text, font, scale and position in the list, in order):

  | state | canvas | what it holds | commands |
  |---|---|---|---|
  | `OnePlayer` | 1280×720 | one living row; the controls HUD, defaults; the co-op hint | 11 |
  | `TwoLocalPlayers` | 1280×720 | two rows, the second out with a 37-tick countdown; the shared camera | 11 |
  | `CapNotice` | 1280×720 | four rows; the cap notice (4 local players) | 17 |
  | `SessionFullNotice` | 1280×720 | three rows; the full-session notice (3 players) | 15 |
  | `LegendOpenScaled` | 1920×1080 | the scoreboard at scale 2 and alpha 0.5; the controls HUD camera-relative, camera look on, legend open, scale 1.5, alpha 0.6 | 27 |

  A state that has no pin, or does not match its pin, has its line printed in the form of the pin table, so a
  deliberate layout change is re-pinned by copying the printed lines; a passing run prints nothing. The values are in
  the impl notes of task 37a too.
* **`HudDrawList.OneRectMovedByOnePixelChangesTheHash`**: every rect of `OnePlayer`, moved 1 px in x and then in y,
  changes the hash.
* **`HudDrawList.TheScoreboardIsThePreMoveHudsCallSequence`**, **`HudDrawList.TheControlsHudIsThePreMoveHudsCallSequence`**,
  **`HudDrawList.TheJoinScreenIsThePreMoveHudsCallSequence`** and
  **`HudDrawList.TheLocalPlayerNoticeIsThePreMoveHudsCallSequence`**: `legacyScoreboard`, `legacyControlsHud`,
  `legacyJoinScreen` and `legacyNotice` are copies of Unreal's `AOGBrawlerUEHUD` methods as they were at pin point 17
  (`8094d42`), with the canvas replaced by `LegacyCanvas` and `FMath::Max(1.f, x)` written as `(x < 1.f) ? 1.f : x`
  (Unreal's definition). Each is compared call by call, every float to the bit, with the builder's sequence over a
  matrix: five canvases (one empty), several scales and alphas, 0 to 10 scoreboard rows, every movement scheme, both
  camera views and every flag combination of the controls HUD, eight join-screen states (empty, recents, a typed field
  with the caret inside, the button, a list row, connecting, failed, refused) with and without a build label, and three
  notices (the cap, the full session, empty).
* **`HudDrawList.ReplayDrawsEveryCommandInOrderWithItsOwnText`**: `replay` hands every command to the drawer in order,
  with its own text bytes (an empty one included), and `clear` empties the list.

## 4. Seen failing (task 37a)

Each poison applied to `HudDrawList.h` alone, built and run, then restored byte-equal:

| poison | failing cases |
|---|---|
| the scoreboard swatch rect 1 px right | `TheScriptedStatesHashToThePinnedValues`, `TheScoreboardIsThePreMoveHudsCallSequence` |
| the controls backdrop drawn at alpha 0 too | `TheControlsHudIsThePreMoveHudsCallSequence` |
| the join button's label measured once more, before its rect | `TheJoinScreenIsThePreMoveHudsCallSequence` |
| the countdown gated on the tick count, not on `isDead` | `TheScoreboardIsThePreMoveHudsCallSequence` |
