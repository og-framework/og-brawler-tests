<!-- SPDX-License-Identifier: BUSL-1.1 -->
# PresentationReplayTest — rationale

Source: `Source/OGBrawlerTests/PresentationReplayTest.cpp`. The engine-free replay of the presentation recordings that
og-brawler-unreal's recorder writes (og-brawler-bevy task 62, 2026-12-02). The format is og-brawler-unreal's
`Source/OGBrawlerUnreal/PresentationRecordUImpl.h`; what is recorded, and where, is that repository's
`PresentationRecorderUImpl-rationale.md`.

## 1. Why it is compiled only in the Unreal build

The test includes the format header from og-brawler-unreal's `Source/` (on this module's include path in
`OGBrawlerTests.Build.cs`), and two of its replays use Unreal Core's math (`FBox`, `FQuat`, `FRotator`,
`FMath::IsNearlyEqual`), because the code they replay does. Its content is inside
`#if __has_include("Math/UnrealMathUtility.h")`, so the CMake build compiles the file to nothing and its CTest count is
unchanged. The format header is included without a `__has_include` of its own: in the Unreal build a missing header
must fail the build, not empty the test.

## 2. What a replay checks

`replayLines` decodes every line (a line that does not decode is a failure), runs the order check, then replays the
four seams. Every comparison is of bit patterns (`bitsOf`), so it is at 0 ulp; a failure names the line, the frame and
the field, with both values.

**Order** (`checkOrder`). The first line is the header, of this format's version. Frames increase. Within a frame every
placed record carries that frame, the sequence numbers run 0, 1, 2, … in file order, each record ran in its seam's
pinned tick group (camera `TG_PrePhysics` = 0, visualization `TG_DuringPhysics` = 2, HUD `kNotTicked`), and the seams
come in the order camera, visualization, HUD: a record of an earlier seam after one of a later seam fails as
`(camera) comes after the visualization seam`. The tick-group numbers are written here as constants because the enum is
in Unreal's Engine module, which this test does not link.

**Solo camera.** `CS`: the state is `seedFromUERotation` of the recorded iso rotation. `CI`: the input is rebuilt from
the raw values by og-brawler's `brawlerCameraDirector::soloCameraInput`, the function the character calls since
og-brawler-bevy task 48 (mouse sign, stick Y flip, the ground up or `kCameraUp`, `cameraTargetUp`, the target pitch
and the iso yaw from the iso rotation), and must equal the recorded input; the state
after is `integrate` of it; the state before is the owner's previous state; `deltaSeconds` is the frame's world delta.
`CB`: the state, settings and target pitch are the owner's from the same frame, and the rotation, arm length and FOV
are `brawlerCameraDirector::soloBoom` (`worldView`, `boomLength`, `fovAtPitch` and `horizontalFovDeg`) with the
character's FOV update rule; the FOV before
is the owner's previous FOV after, since the owner's last `CS`. A seed starts a fresh camera, whose FOV before is its own
starting value, so the seed clears the owner's FOV (og-brawler-bevy task 79, 2026-12-03). The owner key is how the
recorder names a character's camera, and two characters can share it: on gate 18's packaged client the first character
drew as owner 0 at startup, and the character that joined later as owner 0 too, so without the reset the joiner's
first `CB` was checked against the first character's FOV (`CB.fovBefore` 90° recorded, 65.8° carried). No camera
output differed. The recorder is unchanged.

**Shared camera.** The actor's `Tick`, through the functions it calls since og-brawler-bevy task 48:
`brawlerCameraDirector::sharedLens` (`resolveIsoFraming` and the rendered FOV), the FOV update rule, the rotation-set
test, and `brawlerCameraDirector::frameGroup` instantiated with Unreal's math policy
(`cameraMathUImpl::UnrealCameraMath`, root `Source/OGBrawlerUnreal/CameraMathUImpl.h`): the box of the positions
rotated into camera space by the actor's quaternion, the half extents, `isoFramingDistance`, the target location along
the forward vector, and `followStep`; the location, tracking flag and
FOV before are the previous frame's after.
The quaternion is a recorded input, not a derived value: the actor rotates only when its rotation is more than
0.01° from the target, so its quaternion can be the one it had before the first tick, which is 3 ulp from the target's
in task 62's Shared recording. The replay requires it to be the target's quaternion on a frame where `Tick` sets the
rotation, and otherwise unchanged from the frame before.

**Visualization.** The calls of one pass (`VB` … `VE`) go through `vizDrawList::DrawListRenderer` into a `VizDrawList`,
which is replayed (`vizDrawList::replay`) into a capturing renderer; the replayed calls must equal the recorded calls.
A pass that drew nothing has no calls.

**HUD.** Each section is redrawn by a transcription of the HUD's code for it (`drawScoreboard`, `drawControlsHud`,
`drawLocalPlayerLimitNotice`, `drawJoinScreen`, using og-brawler's real layout functions and the default input
mapping), on a canvas of the recorded size; a text measurement is answered with the recorded measurement when the
request (text, font, scale) is the recorded one. The calls it makes must equal the recorded calls. The join screen is
drawn from the view its section records (`JoinScreenView`: the rows, the focus, the field, the caret's text before it,
the status line and the build label), not from a model, so the replay needs no join session. A HUD call outside a
section fails; so does a section this replay does not draw (the two input-history displays), by name:
`does not draw it`.

The HUD transcriptions are of `AOGBrawlerUEHUD`'s draw functions as they were before og-brawler-bevy task 37a
(og-brawler-unreal at pin point 17, `8094d42`). Since 37a those four parts are og-brawler's `hudDrawList` builders
(`Presentation/HudDrawList.h`), which Unreal's HUD replays onto its canvas, so a real recording checks the builders
and Unreal's canvas and measure glue against the pre-move code; `HudDrawListTest.cpp` checks the builders alone. The
transcriptions deliberately do not call the builders, so the replay is not the code it checks. If the HUD's output is
meant to change, the real recordings stop replaying until the transcription follows. The camera
replays call the same og-brawler functions Unreal calls, so only the glue left in the actor and the character (the
FOV update rule, the rotation-set test and the recorded quaternion) is still transcribed here.

## 3. The cases

Tagged `[CharacterViz][PresentationReplay]`, so they run in `[@og]`:

| case | checks |
|---|---|
| `PresentationReplay.TheSoloExcerptReplaysAtZeroUlp` | the Solo excerpt: the seed frame and the next (`CS`, `CI`, `CB`, the HUD's scoreboard and controls) |
| `PresentationReplay.TheSharedExcerptReplaysAtZeroUlp` | the Shared excerpt: two frames with two local brawlers and a tracking shared camera |
| `PresentationReplay.TheAttackExcerptReplaysAtZeroUlp` | the attack excerpt: two frames of an attack's visualization |
| `PresentationReplay.TheFrontEndExcerptReplaysAtZeroUlp` | the front-end excerpt: one join-screen draw with the field focused, its caret and at least one recent; two measures (the caret and the Join label) |
| `PresentationReplay.AJoinScreenCaretOneByteLeftFailsTheReplay` | the recorded text before the caret one byte shorter fails a HUD call (the caret's measure) |
| `PresentationReplay.EveryExcerptLineRoundTripsThroughTheFormat` | every excerpt line re-encodes to itself; a line missing its last field does not decode |
| `PresentationReplay.ASoloSettingOneStepOffFailsTheReplay` | the solo boom length one float step up fails `CB.armLength` |
| `PresentationReplay.ASharedSettingOneStepOffFailsTheReplay` | the shared camera's follow speed one float step up fails `SC.locationAfter` |
| `PresentationReplay.AHudSettingOneStepOffFailsTheReplay` | the scoreboard's scale one float step up fails a HUD call |
| `PresentationReplay.ACameraCallAfterTheVisualizationFailsTheOrderCheck` | the frame's last camera record moved after its visualization, sequence renumbered, fails the order check and only it |
| `PresentationReplay.AnUnreplayedHudSectionFailsTheReplay` | a section this replay does not draw fails |
| `PresentationReplay.ACameraSeedStartsItsOwnersFovAfresh` | the Solo excerpt with its seed frame repeated as a third frame: the repeat's first `CB` has the fresh camera's FOV before (it differs from the owner's FOV after on the frame before, which the case requires) and replays with no failure. Seen failing in task 79: without the reset at `CS` it fails on `CB.fovBefore` |

The excerpts are whole frames, with the header, cut from task 62's three gate recordings by a script of that task (the
first frame with the solo seed, the first with two positions and a tracking shared camera, the first with an attack's
mesh, each with the frame after it); they are embedded so `[@og]` needs no file. The front-end excerpt is the first
HUD draw of an off-screen front-end recording made in og-brawler-bevy task 37a's rework (`-RenderOffScreen`, no
address): the header, the first frame and that frame's first join-screen section with its calls.

`PresentationReplay.TheRecordingsInTheReplayDirReplayAtZeroUlp` is hidden (`[.][PresentationReplayFiles]`): it replays
every `.ogrec` file in the folder named by `OG_PRESENTATION_REPLAY_DIR`, and reports each file's frames, record counts,
comparisons and failures. A file that does not end in a newline was cut by a stopped game; its last frame is dropped
and the count of dropped lines reported.
