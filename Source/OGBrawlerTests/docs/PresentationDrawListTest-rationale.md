<!-- SPDX-License-Identifier: BUSL-1.1 -->
# PresentationDrawListTest — rationale

Source: `Source/OGBrawlerTests/PresentationDrawListTest.cpp`. The golden-data test of research R2 §6.2, items 1–4, for
og-brawler's `Presentation/VizDrawList.h` and `Presentation/BrawlerPresentation.h` (og-brawler-bevy task 35, 2026-12-01).
What the code under test does is in og-brawler's `VizDrawList-rationale.md` and `BrawlerPresentation-rationale.md`.

## 1. The scenarios

117 brawler states, each run through `brawlerPresentation::visualizeBrawler` with a fake session (the concept of
`BrawlerPresentation-rationale.md` §2) and the shipped `simulatableBrawler::StaticData`:

* **55 flat cases**, the grid of `GroundAlignedVisualizationTest`'s 55 (five aims × three move directions × idle aim, swing,
  block prediction; five aims × legacy arcs idle and attacking), each now a whole-pass state: the idle-aim cases turn the
  movement debug pass on, the swing cases carry a guard hit (a timed sphere), the block cases a defender, a live projectile
  and a block sphere, and the legacy-arc cases are remote characters drawn from a relayed input with the arcs on.
* **55 slope cases**, the same grid on a 30° slope (the guard posed on the slope, the swing's frame tilted).
* **7 render-rate echo states** from `RenderRateInputEchoTest`: a local character over four render frames of one sim
  tick, a remote with a held relayed input, a remote with nothing relayed, and a character with no input collection.

## 2. The cases

* **Transcription** (R2 item 1). A recording renderer writes each seam call as words, together with the colour Unreal
  draws it in (`vizPalette`, with the mesh alpha) and, for an arc, ten lines from an independent copy of the sweep. The
  draw list of the same pass, decoded, must give the same words. Seen failing: a triangle stored with the mesh alpha; a
  mesh stored with the default alpha; an arc stored with nine segments.
* **Pre-move sequence.** `preMoveSequence` is the body of Unreal's `TickComponent` at commit e125dc6 from the
  display-state lookup to the end of the block-prediction pass (lines 293-424), with the component's members as
  parameters. The moved pass must make the same calls, word for word, in all 117. Seen
  failing: the projectile pass moved before the aim pass.
* **Replay.** `vizDrawList::replay` into the recording renderer gives the recorded calls back.
* **Pinned hashes** (R2 item 2). FNV-1a over every buffer of the draw list, per scenario, in the printed-table pattern of
  `GroundAlignedVisualizationTest` (the case prints the table; a changed row is copied in only after the change is
  understood). The hashes depend on the visualizations' own float arithmetic, which uses the platform's trigonometry
  through glm, so they are pinned for the platform that runs this module; the list's own arc samples use `simTrig`.
* **Allocation** (R2 item 3). Counting allocators on the list and the timed spheres over a 120-frame scripted swing:
  nothing after construction. Under Unreal the case also wraps the engine allocator for the same frames
  (`EngineAllocationScope`, the calling thread only, with a control allocation that must be counted) and prints the
  visualization side's count; replacing the global `operator new` is not possible there. Seen failing: `shrink_to_fit`
  in `clear()`.
* **Timed spheres** (R2 item 4): ⌈lifetime / dt⌉ frames for seven lifetime and step pairs, and de-duplication across
  frames and owners. Seen failing: no de-duplication; the expiry compared below zero.
* **Capacities**: the peaks over the scenarios and over eight brawlers, printed and checked against the header's
  capacities; a full list refuses whole commands and counts them.
* **Timing** (hidden, `[PresentationDrawListTiming]`, not in `[@og]`): eight brawlers, the pass with a do-nothing
  renderer, with the list, and the replay; median and p99 per frame. A kept measurement: run it only on a quiet host.
