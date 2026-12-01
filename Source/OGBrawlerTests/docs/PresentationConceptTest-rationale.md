<!-- SPDX-License-Identifier: BUSL-1.1 -->
# PresentationConceptTest — rationale

Source: `Source/OGBrawlerTests/PresentationConceptTest.cpp` (og-brawler-bevy task 35, 2026-12-01).

og-brawler's `Presentation/BrawlerPresentation.h` reads the session through template parameters, because og-sim-session
is a higher tier than og-brawler (`BrawlerPresentation-rationale.md` §2). This file pins that concept with fakes that
count every call, and includes the header before anything else, so the header compiles from its own includes.

* **The gates.** Without a viz world the pass asks nothing else; without a display state it stops after that lookup.
* **The doors, as Unreal called them.** A local character: one state lookup, one snapshot read, one relayed read (the
  rule's argument is evaluated on every path, as before), two `editVizQuery` and one `getVizReader`, one aim read, one
  live sample. A remote character: no live sample; one `editVizQuery` and no reader when nothing is relayed. No input
  collection: the aim is never asked.
* **The facing rule** (R2 Q-R1). The legacy rule keeps a remote's facing at `simFrame::kForward` whatever its guard
  faces; the corrected rule follows the guard. With the legacy arcs on, a defender behind and to the right is drawn only
  when the remote faces its guard. Seen failing: the default rule switched to `FacingRule::GuardBody`.
* **`poseFrameOf`**: the tint, the support and local flags, the root, the legacy and corrected facings, a live facing
  that stays upright, a half turn, and no frame for `SimCharacterId::None` or an unknown character.
