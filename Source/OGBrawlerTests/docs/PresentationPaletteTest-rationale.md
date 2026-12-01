<!-- SPDX-License-Identifier: BUSL-1.1 -->
# PresentationPaletteTest — rationale

Source: `PresentationPaletteTest.cpp`. It tests og-brawler's `OGBrawler/Presentation/VizPalette.h` and, in an Unreal
build, Unreal's `Source/OGBrawlerUnreal/VizPaletteUImpl.h`. Tags `[CharacterViz][VizPalette]`; `[CharacterViz]` is in
the `[@og]` whitelist (`OgTagAliases.cpp`).

## 1. What it pins

og-brawler-bevy task 33 (2026-12-01) moved the visualization colours and the brawler tints out of two Unreal files into
`vizPalette`, with the rule that Unreal must not change by one colour value. The cases:

* `VizPalette.TheFifteenVizColorsAreUnrealsIdToColorConstants`: each of the 15 entries, through `kVizColors` and
  `vizColor`, against the sRGB values of the Unreal constants `idToColor` returned (the table and its engine source
  lines are in `VizPalette-rationale.md` §3).
* `VizPalette.AnIdPastTheTableDrawsOpaqueBlack`: ids 15, 16, 255, 1000 and the largest `unsigned int` get the fallback.
* `VizPalette.TheTenTintsAreTheCharacterFilesPaletteBitForBit`: each tint's channels, compared as bits, against the
  values `OGBrawlerUECharacter.cpp` held.
* `VizPalette.TintIndexForWrapsTheSimIdOverTheTenTints`: sim ids 1 to 25, and `SimCharacterId::None` → 5.
* `VizPalette.UnrealReturnsThePreMoveColorForEveryIdAndSimId`, Unreal builds only: for colour ids 0 to 15,
  `vizPaletteUImpl::vizColor` against `preMoveIdToColor`; for sim ids 0 to 11, `vizPaletteUImpl::brawlerColor` against
  `preMoveBrawlerColor`, by bits. It counts its comparisons (28) so a loop that ran short fails.

Compile-time: the two colour types carry their spaces, neither converts to the other, and each table has its type.

## 2. The pre-move copy

`preMoveIdToColor`, `kPreMoveBrawlerPalette` and `preMoveBrawlerColor` are the code Unreal ran before task 33, copied
from `DAttackCircularVisualizationUImpl.cpp` and `OGBrawlerUECharacter.cpp` at og-brawler-unreal `b2e5272` (the
`checkf` left out: it cannot fire after the `None` branch). They name Unreal's own `FColor` constants, so the last case
compares against what the engine defines, not against numbers typed here.

The copy is the equivalence proof for that move. A later, deliberate change to a colour updates the palette, the
transcribed tables here and this copy together.

## 3. Unreal and non-Unreal builds

The Unreal case sits behind `__has_include("Math/UnrealMathUtility.h")`, the same guard `AimPlaneTest.cpp` uses, so the
file also builds where og-brawler-tests is compiled without Unreal. Inside the guard, `OGBrawlerUnreal/VizPaletteUImpl.h`
is included unconditionally: in an Unreal build a missing include path is a compile error, not a skipped case.
`OGBrawlerTests.Build.cs` adds `Source/` to the include path for it; the module `OGBrawlerUnreal` is not linked.

## 4. Seen failing (task 33)

Each poison was built into `OGBrawlerTests` and run with `"[VizPalette]"`, then restored byte for byte:

* Orange's green 156 → 157 in `kVizColors`: the first case fails at id 6 (both checks), and the Unreal case at
  colour id 6, before (243, 156, 18, 255), after (243, 157, 18, 255).
* Tint 3's green 0.75 → 0.7500001 (two ulps up): the third case fails at tint 3, and the Unreal case at sim id 4.
* `brawlerColor`'s `None` branch returning black: only the Unreal case fails, at sim id 0.
