<!-- SPDX-License-Identifier: BUSL-1.1 -->
# BrawlerModelTest — rationale

Source: `Source/OGBrawlerTests/BrawlerModelTest.cpp`. It tests og-brawler's `OGBrawler/Presentation/HumanoidTessellation.h`
and `OGBrawler/Presentation/BrawlerModel.h` (og-brawler-bevy task 34, 2026-12-01). Every case is tagged
`[CharacterViz][BrawlerModel]`, so `[@og]` runs it.

## 1. Expectations are written out by hand

The cases do not read `BrawlerModel.h`'s map constants. They convert with their own `handPoint` and `handDirection`:
an Unreal point (x, y, z) cm becomes (−x, z, −y) / 100 m, a direction (−x, z, −y). That is the Backlog's axis table
(X → −Z, Y → +X, Z → +Y, ÷ 100) followed by the baked facing yaw (`BrawlerModel-rationale.md` §3), worked out once on
paper. A sign changed in the header is therefore a failure here, not a self-consistent change.

The Unreal side of each comparison is og-brawler's own `humanoidTessellation::buildEllipsoidSection` at Unreal's
12 × 16: the data Unreal draws, since Unreal copies it unchanged (`Source/OGBrawlerUnreal/docs/HumanoidMeshBuilder-rationale.md`).

## 2. The cases

| case | checks |
|---|---|
| `BrawlerModel.HasThreeSectionsOf221VerticesAnd384Triangles` | 3 × 221 vertices, 3 × 384 triangles, the section ranges, every index in range |
| `BrawlerModel.EveryVertexIsTheConvertedUnrealVertex` | each position within 10⁻⁶ m, normal and tangent direction within 10⁻⁶ of the hand conversion; UVs equal; the index order Unreal's (no swap) |
| `BrawlerModel.SectionsMeasureTheirAuthoredPartsWithin1mm` | each section's extent and centre within 1 mm of the converted Unreal data and of the converted radii and offset |
| `BrawlerModel.FrontFacesAreCounterClockwiseInTheSimFrame` | the handedness case: 352 triangles per section with their cross product along the normals in the sim frame, and the same 352 against them in Unreal's numbers |
| `BrawlerModel.AChiralHullKeepsItsHandednessThroughTheConversion` | a tetrahedron with 10, 20 and 30 cm legs: its corners land on the model's left, forward and up; its faces point out and are counter-clockwise |
| `BrawlerModel.ATaperedCylinderConvertsWithCounterClockwiseFrontFaces` | 2, 3 and 16 segments (2 clamped to 3): every triangle counter-clockwise after conversion |
| `BrawlerModel.TheTangentSignKeepsUnrealsBitangent` | w = −1 on every vertex, and cross(n, t) · w equals Unreal's bitangent converted |
| `BrawlerModel.TheRootToModelOffsetDropsByHalfHeightPlusRideHeight` | the offset (0, −1.06, 0) m for 0.96 and 0.1; the head's centre at 0.64 m above the root |
| `HumanoidTessellation.TheBuildersKeepUnrealsCountsAndWinding` | the builders' counts, the 16 zero-area north-pole triangles, Unreal's winding on the hull and the cylinders |
| `HumanoidTessellation.TheEllipsoidIsUnrealsFormulaWithTheLibmSineBitForBit` | every position, normal, tangent and UV of the three sections equal, bit for bit, to the formula restated with `std::sin` and `std::cos` |

**Why the ellipsoid's symmetric parts are not enough.** Today's three parts have identity rotations and offsets on the
authored Z only, so they are mirror-symmetric: a wrong sign on the authored X leaves their extents and centres
unchanged. The per-vertex case and the chiral hull catch it; the extent case cannot, and is not meant to.

**The pole triangles.** The winding counts leave out every triangle whose cross product is shorter than 10⁻⁶ of the
section's largest: the 16 zero-area triangles at the north pole and the 16 slivers at the south pole
(`HumanoidTessellation-rationale.md` §4). The case requires exactly 352 counted, so it cannot pass by skipping.

## 3. Seen failing (task 34)

Each mutant was applied to the header in the tree, the test was built and run, and the header restored byte-equal
(sha256):

| mutant | failed cases |
|---|---|
| W: swap two indices exactly when the map reflects (the Backlog's literal "triangles flipped for the reflection") | `FrontFacesAreCounterClockwiseInTheSimFrame`, `EveryVertexIsTheConvertedUnrealVertex`, `AChiralHullKeepsItsHandednessThroughTheConversion`, `ATaperedCylinderConvertsWithCounterClockwiseFrontFaces` |
| A: authored X to the model's right (one axis sign) | `EveryVertexIsTheConvertedUnrealVertex`, `AChiralHullKeepsItsHandednessThroughTheConversion`, `TheTangentSignKeepsUnrealsBitangent` |
| T: the tangent sign without the reflection | `TheTangentSignKeepsUnrealsBitangent` |
| G: og-sim's `simTrig::sin` and `simTrig::cos` in the ellipsoid | `TheEllipsoidIsUnrealsFormulaWithTheLibmSineBitForBit` |

Under A the handedness case passes, as it should: with one sign flipped the map no longer reflects, so the header's
rule `kReverseWinding = !kAuthoredToModelReflects` swaps two indices and the faces stay counter-clockwise. The mirrored
body is caught by the position cases instead.
