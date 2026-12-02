<!-- SPDX-License-Identifier: BUSL-1.1 -->
<!-- lint-external-ref: cpp/capi/tests/OgbDriftRigTest.cpp -- gate 14's rig, in og-brawler-bevy (a separate repository, whose CMake build is to compile this file: its task 61b) -->
<!-- lint-external-ref: BrawlerBevyTraits.h -- in og-brawler-bevy (a separate repository, whose CMake build is to compile this file: its task 61b) -->
<!-- lint-external-ref: og_brawler.h -- its C interface header, in og-brawler-bevy (a separate repository, whose CMake build is to compile this file: its task 61b) -->
<!-- lint-external-ref: OgbWorldStream.h -- in og-brawler-bevy (a separate repository, whose CMake build is to compile this file: its task 61b) -->
<!-- lint-external-ref: ogbCapi::EngineTraits -- declared in og-brawler-bevy (a separate repository, whose CMake build is to compile this file: its task 61b) -->
<!-- lint-external-ref: ogbCapi::StdTraits::kMappedCategories -- declared in og-brawler-bevy (a separate repository, whose CMake build is to compile this file: its task 61b) -->
<!-- lint-external-ref: ogbWorld::kFnvOffset -- declared in og-brawler-bevy (a separate repository, whose CMake build is to compile this file: its task 61b) -->
<!-- lint-external-ref: Lattice -- ogbWorld::Lattice, declared in og-brawler-bevy (a separate repository, whose CMake build is to compile this file: its task 61b) -->
<!-- lint-external-ref: canonicalZero -- ogbWorld::canonicalZero, declared in og-brawler-bevy (a separate repository, whose CMake build is to compile this file: its task 61b) -->
<!-- lint-external-ref: Imprecise -- an enumerator of Unreal Build Tool's FPSemanticsMode (UBT's C# rules, outside the scanned C++ roots) -->
<!-- lint-external-ref: ForceIncludeFiles -- a ModuleRules property of Unreal Build Tool (UBT's C# rules, outside the scanned C++ roots) -->
# BrawlerDriftRigTest — rationale

Source: `Source/OGBrawlerStdTests/Std/BrawlerDriftRigTest.cpp`. A deterministic two-brawler rig: no session, no network,
one Jolt world, 1 200 ticks at 60 Hz. It is gate 14's rig (og-brawler-bevy task 14, `cpp/capi/tests/OgbDriftRigTest.cpp`
at og-brawler-bevy `c31a161`), moved here by og-brawler-bevy task 61a so that one file is compiled by two builds:
Unreal's UBT (the `OGBrawlerStdTests` target) and og-brawler-bevy's CMake (task 61b). Both must step the brawler to the
same bits; the recorded per-tick hashes are how that is compared.

## 1. Why it is written against engine-free headers only

The file includes og-brawler (`BrawlerStdTraits.h`, the composition), og-simulation, og-tickdriver, og-simulation-jolt
(`StdJoltEngineTraits.h`, the Jolt world) and og-sim-host's `OGSimHostStd/StdPlatform.h` (the `ogsimhoststd::Engine`
and `ogsimhoststd::logLine` that `StdJoltEngineTraits` is instantiated with, as `BrawlerStdTraitsTest.cpp` does).
Nothing from Unreal and nothing from og-brawler-bevy, so a CMake build that has those repositories' include roots can
compile it from `extern/og-brawler-tests`.

- **UBT.** `OGBrawlerStdTests.Build.cs` adds this folder with `ConditionalAddModuleDirectory`, so the file needs no
  build-file change. The module compiles with `FPSemantics = FPSemanticsMode.Precise` (`/fp:precise`); og-simulation-jolt
  is its own module and compiles Jolt.
- **CMake.** The content is inside `#if WITH_LOW_LEVEL_TESTS`, like the rest of og-brawler-tests: a target that compiles
  it must define `WITH_LOW_LEVEL_TESTS=1`, or the file compiles to nothing and the cases are missing.
- The test-case names start with `BrawlerDriftRig:` and the tags with `brawler_drift`, so they do not collide with gate
  14's `OgbDriftRig:` cases if one binary compiles both files (Catch2 refuses two cases with one name).

## 2. The rig (unchanged from gate 14)

- **Composition.** `BrawlerStdTraits<StdJoltEngineTraits<ogsimhoststd::Engine, &ogsimhoststd::logLine>>::Composition`,
  that is `BrawlerComposition` over the std Jolt adapters: the same adapters as og-brawler-bevy's `ogbCapi::EngineTraits`,
  which derives from that `StdJoltEngineTraits` and changes only its `WorldHost`, which the rig does not use. The systems
  are hit detection, hit routing, the ring-out score system and the respawn-slot system, fired pre- and post-integrate
  around the integration executor, then one Jolt step, then the body states are captured and the tick saved.
- **Terrain.** A periodic heightfield with a 192-sample (192 m) period: a sum of three triangle waves, and the samples
  with `u` in 0–2 and `v` in 3–8 of every tile at −30 m (the pit). The rig loads the 3 × 3 chunks of 64 × 64 cells
  (65 × 65 samples, 1 m apart) around the chunk under the run's offset. Each chunk is one streamed static body in slot
  `GridSlotAssigner{ 8, 0 }.slotOf(cx, cz)` of 64 reserved slots (one body per slot), categorised `world` and blocking
  `BrawlerStdTraits::kMappedCategories` (0x3F). Heights and chunk corners go to sim coordinates through
  `WorldAnchor::toSim` (subtract in double, narrow once). The chunk's stable key is `gridBatchKey(cx, cz)`.
- **Spawns.** A at world (offset + 1, ground + 3.06, offset + 1), B at (offset + 2.8, ground + 3.06, offset + 1), in
  brawler slots 0 and 1 and ring-out spawn points 0 and 1. Both drop; their movement flags change from 8 to 10 at
  tick 35.
- **The script** (synced inputs per tick):
  - A walks a square: −x for ticks 121–240, −z 241–360, +x 361–480, +z 481–600, then stands facing B.
  - A swings at 661, 711, 761 and 811. B guards right for 656–705 and left for 706–755, then stands unguarded facing
    +x: block, block, hit (the knockback), and a swing away from B.
  - From 861, A walks +z into the pit.
- **Hashes, per tick.**
  - **Jolt:** `JoltWorld::stateHash(tick)` after `saveTick(tick)`; at tick 0 (before any step) nothing is saved and the
    rig records 0.
  - **State, per brawler:** FNV-1a 64 over `writeCompositeToSyncedBuffer` of the brawler's synced state
    (`getAllState().getState()`; the derived state is not hashed). This is what og-brawler-bevy's Backlog calls the
    "AllState" hash. The `static_assert` beside `fnv` pins the published FNV-1a vectors.
- **Runs.** `anchored_0` (anchor and offset 0), `anchored_29952` (anchor = offset = (29 952, 0, 29 952): sim coordinates
  equal to the origin run's), `anchored_29184` (a slot-aligned anchor), and the sweep's unanchored and anchored offsets.
  The `static_assert`s on the tile period are why the terrain under every offset is the origin's.

## 3. The cases (all hidden: `[.]`, never in `[@og]`)

| Tag | What it does | Environment |
|---|---|---|
| `[brawler_drift]` | gate 14's T1: `anchored_29952` and `anchored_29184` equal `anchored_0` in every tick's three hashes; A hits at least once and rings out | `OGB_DRIFT_POISON=corner_world` builds `anchored_29952`'s terrain at world coordinates (its seen-failing input: first differing tick 35) |
| `[brawler_drift_sweep]` | gate 14's sweep: writes one CSV per run (`<tag>.csv`, gate 14's columns and formats) | `OGB_DRIFT_OUT` = the output folder (required) |
| `[brawler_drift_hashes]` | runs `anchored_0` and `anchored_29952`, checks they are equal; optionally writes their hashes and compares them with a reference file | `OGB_DRIFT_HASHES` = the file to write; `OGB_DRIFT_REFERENCE` = the file to compare with |

The hash file is text: a `#` header line, a `tag,tick,jolt,a_state,b_state` line, then one line per run and tick (1 201
per run, ticks 0–1 200), the hashes as 16 hex digits. The compare reads it back (ticks must run 0, 1, 2, … per tag), and
for each run prints `[DriftRig.Compare] tag=… : none differ` or `first differing tick N (jolt+a_state+…)` and fails on a
difference. A different length is reported as `(length)`.

## 4. How it differs from gate 14's file

- The og-brawler-bevy includes are replaced:
  - `BrawlerBevyTraits.h`'s `ogbCapi::EngineTraits` by `StdJoltEngineTraits<ogsimhoststd::Engine, &ogsimhoststd::logLine>`;
  - its `ogbCapi::StdTraits::kMappedCategories` by `BrawlerStdTraits::kMappedCategories`;
  - `og_brawler.h`'s manifest and `OgbWorldStream.h`'s `Lattice` and `heightFieldBatch` by `heightFieldBatch(anchor, cx, cz)`,
    which builds the same field. It uses gate 14's manifest values: lattice origin 0, 1 m spacing, 64 cells, `grid_k` 8,
    one body per slot, no holes.
  - The manifest's min and max height are not needed: gate 14 never read them in the rig.
  - The anchor is not passed through `canonicalZero`: every anchor here is +0 or positive.
  - `ogbWorld::kFnvOffset` and `kFnvPrime` become local constants with the same values.
- The `static_assert` that the composition is the stand-in's now says it is `BrawlerStdTraits`'.
- Case names and tags are renamed (§1). The variable `far` is `anchored`.
- **New:** `[brawler_drift_hashes]`, the hash file and the compare.
- **Measured:** under UBT, the sweep's 31 CSVs are byte-equal to gate 14's recorded ones. Those were
  `ogb_capi_tests.exe`, og-brawler-bevy CMake Release, built against the pins of that time.

## 5. The `/fp:fast` case, and why it needs a forced include

og-simulation's `CompilerControl.h` stops the build with `#error` when `_M_FP_FAST` (or `__FAST_MATH__`) is defined,
so a `/fp:fast` build of any file that includes og-simulation does not compile. To see the probe fail on a `/fp:fast`
build (task 61a's seen-failing case), the module's `FPSemantics` was set to `Imprecise` (UBT's `/fp:fast`) and a header
containing only `#undef _M_FP_FAST` was force-included (`ForceIncludeFiles`). That temporary build gave a first
differing tick of 35 (the Jolt hash) at both anchors, and its two anchors still agreed with each other. The Build.cs was
restored afterwards. The case shows that the probe sees a floating-point mode change; the `#error` remains the guard
that keeps such a build from happening.
