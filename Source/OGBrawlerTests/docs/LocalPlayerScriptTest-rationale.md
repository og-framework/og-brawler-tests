<!-- SPDX-License-Identifier: BUSL-1.1 -->
# LocalPlayerScriptTest — rationale

Source: `LocalPlayerScriptTest.cpp`. This file has no guards document: nothing in it carries a `⛔` tag.

## 1. What this file is for

The parser test of og-brawler-bevy task 59 (2026-11-30): og-brawler's engine-free
`brawlerLocalPlayerScript::parse` and `brawlerLocalPlayerScript::dueStep` (`LocalPlayerScript.h`, reasoning in
og-brawler's `LocalPlayerScript-rationale.md`). The Unreal caller, the player controller's lever
`og.test.localPlayerScript`, is in the game module, which this target cannot compile; its session proof is in
`OGBrawlerPlayerController-rationale.md` §8 there.

Tags: `[BrawlerJoinScreen]` puts every case in the `[@og]` whitelist (the local co-op keys and their notice
are join-screen features, and this task may not edit the whitelist file); `[LocalPlayerScript]` selects the
cases on their own.

## 2. The cases

* **Accepted scripts** parse to their steps: the off rule (empty and blank), the backlog's example, blanks
  around tokens, fractions, equal times, zero, the one-hour bound, and exactly 16 steps.
* **Refused scripts**, one row per reason and per kind of bad time: each row names the refusal, the bad
  token's index, and the token's text as cut from the script by the reported offset and length. Every row
  also checks that a refused script keeps no step and that `dueStep` yields nothing for it. This is the
  parser half of the task's "a bad token is refused with its log line"; the package half is the controller's.
* **Due steps** fall due in order, at their time and not a millisecond before, one per call, and never past
  the end.
* **Wide text** (`std::wstring_view`, the form Unreal's `TCHAR` text takes) parses to the same steps as the
  narrow spelling, and a non-ASCII character makes its token an `UnknownOp` at the same offset.

## 3. One detail

The `CHECK`s compare `std::string`, not `std::string_view`. The UE low-level-test runner's Catch2 does not
define the `string_view` value printer, and a `string_view` comparison failed to link (LNK2019 on
`Catch::StringMaker<std::string_view>::convert`).
