// SPDX-License-Identifier: BUSL-1.1
// docs/BrawlerInputCollectionTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/DAttackMachineSimulationRuntimeTweakables.h"
#include "OGBrawler/InputMapping/BrawlerInputCollection.h"
#include "OGBrawler/InputMapping/StickRouting.h"
#include "OGBrawler/SimulatableBrawlerTypes.h"
#include "OGSimulation/Network/LocalInputCache.h"
#include "OGSimulation/SimulationFrame.h"

#include "glm/geometric.hpp"
#include "glm/vec2.hpp"
#include "glm/vec3.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

namespace brawlerInputCollectionTest
{
struct ScriptFrame
{
	dInput::stickRouting::RoutingSettings settings{};
	bool bound = true;
	std::optional<glm::vec2> moveKeys;
	bool dpadHeld = false;
	std::optional<glm::vec2> leftStick;
	std::optional<glm::vec2> rightStick;
	bool toggleBlockLook = false;
	std::optional<bool> holdGuard;
	std::optional<bool> leftAttack;
	std::optional<bool> rightAttack;
	bool tickCharacter = true;
	glm::vec3 camForward = glm::vec3(0.f, -0.8660254f, -0.5f);
	std::optional<glm::vec2> primaryCursor;
	glm::vec3 mouseAim = glm::vec3(0.f, 0.f, 0.f);
	bool publish = true;
	int steps = 1;
};
inline std::vector<ScriptFrame> makeInputCollectionScript()
{
	using dAttackMachineSimulation::MovementScheme;
	const auto settingsOf = [](MovementScheme scheme, bool legacySwap, bool feedsAim)
	{
		return dInput::stickRouting::RoutingSettings{ scheme, legacySwap, feedsAim, 0.15f, 0.2f, 0.45f };
	};
	const glm::vec3 camLevel(0.f, -0.8660254f, -0.5f);
	const glm::vec3 camYawed(0.35355338f, -0.8660254f, -0.35355338f);
	std::vector<ScriptFrame> frames;
	ScriptFrame base;
	base.settings = settingsOf(MovementScheme::CameraRelative, false, true);
	base.camForward = camLevel;
	base.mouseAim = glm::vec3(0.6f, 0.f, -0.8f);
	const auto emit = [&](auto&& edit)
	{
		ScriptFrame next = base;
		edit(next);
		frames.push_back(next);
	};
	const auto idle = [](ScriptFrame&) {};
	emit([](ScriptFrame& f) { f.tickCharacter = false; f.publish = false; });
	base.bound = false;
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 1.f); f.leftAttack = true; });
	emit([](ScriptFrame& f) { f.leftAttack = false; });
	base.bound = true;
	base.primaryCursor = glm::vec2(640.f, 360.f);
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 1.f); });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(1.f, 1.f); });
	emit([](ScriptFrame& f) { f.leftAttack = true; });
	emit(idle);
	emit([](ScriptFrame& f) { f.leftAttack = false; f.rightAttack = true; });
	emit([](ScriptFrame& f) { f.rightAttack = false; f.leftAttack = true; f.steps = 2; });
	emit([](ScriptFrame& f) { f.rightAttack = true; f.steps = 0; });
	emit([](ScriptFrame& f) { f.leftAttack = false; f.rightAttack = false; f.publish = false; });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 0.f); f.camForward = glm::vec3(0.35355338f, -0.8660254f, -0.35355338f); });
	base.camForward = camYawed;
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(-1.f, 0.f); f.mouseAim = glm::vec3(-0.8f, 0.f, 0.6f); });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 0.f); f.mouseAim = glm::vec3(0.f, 0.f, 0.f); });
	emit([](ScriptFrame& f) { f.mouseAim = glm::vec3(0.1f, 0.f, 0.1f); });
	base.settings = settingsOf(MovementScheme::CameraRelative, true, true);
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, -1.f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.7f, 0.7f); });
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, 0.f); f.leftStick = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 1.f); });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 0.f); });
	base.settings = settingsOf(MovementScheme::AimRelative, false, true);
	base.camForward = camLevel;
	base.mouseAim = glm::vec3(0.f, 0.f, -1.f);
	emit([](ScriptFrame& f) { f.primaryCursor = glm::vec2(700.f, 360.f); });
	base.primaryCursor = glm::vec2(700.f, 360.f);
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 1.f); });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 0.f); f.mouseAim = glm::vec3(0.70710677f, 0.f, -0.70710677f); });
	base.mouseAim = glm::vec3(0.70710677f, 0.f, -0.70710677f);
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, -1.f); });
	emit(idle);
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(-1.f, -1.f); });
	emit(idle);
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(-1.f, 0.f); });
	emit([](ScriptFrame& f) { f.leftAttack = true; });
	emit([](ScriptFrame& f) { f.leftAttack = false; });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, -1.f); });
	emit(idle);
	emit([](ScriptFrame& f) { f.rightAttack = true; });
	emit([](ScriptFrame& f) { f.rightAttack = false; f.moveKeys = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.holdGuard = true; });
	emit(idle);
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(1.f, 0.f); });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 0.f); f.holdGuard = false; });
	emit([](ScriptFrame& f) { f.toggleBlockLook = true; });
	emit([](ScriptFrame& f) { f.camForward = glm::vec3(0.35355338f, -0.8660254f, -0.35355338f); f.moveKeys = glm::vec2(0.f, 1.f); });
	emit([](ScriptFrame& f) { f.camForward = glm::vec3(0.f, -0.9998477f, -0.017452406f); });
	emit([](ScriptFrame& f) { f.toggleBlockLook = true; f.moveKeys = glm::vec2(0.f, 0.f); });
	emit(idle);
	base.settings = settingsOf(MovementScheme::MoveRelativeAim, false, true);
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 1.f); });
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(1.f, 0.f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.5f, -0.5f); f.leftAttack = true; });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 0.f); f.leftAttack = false; });
	base.settings = settingsOf(MovementScheme::AimRelative, false, true);
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.05f, 0.02f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 0.9f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.primaryCursor = glm::vec2(703.f, 362.f); });
	base.primaryCursor = glm::vec2(703.f, 362.f);
	emit(idle);
	emit([](ScriptFrame& f) { f.primaryCursor = glm::vec2(730.f, 380.f); });
	base.primaryCursor = glm::vec2(730.f, 380.f);
	emit(idle);
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 1.f); f.dpadHeld = true; });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(1.f, 0.f); });
	emit([](ScriptFrame& f) { f.moveKeys = glm::vec2(0.f, 0.f); });
	base.primaryCursor.reset();
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, -0.8f); });
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, 0.f); });
	emit(idle);
	base.settings = settingsOf(MovementScheme::AimRelativeSwapped, false, true);
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, -1.f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(-0.6f, 0.6f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, 0.f); });
	emit(idle);
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, 0.3f); });
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, 0.8f); });
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.8f, 0.f); });
	emit([](ScriptFrame& f) { f.holdGuard = true; });
	emit([](ScriptFrame& f) { f.holdGuard = false; f.leftStick = glm::vec2(0.f, 0.f); });
	emit([](ScriptFrame& f) { f.rightAttack = true; f.rightStick = glm::vec2(0.5f, 0.5f); });
	emit([](ScriptFrame& f) { f.rightAttack = false; f.rightStick = glm::vec2(0.f, 0.f); });
	base.settings = settingsOf(MovementScheme::AimRelativeSwapped, false, false);
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(1.f, 0.f); });
	emit([](ScriptFrame& f) { f.rightStick = glm::vec2(0.f, 0.f); });
	base.settings = settingsOf(MovementScheme::AimRelative, false, false);
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 1.f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 0.f); });
	base.settings = settingsOf(MovementScheme::AimRelative, false, true);
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 1.f); });
	emit([](ScriptFrame& f) { f.leftStick = glm::vec2(0.f, 0.f); });
	emit(idle);
	return frames;
}
inline std::string inputBytesOf(const simulatableBrawler::PlayerInput& input)
{
	const auto bitsOf = [](float value)
	{
		std::uint32_t bits = 0u;
		std::memcpy(&bits, &value, sizeof(bits));
		return bits;
	};
	char text[160];
	std::snprintf(text, sizeof(text), "%08x%08x%08x %d%d %08x%08x %08x%08x%08x %u %02x",
		bitsOf(input.aimDirection.x), bitsOf(input.aimDirection.y), bitsOf(input.aimDirection.z),
		input.attackLeft ? 1 : 0, input.attackRight ? 1 : 0,
		bitsOf(input.moveStick.x), bitsOf(input.moveStick.y),
		bitsOf(input.moveDirectionWorld.x), bitsOf(input.moveDirectionWorld.y), bitsOf(input.moveDirectionWorld.z),
		static_cast<unsigned>(input.triggeredActionId), static_cast<unsigned>(input.flags));
	return text;
}
const char* const kPreMoveRows[] = {
	"0 v - 0000000000000000bf800000 00 0000000000000000 000000000000000000000000 0 00",
	"0 s 100 000000003f80000000000000 00 0000000000000000 000000000000000000000000 0 00",
	"1 v - 000000003f80000000000000 00 0000000000000000 000000000000000000000000 0 00",
	"1 s 101 000000003f80000000000000 00 0000000000000000 000000000000000000000000 0 00",
	"2 v - 000000003f80000000000000 00 0000000000000000 000000000000000000000000 0 00",
	"2 s 102 000000003f80000000000000 00 0000000000000000 000000000000000000000000 0 00",
	"3 v - 3f19999a00000000bf4ccccd 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"3 s 103 3f19999a00000000bf4ccccd 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"4 v - 3f19999a00000000bf4ccccd 00 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"4 s 104 3f19999a00000000bf4ccccd 00 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"5 v - 3f19999a00000000bf4ccccd 00 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"5 s 105 3f19999a00000000bf4ccccd 10 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"6 v - 3f19999a00000000bf4ccccd 00 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"6 s 106 3f19999a00000000bf4ccccd 10 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"7 v - 3f19999a00000000bf4ccccd 00 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"7 s 107 3f19999a00000000bf4ccccd 01 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"8 v - 3f19999a00000000bf4ccccd 00 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"8 s 108 3f19999a00000000bf4ccccd 10 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"8 s 109 3f19999a00000000bf4ccccd 10 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"9 v - 3f19999a00000000bf4ccccd 00 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"10 v - 3f19999a00000000bf4ccccd 00 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"10 s 110 3f19999a00000000bf4ccccd 11 3f3504f3bf3504f3 3f3504f500000000bf3504f3 0 00",
	"11 v - 3f19999a00000000bf4ccccd 00 0000000000000000 000000000000000000000000 0 00",
	"11 s 111 3f19999a00000000bf4ccccd 00 0000000000000000 000000000000000000000000 0 00",
	"12 v - bf4ccccd000000003f19999a 00 bf80000000000000 bf3504f000000000bf3504f6 0 00",
	"12 s 112 bf4ccccd000000003f19999a 00 bf80000000000000 bf3504f000000000bf3504f6 0 00",
	"13 v - 3f3504f400000000bf3504f4 00 0000000000000000 000000000000000000000000 0 00",
	"13 s 113 3f3504f400000000bf3504f4 00 0000000000000000 000000000000000000000000 0 00",
	"14 v - 3f3504f400000000bf3504f4 00 0000000000000000 000000000000000000000000 0 00",
	"14 s 114 3f3504f400000000bf3504f4 00 0000000000000000 000000000000000000000000 0 00",
	"15 v - 3f3504f600000000bf3504f0 00 00000000bf800000 3f3504f600000000bf3504f0 0 00",
	"15 s 115 3f3504f600000000bf3504f0 00 00000000bf800000 3f3504f600000000bf3504f0 0 00",
	"16 v - 3f8000000000000034900000 00 00000000bf800000 3f3504f600000000bf3504f0 0 00",
	"16 s 116 3f8000000000000034900000 00 00000000bf800000 3f3504f600000000bf3504f0 0 00",
	"17 v - 3f19999a00000000bf4ccccd 00 0000000000000000 000000000000000000000000 0 00",
	"17 s 117 3f19999a00000000bf4ccccd 00 0000000000000000 000000000000000000000000 0 00",
	"18 v - 3f3504f600000000bf3504f0 00 0000000000000000 000000000000000000000000 0 00",
	"18 s 118 3f3504f600000000bf3504f0 00 0000000000000000 000000000000000000000000 0 00",
	"19 v - 3f19999a00000000bf4ccccd 00 0000000000000000 000000000000000000000000 0 00",
	"19 s 119 3f19999a00000000bf4ccccd 00 0000000000000000 000000000000000000000000 0 00",
	"20 v - 0000000000000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"20 s 120 0000000000000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"21 v - 0000000000000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"21 s 121 0000000000000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"22 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"22 s 122 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"23 v - 3f3504f400000000bf3504f4 00 000000003f800000 bf3504f6000000003f3504f0 0 00",
	"23 s 123 3f3504f400000000bf3504f4 00 000000003f800000 bf3504f6000000003f3504f0 0 00",
	"24 v - 3f3504f400000000bf3504f4 00 000000003f800000 bf3504f6000000003f3504f0 0 00",
	"24 s 124 3f3504f400000000bf3504f4 00 000000003f800000 bf3504f6000000003f3504f0 0 00",
	"25 v - 3f3504f400000000bf3504f4 00 bf3504f33f3504f3 bf80000100000000b4900000 0 00",
	"25 s 125 3f3504f400000000bf3504f4 00 bf3504f33f3504f3 bf80000100000000b4900000 0 00",
	"26 v - 3f3504f400000000bf3504f4 00 bf3504f33f3504f3 bf80000100000000b4900000 0 00",
	"26 s 126 3f3504f400000000bf3504f4 00 bf3504f33f3504f3 bf80000100000000b4900000 0 00",
	"27 v - 3f3504f400000000bf3504f4 00 bf80000080000000 bf3504f000000000bf3504f6 0 00",
	"27 s 127 3f3504f400000000bf3504f4 00 bf80000080000000 bf3504f000000000bf3504f6 0 00",
	"28 v - 3f3504f400000000bf3504f4 00 bf80000080000000 bf3504f000000000bf3504f6 0 00",
	"28 s 128 3f3504f400000000bf3504f4 10 bf80000080000000 bf3504f000000000bf3504f6 1 00",
	"29 v - 3f3504f400000000bf3504f4 00 bf80000080000000 bf3504f000000000bf3504f6 0 00",
	"29 s 129 3f3504f400000000bf3504f4 00 bf80000080000000 bf3504f000000000bf3504f6 0 00",
	"30 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"30 s 130 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"31 v - 3f3504f400000000bf3504f4 00 000000003f800000 bf3504f6000000003f3504f0 0 00",
	"31 s 131 3f3504f400000000bf3504f4 00 000000003f800000 bf3504f6000000003f3504f0 0 00",
	"32 v - 3f3504f400000000bf3504f4 00 000000003f800000 bf3504f6000000003f3504f0 0 00",
	"32 s 132 3f3504f400000000bf3504f4 00 000000003f800000 bf3504f6000000003f3504f0 0 00",
	"33 v - 3f3504f400000000bf3504f4 00 000000003f800000 bf3504f6000000003f3504f0 0 00",
	"33 s 133 3f3504f400000000bf3504f4 01 000000003f800000 bf3504f6000000003f3504f0 1 00",
	"34 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"34 s 134 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"35 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"35 s 135 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 01",
	"36 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"36 s 136 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 01",
	"37 v - 3f3504f400000000bf3504f4 00 3f80000080000000 3f3504f0000000003f3504f6 0 00",
	"37 s 137 3f3504f400000000bf3504f4 00 3f80000080000000 3f3504f0000000003f3504f6 0 00",
	"38 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"38 s 138 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"39 v - 0000000000000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"39 s 139 0000000000000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"40 v - 3f3504f400000000bf3504f4 00 00000000bf800000 3f3504f600000000bf3504f0 0 00",
	"40 s 140 3f3504f400000000bf3504f4 00 00000000bf800000 3f3504f600000000bf3504f0 0 00",
	"41 v - 0000000000000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"41 s 141 0000000000000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"42 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"42 s 142 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"43 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"43 s 143 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"44 v - 333bbd2e00000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"44 s 144 333bbd2e00000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"45 v - 3f80000000000000333bbd2e 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"45 s 145 3f80000000000000333bbd2e 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"46 v - 3f80000000000000333bbd2e 00 0000000080000000 000000000000000000000000 0 00",
	"46 s 146 3f80000000000000333bbd2e 00 0000000080000000 000000000000000000000000 0 00",
	"47 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"47 s 147 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"48 v - 3f3504f2000000003f3504f4 00 3f0000003f000000 3f3504f2000000003f3504f4 0 00",
	"48 s 148 3f3504f2000000003f3504f4 10 3f0000003f000000 3f3504f2000000003f3504f4 0 00",
	"49 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"49 s 149 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"50 v - 3f3504f400000000bf3504f4 00 3d4ccccdbca3d70a 000000000000000000000000 0 00",
	"50 s 150 3f3504f400000000bf3504f4 00 3d4ccccdbca3d70a 000000000000000000000000 0 00",
	"51 v - 333bbd2e00000000bf800000 00 00000000bf666666 333bbd2e00000000bf800000 0 00",
	"51 s 151 333bbd2e00000000bf800000 00 00000000bf666666 333bbd2e00000000bf800000 0 00",
	"52 v - 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"52 s 152 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"53 v - 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"53 s 153 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"54 v - 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"54 s 154 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"55 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"55 s 155 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"56 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"56 s 156 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"57 v - 333bbd2e00000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"57 s 157 333bbd2e00000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"58 v - 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"58 s 158 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"59 v - 3f3504f400000000bf3504f4 00 3f80000080000000 3f3504f0000000003f3504f6 0 00",
	"59 s 159 3f3504f400000000bf3504f4 00 3f80000080000000 3f3504f0000000003f3504f6 0 00",
	"60 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"60 s 160 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"61 v - 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"61 s 161 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"62 v - 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"62 s 162 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"63 v - 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"63 s 163 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"64 v - 333bbd2e00000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"64 s 164 333bbd2e00000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"65 v - bf3504f200000000bf3504f4 00 00000000bf800000 bf3504f100000000bf3504f5 0 00",
	"65 s 165 bf3504f200000000bf3504f4 00 00000000bf800000 bf3504f100000000bf3504f5 0 00",
	"66 v - bf3504f200000000bf3504f4 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"66 s 166 bf3504f200000000bf3504f4 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"67 v - bf3504f200000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"67 s 167 bf3504f200000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"68 v - bf3504f200000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"68 s 168 bf3504f200000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"69 v - bf3504f200000000bf3504f4 00 0000000000000000 000000000000000000000000 0 00",
	"69 s 169 bf3504f200000000bf3504f4 00 0000000000000000 000000000000000000000000 0 00",
	"70 v - bf3504f200000000bf3504f4 00 000000003f4ccccd b33bbd2e000000003f800000 0 00",
	"70 s 170 bf3504f200000000bf3504f4 00 000000003f4ccccd b33bbd2e000000003f800000 0 00",
	"71 v - bf3504f200000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"71 s 171 bf3504f200000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"72 v - 3f80000000000000333bbd2e 00 3f4ccccd80000000 3f80000000000000333bbd2e 0 00",
	"72 s 172 3f80000000000000333bbd2e 00 3f4ccccd80000000 3f80000000000000333bbd2e 0 00",
	"73 v - 3f80000000000000333bbd2e 00 3f4ccccd80000000 3f80000000000000333bbd2e 0 00",
	"73 s 173 3f80000000000000333bbd2e 00 3f4ccccd80000000 3f80000000000000333bbd2e 0 01",
	"74 v - 3f80000000000000333bbd2e 00 0000000080000000 000000000000000000000000 0 00",
	"74 s 174 3f80000000000000333bbd2e 00 0000000080000000 000000000000000000000000 0 00",
	"75 v - 3f80000000000000333bbd2e 00 3f0000003f000000 3f3504f2000000003f3504f4 0 00",
	"75 s 175 3f80000000000000333bbd2e 01 3f0000003f000000 3f3504f2000000003f3504f4 0 00",
	"76 v - 3f80000000000000333bbd2e 00 0000000080000000 000000000000000000000000 0 00",
	"76 s 176 3f80000000000000333bbd2e 00 0000000080000000 000000000000000000000000 0 00",
	"77 v - 3f3504f400000000bf3504f4 00 3f80000000000000 3f3504f0000000003f3504f6 0 00",
	"77 s 177 3f3504f400000000bf3504f4 00 3f80000000000000 3f3504f0000000003f3504f6 0 00",
	"78 v - 3f3504f400000000bf3504f4 00 0000000000000000 000000000000000000000000 0 00",
	"78 s 178 3f3504f400000000bf3504f4 00 0000000000000000 000000000000000000000000 0 00",
	"79 v - 3f3504f400000000bf3504f4 00 00000000bf800000 3f3504f600000000bf3504f0 0 00",
	"79 s 179 3f3504f400000000bf3504f4 00 00000000bf800000 3f3504f600000000bf3504f0 0 00",
	"80 v - 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"80 s 180 3f3504f400000000bf3504f4 00 0000000080000000 000000000000000000000000 0 00",
	"81 v - 333bbd2e00000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"81 s 181 333bbd2e00000000bf800000 00 00000000bf800000 333bbd2e00000000bf800000 0 00",
	"82 v - 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"82 s 182 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"83 v - 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
	"83 s 183 333bbd2e00000000bf800000 00 0000000080000000 000000000000000000000000 0 00",
};

class RoutingGlobalsRestorer
{
public:
	RoutingGlobalsRestorer() : m_saved(brawlerInputCollection::loadRoutingSettings()) {}
	~RoutingGlobalsRestorer() { store(m_saved); }

	static void store(const dInput::stickRouting::RoutingSettings& settings)
	{
		dAttackMachineSimulation::g_movementScheme = settings.scheme;
		dAttackMachineSimulation::g_swapMoveAndAimSticks = settings.legacySwap;
		dAttackMachineSimulation::g_gamepadMoveStickFeedsAim = settings.feedsAim;
		dAttackMachineSimulation::g_moveStickDeadzone = settings.moveDeadzone;
		dAttackMachineSimulation::g_aimStickDeadzone = settings.aimDeadzone;
		dAttackMachineSimulation::g_backStopMaxMagnitude = settings.backStopMaxMagnitude;
	}

private:
	const dInput::stickRouting::RoutingSettings m_saved;
};

struct ScriptRun
{
	std::vector<std::string> rows;
	int stampMismatches = 0;
};

inline ScriptRun runScript(const std::vector<ScriptFrame>& script)
{
	using brawlerInputCollection::loadRoutingSettings;
	const RoutingGlobalsRestorer restorer;
	brawlerInputCollection::BrawlerInputCollection collection;
	LocalInputCache<simulatableBrawler::PlayerInput> delayLine(simulatableBrawler::getZeroPlayerInput());
	ScriptRun run;
	std::uint32_t tick = 100u;
	double stagedSeconds = 0.0;
	char row[200];
	for (std::size_t index = 0; index < script.size(); ++index)
	{
		const ScriptFrame& frame = script[index];
		RoutingGlobalsRestorer::store(frame.settings);
		collection.setBound(frame.bound);

		if (frame.moveKeys)
			collection.noteMoveKeys(glm::vec2(frame.moveKeys->x, frame.moveKeys->y * -1.f), frame.dpadHeld);
		if (frame.leftStick)
			collection.noteLeftStick(glm::vec2(frame.leftStick->x, frame.leftStick->y * -1.f), loadRoutingSettings());
		if (frame.rightStick)
			collection.noteRightStick(glm::vec2(frame.rightStick->x, frame.rightStick->y), loadRoutingSettings());
		if (frame.toggleBlockLook)
			collection.toggleBlockLook();
		if (frame.holdGuard)
			collection.setHoldGuard(*frame.holdGuard);
		if (frame.leftAttack)
			collection.setLeftAttack(*frame.leftAttack);
		if (frame.rightAttack)
			collection.setRightAttack(*frame.rightAttack);

		if (frame.tickCharacter)
		{
			const double sampledSeconds = 10.0 + static_cast<double>(index) / 60.0;
			collection.setCamForward(frame.camForward);
			if (collection.liveSample().blockLook)
			{
				collection.setMouseAim(glm::vec3(0.f, 0.f, 0.f));
			}
			else
			{
				if (frame.primaryCursor.has_value())
					collection.noteCursor(*frame.primaryCursor);
				collection.setMouseAim(frame.mouseAim);
			}
			collection.stageSample(sampledSeconds, loadRoutingSettings());
			stagedSeconds = sampledSeconds;
		}

		std::snprintf(row, sizeof(row), "%zu v - %s", index, inputBytesOf(
			brawlerInputCollection::buildLatestVisualizationInput(collection.liveSample(), loadRoutingSettings())).c_str());
		run.rows.emplace_back(row);
		if (frame.publish)
		{
			collection.publishSample();
			const brawlerInputCollection::BrawlerInputSample* const published = collection.acquireLatestSample();
			if (published == nullptr || published->sampledSeconds != stagedSeconds)
				++run.stampMismatches;
		}
		for (int step = 0; step < frame.steps; ++step)
		{
			const simulatableBrawler::PlayerInput input = brawlerInputCollection::buildPlayerInput(
				collection.acquireLatestSample(), tick, delayLine, loadRoutingSettings());
			delayLine.push(static_cast<std::int32_t>(tick), input);
			std::snprintf(row, sizeof(row), "%zu s %u %s", index, tick, inputBytesOf(input).c_str());
			run.rows.emplace_back(row);
			++tick;
		}
	}
	return run;
}

inline std::vector<std::string> preMoveRows()
{
	return std::vector<std::string>(std::begin(kPreMoveRows), std::end(kPreMoveRows));
}

inline std::size_t firstDifference(const std::vector<std::string>& got, const std::vector<std::string>& expected)
{
	std::size_t index = 0;
	while (index < got.size() && index < expected.size() && got[index] == expected[index])
		++index;
	return index;
}

inline bool rowHasField(const std::string& row, const std::size_t field, const char* const value)
{
	std::size_t start = 0;
	for (std::size_t skipped = 0; skipped < field; ++skipped)
	{
		start = row.find(' ', start);
		if (start == std::string::npos)
			return false;
		++start;
	}
	const std::size_t end = row.find(' ', start);
	return row.compare(start, end == std::string::npos ? std::string::npos : end - start, value) == 0;
}

inline std::size_t countSimRows(const std::vector<std::string>& rows, const std::size_t field, const char* const value)
{
	std::size_t count = 0;
	for (const std::string& row : rows)
		if (rowHasField(row, 1, "s") && rowHasField(row, field, value))
			++count;
	return count;
}

constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;

} // namespace brawlerInputCollectionTest

TEST_CASE("BrawlerInputCollection.TheMovedCodeMatchesThePreMoveComponentByteForByte", "[InputPackaging][InputCollection]")
{
	using namespace brawlerInputCollectionTest;
	const std::vector<ScriptFrame> script = makeInputCollectionScript();
	const std::vector<std::string> expected = preMoveRows();
	REQUIRE(script.size() == 84);
	REQUIRE(expected.size() == 168);

	const ScriptRun run = runScript(script);
	const std::size_t first = firstDifference(run.rows, expected);
	INFO("first differing row " << first << ": got '" << (first < run.rows.size() ? run.rows[first] : std::string("<none>"))
		<< "', the pre-move component gave '" << (first < expected.size() ? expected[first] : std::string("<none>")) << "'");
	CHECK(run.rows.size() == expected.size());
	CHECK(first == expected.size());
	CHECK(run.stampMismatches == 0);

	CHECK(countSimRows(expected, 7, "1") == 2);
	CHECK(countSimRows(expected, 8, "01") == 3);
	CHECK(countSimRows(expected, 4, "10") == 6);
	CHECK(countSimRows(expected, 4, "01") == 3);
	CHECK(countSimRows(expected, 4, "11") == 1);
	bool schemes[4] = { false, false, false, false };
	for (const ScriptFrame& frame : script)
		schemes[static_cast<int>(frame.settings.scheme)] = true;
	CHECK((schemes[0] && schemes[1] && schemes[2] && schemes[3]));
}

TEST_CASE("BrawlerInputCollection.TheTableFailsWhenTheMoveStickNoLongerFeedsTheAim", "[InputPackaging][InputCollection]")
{
	using namespace brawlerInputCollectionTest;
	std::vector<ScriptFrame> script = makeInputCollectionScript();
	for (ScriptFrame& frame : script)
		frame.settings.feedsAim = false;
	const std::vector<std::string> expected = preMoveRows();
	const ScriptRun run = runScript(script);
	CHECK(run.rows.size() == expected.size());
	CHECK(firstDifference(run.rows, expected) < expected.size());
}

TEST_CASE("BrawlerInputCollection.TheMouseAimLiesOnFlatGround", "[InputPackaging][InputCollection]")
{
	using brawlerInputCollection::SimAimFrame;
	using brawlerInputCollection::mouseAimOnGround;
	const glm::dvec3 rayOrigin(0.0, 10.0, 0.0);
	const glm::dvec3 rayDirection = glm::normalize(glm::dvec3(3.0, -10.0, -4.0));
	const glm::dvec3 planePoint(0.0, 0.0, 0.0);
	for (const std::optional<glm::vec3>& groundUp : { std::optional<glm::vec3>(), std::optional<glm::vec3>(simFrame::kUp) })
	{
		const glm::vec3 aim = mouseAimOnGround<SimAimFrame>(rayOrigin, rayDirection, planePoint, groundUp);
		CHECK(std::fabs(aim.x - 0.6f) < 1e-5f);
		CHECK(std::fabs(aim.y) < 1e-5f);
		CHECK(std::fabs(aim.z + 0.8f) < 1e-5f);
	}
}

TEST_CASE("BrawlerInputCollection.OnATwentyDegreeSlopeTheMouseAimLiesInTheSlopePlane", "[InputPackaging][InputCollection]")
{
	using namespace brawlerInputCollectionTest;
	using brawlerInputCollection::SimAimFrame;
	using brawlerInputCollection::mouseAimOnGround;
	const double slope = 20.0 * kDegreesToRadians;
	const glm::vec3 groundUp(static_cast<float>(-std::sin(slope)), static_cast<float>(std::cos(slope)), 0.f);
	const glm::dvec3 planePoint(1.0, 2.0, 3.0);
	const glm::dvec3 target = planePoint + glm::dvec3(3.0, 3.0 * std::tan(slope), -4.0);
	const glm::dvec3 rayOrigin = planePoint + glm::dvec3(0.0, 10.0, 0.0);
	const glm::dvec3 rayDirection = glm::normalize(target - rayOrigin);

	const glm::vec3 aim = mouseAimOnGround<SimAimFrame>(rayOrigin, rayDirection, planePoint, groundUp);
	const glm::vec3 expected = glm::normalize(glm::vec3(target - planePoint));
	CHECK(std::fabs(glm::length(aim) - 1.f) < 1e-5f);
	CHECK(std::fabs(glm::dot(aim, groundUp)) < 1e-5f);
	CHECK(glm::length(aim - expected) < 1e-4f);
	CHECK(aim.y > 0.2f);

	const glm::vec3 flatAim = mouseAimOnGround<SimAimFrame>(rayOrigin, rayDirection, planePoint, std::nullopt);
	CHECK(std::fabs(flatAim.y) < 1e-5f);
	CHECK(glm::length(flatAim - aim) > 0.1f);
}

TEST_CASE("BrawlerInputCollection.ANearParallelRayIsRejectedAsAZeroAim", "[InputPackaging][InputCollection]")
{
	using brawlerInputCollection::SimAimFrame;
	using brawlerInputCollection::mouseAimOnGround;
	const glm::dvec3 rayOrigin(0.0, 1.0, 0.0);
	const glm::dvec3 planePoint(0.0, 0.0, 0.0);

	const glm::vec3 parallel = mouseAimOnGround<SimAimFrame>(
		rayOrigin, glm::normalize(glm::dvec3(1.0, -1e-6, 0.0)), planePoint, std::nullopt);
	CHECK(parallel == glm::vec3(0.f, 0.f, 0.f));

	const glm::vec3 steepEnough = mouseAimOnGround<SimAimFrame>(
		rayOrigin, glm::normalize(glm::dvec3(1.0, -0.01, 0.0)), planePoint, std::nullopt);
	CHECK(std::fabs(glm::length(steepEnough) - 1.f) < 1e-5f);
	CHECK(steepEnough.x > 0.99f);
}

TEST_CASE("BrawlerInputCollection.ACursorRayNotFoundGivesNoMouseAimAndTheCameraForwardAim", "[InputPackaging][InputCollection]")
{
	using brawlerInputCollection::BrawlerInputCollection;
	using brawlerInputCollection::SampleReads;
	using brawlerInputCollection::SimAimFrame;
	using brawlerInputCollection::mouseAimFromCursorRay;
	const glm::dvec3 rayOrigin(0.0, 10.0, 0.0);
	const glm::dvec3 rayDirection = glm::normalize(glm::dvec3(3.0, -10.0, -4.0));
	const glm::dvec3 planePoint(0.0, 0.0, 0.0);
	const glm::vec3 camForward = glm::normalize(glm::vec3(0.f, -0.5f, -1.f));
	const dInput::stickRouting::RoutingSettings settings = brawlerInputCollection::loadRoutingSettings();

	const glm::vec3 found = mouseAimFromCursorRay<SimAimFrame>(true, rayOrigin, rayDirection, planePoint, std::nullopt);
	CHECK(std::fabs(found.x - 0.6f) < 1e-5f);
	CHECK(std::fabs(found.y) < 1e-5f);
	CHECK(std::fabs(found.z + 0.8f) < 1e-5f);

	const glm::vec3 notFound = mouseAimFromCursorRay<SimAimFrame>(false, rayOrigin, rayDirection, planePoint, std::nullopt);
	CHECK(notFound == glm::vec3(0.f, 0.f, 0.f));

	BrawlerInputCollection input;
	input.setBound(true);
	input.setCamForward(camForward);
	input.setMouseAim(found);
	CHECK(glm::length(SampleReads{ input.liveSample(), settings }.buildAimDirection() - found) < 1e-5f);
	input.setMouseAim(notFound);
	CHECK(glm::length(SampleReads{ input.liveSample(), settings }.buildAimDirection() - simFrame::kForward) < 1e-5f);
}

#endif
