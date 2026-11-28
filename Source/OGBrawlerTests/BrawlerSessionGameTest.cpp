// SPDX-License-Identifier: BUSL-1.1
#if WITH_LOW_LEVEL_TESTS

#include "OGBrawler/BrawlerSessionGame.h"

#include "catch_amalgamated.hpp"

#include "OGBrawler/SimulatableBrawlerTypes.h"
#include "OGSimulation/SimulationFrame.h"

#include <cstdint>
#include <type_traits>

TEST_CASE("BrawlerSessionGame.TheNeutralInputIsTheZeroInputNotAValueInitialisedOne", "[SimulatableBrawler]")
{
	const simulatableBrawler::PlayerInput neutral = BrawlerSessionGame::neutralInput();
	const simulatableBrawler::PlayerInput zero = simulatableBrawler::getZeroPlayerInput();
	CHECK(neutral.aimDirection == zero.aimDirection);
	CHECK(neutral.attackLeft == zero.attackLeft);
	CHECK(neutral.attackRight == zero.attackRight);
	CHECK(neutral.moveStick == zero.moveStick);
	CHECK(neutral.moveDirectionWorld == zero.moveDirectionWorld);
	CHECK(neutral.triggeredActionId == zero.triggeredActionId);
	CHECK(neutral.flags == zero.flags);

	CHECK(neutral.aimDirection == simFrame::kUp);
	const simulatableBrawler::PlayerInput valueInitialised{};
	CHECK(neutral.aimDirection != valueInitialised.aimDirection);
}

TEST_CASE("BrawlerSessionGame.ThePresentationSliceDefaultsToNoScoreEntry", "[SimulatableBrawler]")
{
	static_assert(std::is_same_v<decltype(BrawlerSessionGame::AuthorityPresentationSlice::ringoutScore), uint32_t>,
		"BrawlerSessionGame's presentation slice carries the ring-out score as og-brawler's uint32_t");
	const BrawlerSessionGame::AuthorityPresentationSlice slice{};
	CHECK(slice.ringoutScore == 0u);
	CHECK_FALSE(slice.hasScoreEntry);
}

#endif // WITH_LOW_LEVEL_TESTS
