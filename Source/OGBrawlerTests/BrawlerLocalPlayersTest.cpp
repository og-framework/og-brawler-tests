// SPDX-License-Identifier: BUSL-1.1
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/BrawlerJoinScreen.h"
#include "OGBrawler/LocalPlayers/BrawlerLocalPlayers.h"
#include "OGBrawler/SessionConstants.h"
#include "OGBrawler/SimCharacterId.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace brawlerLocalPlayersTest
{

using namespace brawlerLocalPlayers;

constexpr SimCharacterId sim(std::uint8_t id)
{
    return static_cast<SimCharacterId>(id);
}

void makeLive(LocalPlayerSet& set, std::uint8_t index, SimCharacterId simId)
{
    set.requestJoin(index);
    set.onRosterLocal(index, simId);
}

LocalPlayerSet setWanting(unsigned int maskOfIndicesOneToThree)
{
    LocalPlayerSet set;
    for (std::uint8_t index = 1u; index <= 3u; ++index)
    {
        if ((maskOfIndicesOneToThree >> (index - 1u)) & 1u)
            set.requestJoin(index);
    }
    return set;
}

constexpr std::array<Refusal, 7> kEveryRefusal{ Refusal::NotSupported, Refusal::IndexOutOfRange, Refusal::AlreadySeated,
                                                Refusal::NotSeated,    Refusal::SessionFull,     Refusal::PrimaryStays,
                                                Refusal::SpawnFailed };

} // namespace brawlerLocalPlayersTest

TEST_CASE("BrawlerLocalPlayers.ANewSetHoldsOneAbsentEntryPerLocalIndexAndWantsOnlyThePrimary",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    const LocalPlayerSet set;
    REQUIRE(set.players().size() == static_cast<std::size_t>(og::brawler::session::maxLocalPlayersPerClient));
    CHECK(set.sessionMaxPlayers() == og::brawler::session::hardPlayerCeiling);
    for (std::size_t index = 0u; index < set.players().size(); ++index)
    {
        const LocalPlayer& player = set.players()[index];
        CHECK(player.state == State::Absent);
        CHECK(player.simId == SimCharacterId::None);
        CHECK(player.wanted == (index == kPrimaryIndex));
        CHECK_FALSE(player.lastRefusal.has_value());
        CHECK(player.refusalSerial == 0u);
    }
}

TEST_CASE("BrawlerLocalPlayers.JoinAndLeaveIndicesOverEveryWantedSetOfIndicesOneToThree",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    int setsChecked = 0;
    for (unsigned int mask = 0u; mask < 8u; ++mask)
    {
        CAPTURE(mask);
        std::optional<std::uint8_t> lowestFree;
        std::optional<std::uint8_t> highestWanted;
        for (std::uint8_t index = 1u; index <= 3u; ++index)
        {
            const bool wanted = (mask >> (index - 1u)) & 1u;
            if (!wanted && !lowestFree.has_value())
                lowestFree = index;
            if (wanted)
                highestWanted = index;
        }

        LocalPlayerSet set = setWanting(mask);
        const std::optional<std::uint8_t> leaving = set.leaveIndex();
        CHECK(leaving == highestWanted);
        CHECK(leaving != std::optional<std::uint8_t>(kPrimaryIndex));
        CHECK(set.joinIndex(10.0) == lowestFree);
        ++setsChecked;
    }
    CHECK(setsChecked == 8);
}

TEST_CASE("BrawlerLocalPlayers.TheFifthLocalPlayerSendsNothingAndShowsTheCapNoticeForItsWindowOnly",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    for (std::uint8_t expected = 1u; expected <= 3u; ++expected)
    {
        const std::optional<std::uint8_t> joining = set.joinIndex(1.0);
        REQUIRE(joining == std::optional<std::uint8_t>(expected));
        CHECK(set.requestJoin(*joining));
    }
    CHECK_FALSE(set.notice(1.0).has_value());

    const std::array<LocalPlayer, kLocalPlayerCount> before = set.players();
    CHECK_FALSE(set.joinIndex(100.0).has_value());
    CHECK(set.players() == before);

    const std::string capText = brawlerJoinScreen::localPlayerLimitNoticeText(og::brawler::session::maxLocalPlayersPerClient);
    CHECK(capText == "No local player added: this PC already has 4, the most one PC can have.");
    CHECK(set.noticeKind(100.0) == Notice::LocalPlayerLimit);
    CHECK(set.notice(100.0) == std::optional<std::string>(capText));
    CHECK(set.notice(100.0 + brawlerJoinScreen::kLocalPlayerLimitNoticeSeconds - 0.01) == std::optional<std::string>(capText));
    CHECK_FALSE(set.notice(100.0 + brawlerJoinScreen::kLocalPlayerLimitNoticeSeconds).has_value());
    CHECK_FALSE(set.notice(1000.0).has_value());
    CHECK_FALSE(set.notice(99.9).has_value());
    CHECK(set.noticeKind(1000.0) == Notice::None);
}

TEST_CASE("BrawlerLocalPlayers.AJoinGoesRequestedThenLiveAndALeaveStaysLeavingUntilTheRosterRemovesIt",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    CHECK(set.requestJoin(1u));
    CHECK(set.players()[1].state == State::Requested);
    CHECK(set.players()[1].wanted);
    CHECK_FALSE(set.requestJoin(1u));

    set.onRosterLocal(1u, sim(5u));
    set.onRosterLocal(1u, sim(5u));
    CHECK(set.players()[1].state == State::Live);
    CHECK(set.players()[1].simId == sim(5u));
    CHECK_FALSE(set.requestJoin(1u));

    CHECK(set.requestLeave(1u));
    CHECK(set.players()[1].state == State::Leaving);
    CHECK_FALSE(set.players()[1].wanted);
    CHECK_FALSE(set.requestLeave(1u));

    set.onRosterLocal(1u, sim(5u));
    CHECK(set.players()[1].state == State::Leaving);
    CHECK_FALSE(set.players()[1].wanted);

    set.onRosterRemoved(sim(5u));
    CHECK(set.players()[1].state == State::Absent);
    CHECK(set.players()[1].simId == SimCharacterId::None);
    CHECK_FALSE(set.requestLeave(1u));
    CHECK(set.joinIndex(2.0) == std::optional<std::uint8_t>(1u));
}

TEST_CASE("BrawlerLocalPlayers.ALeaveThenAJoinOfOneIndexWaitsForTheOldCharactersRemoveAndTakesTheNewSimId",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    makeLive(set, 1u, sim(5u));
    CHECK(set.requestLeave(1u));
    CHECK(set.requestJoin(1u));
    CHECK(set.players()[1].state == State::Requested);
    CHECK(set.players()[1].wanted);

    set.onRosterLocal(1u, sim(5u));
    CHECK(set.players()[1].state == State::Requested);

    set.onRosterRemoved(sim(5u));
    CHECK(set.players()[1].state == State::Requested);
    CHECK(set.players()[1].simId == SimCharacterId::None);

    set.onRosterLocal(1u, sim(6u));
    CHECK(set.players()[1].state == State::Live);
    CHECK(set.players()[1].simId == sim(6u));
}

TEST_CASE("BrawlerLocalPlayers.SessionFullClearsWantedAndShowsTheSessionFullTextForItsWindow",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    REQUIRE(set.requestJoin(1u));
    set.onRefused(Op::Join, 1u, Refusal::SessionFull, 50.0);
    CHECK(set.players()[1].state == State::Absent);
    CHECK_FALSE(set.players()[1].wanted);
    CHECK(set.players()[1].lastRefusal == std::optional<Refusal>(Refusal::SessionFull));
    CHECK(set.players()[1].refusalSerial == 1u);

    const std::string fullText = brawlerJoinScreen::localPlayerSessionFullNoticeText(og::brawler::session::hardPlayerCeiling);
    CHECK(fullText == "No local player added: the session already has 8 players, the most it can have.");
    CHECK(set.noticeKind(50.0) == Notice::SessionFull);
    CHECK(set.notice(50.0) == std::optional<std::string>(fullText));
    CHECK_FALSE(set.notice(50.0 + brawlerJoinScreen::kLocalPlayerLimitNoticeSeconds).has_value());
    CHECK(set.joinIndex(60.0) == std::optional<std::uint8_t>(1u));

    LocalPlayerSet smallSession(4);
    REQUIRE(smallSession.requestJoin(2u));
    smallSession.onRefused(Op::Join, 2u, Refusal::SessionFull, 0.0);
    CHECK(smallSession.notice(0.0)
          == std::optional<std::string>("No local player added: the session already has 4 players, the most it can have."));
}

TEST_CASE("BrawlerLocalPlayers.AlreadySeatedAndNotSeatedChangeNoStateTheRosterHasSet",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    makeLive(set, 1u, sim(5u));
    const LocalPlayer live = set.players()[1];

    set.onRefused(Op::Join, 1u, Refusal::AlreadySeated, 1.0);
    set.onRefused(Op::Leave, 1u, Refusal::NotSeated, 1.0);
    CHECK(set.players()[1].state == live.state);
    CHECK(set.players()[1].simId == live.simId);
    CHECK(set.players()[1].wanted == live.wanted);
    CHECK(set.players()[1].lastRefusal == std::optional<Refusal>(Refusal::NotSeated));
    CHECK(set.players()[1].refusalSerial == 2u);

    REQUIRE(set.requestJoin(2u));
    set.onRefused(Op::Join, 2u, Refusal::AlreadySeated, 1.0);
    CHECK(set.players()[2].state == State::Requested);
    CHECK(set.players()[2].wanted);

    REQUIRE(set.requestLeave(1u));
    set.onRosterRemoved(sim(5u));
    set.onRefused(Op::Leave, 1u, Refusal::NotSeated, 2.0);
    CHECK(set.players()[1].state == State::Absent);
    CHECK(set.players()[1].simId == SimCharacterId::None);
    CHECK_FALSE(set.players()[1].wanted);
    CHECK_FALSE(set.notice(2.0).has_value());
}

TEST_CASE("BrawlerLocalPlayers.EveryJoinRefusalButAlreadySeatedEndsTheRequestAndALeftOverCharacterStillLeaves",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    int reasonsChecked = 0;
    for (const Refusal reason : kEveryRefusal)
    {
        const std::string reasonName(refusalName(reason));
        CAPTURE(reasonName);
        LocalPlayerSet set;
        REQUIRE(set.requestJoin(3u));
        set.onRefused(Op::Join, 3u, reason, 0.0);
        if (reason == Refusal::AlreadySeated)
        {
            CHECK(set.players()[3].state == State::Requested);
            CHECK(set.players()[3].wanted);
        }
        else
        {
            CHECK(set.players()[3].state == State::Absent);
            CHECK_FALSE(set.players()[3].wanted);
        }
        ++reasonsChecked;
    }
    CHECK(reasonsChecked == 7);

    LocalPlayerSet set;
    makeLive(set, 1u, sim(5u));
    REQUIRE(set.requestLeave(1u));
    REQUIRE(set.requestJoin(1u));
    set.onRefused(Op::Join, 1u, Refusal::SpawnFailed, 0.0);
    CHECK(set.players()[1].state == State::Leaving);
    CHECK_FALSE(set.players()[1].wanted);
    set.onRosterLocal(1u, sim(5u));
    CHECK(set.players()[1].state == State::Leaving);
    set.onRosterRemoved(sim(5u));
    CHECK(set.players()[1].state == State::Absent);
}

TEST_CASE("BrawlerLocalPlayers.ARefusedLeaveKeepsTheCharacterAndANotSeatedLeaveWithNoCharacterEnds",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    set.onRosterLocal(kPrimaryIndex, sim(1u));
    CHECK(set.players()[0].state == State::Live);
    REQUIRE(set.requestLeave(kPrimaryIndex));
    set.onRefused(Op::Leave, kPrimaryIndex, Refusal::PrimaryStays, 0.0);
    CHECK(set.players()[0].state == State::Live);
    CHECK(set.players()[0].simId == sim(1u));
    CHECK(set.players()[0].wanted);

    makeLive(set, 2u, sim(2u));
    REQUIRE(set.requestLeave(2u));
    set.onRefused(Op::Leave, 2u, Refusal::NotSupported, 0.0);
    CHECK(set.players()[2].state == State::Live);
    CHECK(set.players()[2].wanted);

    REQUIRE(set.requestJoin(3u));
    REQUIRE(set.requestLeave(3u));
    set.onRefused(Op::Join, 3u, Refusal::SessionFull, 0.0);
    CHECK(set.players()[3].state == State::Leaving);
    set.onRefused(Op::Leave, 3u, Refusal::NotSeated, 0.0);
    CHECK(set.players()[3].state == State::Absent);
    CHECK_FALSE(set.players()[3].wanted);
}

TEST_CASE("BrawlerLocalPlayers.ALeaveThenAJoinOfThePrimaryAnsweredPrimaryStaysAndAlreadySeatedEndsLive",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    set.onRosterLocal(kPrimaryIndex, sim(5u));
    REQUIRE(set.requestLeave(kPrimaryIndex));
    REQUIRE(set.requestJoin(kPrimaryIndex));
    REQUIRE(set.players()[0].state == State::Requested);

    set.onRefused(Op::Leave, kPrimaryIndex, Refusal::PrimaryStays, 1.0);
    set.onRefused(Op::Join, kPrimaryIndex, Refusal::AlreadySeated, 1.0);
    for (int frame = 0; frame < 3; ++frame)
        set.onRosterLocal(kPrimaryIndex, sim(5u));
    CHECK(set.players()[0].state == State::Live);
    CHECK(set.players()[0].simId == sim(5u));
    CHECK(set.players()[0].wanted);
    CHECK(set.players()[0].refusalSerial == 2u);
}

TEST_CASE("BrawlerLocalPlayers.ALeaveThenAJoinOnAServerWithoutSeatsKeepsTheListedCharacterLive",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    set.onRosterLocal(kPrimaryIndex, sim(5u));
    REQUIRE(set.requestLeave(kPrimaryIndex));
    REQUIRE(set.requestJoin(kPrimaryIndex));

    set.onRefused(Op::Leave, kPrimaryIndex, Refusal::NotSupported, 1.0);
    set.onRefused(Op::Join, kPrimaryIndex, Refusal::NotSupported, 1.0);
    for (int frame = 0; frame < 3; ++frame)
        set.onRosterLocal(kPrimaryIndex, sim(5u));
    CHECK(set.players()[0].state == State::Live);
    CHECK(set.players()[0].simId == sim(5u));
    CHECK(set.players()[0].wanted);
}

TEST_CASE("BrawlerLocalPlayers.AnAlreadySeatedJoinWhoseLeaveRefusalWasDroppedTakesTheHeldCharacterLive",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    makeLive(set, 2u, sim(7u));
    REQUIRE(set.requestLeave(2u));
    REQUIRE(set.requestJoin(2u));

    set.onRefused(Op::Join, 2u, Refusal::AlreadySeated, 1.0);
    set.onRosterLocal(2u, sim(7u));
    CHECK(set.players()[2].state == State::Live);
    CHECK(set.players()[2].simId == sim(7u));
    CHECK(set.players()[2].wanted);

    LocalPlayerSet fresh;
    REQUIRE(fresh.requestJoin(3u));
    fresh.onRefused(Op::Join, 3u, Refusal::AlreadySeated, 1.0);
    CHECK(fresh.players()[3].state == State::Requested);
    fresh.onRosterLocal(3u, sim(8u));
    CHECK(fresh.players()[3].state == State::Live);
}

TEST_CASE("BrawlerLocalPlayers.ADisconnectKeepsWantedAndTheReconnectAsksAgainForEveryWantedIndexButThePrimary",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    set.onRosterLocal(kPrimaryIndex, sim(1u));
    makeLive(set, 1u, sim(2u));
    makeLive(set, 2u, sim(3u));
    REQUIRE(set.requestJoin(3u));
    REQUIRE(set.requestLeave(2u));

    set.onDisconnected();
    for (const LocalPlayer& player : set.players())
    {
        CHECK(player.state == State::Absent);
        CHECK(player.simId == SimCharacterId::None);
    }
    CHECK(set.players()[0].wanted);
    CHECK(set.players()[1].wanted);
    CHECK_FALSE(set.players()[2].wanted);
    CHECK(set.players()[3].wanted);

    const IndexList again = set.onConnected();
    REQUIRE(again.count == 2u);
    CHECK(again.indices[0] == 1u);
    CHECK(again.indices[1] == 3u);
    CHECK(set.players()[0].state == State::Absent);
    CHECK(set.players()[1].state == State::Requested);
    CHECK(set.players()[2].state == State::Absent);
    CHECK(set.players()[3].state == State::Requested);
    CHECK(set.onConnected().count == 0u);
}

TEST_CASE("BrawlerLocalPlayers.OutOfRangeIndicesAndTheNoneSimIdChangeNothing",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    LocalPlayerSet set;
    makeLive(set, 1u, sim(5u));
    const std::array<LocalPlayer, kLocalPlayerCount> before = set.players();

    const auto pastTheEnd = static_cast<std::uint8_t>(kLocalPlayerCount);
    CHECK_FALSE(set.requestJoin(pastTheEnd));
    CHECK_FALSE(set.requestLeave(pastTheEnd));
    set.onRosterLocal(pastTheEnd, sim(9u));
    set.onRosterLocal(2u, SimCharacterId::None);
    set.onRosterRemoved(SimCharacterId::None);
    set.onRosterRemoved(sim(9u));
    set.onRefused(Op::Join, pastTheEnd, Refusal::SessionFull, 0.0);
    CHECK(set.players() == before);
    CHECK_FALSE(set.notice(0.0).has_value());
}

TEST_CASE("BrawlerLocalPlayers.EveryStateOpAndRefusalHasItsOwnName",
          "[BrawlerJoinScreen][BrawlerLocalPlayers]")
{
    using namespace brawlerLocalPlayersTest;

    CHECK(std::string(stateName(State::Absent)) == "Absent");
    CHECK(std::string(stateName(State::Requested)) == "Requested");
    CHECK(std::string(stateName(State::Live)) == "Live");
    CHECK(std::string(stateName(State::Leaving)) == "Leaving");
    CHECK(std::string(opName(Op::Join)) == "Join");
    CHECK(std::string(opName(Op::Leave)) == "Leave");
    const std::array<std::string, 7> names{ "NotSupported", "IndexOutOfRange", "AlreadySeated", "NotSeated",
                                                 "SessionFull",  "PrimaryStays",    "SpawnFailed" };
    for (std::size_t i = 0u; i < kEveryRefusal.size(); ++i)
        CHECK(std::string(refusalName(kEveryRefusal[i])) == names[i]);
}

#endif // WITH_LOW_LEVEL_TESTS
