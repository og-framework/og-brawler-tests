// SPDX-License-Identifier: BUSL-1.1
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/LocalPlayers/BrawlerSeatPolicy.h"
#include "OGBrawler/OGBrawlerLog.h"
#include "OGBrawler/SessionConstants.h"
#include "OGBrawler/SimCharacterId.h"

#include "glm/geometric.hpp"
#include "glm/vec3.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace brawlerSeatPolicyTest
{

using namespace brawlerSeatPolicy;

struct SinkCapture
{
    std::vector<std::string>         lines;
    std::function<void(const char*)> previous = ::ogblog::g_sink;

    SinkCapture() { ::ogblog::setGlobal([this](const char* line) { lines.emplace_back(line); }); }
    ~SinkCapture() { ::ogblog::setGlobal(std::move(previous)); }
};

constexpr unsigned int kAssignable = static_cast<unsigned int>(SimCharacterIdAllocator::kLastAssignable);

BrawlerSeatPolicy& spendIds(BrawlerSeatPolicy& policy, unsigned int count)
{
    for (unsigned int i = 0u; i < count; ++i)
        REQUIRE(policy.allocateSimId().has_value());
    return policy;
}

const glm::vec3 kPrimary(3.f, 2.f, -3.f);

const std::array<glm::vec3, 3> kRingAroundPrimary{
    glm::vec3(4.5f, 2.f, -3.f),
    glm::vec3(2.25f, 2.f, -1.70096195f),
    glm::vec3(2.25f, 2.f, -4.29903793f),
};

} // namespace brawlerSeatPolicyTest

TEST_CASE("BrawlerSeatPolicy.SimIdsRunFromOneInOrderAndSimIdsLeftCountsDown", "[BrawlerSeatPolicy]")
{
    using namespace brawlerSeatPolicyTest;

    const SinkCapture capture;
    BrawlerSeatPolicy policy(og::brawler::session::hardPlayerCeiling, og::brawler::session::maxLocalPlayersPerClient);
    REQUIRE(policy.simIdsLeft() == kAssignable);
    for (unsigned int expected = 1u; expected <= kAssignable; ++expected)
    {
        const std::optional<SimCharacterId> simId = policy.allocateSimId();
        REQUIRE(simId.has_value());
        REQUIRE(toStorageKey(*simId) == expected);
        REQUIRE(policy.simIdsLeft() == kAssignable - expected);
    }
}

TEST_CASE("BrawlerSeatPolicy.TheAllocationThatLeavesThirtyTwoIdsWarnsAndSoDoesEachLaterOne", "[BrawlerSeatPolicy]")
{
    using namespace brawlerSeatPolicyTest;

    constexpr unsigned int kWarnAtOrBelow = 32u;
    const SinkCapture capture;
    BrawlerSeatPolicy policy(og::brawler::session::hardPlayerCeiling, og::brawler::session::maxLocalPlayersPerClient);
    spendIds(policy, kAssignable - kWarnAtOrBelow - 1u);
    REQUIRE(policy.simIdsLeft() == kWarnAtOrBelow + 1u);
    CHECK(capture.lines.empty());

    for (int left = static_cast<int>(kWarnAtOrBelow); left >= 0; --left)
    {
        const std::size_t before = capture.lines.size();
        REQUIRE(policy.allocateSimId().has_value());
        REQUIRE(capture.lines.size() == before + 1u);
        CHECK(capture.lines.back() == "[Warning][Admission] simIdsLeft=" + std::to_string(left));
    }
    CHECK(policy.simIdsLeft() == 0u);
    CHECK(capture.lines.size() == static_cast<std::size_t>(kWarnAtOrBelow) + 1u);
}

TEST_CASE("BrawlerSeatPolicy.AfterTheLastIdEachCallReturnsNoIdAndLogsTheErrorOnceWithoutAborting", "[BrawlerSeatPolicy]")
{
    using namespace brawlerSeatPolicyTest;

    const SinkCapture capture;
    BrawlerSeatPolicy policy(og::brawler::session::hardPlayerCeiling, og::brawler::session::maxLocalPlayersPerClient);
    spendIds(policy, kAssignable);
    REQUIRE(policy.simIdsLeft() == 0u);

    for (int call = 0; call < 3; ++call)
    {
        const std::size_t before = capture.lines.size();
        CHECK_FALSE(policy.allocateSimId().has_value());
        REQUIRE(capture.lines.size() == before + 1u);
        CHECK(capture.lines.back() == "[Error][Admission] simIdsExhausted");
        CHECK(policy.simIdsLeft() == 0u);
    }
}

TEST_CASE("BrawlerSeatPolicy.JoinersOneToThreeStandOnTheRingAroundThePrimaryWithoutAProbe", "[BrawlerSeatPolicy]")
{
    using namespace brawlerSeatPolicyTest;

    const BrawlerSeatPolicy policy(og::brawler::session::hardPlayerCeiling, og::brawler::session::maxLocalPlayersPerClient);
    std::array<glm::vec3, 3> placed{};
    for (std::uint8_t index = 1u; index <= 3u; ++index)
    {
        const std::optional<glm::vec3> position = policy.joinerPosition(index, kPrimary, HeightProbe{});
        REQUIRE(position.has_value());
        placed[index - 1u] = *position;
        CHECK(position->x == kRingAroundPrimary[index - 1u].x);
        CHECK(position->y == kRingAroundPrimary[index - 1u].y);
        CHECK(position->z == kRingAroundPrimary[index - 1u].z);
        CHECK(position->y == kPrimary.y);
        CHECK(std::abs(glm::length(*position - kPrimary) - 1.5f) < 1e-5f);
    }
    CHECK(placed[0] != placed[1]);
    CHECK(placed[0] != placed[2]);
    CHECK(placed[1] != placed[2]);
}

TEST_CASE("BrawlerSeatPolicy.ThePrimaryIndexOrAMissingPrimaryPoseGivesNoJoinerPosition", "[BrawlerSeatPolicy]")
{
    using namespace brawlerSeatPolicyTest;

    const BrawlerSeatPolicy policy(og::brawler::session::hardPlayerCeiling, og::brawler::session::maxLocalPlayersPerClient);
    const HeightProbe flat = [](float, float) { return std::optional<float>(0.f); };
    CHECK_FALSE(policy.joinerPosition(0u, kPrimary, HeightProbe{}).has_value());
    CHECK_FALSE(policy.joinerPosition(0u, kPrimary, flat).has_value());
    for (std::uint8_t index = 1u; index <= 3u; ++index)
    {
        CHECK_FALSE(policy.joinerPosition(index, std::nullopt, HeightProbe{}).has_value());
        CHECK_FALSE(policy.joinerPosition(index, std::nullopt, flat).has_value());
    }
}

TEST_CASE("BrawlerSeatPolicy.AProbeThatRefusesIndexOnesFirstCandidateGivesItsSecond", "[BrawlerSeatPolicy]")
{
    using namespace brawlerSeatPolicyTest;

    const BrawlerSeatPolicy policy(og::brawler::session::hardPlayerCeiling, og::brawler::session::maxLocalPlayersPerClient);
    const glm::vec3 refused = kRingAroundPrimary[0];
    int refusals = 0;
    const HeightProbe probe = [&](float x, float z) -> std::optional<float> {
        if (x == refused.x && z == refused.z)
        {
            ++refusals;
            return std::nullopt;
        }
        return 0.5f;
    };
    const std::optional<glm::vec3> position = policy.joinerPosition(1u, kPrimary, probe);
    REQUIRE(position.has_value());
    CHECK(refusals == 1);
    CHECK(position->x == kRingAroundPrimary[1].x);
    CHECK(position->z == kRingAroundPrimary[1].z);
    CHECK(position->y == kPrimary.y);
}

TEST_CASE("BrawlerSeatPolicy.AProbeThatRefusesEveryCandidateOrThePrimaryGivesNoPosition", "[BrawlerSeatPolicy]")
{
    using namespace brawlerSeatPolicyTest;

    const BrawlerSeatPolicy policy(og::brawler::session::hardPlayerCeiling, og::brawler::session::maxLocalPlayersPerClient);
    int candidateProbes = 0;
    const HeightProbe onlyThePrimary = [&](float x, float z) -> std::optional<float> {
        if (x == kPrimary.x && z == kPrimary.z)
            return 0.f;
        ++candidateProbes;
        return std::nullopt;
    };
    for (std::uint8_t index = 1u; index <= 3u; ++index)
        CHECK_FALSE(policy.joinerPosition(index, kPrimary, onlyThePrimary).has_value());
    CHECK(candidateProbes == 9);

    const HeightProbe notThePrimary = [](float x, float z) -> std::optional<float> {
        if (x == kPrimary.x && z == kPrimary.z)
            return std::nullopt;
        return 0.f;
    };
    for (std::uint8_t index = 1u; index <= 3u; ++index)
        CHECK_FALSE(policy.joinerPosition(index, kPrimary, notThePrimary).has_value());
}

TEST_CASE("BrawlerSeatPolicy.OnASlopedProbeAJoinerKeepsThePrimarysHeightAboveTheGround", "[BrawlerSeatPolicy]")
{
    using namespace brawlerSeatPolicyTest;

    const BrawlerSeatPolicy policy(og::brawler::session::hardPlayerCeiling, og::brawler::session::maxLocalPlayersPerClient);
    const HeightProbe slope = [](float x, float) { return std::optional<float>(0.5f * x); };
    const std::array<float, 3> expectedY{ 2.75f, 1.625f, 1.625f };
    for (std::uint8_t index = 1u; index <= 3u; ++index)
    {
        const std::optional<glm::vec3> position = policy.joinerPosition(index, kPrimary, slope);
        REQUIRE(position.has_value());
        CHECK(position->x == kRingAroundPrimary[index - 1u].x);
        CHECK(position->z == kRingAroundPrimary[index - 1u].z);
        CHECK(position->y == expectedY[index - 1u]);
        CHECK(position->y - 0.5f * position->x == kPrimary.y - 0.5f * kPrimary.x);
    }
}

TEST_CASE("BrawlerSeatPolicy.TheAdmissionLineNamesSessionConstantsOnlyWhenBothValuesAreTheConstants", "[BrawlerSeatPolicy]")
{
    CHECK(brawlerSeatPolicy::BrawlerSeatPolicy(8, 4).admissionLine()
          == "[Admission] maxPlayers=8 maxLocalPerConnection=4 (SessionConstants)");
    CHECK(brawlerSeatPolicy::BrawlerSeatPolicy(6, 2).admissionLine() == "[Admission] maxPlayers=6 maxLocalPerConnection=2 (config)");
    CHECK(brawlerSeatPolicy::BrawlerSeatPolicy(8, 2).admissionLine() == "[Admission] maxPlayers=8 maxLocalPerConnection=2 (config)");
    CHECK(brawlerSeatPolicy::BrawlerSeatPolicy(6, 4).admissionLine() == "[Admission] maxPlayers=6 maxLocalPerConnection=4 (config)");
    CHECK(og::brawler::session::hardPlayerCeiling == 8);
    CHECK(og::brawler::session::maxLocalPlayersPerClient == 4);
}

TEST_CASE("BrawlerSeatPolicy.ASeatIsRecordedLookedUpAndVacatedAndItsIdIsNotHandedOutAgain", "[BrawlerSeatPolicy]")
{
    using namespace brawlerSeatPolicyTest;

    const SinkCapture capture;
    BrawlerSeatPolicy policy(og::brawler::session::hardPlayerCeiling, og::brawler::session::maxLocalPlayersPerClient);
    const SimCharacterId primary = *policy.allocateSimId();
    const SimCharacterId joiner  = *policy.allocateSimId();
    policy.recordSeat(7u, 0u, primary);
    policy.recordSeat(7u, 1u, joiner);
    CHECK(policy.simIdOf(7u, 0u) == primary);
    CHECK(policy.simIdOf(7u, 1u) == joiner);
    CHECK_FALSE(policy.simIdOf(7u, 2u).has_value());
    CHECK_FALSE(policy.simIdOf(8u, 0u).has_value());

    policy.vacate(7u, 1u);
    CHECK_FALSE(policy.simIdOf(7u, 1u).has_value());
    CHECK(policy.simIdOf(7u, 0u) == primary);

    const std::optional<SimCharacterId> next = policy.allocateSimId();
    REQUIRE(next.has_value());
    CHECK(*next != joiner);
    CHECK(*next != primary);
    CHECK(toStorageKey(*next) == 3u);
    policy.recordSeat(7u, 1u, *next);
    CHECK(policy.simIdOf(7u, 1u) == next);
    CHECK(policy.simIdsLeft() == kAssignable - 3u);
}

#endif // WITH_LOW_LEVEL_TESTS
