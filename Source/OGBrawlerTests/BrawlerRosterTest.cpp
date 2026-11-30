// SPDX-License-Identifier: BUSL-1.1
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/BrawlerRoster.h"
#include "OGBrawler/BrawlerMovementSimulation.h"
#include "OGBrawler/BrawlerRingoutSimulation.h"
#include "OGBrawler/SimulatableBrawler.h"
#include "OGBrawler/SimulatableBrawlerTypes.h"
#include "OGSimulation/BodyId.h"

#include <bit>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace brawlerRosterTest
{

using brawlerRingout::SpawnSlotAllocator;

inline const simulatableBrawler::StaticData& prototypeStaticData()
{
    static const simulatableBrawler::StaticData staticData;
    return staticData;
}

inline std::unique_ptr<SimulatableBrawler> brawlerWithBodies(std::uint32_t ownBodyId, std::uint32_t parentBodyId)
{
    auto brawler = std::make_unique<SimulatableBrawler>(prototypeStaticData());
    PhysicsRuntimeBindings& bindings =
        brawler->editPhysicsComposite().edit<brawlerMovementSimulation::PhysicsDeclaration>().bindings;
    bindings.ownBodyId    = BodyId{ ownBodyId };
    bindings.parentBodyId = BodyId{ parentBodyId };
    return brawler;
}

inline std::uint32_t spawnSlotIC(const SimulatableBrawler& brawler)
{
    return brawler.getAllState().getState().get<brawlerRingout::InitialConditions>().spawnSlot;
}

inline const brawlerMovementSimulation::InitialConditions& movementIC(const SimulatableBrawler& brawler)
{
    return brawler.getAllState().getState().get<brawlerMovementSimulation::InitialConditions>();
}

inline bool bitEqual(const glm::vec3& a, const glm::vec3& b)
{
    return std::bit_cast<std::uint32_t>(a.x) == std::bit_cast<std::uint32_t>(b.x)
        && std::bit_cast<std::uint32_t>(a.y) == std::bit_cast<std::uint32_t>(b.y)
        && std::bit_cast<std::uint32_t>(a.z) == std::bit_cast<std::uint32_t>(b.z);
}

struct NineArrivals
{
    BrawlerRoster                                     roster;
    std::vector<std::unique_ptr<SimulatableBrawler>>  brawlers;
    std::vector<std::uint32_t>                        slots;

    NineArrivals()
    {
        for (std::uint32_t id = 1u; id <= 9u; ++id)
        {
            brawlers.push_back(brawlerWithBodies(id, id));
            slots.push_back(roster.acquireSpawnSlot(*brawlers.back(), id));
        }
    }
};

inline std::vector<brawlerRingout::LevelSpawnPoint> threePlacements()
{
    return {
        brawlerRingout::LevelSpawnPoint{ "b", glm::vec3(1.f, 2.f, 1.f) },
        brawlerRingout::LevelSpawnPoint{ "a", glm::vec3(2.f, 2.f, 2.f) },
        brawlerRingout::LevelSpawnPoint{ "low", glm::vec3(0.f, -4.5f, 0.f) },
    };
}

} // namespace brawlerRosterTest

TEST_CASE("BrawlerRoster.StampCharacterBindingsCopiesTheMovementDeclarationsOwnBody", "[BrawlerRoster]")
{
    using namespace brawlerRosterTest;

    const std::unique_ptr<SimulatableBrawler> brawler = brawlerWithBodies(7u, 7u);
    REQUIRE(brawler->getCharacterBindings().capsuleBodyId.value == 0u);

    BrawlerRoster::stampCharacterBindings(*brawler);

    CHECK(brawler->getCharacterBindings().capsuleBodyId.value == 7u);
}

TEST_CASE("BrawlerRoster.WriteSpawnTeleportArmsTheMovementTeleportAtThePosition", "[BrawlerRoster]")
{
    using namespace brawlerRosterTest;

    const std::unique_ptr<SimulatableBrawler> brawler = brawlerWithBodies(7u, 7u);
    REQUIRE(movementIC(*brawler).teleportPending == 0u);
    const glm::vec3 position(3.25f, 1.0625f, -7.5f);

    BrawlerRoster::writeSpawnTeleport(*brawler, position);

    CHECK(movementIC(*brawler).teleportPending == 1u);
    CHECK(bitEqual(movementIC(*brawler).teleportPos, position));
}

TEST_CASE("BrawlerRoster.SpawnSlotsGoInArrivalOrderAndTheNinthGetsNoFreeSlotWrittenThrough", "[BrawlerRoster]")
{
    using namespace brawlerRosterTest;

    NineArrivals arrivals;

    for (std::uint32_t index = 0u; index < 8u; ++index)
    {
        INFO("id " << index + 1u);
        CHECK(arrivals.slots[index] == index);
        CHECK(spawnSlotIC(*arrivals.brawlers[index]) == index);
        CHECK(arrivals.roster.spawnSlotOf(index + 1u) == index);
    }
    CHECK(arrivals.slots[8] == SpawnSlotAllocator::kNoFreeSlot);
    CHECK(SpawnSlotAllocator::kNoFreeSlot == 8u);
    CHECK(spawnSlotIC(*arrivals.brawlers[8]) == 8u);
    CHECK(arrivals.roster.spawnSlotOf(9u) == SpawnSlotAllocator::kNoFreeSlot);

    CHECK(arrivals.roster.acquireSpawnSlot(*arrivals.brawlers[2], 3u) == 2u);
    CHECK(spawnSlotIC(*arrivals.brawlers[2]) == 2u);
}

TEST_CASE("BrawlerRoster.ForgetCharacterReleasesTheSlotForTheNextArrival", "[BrawlerRoster]")
{
    using namespace brawlerRosterTest;

    NineArrivals arrivals;
    REQUIRE(arrivals.roster.spawnSlotOf(3u) == 2u);

    arrivals.roster.forgetCharacter(3u);
    CHECK(arrivals.roster.spawnSlotOf(3u) == SpawnSlotAllocator::kNoFreeSlot);

    const std::unique_ptr<SimulatableBrawler> tenth = brawlerWithBodies(10u, 10u);
    CHECK(arrivals.roster.acquireSpawnSlot(*tenth, 10u) == 2u);
    CHECK(spawnSlotIC(*tenth) == 2u);
}

TEST_CASE("BrawlerRoster.OnRegisteredCountsTheAuthoritysSetOfIdsAndNothingOnAClient", "[BrawlerRoster]")
{
    BrawlerRoster authority;
    CHECK(authority.onRegistered(1u, true) == 1);
    CHECK(authority.onRegistered(2u, true) == 2);
    CHECK(authority.onRegistered(1u, true) == 2);

    authority.forgetCharacter(9u);
    CHECK(authority.onRegistered(3u, true) == 3);

    BrawlerRoster client;
    CHECK(client.onRegistered(4u, false) == 0);
}

TEST_CASE("BrawlerRoster.SeedSpawnPointsSeedsTheTableFromThePlacementsOnce", "[BrawlerRoster]")
{
    using namespace brawlerRosterTest;

    BrawlerRoster roster;
    simulatableBrawler::StaticData staticData;
    const brawlerRingout::StaticData authored;
    REQUIRE_FALSE(roster.seeded());

    const brawlerRingout::LevelSpawnSeed seed = roster.seedSpawnPoints(threePlacements(), std::nullopt, staticData, false);
    const brawlerRingout::LevelSpawnSeed reference =
        brawlerRingout::seedFromLevelPlacements(threePlacements(), authored.spawnPoints, authored.killPlaneHeight);

    CHECK(roster.seeded());
    CHECK(seed.levelSlotCount == 2u);
    INFO("slot 0 (" << seed.spawnPoints[0].x << ", " << seed.spawnPoints[0].y << ", " << seed.spawnPoints[0].z << "), slot 2 ("
        << seed.spawnPoints[2].x << ", " << seed.spawnPoints[2].y << ", " << seed.spawnPoints[2].z << ")");
    CHECK(bitEqual(seed.spawnPoints[0], glm::vec3(2.f, 2.f, 2.f)));
    CHECK(bitEqual(seed.spawnPoints[1], glm::vec3(1.f, 2.f, 1.f)));
    for (std::uint32_t slot = 2u; slot < brawlerRingout::kMaxSpawnPoints; ++slot)
    {
        INFO("slot " << slot);
        CHECK(bitEqual(seed.spawnPoints[slot], authored.spawnPoints[slot]));
    }
    REQUIRE(seed.rejected.size() == 1u);
    CHECK(seed.rejected[0].name == "low");

    CHECK(seed.levelSlotCount == reference.levelSlotCount);
    REQUIRE(seed.rejected.size() == reference.rejected.size());
    CHECK(seed.rejected[0].name == reference.rejected[0].name);
    CHECK(bitEqual(seed.rejected[0].position, reference.rejected[0].position));
    for (std::uint32_t slot = 0u; slot < brawlerRingout::kMaxSpawnPoints; ++slot)
    {
        INFO("slot " << slot);
        CHECK(bitEqual(seed.spawnPoints[slot], reference.spawnPoints[slot]));
        CHECK(bitEqual(staticData.m_ringoutStaticData.spawnPoints[slot], seed.spawnPoints[slot]));
    }
    CHECK(std::bit_cast<std::uint32_t>(staticData.m_ringoutStaticData.killPlaneHeight)
        == std::bit_cast<std::uint32_t>(authored.killPlaneHeight));
}

#endif // WITH_LOW_LEVEL_TESTS
