// SPDX-License-Identifier: BUSL-1.1
// docs/PresentationConceptTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "OGBrawler/Presentation/BrawlerPresentation.h"

#include "catch_amalgamated.hpp"

#include "OGBrawler/CollisionCategoryConstants.h"
#include "OGSimulation/QueryGeometry.h"
#include "OGSimulation/SimulationFrame.h"
#include "OGSimulation/SpatialQueryResult.h"

#include "glm/geometric.hpp"
#include "glm/gtc/quaternion.hpp"
#include "glm/mat4x4.hpp"
#include "glm/vec3.hpp"

#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

namespace presentationConceptTest
{

constexpr unsigned int kKey = 5u;

struct ConceptRenderer
{
    int* calls = nullptr;
    void drawLine(const glm::vec3&, const glm::vec3&, unsigned int, float) const { ++*calls; }
    void drawCircleArc(const glm::vec3&, const glm::vec3&, float, float, unsigned int, float) const { ++*calls; }
    void drawTriangle(const glm::vec3&, const glm::vec3&, const glm::vec3&, unsigned int) const { ++*calls; }
    void drawMesh(const std::vector<glm::vec3>&, const std::vector<unsigned int>&, unsigned int, unsigned int = 150u) const { ++*calls; }
    void drawSphere(const glm::vec3&, float, unsigned int, float = -1.f) const { ++*calls; }
    void drawPoint(const glm::vec3&) const { ++*calls; }
};

struct ConceptLogger
{
    void logVec3(const char*, const glm::vec3&) const {}
    void logInt(const char*, int) const {}
};

struct ConceptQuery
{
    SpatialQueryReport report;
    void setVolumeParentTransform(QueryVolumeId, const glm::mat4&) {}
    SpatialQueryReport overlap(const std::vector<QueryVolumeId>&) const { return report; }
};

struct ConceptReader
{
    bool isBodyResolvable(BodyId) const { return true; }
    glm::mat4 getBodyTransform(BodyId) const { return glm::mat4(1.f); }
};

struct ConceptClock
{
    unsigned int predictionTick = 77u;
    float stepDeltaSeconds = 1.f / 60.f;
};

struct ConceptSnapshot
{
    ConceptClock clock;
};

struct ConceptRuntime
{
    std::optional<simulatableBrawler::AllState> state;
    std::optional<simulatableBrawler::PlayerInput> relayed;
    ConceptSnapshot snapshot;
    mutable int stateReads = 0;
    mutable int snapshotReads = 0;
    mutable int relayedReads = 0;

    const simulatableBrawler::AllState* findDisplayVizState(unsigned int id) const
    {
        ++stateReads;
        return id == kKey && state.has_value() ? &*state : nullptr;
    }
    const ConceptSnapshot* getDisplaySnapshot() const
    {
        ++snapshotReads;
        return &snapshot;
    }
    std::optional<simulatableBrawler::PlayerInput> getLastRelayedInput(unsigned int id) const
    {
        ++relayedReads;
        return id == kKey ? relayed : std::nullopt;
    }
};

struct ConceptSession
{
    bool vizWorld = true;
    ConceptRuntime runtimeState;
    ConceptQuery query;
    ConceptReader reader;
    mutable int queryDoors = 0;
    mutable int readerDoors = 0;

    bool hasGameThreadVizWorld() const { return vizWorld; }
    const ConceptRuntime& runtime() const { return runtimeState; }
    ConceptQuery& editVizQuery()
    {
        ++queryDoors;
        return query;
    }
    const ConceptReader& getVizReader() const
    {
        ++readerDoors;
        return reader;
    }
};

struct ConceptLocalInput
{
    bool inputComponent = true;
    glm::vec3 aim = simFrame::kForward;
    mutable int aimReads = 0;
    mutable int liveReads = 0;

    bool hasInputComponent() const { return inputComponent; }
    glm::vec3 buildAimDirection() const
    {
        ++aimReads;
        return aim;
    }
    simulatableBrawler::PlayerInput buildLatestVisualizationInput() const
    {
        ++liveReads;
        simulatableBrawler::PlayerInput input = simulatableBrawler::getZeroPlayerInput();
        input.aimDirection = aim;
        input.moveDirectionWorld = simFrame::kRight;
        return input;
    }
};

brawlerPresentation::BrawlerVizStates conceptStates()
{
    const std::vector<QueryVolumeId> volumes{QueryVolumeId{1u}};
    brawlerPresentation::BrawlerVizStates states;
    states.target.emplace(volumes);
    states.aim.emplace();
    states.blockPrediction.emplace(volumes);
    return states;
}

simulatableBrawler::AllState stateFacing(float yawRadians)
{
    simulatableBrawler::AllState all;
    dAttackGuardSimulation::State& guard = all.editState().edit<dAttackGuardSimulation::State>();
    guard.bodyState.position = glm::vec3(1.f, 0.f, 2.f);
    guard.bodyState.rotation = glm::angleAxis(yawRadians, simFrame::kTurnAxis);
    dAttackRadialSimulation::InitialConditions& ic = all.editState().edit<dAttackRadialSimulation::InitialConditions>();
    ic.activeAttackSequence = InvalidAttackSequenceId;
    return all;
}

struct Pass
{
    brawlerPresentation::VisualizedFrame frame;
    int draws = 0;
};

Pass run(ConceptSession& session, const ConceptLocalInput* local,
    const brawlerPresentation::PresentationOptions& options = brawlerPresentation::PresentationOptions{})
{
    static const simulatableBrawler::StaticData staticData;
    brawlerPresentation::BrawlerVizStates states = conceptStates();
    Pass pass;
    pass.frame = brawlerPresentation::visualizeBrawler(session, kKey, local, staticData, states, ConceptRenderer{&pass.draws},
        ConceptLogger{}, options, 1.f / 60.f);
    return pass;
}

float angleBetween(const glm::vec3& a, const glm::vec3& b)
{
    return std::acos(glm::clamp(glm::dot(glm::normalize(a), glm::normalize(b)), -1.f, 1.f));
}

} // namespace presentationConceptTest

TEST_CASE("PresentationConcept.WithoutAVizWorldThePassReadsNothing", "[CharacterViz][PresentationConcept]")
{
    using namespace presentationConceptTest;
    ConceptSession session;
    session.vizWorld = false;
    session.runtimeState.state = stateFacing(0.f);
    ConceptLocalInput local;
    const Pass pass = run(session, &local);
    CHECK(pass.frame.state == nullptr);
    CHECK(pass.draws == 0);
    CHECK(session.runtimeState.stateReads == 0);
    CHECK(session.runtimeState.relayedReads == 0);
    CHECK(session.queryDoors == 0);
    CHECK(local.aimReads == 0);
}

TEST_CASE("PresentationConcept.WithoutADisplayStateThePassStopsAfterTheLookup", "[CharacterViz][PresentationConcept]")
{
    using namespace presentationConceptTest;
    ConceptSession session;
    ConceptLocalInput local;
    const Pass pass = run(session, &local);
    CHECK(pass.frame.state == nullptr);
    CHECK_FALSE(pass.frame.vizPlayerInput.has_value());
    CHECK(pass.draws == 0);
    CHECK(session.runtimeState.stateReads == 1);
    CHECK(session.runtimeState.snapshotReads == 0);
    CHECK(session.runtimeState.relayedReads == 0);
    CHECK(session.queryDoors == 0);
    CHECK(local.aimReads == 0);
}

TEST_CASE("PresentationConcept.ALocalBrawlerUsesTheDoorsAsUnrealDid", "[CharacterViz][PresentationConcept]")
{
    using namespace presentationConceptTest;
    ConceptSession session;
    session.runtimeState.state = stateFacing(0.f);
    ConceptLocalInput local;
    local.aim = glm::normalize(glm::vec3(1.f, 0.f, -1.f));
    const Pass pass = run(session, &local);
    REQUIRE(pass.frame.state != nullptr);
    CHECK(pass.frame.state == &*session.runtimeState.state);
    CHECK(pass.frame.predictionTick == 77u);
    REQUIRE(pass.frame.vizPlayerInput.has_value());
    CHECK(pass.frame.vizPlayerInput->aimDirection == local.aim);
    CHECK(pass.draws > 0);
    CHECK(session.runtimeState.stateReads == 1);
    CHECK(session.runtimeState.snapshotReads == 1);
    CHECK(session.runtimeState.relayedReads == 1);
    CHECK(session.queryDoors == 2);
    CHECK(session.readerDoors == 1);
    CHECK(local.aimReads == 1);
    CHECK(local.liveReads == 1);
}

TEST_CASE("PresentationConcept.ARemoteBrawlerReadsTheRelayedInputAndNeverTheLiveOne", "[CharacterViz][PresentationConcept]")
{
    using namespace presentationConceptTest;
    ConceptSession session;
    session.runtimeState.state = stateFacing(0.f);
    ConceptLocalInput remote;
    remote.inputComponent = false;
    SECTION("nothing relayed yet: the input-carrying passes are skipped")
    {
        const Pass pass = run(session, &remote);
        REQUIRE(pass.frame.state != nullptr);
        CHECK_FALSE(pass.frame.vizPlayerInput.has_value());
        CHECK(session.queryDoors == 1);
        CHECK(session.readerDoors == 0);
    }
    SECTION("a relayed input drives the aim and block-prediction passes")
    {
        simulatableBrawler::PlayerInput relayed = simulatableBrawler::getZeroPlayerInput();
        relayed.aimDirection = simFrame::kRight;
        relayed.moveDirectionWorld = simFrame::kForward;
        session.runtimeState.relayed = relayed;
        const Pass pass = run(session, &remote);
        REQUIRE(pass.frame.vizPlayerInput.has_value());
        CHECK(pass.frame.vizPlayerInput->aimDirection == simFrame::kRight);
        CHECK(session.queryDoors == 2);
        CHECK(session.readerDoors == 1);
    }
    CHECK(remote.liveReads == 0);
    CHECK(remote.aimReads == 1);
    CHECK(session.runtimeState.relayedReads == 1);
}

TEST_CASE("PresentationConcept.WithoutAnInputCollectionTheAimIsNeverAsked", "[CharacterViz][PresentationConcept]")
{
    using namespace presentationConceptTest;
    ConceptSession session;
    session.runtimeState.state = stateFacing(0.f);
    const Pass pass = run(session, static_cast<const ConceptLocalInput*>(nullptr));
    REQUIRE(pass.frame.state != nullptr);
    CHECK(session.runtimeState.relayedReads == 1);
}

TEST_CASE("PresentationConcept.TheLegacyFacingRuleKeepsARemoteBrawlerFacingForward", "[CharacterViz][PresentationConcept]")
{
    using namespace presentationConceptTest;
    CHECK(brawlerPresentation::kDefaultFacingRule == brawlerPresentation::FacingRule::LegacyForward);
    CHECK(brawlerPresentation::PresentationOptions{}.facing == brawlerPresentation::FacingRule::LegacyForward);
    const float quarterTurn = 1.5707963f;
    const dAttackGuardSimulation::State guard = stateFacing(quarterTurn).getState().get<dAttackGuardSimulation::State>();
    const glm::vec3 legacy = brawlerPresentation::remoteFacingOf(brawlerPresentation::FacingRule::LegacyForward, guard);
    CHECK(legacy == simFrame::kForward);
    const glm::vec3 corrected = brawlerPresentation::remoteFacingOf(brawlerPresentation::FacingRule::GuardBody, guard);
    const glm::vec3 guardForward = guard.bodyState.rotation * simFrame::kForward;
    CHECK(angleBetween(corrected, guardForward) < 1e-5f);
    CHECK(angleBetween(corrected, simFrame::kForward) > 1.5f);
}

TEST_CASE("PresentationConcept.TheFacingRuleSetsARemoteBrawlersVizAim", "[CharacterViz][PresentationConcept]")
{
    using namespace presentationConceptTest;
    const glm::vec3 behindRight = glm::normalize(simFrame::kRight * 0.866f - simFrame::kForward * 0.5f) * 1.5f;
    SpatialQueryReport report;
    report.hits.push_back({behindRight, BodyId{31u}, BodyId{30u}, CollisionCategories::single(collisionCategory::guard)});
    const auto sessionFacing = [&report](float yawRadians) {
        ConceptSession session;
        session.runtimeState.state = stateFacing(yawRadians);
        session.query.report = report;
        return session;
    };
    ConceptLocalInput remote;
    remote.inputComponent = false;
    brawlerPresentation::PresentationOptions legacy;
    legacy.legacyEnemyRangeArcs = true;
    brawlerPresentation::PresentationOptions corrected = legacy;
    corrected.facing = brawlerPresentation::FacingRule::GuardBody;
    ConceptSession facingRight = sessionFacing(-1.5707963f);
    ConceptSession facingRightAgain = sessionFacing(-1.5707963f);
    ConceptSession facingForward = sessionFacing(0.f);
    ConceptSession facingForwardAgain = sessionFacing(0.f);
    const int legacyRight = run(facingRight, &remote, legacy).draws;
    const int correctedRight = run(facingRightAgain, &remote, corrected).draws;
    const int legacyForward = run(facingForward, &remote, legacy).draws;
    const int correctedForward = run(facingForwardAgain, &remote, corrected).draws;
    CHECK(correctedRight > legacyRight);
    CHECK(legacyRight == legacyForward);
    CHECK(correctedForward == legacyForward);
}

TEST_CASE("PresentationConcept.PoseFrameOfCarriesTheTintTheFlagsAndTheFacing", "[CharacterViz][PresentationConcept]")
{
    using namespace presentationConceptTest;
    ConceptRuntime runtime;
    runtime.state = stateFacing(1.5707963f);
    brawlerMovementSimulation::State& movement = runtime.state->editState().edit<brawlerMovementSimulation::State>();
    movement.flags = static_cast<std::uint8_t>(
        static_cast<std::uint8_t>(brawlerMovementSimulation::SupportState::Supported) << brawlerMovementSimulation::kFlagSupportShift);
    const SimCharacterId id = static_cast<SimCharacterId>(kKey);
    const glm::vec3 root(4.f, 1.f, -2.f);

    ConceptLocalInput remote;
    remote.inputComponent = false;
    const std::optional<brawlerPresentation::BrawlerPoseFrame> legacy = brawlerPresentation::poseFrameOf(runtime, id, root, &remote);
    REQUIRE(legacy.has_value());
    CHECK(legacy->simId == id);
    CHECK(legacy->tintIndex == vizPalette::tintIndexFor(id));
    CHECK(legacy->rootPosition == root);
    CHECK(legacy->flags == brawlerPresentation::kPoseFlagSupported);
    CHECK(glm::length(legacy->facing * simFrame::kForward - simFrame::kForward) < 1e-6f);
    CHECK(remote.aimReads == 0);

    const std::optional<brawlerPresentation::BrawlerPoseFrame> corrected
        = brawlerPresentation::poseFrameOf(runtime, id, root, &remote, brawlerPresentation::FacingRule::GuardBody);
    REQUIRE(corrected.has_value());
    const glm::vec3 guardForward = runtime.state->getState().get<dAttackGuardSimulation::State>().bodyState.rotation * simFrame::kForward;
    CHECK(angleBetween(corrected->facing * simFrame::kForward, guardForward) < 1e-5f);

    ConceptLocalInput local;
    local.aim = glm::normalize(glm::vec3(-1.f, 0.4f, 1.f));
    const std::optional<brawlerPresentation::BrawlerPoseFrame> live = brawlerPresentation::poseFrameOf(runtime, id, root, &local);
    REQUIRE(live.has_value());
    CHECK(live->flags == (brawlerPresentation::kPoseFlagSupported | brawlerPresentation::kPoseFlagLocal));
    CHECK(angleBetween(live->facing * simFrame::kForward, glm::vec3(-1.f, 0.f, 1.f)) < 1e-5f);
    CHECK(std::abs(glm::dot(live->facing * simFrame::kUp, simFrame::kUp) - 1.f) < 1e-6f);

    ConceptLocalInput behind;
    behind.aim = -simFrame::kForward;
    const std::optional<brawlerPresentation::BrawlerPoseFrame> turned = brawlerPresentation::poseFrameOf(runtime, id, root, &behind);
    REQUIRE(turned.has_value());
    CHECK(glm::length(turned->facing * simFrame::kForward + simFrame::kForward) < 1e-6f);

    CHECK_FALSE(brawlerPresentation::poseFrameOf(runtime, SimCharacterId::None, root, &local).has_value());
    CHECK_FALSE(brawlerPresentation::poseFrameOf(runtime, static_cast<SimCharacterId>(kKey + 1u), root, &local).has_value());
}

#endif // WITH_LOW_LEVEL_TESTS
