// SPDX-License-Identifier: BUSL-1.1
// docs/PresentationDrawListTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/Presentation/BrawlerPresentation.h"
#include "OGBrawler/Presentation/VizDrawList.h"

#include "OGBrawler/CollisionCategoryConstants.h"
#include "OGBrawler/DAttackDirectionClassifier.h"
#include "OGBrawler/DAttackSequenceId.h"
#include "OGSimulation/QueryGeometry.h"
#include "OGSimulation/SimTrig.h"
#include "OGSimulation/SimulationFrame.h"
#include "OGSimulation/SpatialQueryResult.h"
#include "OGSimulation/SurfaceFrame.h"

#include "glm/geometric.hpp"
#include "glm/gtc/matrix_transform.hpp"
#include "glm/gtc/quaternion.hpp"
#include "glm/mat3x3.hpp"
#include "glm/mat4x4.hpp"
#include "glm/trigonometric.hpp"
#include "glm/vec2.hpp"
#include "glm/vec3.hpp"

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#if defined(UE_MODULE_NAME)
#include "HAL/MemoryBase.h"
#define OG_PRESENTATION_DRAW_LIST_TEST_COUNTS_ENGINE_ALLOCATIONS 1
#else
#define OG_PRESENTATION_DRAW_LIST_TEST_COUNTS_ENGINE_ALLOCATIONS 0
#endif

namespace presentationDrawListTest
{

using vizDrawList::VizOp;

constexpr float kFrameSeconds = 1.f / 60.f;
constexpr unsigned int kOwnKey = 3u;
constexpr glm::vec3 kRoot = glm::vec3(-0.35f, 0.42f, -1.2f);
const glm::vec3 kThirtyDegreeNormal(0.f, std::cos(glm::radians(30.f)), std::sin(glm::radians(30.f)));

struct Call
{
    VizOp op = VizOp::Line;
    std::vector<std::uint32_t> words;
};

struct Recording
{
    std::vector<Call> calls;
};

void pushFloat(std::vector<std::uint32_t>& words, float value)
{
    words.push_back(std::bit_cast<std::uint32_t>(value));
}

void pushVec(std::vector<std::uint32_t>& words, const glm::vec3& v)
{
    pushFloat(words, v.x);
    pushFloat(words, v.y);
    pushFloat(words, v.z);
}

std::uint32_t packColor(const vizPalette::Srgb8Color& color)
{
    return static_cast<std::uint32_t>(color.r) | (static_cast<std::uint32_t>(color.g) << 8u)
        | (static_cast<std::uint32_t>(color.b) << 16u) | (static_cast<std::uint32_t>(color.a) << 24u);
}

vizPalette::Srgb8Color drawnColor(unsigned int colorId, unsigned int alpha)
{
    vizPalette::Srgb8Color color = vizPalette::vizColor(colorId);
    color.a = static_cast<std::uint8_t>(alpha);
    return color;
}

std::vector<glm::vec3> oracleArcPoints(const glm::vec3& center, const glm::vec3& direction, float radius, float halfAngle)
{
    const glm::vec3 along = glm::normalize(direction);
    const glm::vec3 axis = simFrame::kTurnAxis;
    const glm::vec3 across = glm::cross(axis, along);
    const float axial = glm::dot(axis, along);
    std::vector<glm::vec3> points;
    for (int segment = 0; segment <= 10; ++segment)
    {
        const float angle = -halfAngle + (halfAngle * 2.f / 10.f) * static_cast<float>(segment);
        const simTrig::SinCos sc = simTrig::sinCos(angle);
        points.push_back(center + (along * sc.cos + across * sc.sin + axis * (axial * (1.f - sc.cos))) * radius);
    }
    return points;
}

struct RecordingRenderer
{
    Recording* recording = nullptr;

    void drawLine(const glm::vec3& start, const glm::vec3& end, unsigned int colorId, float thickness) const
    {
        Call call{VizOp::Line, {}};
        pushVec(call.words, start);
        pushVec(call.words, end);
        call.words.push_back(colorId);
        pushFloat(call.words, thickness);
        call.words.push_back(packColor(drawnColor(colorId, 255u)));
        recording->calls.push_back(call);
    }
    void drawCircleArc(const glm::vec3& center, const glm::vec3& direction, float radius, float halfAngle, unsigned int colorId,
        float thickness) const
    {
        Call call{VizOp::CircleArc, {}};
        pushVec(call.words, center);
        pushVec(call.words, direction);
        pushFloat(call.words, radius);
        pushFloat(call.words, halfAngle);
        call.words.push_back(colorId);
        pushFloat(call.words, thickness);
        call.words.push_back(packColor(drawnColor(colorId, 255u)));
        const std::vector<glm::vec3> points = oracleArcPoints(center, direction, radius, halfAngle);
        call.words.push_back(static_cast<std::uint32_t>(points.size() - 1u));
        for (std::size_t i = 1; i < points.size(); ++i)
        {
            pushVec(call.words, points[i - 1]);
            pushVec(call.words, points[i]);
        }
        recording->calls.push_back(call);
    }
    void drawTriangle(const glm::vec3& one, const glm::vec3& two, const glm::vec3& three, unsigned int colorId) const
    {
        Call call{VizOp::Triangle, {}};
        for (const glm::vec3& vertex : {one, two, three})
        {
            pushVec(call.words, vertex);
            call.words.push_back(packColor(drawnColor(colorId, 255u)));
        }
        for (std::uint32_t index : {0u, 1u, 2u})
            call.words.push_back(index);
        call.words.push_back(colorId);
        call.words.push_back(packColor(drawnColor(colorId, 255u)));
        recording->calls.push_back(call);
    }
    void drawMesh(const std::vector<glm::vec3>& vertices, const std::vector<unsigned int>& indices, unsigned int colorId,
        unsigned int alpha = 150u) const
    {
        Call call{VizOp::Mesh, {}};
        call.words.push_back(static_cast<std::uint32_t>(vertices.size()));
        for (const glm::vec3& vertex : vertices)
        {
            pushVec(call.words, vertex);
            call.words.push_back(packColor(drawnColor(colorId, alpha)));
        }
        call.words.push_back(static_cast<std::uint32_t>(indices.size()));
        for (const unsigned int index : indices)
            call.words.push_back(index);
        call.words.push_back(colorId);
        call.words.push_back(alpha);
        call.words.push_back(packColor(drawnColor(colorId, alpha)));
        recording->calls.push_back(call);
    }
    void drawSphere(const glm::vec3& position, float radius, unsigned int colorId, float lifetime = -1.f) const
    {
        Call call{VizOp::Sphere, {}};
        pushVec(call.words, position);
        pushFloat(call.words, radius);
        call.words.push_back(colorId);
        pushFloat(call.words, lifetime);
        call.words.push_back(packColor(drawnColor(colorId, 255u)));
        recording->calls.push_back(call);
    }
    void drawPoint(const glm::vec3& point) const
    {
        Call call{VizOp::Point, {}};
        pushVec(call.words, point);
        recording->calls.push_back(call);
    }
    void drawSolidBox(const glm::vec3& position, const glm::mat3& rotation, const glm::vec3& extents, unsigned int colorId) const
    {
        Call call{VizOp::SolidBox, {}};
        pushVec(call.words, position);
        for (int column = 0; column < 3; ++column)
            pushVec(call.words, rotation[column]);
        pushVec(call.words, extents);
        call.words.push_back(colorId);
        call.words.push_back(packColor(drawnColor(colorId, 255u)));
        recording->calls.push_back(call);
    }
};

template <typename AllocatorT>
Recording decode(const vizDrawList::BasicVizDrawList<AllocatorT>& list)
{
    Recording out;
    for (const vizDrawList::VizCommand& command : list.commands())
    {
        Call call{command.op, {}};
        switch (command.op)
        {
        case VizOp::Line:
        {
            const vizDrawList::VizLine& line = list.lines()[command.index];
            pushVec(call.words, line.start);
            pushVec(call.words, line.end);
            call.words.push_back(line.colorId);
            pushFloat(call.words, line.thickness);
            call.words.push_back(packColor(line.color));
            break;
        }
        case VizOp::CircleArc:
        {
            const vizDrawList::VizArc& arc = list.arcs()[command.index];
            pushVec(call.words, arc.center);
            pushVec(call.words, arc.direction);
            pushFloat(call.words, arc.radius);
            pushFloat(call.words, arc.halfAngle);
            call.words.push_back(arc.colorId);
            pushFloat(call.words, arc.thickness);
            call.words.push_back(packColor(arc.color));
            call.words.push_back(arc.lineCount);
            for (const vizDrawList::VizLine& line : list.lines().subspan(arc.firstLine, arc.lineCount))
            {
                pushVec(call.words, line.start);
                pushVec(call.words, line.end);
            }
            break;
        }
        case VizOp::Triangle:
        case VizOp::Mesh:
        {
            const vizDrawList::VizBatch& batch = list.batches()[command.index];
            if (command.op == VizOp::Mesh)
                call.words.push_back(batch.vertexCount);
            for (const vizDrawList::VizVertex& vertex : list.vertices().subspan(batch.firstVertex, batch.vertexCount))
            {
                pushVec(call.words, vertex.position);
                call.words.push_back(packColor(vertex.color));
            }
            if (command.op == VizOp::Mesh)
                call.words.push_back(batch.indexCount);
            for (const std::uint32_t index : list.indices().subspan(batch.firstIndex, batch.indexCount))
                call.words.push_back(index - batch.firstVertex);
            call.words.push_back(batch.colorId);
            if (command.op == VizOp::Mesh)
                call.words.push_back(batch.color.a);
            call.words.push_back(packColor(batch.color));
            break;
        }
        case VizOp::Sphere:
        {
            const vizDrawList::VizSphere& sphere = list.spheres()[command.index];
            pushVec(call.words, sphere.center);
            pushFloat(call.words, sphere.radius);
            call.words.push_back(sphere.colorId);
            pushFloat(call.words, sphere.lifetime);
            call.words.push_back(packColor(sphere.color));
            break;
        }
        case VizOp::Point:
            pushVec(call.words, list.points()[command.index].position);
            break;
        case VizOp::SolidBox:
        {
            const vizDrawList::VizBox& box = list.boxes()[command.index];
            pushVec(call.words, box.position);
            for (int column = 0; column < 3; ++column)
                pushVec(call.words, box.rotation[column]);
            pushVec(call.words, box.extents);
            call.words.push_back(box.colorId);
            call.words.push_back(packColor(box.color));
            break;
        }
        }
        out.calls.push_back(call);
    }
    return out;
}

struct FnvHash
{
    std::uint64_t value = 0xcbf29ce484222325ull;
    void mix(std::uint32_t word)
    {
        for (int byte = 0; byte < 4; ++byte)
        {
            value ^= (word >> (8 * byte)) & 0xffu;
            value *= 0x100000001b3ull;
        }
    }
    void mixFloat(float word) { mix(std::bit_cast<std::uint32_t>(word)); }
    void mixVec(const glm::vec3& v)
    {
        mixFloat(v.x);
        mixFloat(v.y);
        mixFloat(v.z);
    }
};

template <typename AllocatorT>
std::uint64_t hashOfList(const vizDrawList::BasicVizDrawList<AllocatorT>& list)
{
    FnvHash hash;
    hash.mix(static_cast<std::uint32_t>(list.commands().size()));
    for (const vizDrawList::VizCommand& command : list.commands())
    {
        hash.mix(static_cast<std::uint32_t>(command.op));
        hash.mix(command.owner);
        hash.mix(command.index);
    }
    hash.mix(static_cast<std::uint32_t>(list.vertices().size()));
    for (const vizDrawList::VizVertex& vertex : list.vertices())
    {
        hash.mixVec(vertex.position);
        hash.mix(packColor(vertex.color));
    }
    hash.mix(static_cast<std::uint32_t>(list.indices().size()));
    for (const std::uint32_t index : list.indices())
        hash.mix(index);
    hash.mix(static_cast<std::uint32_t>(list.lines().size()));
    for (const vizDrawList::VizLine& line : list.lines())
    {
        hash.mixVec(line.start);
        hash.mixVec(line.end);
        hash.mixFloat(line.thickness);
        hash.mix(line.colorId);
        hash.mix(packColor(line.color));
    }
    hash.mix(static_cast<std::uint32_t>(list.arcs().size()));
    for (const vizDrawList::VizArc& arc : list.arcs())
    {
        hash.mixVec(arc.center);
        hash.mixVec(arc.direction);
        hash.mixFloat(arc.radius);
        hash.mixFloat(arc.halfAngle);
        hash.mixFloat(arc.thickness);
        hash.mix(arc.colorId);
        hash.mix(packColor(arc.color));
        hash.mix(arc.firstLine);
        hash.mix(arc.lineCount);
    }
    hash.mix(static_cast<std::uint32_t>(list.batches().size()));
    for (const vizDrawList::VizBatch& batch : list.batches())
    {
        hash.mix(batch.firstVertex);
        hash.mix(batch.vertexCount);
        hash.mix(batch.firstIndex);
        hash.mix(batch.indexCount);
        hash.mix(batch.colorId);
        hash.mix(packColor(batch.color));
    }
    hash.mix(static_cast<std::uint32_t>(list.spheres().size()));
    for (const vizDrawList::VizSphere& sphere : list.spheres())
    {
        hash.mixVec(sphere.center);
        hash.mixFloat(sphere.radius);
        hash.mix(sphere.colorId);
        hash.mixFloat(sphere.lifetime);
        hash.mix(packColor(sphere.color));
    }
    hash.mix(static_cast<std::uint32_t>(list.points().size()));
    for (const vizDrawList::VizPoint& point : list.points())
        hash.mixVec(point.position);
    hash.mix(static_cast<std::uint32_t>(list.boxes().size()));
    for (const vizDrawList::VizBox& box : list.boxes())
    {
        hash.mixVec(box.position);
        for (int column = 0; column < 3; ++column)
            hash.mixVec(box.rotation[column]);
        hash.mixVec(box.extents);
        hash.mix(box.colorId);
        hash.mix(packColor(box.color));
    }
    return hash.value;
}

struct NullLogger
{
    void logVec3(const char*, const glm::vec3&) const {}
    void logInt(const char*, int) const {}
};

struct NullRenderer
{
    void drawLine(const glm::vec3&, const glm::vec3&, unsigned int, float) const {}
    void drawCircleArc(const glm::vec3&, const glm::vec3&, float, float, unsigned int, float) const {}
    void drawTriangle(const glm::vec3&, const glm::vec3&, const glm::vec3&, unsigned int) const {}
    void drawMesh(const std::vector<glm::vec3>&, const std::vector<unsigned int>&, unsigned int, unsigned int = 150u) const {}
    void drawSphere(const glm::vec3&, float, unsigned int, float = -1.f) const {}
    void drawPoint(const glm::vec3&) const {}
    void drawSolidBox(const glm::vec3&, const glm::mat3&, const glm::vec3&, unsigned int) const {}
};

struct DrawListQuery
{
    SpatialQueryReport report;
    void setVolumeParentTransform(QueryVolumeId, const glm::mat4&) {}
    SpatialQueryReport overlap(const std::vector<QueryVolumeId>&) const { return report; }
};

struct DrawListReader
{
    glm::mat4 guardTransform{1.f};
    bool isBodyResolvable(BodyId) const { return true; }
    glm::mat4 getBodyTransform(BodyId) const { return guardTransform; }
};

struct DrawListClock
{
    unsigned int predictionTick = 0u;
    float stepDeltaSeconds = kFrameSeconds;
};

struct DrawListSnapshot
{
    DrawListClock clock;
};

struct DrawListRuntime
{
    std::map<unsigned int, simulatableBrawler::AllState> states;
    std::map<unsigned int, std::optional<simulatableBrawler::PlayerInput>> relayed;
    DrawListSnapshot snapshot;

    const simulatableBrawler::AllState* findDisplayVizState(unsigned int id) const
    {
        const auto found = states.find(id);
        return found != states.end() ? &found->second : nullptr;
    }
    const DrawListSnapshot* getDisplaySnapshot() const { return &snapshot; }
    std::optional<simulatableBrawler::PlayerInput> getLastRelayedInput(unsigned int id) const
    {
        const auto found = relayed.find(id);
        return found != relayed.end() ? found->second : std::nullopt;
    }
};

struct DrawListSession
{
    DrawListRuntime runtimeState;
    DrawListQuery query;
    DrawListReader reader;

    bool hasGameThreadVizWorld() const { return true; }
    const DrawListRuntime& runtime() const { return runtimeState; }
    DrawListQuery& editVizQuery() { return query; }
    const DrawListReader& getVizReader() const { return reader; }
};

struct DrawListLocalInput
{
    bool inputComponent = true;
    glm::vec3 aim = simFrame::kForward;
    simulatableBrawler::PlayerInput live = simulatableBrawler::getZeroPlayerInput();

    bool hasInputComponent() const { return inputComponent; }
    glm::vec3 buildAimDirection() const { return aim; }
    simulatableBrawler::PlayerInput buildLatestVisualizationInput() const { return live; }
};

const simulatableBrawler::StaticData& shippedStaticData()
{
    static const simulatableBrawler::StaticData data;
    return data;
}

glm::vec3 aimAtDegrees(float degrees)
{
    const glm::vec3 forward = simFrame::kForward;
    return glm::vec3(glm::rotate(glm::mat4(1.f), glm::radians(degrees), simFrame::kTurnAxis) * glm::vec4(forward, 0.f));
}

struct LocalAim
{
    float angle = 0.f;
    glm::vec3 axis{0.f};
};

LocalAim localAimOn(const glm::vec3& normal, const glm::vec3& aim)
{
    const glm::vec3 heading = glm::normalize(simFrame::flatten(surfaceFrame::tiltFromSurface(normal, aim)));
    const glm::vec3 forward = simFrame::kForward;
    const float aimDot = glm::clamp(glm::dot(heading, forward), -1.f, 1.f);
    LocalAim out;
    out.angle = glm::acos(aimDot);
    out.axis = glm::abs(glm::abs(aimDot) - 1.f) < 0.0001f ? glm::vec3(0.f, -1.f, 0.f) : glm::normalize(glm::cross(forward, heading));
    return out;
}

dAttackGuardSimulation::State guardStateOn(const glm::vec3& normal, const glm::vec3& aim)
{
    const LocalAim local = localAimOn(normal, aim);
    glm::mat4 pose = glm::rotate(glm::mat4(1.f), local.angle, local.axis);
    if (!surfaceFrame::isFlat(normal))
        pose = glm::mat4(surfaceFrame::tiltMatrix(normal)) * pose;
    dAttackGuardSimulation::State guard;
    guard.bodyState.position = kRoot;
    guard.bodyState.rotation = glm::quat_cast(pose);
    return guard;
}

dAttackRadialSimulation::InitialConditions idleIc()
{
    dAttackRadialSimulation::InitialConditions ic{};
    ic.activeAttackSequence = InvalidAttackSequenceId;
    return ic;
}

dAttackRadialSimulation::InitialConditions swingIcOn(const glm::vec3& normal, const glm::vec3& aim)
{
    const LocalAim local = localAimOn(normal, aim);
    dAttackRadialSimulation::InitialConditions ic{};
    ic.activeAttackSequence = 0u;
    const surfaceFrame::AngleAxis frame
        = surfaceFrame::toAngleAxis(surfaceFrame::tiltMatrix(normal) * glm::mat3(glm::rotate(glm::mat4(1.f), local.angle, local.axis)));
    ic.initialAimAngle = frame.angle;
    ic.initialAimRotationAxis = frame.axis;
    return ic;
}

enum class MoveKind
{
    None,
    Left,
    Right,
};

const char* nameOf(MoveKind move)
{
    switch (move)
    {
    case MoveKind::None: return "none";
    case MoveKind::Left: return "left";
    case MoveKind::Right: return "right";
    }
    return "?";
}

glm::vec2 stickFor(MoveKind move)
{
    return move == MoveKind::None ? glm::vec2(0.f) : glm::vec2(1.f, 0.f);
}

glm::vec3 moveWorldFor(MoveKind move, float aimDegrees)
{
    if (move == MoveKind::None)
        return glm::vec3(0.f);
    return aimAtDegrees(aimDegrees + (move == MoveKind::Left ? -70.f : 70.f));
}

simulatableBrawler::PlayerInput inputOf(const glm::vec3& aim, const glm::vec2& stick, const glm::vec3& moveWorld)
{
    simulatableBrawler::PlayerInput input = simulatableBrawler::getZeroPlayerInput();
    input.aimDirection = aim;
    input.moveStick = stick;
    input.moveDirectionWorld = moveWorld;
    return input;
}

struct Scenario
{
    std::string name;
    simulatableBrawler::AllState state;
    SpatialQueryReport report;
    glm::mat4 readerTransform{1.f};
    bool hasInputCollection = true;
    DrawListLocalInput local;
    std::optional<simulatableBrawler::PlayerInput> relayed;
    brawlerPresentation::PresentationOptions options;
    unsigned int predictionTick = 120u;
};

simulatableBrawler::AllState stateOn(const glm::vec3& normal, float aimDegrees, const dAttackRadialSimulation::InitialConditions& ic)
{
    simulatableBrawler::AllState all;
    simulatableBrawler::State& state = all.editState();
    dAttackRadialSimulation::State& radial = state.edit<dAttackRadialSimulation::State>();
    radial.bodyState.position = kRoot;
    radial.currenSequenceId = InvalidAttackSequenceId;
    state.edit<dAttackRadialSimulation::InitialConditions>() = ic;
    state.edit<dAttackGuardSimulation::State>() = guardStateOn(normal, aimAtDegrees(aimDegrees));
    return all;
}

SpatialQueryReport defenderReport(const glm::vec3& position)
{
    SpatialQueryReport report;
    report.hits.push_back({position, BodyId{11u}, BodyId{10u}, CollisionCategories::single(collisionCategory::guard)});
    report.hits.push_back({position, BodyId{12u}, BodyId{10u}, CollisionCategories::single(collisionCategory::body)});
    return report;
}

void addProjectileAndBlock(Scenario& scenario, const glm::vec3& at)
{
    brawlerProjectileSimulation::State& projectiles = scenario.state.editState().edit<brawlerProjectileSimulation::State>();
    projectiles.slots[0].spawnTick = scenario.predictionTick - 10u;
    projectiles.slots[0].bodyState.position = at + simFrame::kUp * 0.5f;
    brawlerProjectileSimulation::DerivedState& derived
        = scenario.state.editDerivedState().edit<brawlerProjectileSimulation::DerivedState>();
    derived.blocks.push_back({at, BodyId{10u}, scenario.predictionTick - 3u});
}

void scenarioGrid(std::vector<Scenario>& out, const char* prefix, const glm::vec3& normal)
{
    constexpr float kAims[] = {0.f, 37.f, 90.f, 200.f, 300.f};
    constexpr MoveKind kMoves[] = {MoveKind::None, MoveKind::Left, MoveKind::Right};
    for (const float aim : kAims)
    {
        const glm::vec3 aimDirection = aimAtDegrees(aim);
        for (const MoveKind move : kMoves)
        {
            const std::string suffix = std::to_string(static_cast<int>(aim)) + "/" + nameOf(move);
            const simulatableBrawler::PlayerInput live = inputOf(aimDirection, stickFor(move), moveWorldFor(move, aim));

            Scenario idle{std::string(prefix) + "aim.idle/" + suffix, stateOn(normal, aim, idleIc())};
            idle.local = DrawListLocalInput{true, aimDirection, live};
            idle.options.movementVisualization = true;
            out.push_back(idle);

            Scenario swing{std::string(prefix) + "aim.swing/" + suffix, stateOn(normal, aim, swingIcOn(normal, aimDirection))};
            swing.local = DrawListLocalInput{true, aimDirection, live};
            swing.state.editState().edit<dAttackMachineSimulation::State>().m_currentState = DAttackState::Attacking;
            swing.state.editDerivedState().edit<dAttackRadialSimulation::DerivedState>().editGuardHits().push_back(
                dAttackRadialSimulation::DAttackHit{kRoot + aimDirection * 1.2f, BodyId{21u}});
            out.push_back(swing);

            Scenario block{std::string(prefix) + "block/" + suffix, stateOn(normal, aim, idleIc())};
            block.local = DrawListLocalInput{true, aimDirection, live};
            const glm::vec3 defender = kRoot + aimDirection * 1.5f;
            block.report = defenderReport(defender);
            block.readerTransform = glm::rotate(glm::mat4(1.f), glm::radians(aim + 185.f), simFrame::kTurnAxis);
            block.readerTransform[3] = glm::vec4(defender, 1.f);
            addProjectileAndBlock(block, defender);
            out.push_back(block);
        }
        const std::string aimName = std::to_string(static_cast<int>(aim));
        for (const DAttackState machineState : {DAttackState::Idle, DAttackState::Attacking})
        {
            Scenario arcs{std::string(prefix) + (machineState == DAttackState::Idle ? "legacyArcs.idle/" : "legacyArcs.attacking/")
                    + aimName,
                stateOn(normal, aim, idleIc())};
            arcs.state.editState().edit<dAttackMachineSimulation::State>().m_currentState = machineState;
            arcs.local = DrawListLocalInput{false, aimDirection, inputOf(aimDirection, glm::vec2(0.f), glm::vec3(0.f))};
            arcs.relayed = inputOf(aimDirection, glm::vec2(0.f, 1.f), aimAtDegrees(aim + 90.f));
            arcs.options.legacyEnemyRangeArcs = true;
            arcs.report.hits.push_back({kRoot + aimAtDegrees(aim + 8.f) * 1.5f, BodyId{21u}, BodyId{20u},
                CollisionCategories::single(collisionCategory::guard)});
            arcs.report.hits.push_back({kRoot + aimAtDegrees(aim + 35.f) * 1.2f + simFrame::kUp * 0.2f, BodyId{23u}, BodyId{22u},
                CollisionCategories::single(collisionCategory::guard)});
            out.push_back(arcs);
        }
    }
}

glm::vec3 aimAtRenderFrame(int frame)
{
    const float t = 0.05f * static_cast<float>(frame + 1);
    return glm::normalize(glm::vec3(t, 0.f, -1.f));
}

void echoStates(std::vector<Scenario>& out)
{
    const glm::vec3 moveWorld(1.f, 0.f, -0.f);
    for (int frame = 0; frame < 4; ++frame)
    {
        Scenario local{"echo.local/frame" + std::to_string(frame), stateOn(simFrame::kUp, 0.f, idleIc())};
        local.local = DrawListLocalInput{true, aimAtRenderFrame(frame), inputOf(aimAtRenderFrame(frame), glm::vec2(0.f, 1.f), moveWorld)};
        local.relayed = inputOf(glm::normalize(glm::vec3(-1.f, 0.f, -0.f)), glm::vec2(0.f, 1.f), moveWorld);
        out.push_back(local);
    }
    Scenario held{"echo.remote/held", stateOn(simFrame::kUp, 0.f, idleIc())};
    held.local.inputComponent = false;
    held.relayed = inputOf(glm::normalize(glm::vec3(-1.f, 0.f, -0.f)), glm::vec2(0.f, 1.f), moveWorld);
    out.push_back(held);
    Scenario none{"echo.remote/none", stateOn(simFrame::kUp, 0.f, idleIc())};
    none.local.inputComponent = false;
    out.push_back(none);
    Scenario detached{"echo.noInputCollection", stateOn(simFrame::kUp, 0.f, idleIc())};
    detached.hasInputCollection = false;
    detached.relayed = inputOf(glm::normalize(glm::vec3(0.f, 0.f, -1.f)), glm::vec2(0.f, 1.f), moveWorld);
    out.push_back(detached);
}

std::vector<Scenario> allScenarios()
{
    std::vector<Scenario> out;
    scenarioGrid(out, "", simFrame::kUp);
    scenarioGrid(out, "slope30/", kThirtyDegreeNormal);
    echoStates(out);
    return out;
}

DrawListSession sessionFor(const Scenario& scenario)
{
    DrawListSession session;
    session.runtimeState.states.emplace(kOwnKey, scenario.state);
    session.runtimeState.relayed.emplace(kOwnKey, scenario.relayed);
    session.runtimeState.snapshot.clock.predictionTick = scenario.predictionTick;
    session.query.report = scenario.report;
    session.reader.guardTransform = scenario.readerTransform;
    return session;
}

brawlerPresentation::BrawlerVizStates freshVizStates()
{
    const std::vector<QueryVolumeId> volumes{QueryVolumeId{3u}};
    brawlerPresentation::BrawlerVizStates states;
    states.target.emplace(volumes);
    states.aim.emplace();
    states.blockPrediction.emplace(volumes);
    return states;
}

template <typename RendererT>
brawlerPresentation::VisualizedFrame runPass(const Scenario& scenario, RendererT renderer, DrawListSession& session,
    brawlerPresentation::BrawlerVizStates& states)
{
    const DrawListLocalInput* local = scenario.hasInputCollection ? &scenario.local : nullptr;
    return brawlerPresentation::visualizeBrawler(session, kOwnKey, local, shippedStaticData(), states, renderer, NullLogger{},
        scenario.options, kFrameSeconds);
}

template <typename RendererT>
brawlerPresentation::VisualizedFrame runPass(const Scenario& scenario, RendererT renderer)
{
    DrawListSession session = sessionFor(scenario);
    brawlerPresentation::BrawlerVizStates states = freshVizStates();
    return runPass(scenario, renderer, session, states);
}

template <typename SessionT, typename LocalInputT, typename RendererT, typename LoggerT>
void preMoveSequence(SessionT& session, unsigned int ownKey, const LocalInputT* m_ownerInputCollection,
    const simulatableBrawler::StaticData& staticData, brawlerPresentation::BrawlerVizStates& states, RendererT rendererFunctorImpl,
    LoggerT loggingFunctor, bool movementVizEnabled, bool legacyEnemyRangeArcsEnabled, float DeltaTime)
{
    const simulatableBrawler::AllState* const displayVizState = session.runtime().findDisplayVizState(ownKey);
    if (displayVizState == nullptr)
        return;
    const auto& displayClock = session.runtime().getDisplaySnapshot()->clock;

    {
        const glm::vec3 aimDirection = (m_ownerInputCollection != nullptr) ? m_ownerInputCollection->buildAimDirection() : simFrame::kForward;

        const simulatableBrawler::AllState& attackSimAllState = *displayVizState;
        const simulatableBrawler::State* attackSimState = &(attackSimAllState.getState());

        glm::vec3 tmpAimInput = simFrame::kForward;
        if (m_ownerInputCollection != nullptr && m_ownerInputCollection->hasInputComponent())
            tmpAimInput = aimDirection;

        {
            dAttackRadialVisualization::Input attackCircularVisualizationInput(DeltaTime, tmpAimInput, rendererFunctorImpl, loggingFunctor);
            if (dAttackMachineSimulation::isAimRelativeFamily(dAttackMachineSimulation::g_movementScheme.load()))
            {
                dAttackRadialVisualization::visualize2(attackCircularVisualizationInput,
                    (*attackSimState).get<dAttackRadialSimulation::State>(),
                    (*attackSimState).get<dAttackRadialSimulation::InitialConditions>(),
                    attackSimAllState.getDerivedState().get<dAttackRadialSimulation::DerivedState>(),
                    staticData.m_attackSimulationStaticData, states.radial);
            }
            else
            {
                dAttackRadialVisualization::visualize(attackCircularVisualizationInput,
                    (*attackSimState).get<dAttackRadialSimulation::State>(),
                    (*attackSimState).get<dAttackRadialSimulation::InitialConditions>(),
                    attackSimAllState.getDerivedState().get<dAttackRadialSimulation::DerivedState>(),
                    staticData.m_attackSimulationStaticData, states.radial);
            }
        }

        const bool hasLiveLocalInput = m_ownerInputCollection != nullptr && m_ownerInputCollection->hasInputComponent();
        const std::optional<simulatableBrawler::PlayerInput> vizPlayerInput = simulatableBrawler::selectVisualizationInput(
            hasLiveLocalInput, [m_ownerInputCollection]() { return m_ownerInputCollection->buildLatestVisualizationInput(); },
            session.runtime().getLastRelayedInput(ownKey));

        if (vizPlayerInput.has_value())
        {
            dAttackAimVisualization::Input aimInput(DeltaTime, vizPlayerInput->aimDirection, rendererFunctorImpl, loggingFunctor,
                vizPlayerInput->moveStick, vizPlayerInput->moveDirectionWorld);
            dAttackAimVisualization::visualize(aimInput, (*attackSimState).get<dAttackRadialSimulation::State>(),
                (*attackSimState).get<dAttackRadialSimulation::InitialConditions>(),
                attackSimAllState.getDerivedState().get<dAttackRadialSimulation::DerivedState>(),
                staticData.m_attackSimulationStaticData, (*attackSimState).get<dAttackGuardSimulation::State>(), states.aim.value());
        }

        {
            brawlerProjectileVisualization::Input projectileVisualizationInput(rendererFunctorImpl, staticData.m_projectileStaticData,
                displayClock.predictionTick, displayClock.stepDeltaSeconds);
            brawlerProjectileVisualization::visualize(projectileVisualizationInput,
                (*attackSimState).get<brawlerProjectileSimulation::State>(),
                attackSimAllState.getDerivedState().get<brawlerProjectileSimulation::DerivedState>(), states.projectile);
        }

        if (movementVizEnabled)
        {
            brawlerMovementVisualization::Input<RendererT> movementVisualizationInput(rendererFunctorImpl);
            brawlerMovementVisualization::visualize(movementVisualizationInput, (*attackSimState).get<brawlerMovementSimulation::State>(),
                attackSimAllState.getDerivedState().get<brawlerMovementSimulation::DerivedState>(), staticData.m_movementStaticData);
        }

        {
            dAttackTargetVisualizationTwo::Input attackTargetVisualizationInput(DeltaTime, tmpAimInput, session.editVizQuery(),
                rendererFunctorImpl, legacyEnemyRangeArcsEnabled);
            dAttackTargetVisualizationTwo::visualize(attackTargetVisualizationInput, states.target.value(),
                staticData.m_attackSimulationStaticData, (*attackSimState).get<dAttackMachineSimulation::State>(),
                (*attackSimState).get<dAttackRadialSimulation::State>(), (*attackSimState).get<dAttackGuardSimulation::State>());
        }

        if (vizPlayerInput.has_value())
        {
            dAttackBlockPredictionVisualization::Input blockPredInput(DeltaTime, vizPlayerInput->aimDirection, vizPlayerInput->moveStick,
                vizPlayerInput->moveDirectionWorld, session.getVizReader(), session.editVizQuery(), rendererFunctorImpl);
            dAttackBlockPredictionVisualization::visualize(blockPredInput, states.blockPrediction.value(),
                staticData.m_attackSimulationStaticData, (*attackSimState).get<dAttackRadialSimulation::State>(),
                (*attackSimState).get<dAttackGuardSimulation::State>());
        }
    }
}

bool sameCall(const Call& a, const Call& b)
{
    return a.op == b.op && a.words == b.words;
}

int firstDifference(const Recording& expected, const Recording& actual)
{
    const std::size_t common = std::min(expected.calls.size(), actual.calls.size());
    for (std::size_t i = 0; i < common; ++i)
    {
        if (!sameCall(expected.calls[i], actual.calls[i]))
            return static_cast<int>(i);
    }
    return expected.calls.size() == actual.calls.size() ? -1 : static_cast<int>(common);
}

struct RecordedListHash
{
    const char* name;
    std::size_t commands;
    std::uint64_t hash;
};

constexpr RecordedListHash kRecordedListHashes[] = {
    {"aim.idle/0/none", 100u, 0xe7a9896040c7d9f0ull},
    {"aim.swing/0/none", 14u, 0x40b4fd4f3fe8f221ull},
    {"block/0/none", 15u, 0xf53c1a36f77bbdedull},
    {"aim.idle/0/left", 106u, 0xeffbd8e120eaabaaull},
    {"aim.swing/0/left", 20u, 0x42e64d3a2162c910ull},
    {"block/0/left", 20u, 0x11cfb708d027205cull},
    {"aim.idle/0/right", 106u, 0x8e6c2985bc9452f6ull},
    {"aim.swing/0/right", 20u, 0x1a7e5011e9322bccull},
    {"block/0/right", 20u, 0x8120c50174138b60ull},
    {"legacyArcs.idle/0", 28u, 0x862f1a89330a6351ull},
    {"legacyArcs.attacking/0", 26u, 0x8b8acc42d8e7c89cull},
    {"aim.idle/37/none", 100u, 0xe7c4528e7b6f217full},
    {"aim.swing/37/none", 14u, 0xb8d501b9f96dea20ull},
    {"block/37/none", 15u, 0x3a9e3eea30fc9a26ull},
    {"aim.idle/37/left", 106u, 0x2c5d5611f91675c9ull},
    {"aim.swing/37/left", 20u, 0x9732afbaf33157c4ull},
    {"block/37/left", 20u, 0xe41d8033435969b7ull},
    {"aim.idle/37/right", 106u, 0x86a06b08bebe30f8ull},
    {"aim.swing/37/right", 20u, 0xb60656c773e84602ull},
    {"block/37/right", 20u, 0xfc6b1d77d04965f2ull},
    {"legacyArcs.idle/37", 28u, 0xa72d7782a302f887ull},
    {"legacyArcs.attacking/37", 26u, 0x83b0856d35653499ull},
    {"aim.idle/90/none", 100u, 0x796d9e83fbc35c10ull},
    {"aim.swing/90/none", 13u, 0x42aeeece02e8e9daull},
    {"block/90/none", 15u, 0x61774d302cff5016ull},
    {"aim.idle/90/left", 106u, 0x9f6dc6316c79f019ull},
    {"aim.swing/90/left", 19u, 0x5d11518df4ced327ull},
    {"block/90/left", 20u, 0x3c390cb1ad4eeb23ull},
    {"aim.idle/90/right", 106u, 0xc1ac076e9518e69cull},
    {"aim.swing/90/right", 19u, 0x3a46ffed37317c99ull},
    {"block/90/right", 20u, 0x2ec989c6cc94ec5eull},
    {"legacyArcs.idle/90", 18u, 0xc926997885850806ull},
    {"legacyArcs.attacking/90", 18u, 0xc926997885850806ull},
    {"aim.idle/200/none", 100u, 0xbfde2ed6a29a4ef9ull},
    {"aim.swing/200/none", 13u, 0x937739fabb79c1cbull},
    {"block/200/none", 15u, 0x228596be17d8b09full},
    {"aim.idle/200/left", 106u, 0x95a2f2b78439c71bull},
    {"aim.swing/200/left", 19u, 0xd9f6c74dca41df79ull},
    {"block/200/left", 20u, 0xe7978d1ae3efb5d5ull},
    {"aim.idle/200/right", 106u, 0xe81722d14794fce2ull},
    {"aim.swing/200/right", 19u, 0x73d7f57d861a8393ull},
    {"block/200/right", 20u, 0x3dd02a0137b43574ull},
    {"legacyArcs.idle/200", 18u, 0x9cbb4a769480875eull},
    {"legacyArcs.attacking/200", 18u, 0x9cbb4a769480875eull},
    {"aim.idle/300/none", 100u, 0x91546ace02cf574eull},
    {"aim.swing/300/none", 14u, 0x906f643b085eda16ull},
    {"block/300/none", 15u, 0x424f037220389ec6ull},
    {"aim.idle/300/left", 106u, 0x6908e3c8bdd528e5ull},
    {"aim.swing/300/left", 20u, 0x7035296b2e2fc4dbull},
    {"block/300/left", 20u, 0x393d84d8b74da203ull},
    {"aim.idle/300/right", 106u, 0x795d4e1ebb06db89ull},
    {"aim.swing/300/right", 20u, 0x8a9bc0ec01437b89ull},
    {"block/300/right", 20u, 0x31fb2b38d0e8cbc3ull},
    {"legacyArcs.idle/300", 28u, 0x8fb3697fc6e20b6eull},
    {"legacyArcs.attacking/300", 26u, 0xbe3ce24175e0208dull},
    {"slope30/aim.idle/0/none", 118u, 0xe3e601056515c6b6ull},
    {"slope30/aim.swing/0/none", 32u, 0xb87e182ca1e861a1ull},
    {"slope30/block/0/none", 33u, 0x635dd3a1d9562051ull},
    {"slope30/aim.idle/0/left", 133u, 0x7978c3b29cca5640ull},
    {"slope30/aim.swing/0/left", 47u, 0x2af65a1e44fec39aull},
    {"slope30/block/0/left", 47u, 0x1fc8dfd08dba05beull},
    {"slope30/aim.idle/0/right", 133u, 0x6b5649a3cf7bf6b4ull},
    {"slope30/aim.swing/0/right", 47u, 0x55636702c3b0b6d8ull},
    {"slope30/block/0/right", 47u, 0xd16fc2776b62bfb2ull},
    {"slope30/legacyArcs.idle/0", 91u, 0xeb17cc1e1ec9d4bbull},
    {"slope30/legacyArcs.attacking/0", 89u, 0x70178e15604916bfull},
    {"slope30/aim.idle/37/none", 118u, 0x3f79da0f37138550ull},
    {"slope30/aim.swing/37/none", 32u, 0xb958bf27bf5002d5ull},
    {"slope30/block/37/none", 33u, 0x9082c9cc702ce5fbull},
    {"slope30/aim.idle/37/left", 133u, 0x2c53c546606a9069ull},
    {"slope30/aim.swing/37/left", 47u, 0x152c7741051465f1ull},
    {"slope30/block/37/left", 47u, 0xb70a25422bef6477ull},
    {"slope30/aim.idle/37/right", 133u, 0x530101ea89e5985aull},
    {"slope30/aim.swing/37/right", 47u, 0x489679788eee687bull},
    {"slope30/block/37/right", 47u, 0x5efcf513e2b21de0ull},
    {"slope30/legacyArcs.idle/37", 91u, 0x584da813c46dcf9eull},
    {"slope30/legacyArcs.attacking/37", 89u, 0x08f9c02e4d636c49ull},
    {"slope30/aim.idle/90/none", 118u, 0x3ee3cef75eb551b6ull},
    {"slope30/aim.swing/90/none", 31u, 0x81549aa3e64c5c7bull},
    {"slope30/block/90/none", 33u, 0x2462fa832c80d29aull},
    {"slope30/aim.idle/90/left", 133u, 0xc79b50f50e489550ull},
    {"slope30/aim.swing/90/left", 46u, 0x48df26306bb1e23cull},
    {"slope30/block/90/left", 47u, 0xb7c77a977e1a6d7eull},
    {"slope30/aim.idle/90/right", 133u, 0xda5e0b74bce47aafull},
    {"slope30/aim.swing/90/right", 46u, 0x399abfb40fc9cae9ull},
    {"slope30/block/90/right", 47u, 0x6902091ebbf75959ull},
    {"slope30/legacyArcs.idle/90", 45u, 0xb8bdd869e5f17943ull},
    {"slope30/legacyArcs.attacking/90", 45u, 0xb8bdd869e5f17943ull},
    {"slope30/aim.idle/200/none", 118u, 0xd5a8df60797309c6ull},
    {"slope30/aim.swing/200/none", 31u, 0x741aa48f9d9a9ec9ull},
    {"slope30/block/200/none", 33u, 0x9fb3d358fe3be6ddull},
    {"slope30/aim.idle/200/left", 133u, 0x449a53b14010881bull},
    {"slope30/aim.swing/200/left", 46u, 0xc7d9cc283616ec95ull},
    {"slope30/block/200/left", 47u, 0xf5ced22dd0c3d881ull},
    {"slope30/aim.idle/200/right", 133u, 0x7ad8cedce3714b4full},
    {"slope30/aim.swing/200/right", 46u, 0xce4dd64256ec54b3ull},
    {"slope30/block/200/right", 47u, 0xd888ceed993e6c25ull},
    {"slope30/legacyArcs.idle/200", 45u, 0x47f59304fe8e12ccull},
    {"slope30/legacyArcs.attacking/200", 45u, 0x47f59304fe8e12ccull},
    {"slope30/aim.idle/300/none", 118u, 0x4df67b74723debedull},
    {"slope30/aim.swing/300/none", 32u, 0x127a984929148eceull},
    {"slope30/block/300/none", 33u, 0xfa2a24d61416bab6ull},
    {"slope30/aim.idle/300/left", 133u, 0x91a4d98dc4b96baaull},
    {"slope30/aim.swing/300/left", 47u, 0xf83e0633c7ec4028ull},
    {"slope30/block/300/left", 47u, 0x60496ac25170bf3cull},
    {"slope30/aim.idle/300/right", 133u, 0x9f173c7328214b93ull},
    {"slope30/aim.swing/300/right", 47u, 0xd3f6b6f2b1723123ull},
    {"slope30/block/300/right", 47u, 0x6c00799460ee1a25ull},
    {"slope30/legacyArcs.idle/300", 91u, 0xfbc99417e88ba026ull},
    {"slope30/legacyArcs.attacking/300", 89u, 0x1bd01516ef806351ull},
    {"echo.local/frame0", 18u, 0xe9e86bca8b9360c6ull},
    {"echo.local/frame1", 18u, 0xf85f79e2d788955eull},
    {"echo.local/frame2", 18u, 0xc76b347c609bbe1bull},
    {"echo.local/frame3", 18u, 0x55b3a8a01532240aull},
    {"echo.remote/held", 13u, 0xd798c3fcf9b40dcaull},
    {"echo.remote/none", 0u, 0x943cf28841434e75ull},
    {"echo.noInputCollection", 18u, 0x2ba68033112982f0ull},
};

vizDrawList::VizDrawListCapacity maxOf(const vizDrawList::VizDrawListCapacity& a, const vizDrawList::VizDrawListCapacity& b)
{
    return vizDrawList::VizDrawListCapacity{std::max(a.commands, b.commands), std::max(a.vertices, b.vertices),
        std::max(a.indices, b.indices), std::max(a.lines, b.lines), std::max(a.arcs, b.arcs), std::max(a.batches, b.batches),
        std::max(a.spheres, b.spheres), std::max(a.points, b.points), std::max(a.boxes, b.boxes)};
}

bool fits(const vizDrawList::VizDrawListCapacity& used, const vizDrawList::VizDrawListCapacity& capacity)
{
    return used.commands <= capacity.commands && used.vertices <= capacity.vertices && used.indices <= capacity.indices
        && used.lines <= capacity.lines && used.arcs <= capacity.arcs && used.batches <= capacity.batches
        && used.spheres <= capacity.spheres && used.points <= capacity.points && used.boxes <= capacity.boxes;
}

void printCapacity(const char* label, const vizDrawList::VizDrawListCapacity& c)
{
    std::printf("[PresentationDrawList.capacity] %s commands=%u vertices=%u indices=%u lines=%u arcs=%u batches=%u spheres=%u "
                "points=%u boxes=%u\n",
        label, c.commands, c.vertices, c.indices, c.lines, c.arcs, c.batches, c.spheres, c.points, c.boxes);
}

struct DrawListAllocations
{
    static inline std::uint64_t count = 0u;
};

template <typename T>
struct DrawListCountingAllocator
{
    using value_type = T;

    DrawListCountingAllocator() = default;
    template <typename U>
    DrawListCountingAllocator(const DrawListCountingAllocator<U>&) noexcept
    {}

    T* allocate(std::size_t n)
    {
        ++DrawListAllocations::count;
        return std::allocator<T>{}.allocate(n);
    }
    void deallocate(T* pointer, std::size_t n) noexcept { std::allocator<T>{}.deallocate(pointer, n); }

    template <typename U>
    bool operator==(const DrawListCountingAllocator<U>&) const noexcept
    {
        return true;
    }
};

using CountingDrawList = vizDrawList::BasicVizDrawList<DrawListCountingAllocator<std::byte>>;
using CountingDrawListRenderer = vizDrawList::BasicDrawListRenderer<DrawListCountingAllocator<std::byte>>;
using CountingTimedPrimitives = vizDrawList::BasicTimedPrimitives<DrawListCountingAllocator<std::byte>>;

#if OG_PRESENTATION_DRAW_LIST_TEST_COUNTS_ENGINE_ALLOCATIONS
class ThreadAllocationCounter final : public FMalloc
{
public:
    explicit ThreadAllocationCounter(FMalloc* inner)
        : m_inner(inner)
        , m_thread(std::this_thread::get_id())
    {}

    std::uint64_t allocations() const { return m_allocations.load(std::memory_order_relaxed); }

    void* Malloc(SIZE_T count, uint32 alignment) override
    {
        note();
        return m_inner->Malloc(count, alignment);
    }
    void* TryMalloc(SIZE_T count, uint32 alignment) override
    {
        note();
        return m_inner->TryMalloc(count, alignment);
    }
    void* Realloc(void* original, SIZE_T count, uint32 alignment) override
    {
        note();
        return m_inner->Realloc(original, count, alignment);
    }
    void* TryRealloc(void* original, SIZE_T count, uint32 alignment) override
    {
        note();
        return m_inner->TryRealloc(original, count, alignment);
    }
    void Free(void* original) override { m_inner->Free(original); }
    void* MallocZeroed(SIZE_T count, uint32 alignment) override
    {
        note();
        return m_inner->MallocZeroed(count, alignment);
    }
    void* TryMallocZeroed(SIZE_T count, uint32 alignment) override
    {
        note();
        return m_inner->TryMallocZeroed(count, alignment);
    }
    SIZE_T QuantizeSize(SIZE_T count, uint32 alignment) override { return m_inner->QuantizeSize(count, alignment); }
    bool GetAllocationSize(void* original, SIZE_T& sizeOut) override { return m_inner->GetAllocationSize(original, sizeOut); }
    void Trim(bool trimThreadCaches) override { m_inner->Trim(trimThreadCaches); }
    void SetupTLSCachesOnCurrentThread() override { m_inner->SetupTLSCachesOnCurrentThread(); }
    void MarkTLSCachesAsUsedOnCurrentThread() override { m_inner->MarkTLSCachesAsUsedOnCurrentThread(); }
    void MarkTLSCachesAsUnusedOnCurrentThread() override { m_inner->MarkTLSCachesAsUnusedOnCurrentThread(); }
    void ClearAndDisableTLSCachesOnCurrentThread() override { m_inner->ClearAndDisableTLSCachesOnCurrentThread(); }
    bool IsInternallyThreadSafe() const override { return m_inner->IsInternallyThreadSafe(); }
    bool ValidateHeap() override { return m_inner->ValidateHeap(); }
    const TCHAR* GetDescriptiveName() override { return m_inner->GetDescriptiveName(); }

private:
    void note()
    {
        if (std::this_thread::get_id() == m_thread)
            m_allocations.fetch_add(1u, std::memory_order_relaxed);
    }

    FMalloc* m_inner;
    std::thread::id m_thread;
    std::atomic<std::uint64_t> m_allocations{0u};
};

class EngineAllocationScope
{
public:
    EngineAllocationScope()
        : m_previous(UE::Private::GMalloc)
        , m_counter(m_previous)
    {
        UE::Private::GMalloc = &m_counter;
    }
    ~EngineAllocationScope() { UE::Private::GMalloc = m_previous; }

    EngineAllocationScope(const EngineAllocationScope&) = delete;
    EngineAllocationScope& operator=(const EngineAllocationScope&) = delete;

    std::uint64_t allocations() const { return m_counter.allocations(); }

private:
    FMalloc* m_previous;
    ThreadAllocationCounter m_counter;
};
#endif

simulatableBrawler::AllState swingFrameState(int frame)
{
    const glm::vec3 aim = aimAtDegrees(20.f + 0.5f * static_cast<float>(frame));
    const bool swinging = frame >= 10 && frame < 70;
    simulatableBrawler::AllState all = stateOn(simFrame::kUp, 20.f + 0.5f * static_cast<float>(frame),
        swinging ? swingIcOn(simFrame::kUp, aimAtDegrees(20.f)) : idleIc());
    simulatableBrawler::State& state = all.editState();
    state.edit<dAttackRadialSimulation::State>().bodyState.rotation
        = glm::angleAxis(-1.2f + 0.04f * static_cast<float>(frame - 10), simFrame::kTurnAxis);
    state.edit<dAttackMachineSimulation::State>().m_currentState = swinging ? DAttackState::Attacking : DAttackState::Idle;
    if (frame >= 30 && frame < 33)
    {
        all.editDerivedState().edit<dAttackRadialSimulation::DerivedState>().editGuardHits().push_back(
            dAttackRadialSimulation::DAttackHit{kRoot + aim * 1.2f, BodyId{21u}});
    }
    if (frame >= 40 && frame < 80)
    {
        brawlerProjectileSimulation::ProjectileSlot& slot = state.edit<brawlerProjectileSimulation::State>().slots[0];
        slot.spawnTick = 100u;
        slot.bodyState.position = kRoot + aim * (0.1f * static_cast<float>(frame - 40));
    }
    if (frame >= 60 && frame < 63)
    {
        all.editDerivedState().edit<brawlerProjectileSimulation::DerivedState>().blocks.push_back(
            {kRoot + aim * 1.5f, BodyId{10u}, static_cast<std::uint32_t>(100 + frame)});
    }
    return all;
}

Scenario swingScenario(int frame, unsigned int key)
{
    const glm::vec3 aim = aimAtDegrees(20.f + 0.5f * static_cast<float>(frame) + 40.f * static_cast<float>(key));
    Scenario scenario{"swing/" + std::to_string(frame), swingFrameState(frame)};
    scenario.local = DrawListLocalInput{true, aim, inputOf(aim, glm::vec2(0.f, 1.f), aimAtDegrees(70.f))};
    scenario.options.movementVisualization = true;
    scenario.predictionTick = 100u + static_cast<unsigned int>(frame);
    const glm::vec3 defender = kRoot + aim * 1.5f;
    scenario.report = defenderReport(defender);
    scenario.readerTransform = glm::rotate(glm::mat4(1.f), glm::radians(185.f), simFrame::kTurnAxis);
    scenario.readerTransform[3] = glm::vec4(defender, 1.f);
    return scenario;
}

struct Crowd
{
    DrawListSession session;
    std::vector<DrawListLocalInput> locals;
    std::vector<brawlerPresentation::BrawlerVizStates> states;
    brawlerPresentation::PresentationOptions options;
};

constexpr unsigned int kCrowdSize = 8u;

void setCrowdFrame(Crowd& crowd, int frame)
{
    crowd.session.runtimeState.states.clear();
    crowd.session.runtimeState.relayed.clear();
    crowd.locals.resize(kCrowdSize);
    if (crowd.states.size() != kCrowdSize)
    {
        crowd.states.clear();
        for (unsigned int key = 1u; key <= kCrowdSize; ++key)
            crowd.states.push_back(freshVizStates());
    }
    for (unsigned int key = 1u; key <= kCrowdSize; ++key)
    {
        const Scenario scenario = swingScenario(frame + static_cast<int>(key) * 7, key);
        crowd.session.runtimeState.states.emplace(key, scenario.state);
        crowd.session.runtimeState.relayed.emplace(key, scenario.relayed);
        crowd.session.runtimeState.snapshot.clock.predictionTick = scenario.predictionTick;
        crowd.session.query.report = scenario.report;
        crowd.session.reader.guardTransform = scenario.readerTransform;
        crowd.locals[key - 1u] = scenario.local;
        crowd.options = scenario.options;
    }
}

template <typename RendererFactoryT>
void drawCrowd(Crowd& crowd, RendererFactoryT&& rendererFor)
{
    for (unsigned int key = 1u; key <= kCrowdSize; ++key)
    {
        brawlerPresentation::visualizeBrawler(crowd.session, key, &crowd.locals[key - 1u], shippedStaticData(), crowd.states[key - 1u],
            rendererFor(key), NullLogger{}, crowd.options, kFrameSeconds);
    }
}

} // namespace presentationDrawListTest

TEST_CASE("PresentationDrawList.TheDrawListDecodesToTheSeamCallsBitForBit", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    const std::vector<Scenario> scenarios = allScenarios();
    REQUIRE(scenarios.size() == 117u);
    int matched = 0;
    std::size_t calls = 0u;
    std::size_t arcs = 0u;
    std::size_t meshes = 0u;
    std::size_t spheres = 0u;
    for (const Scenario& scenario : scenarios)
    {
        INFO(scenario.name);
        Recording recorded;
        runPass(scenario, RecordingRenderer{&recorded});
        vizDrawList::VizDrawList list;
        runPass(scenario, vizDrawList::DrawListRenderer(list, kOwnKey));
        CHECK(list.overflowCount() == 0u);
        const Recording decoded = decode(list);
        const int difference = firstDifference(recorded, decoded);
        CHECK(difference == -1);
        matched += difference == -1 ? 1 : 0;
        calls += recorded.calls.size();
        for (const Call& call : recorded.calls)
        {
            arcs += call.op == VizOp::CircleArc ? 1u : 0u;
            meshes += call.op == VizOp::Mesh || call.op == VizOp::Triangle ? 1u : 0u;
            spheres += call.op == VizOp::Sphere ? 1u : 0u;
        }
    }
    std::printf("[PresentationDrawList.transcription] scenarios=%zu matched=%d calls=%zu arcs=%zu meshesAndTriangles=%zu spheres=%zu\n",
        scenarios.size(), matched, calls, arcs, meshes, spheres);
    CHECK(matched == static_cast<int>(scenarios.size()));
    CHECK(arcs > 0u);
    CHECK(meshes > 0u);
    CHECK(spheres > 0u);
}

TEST_CASE("PresentationDrawList.VisualizeBrawlerMakesThePreMoveCallSequence", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    int matched = 0;
    const std::vector<Scenario> scenarios = allScenarios();
    for (const Scenario& scenario : scenarios)
    {
        INFO(scenario.name);
        Recording moved;
        runPass(scenario, RecordingRenderer{&moved});
        Recording before;
        DrawListSession session = sessionFor(scenario);
        brawlerPresentation::BrawlerVizStates states = freshVizStates();
        preMoveSequence(session, kOwnKey, scenario.hasInputCollection ? &scenario.local : nullptr, shippedStaticData(), states,
            RecordingRenderer{&before}, NullLogger{}, scenario.options.movementVisualization, scenario.options.legacyEnemyRangeArcs,
            kFrameSeconds);
        const int difference = firstDifference(before, moved);
        CHECK(difference == -1);
        matched += difference == -1 ? 1 : 0;
    }
    CHECK(matched == static_cast<int>(scenarios.size()));
}

TEST_CASE("PresentationDrawList.ReplayDrawsTheRecordedCalls", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    int matched = 0;
    const std::vector<Scenario> scenarios = allScenarios();
    for (const Scenario& scenario : scenarios)
    {
        INFO(scenario.name);
        Recording recorded;
        runPass(scenario, RecordingRenderer{&recorded});
        vizDrawList::VizDrawList list;
        runPass(scenario, vizDrawList::DrawListRenderer(list, kOwnKey));
        Recording replayed;
        vizDrawList::replay(list, RecordingRenderer{&replayed});
        const int difference = firstDifference(recorded, replayed);
        CHECK(difference == -1);
        matched += difference == -1 ? 1 : 0;
    }
    CHECK(matched == static_cast<int>(scenarios.size()));
}

TEST_CASE("PresentationDrawList.TheDrawListHashesAreTheRecordedOnes", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    const std::vector<Scenario> scenarios = allScenarios();
    int matched = 0;
    for (const Scenario& scenario : scenarios)
    {
        vizDrawList::VizDrawList list;
        runPass(scenario, vizDrawList::DrawListRenderer(list, kOwnKey));
        const std::uint64_t hash = hashOfList(list);
        std::printf("    {\"%s\", %zuu, 0x%016llxull},\n", scenario.name.c_str(), list.commands().size(),
            static_cast<unsigned long long>(hash));
        for (const RecordedListHash& recorded : kRecordedListHashes)
        {
            if (scenario.name == recorded.name)
            {
                INFO(scenario.name);
                CHECK(list.commands().size() == recorded.commands);
                CHECK(hash == recorded.hash);
                ++matched;
            }
        }
    }
    CHECK(std::size(kRecordedListHashes) == scenarios.size());
    CHECK(matched == static_cast<int>(scenarios.size()));
}

TEST_CASE("PresentationDrawList.AnArcIsGroundFrameRenderersSweep", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    struct LineSink
    {
        std::vector<glm::vec3>* points = nullptr;
        void drawLine(const glm::vec3& start, const glm::vec3& end, unsigned int, float) const
        {
            points->push_back(start);
            points->push_back(end);
        }
    };
    const glm::vec3 center(0.f);
    float worst = 0.f;
    int compared = 0;
    for (const float degrees : {0.f, 37.f, 90.f, 200.f, 300.f})
    {
        for (const float halfAngle : {0.1f, 0.6f, 1.4f})
        {
            const glm::vec3 direction = aimAtDegrees(degrees) * 2.f;
            std::vector<glm::vec3> swept;
            dAttackVisualizationUtils::GroundFrameRenderer<LineSink>(LineSink{&swept}, center, simFrame::kUp)
                .drawCircleArc(center, direction, 1.5f, halfAngle, 2u, 0.03f);
            vizDrawList::VizDrawList list;
            vizDrawList::DrawListRenderer(list, kOwnKey).drawCircleArc(center, direction, 1.5f, halfAngle, 2u, 0.03f);
            REQUIRE(list.arcs().size() == 1u);
            REQUIRE(list.lines().size() == vizDrawList::kArcSegments);
            REQUIRE(swept.size() == 2u * vizDrawList::kArcSegments);
            for (std::size_t i = 0; i < list.lines().size(); ++i)
            {
                worst = std::max(worst, glm::length(list.lines()[i].start - swept[2u * i]));
                worst = std::max(worst, glm::length(list.lines()[i].end - swept[2u * i + 1u]));
                compared += 2;
            }
        }
    }
    std::printf("[PresentationDrawList.arcSweep] points=%d worst=%.3g m\n", compared, worst);
    CHECK(compared == 300);
    CHECK(worst <= 1e-5f);
}

TEST_CASE("PresentationDrawList.TheDrawListAllocatesNothingAfterWarmUp", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    constexpr int kFrames = 120;
    std::vector<Scenario> frames;
    for (int frame = 0; frame < kFrames; ++frame)
        frames.push_back(swingScenario(frame, kOwnKey));
    std::vector<DrawListSession> sessions;
    for (const Scenario& scenario : frames)
        sessions.push_back(sessionFor(scenario));

    DrawListAllocations::count = 0u;
    CountingDrawList list;
    CountingTimedPrimitives timed;
    const std::uint64_t construction = DrawListAllocations::count;
    REQUIRE(construction > 0u);
    brawlerPresentation::BrawlerVizStates states = freshVizStates();

#if OG_PRESENTATION_DRAW_LIST_TEST_COUNTS_ENGINE_ALLOCATIONS
    {
        EngineAllocationScope probe;
        std::vector<int> control(16, 1);
        REQUIRE(probe.allocations() >= 1u);
    }
#endif

    std::uint64_t listAfterWarmUp = 0u;
    std::uint64_t engineAfterWarmUp = 0u;
    std::size_t timedSeen = 0u;
    std::size_t commands = 0u;
    for (int frame = 0; frame < kFrames; ++frame)
    {
        const std::uint64_t listBefore = DrawListAllocations::count;
        {
#if OG_PRESENTATION_DRAW_LIST_TEST_COUNTS_ENGINE_ALLOCATIONS
            EngineAllocationScope engine;
#endif
            list.clear();
            runPass(frames[static_cast<std::size_t>(frame)], CountingDrawListRenderer(list, kOwnKey),
                sessions[static_cast<std::size_t>(frame)], states);
            timed.collect(list);
            timed.advance(kFrameSeconds);
#if OG_PRESENTATION_DRAW_LIST_TEST_COUNTS_ENGINE_ALLOCATIONS
            if (frame >= 1)
                engineAfterWarmUp += engine.allocations();
#endif
        }
        if (frame >= 1)
            listAfterWarmUp += DrawListAllocations::count - listBefore;
        timedSeen = std::max(timedSeen, timed.spheres().size());
        commands += list.commands().size();
    }
    std::printf("[PresentationDrawList.allocations] frames=%d construction=%llu drawListAfterWarmUp=%llu commands=%zu timedPeak=%zu "
                "engineAllocationsAfterWarmUp=%s%llu (visualization side = engine - draw list)\n",
        kFrames, static_cast<unsigned long long>(construction), static_cast<unsigned long long>(listAfterWarmUp), commands, timedSeen,
        OG_PRESENTATION_DRAW_LIST_TEST_COUNTS_ENGINE_ALLOCATIONS ? "" : "not-counted-in-this-build ",
        static_cast<unsigned long long>(engineAfterWarmUp));
    CHECK(listAfterWarmUp == 0u);
    CHECK(list.overflowCount() == 0u);
    CHECK(timed.overflowCount() == 0u);
    CHECK(timedSeen > 0u);
    CHECK(commands > 0u);
}

TEST_CASE("PresentationDrawList.ATimedSphereLastsCeilLifetimeOverDtFrames", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    struct Pair
    {
        float lifetime;
        float dt;
    };
    const Pair pairs[] = {{0.333f, 1.f / 60.f}, {0.333f, 1.f / 144.f}, {0.333f, 1.f / 30.f}, {0.5f, 0.125f}, {0.1f, 1.f / 60.f},
        {5.f / 60.f, 1.f / 60.f}, {0.2f, 0.07f}};
    for (const Pair& pair : pairs)
    {
        INFO("lifetime " << pair.lifetime << " dt " << pair.dt);
        vizDrawList::VizDrawList list;
        vizDrawList::TimedPrimitives timed;
        int visibleFrames = 0;
        for (int frame = 0; frame < 400; ++frame)
        {
            list.clear();
            if (frame == 0)
                vizDrawList::DrawListRenderer(list, kOwnKey).drawSphere(kRoot, 0.15f, 2u, pair.lifetime);
            timed.collect(list);
            visibleFrames += timed.spheres().empty() ? 0 : 1;
            timed.advance(pair.dt);
        }
        const int expected = static_cast<int>(std::ceil(static_cast<double>(pair.lifetime) / static_cast<double>(pair.dt) - 1e-4));
        CHECK(visibleFrames == expected);
    }
}

TEST_CASE("PresentationDrawList.TimedSpheresDeduplicateAcrossFrames", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    vizDrawList::VizDrawList list;
    vizDrawList::TimedPrimitives timed;
    const float lifetime = 0.333f;
    const int ceilFrames = static_cast<int>(std::ceil(lifetime / kFrameSeconds));
    int visibleFrames = 0;
    std::size_t peak = 0u;
    for (int frame = 0; frame < 120; ++frame)
    {
        list.clear();
        if (frame < 3)
        {
            vizDrawList::DrawListRenderer(list, kOwnKey).drawSphere(kRoot, 0.15f, 2u, lifetime);
            vizDrawList::DrawListRenderer(list, kOwnKey + 1u).drawSphere(kRoot, 0.15f, 2u, lifetime);
        }
        if (frame == 1)
            vizDrawList::DrawListRenderer(list, kOwnKey).drawSphere(kRoot + simFrame::kUp, 0.15f, 2u, lifetime);
        vizDrawList::DrawListRenderer(list, kOwnKey).drawSphere(kRoot, 0.5f, 0u, 0.f);
        vizDrawList::DrawListRenderer(list, kOwnKey).drawSphere(kRoot, 0.5f, 0u, -1.f);
        timed.collect(list);
        peak = std::max(peak, timed.spheres().size());
        bool first = false;
        for (const vizDrawList::TimedSphere& sphere : timed.spheres())
            first = first || sphere.center == kRoot;
        visibleFrames += first ? 1 : 0;
        timed.advance(kFrameSeconds);
    }
    CHECK(peak == 2u);
    CHECK(visibleFrames == 2 + ceilFrames);
    CHECK(timed.spheres().empty());
}

TEST_CASE("PresentationDrawList.CapacitiesHoldTheCasesAndAnEightBrawlerFrame", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    const vizDrawList::VizDrawListCapacity measuring = vizDrawList::scaled(vizDrawList::kDefaultCapacity, 4u);
    vizDrawList::VizDrawListCapacity perBrawler{};
    std::string heaviest;
    std::uint32_t heaviestVertices = 0u;
    for (const Scenario& scenario : allScenarios())
    {
        vizDrawList::VizDrawList list(measuring);
        runPass(scenario, vizDrawList::DrawListRenderer(list, kOwnKey));
        INFO(scenario.name);
        CHECK(list.overflowCount() == 0u);
        perBrawler = maxOf(perBrawler, list.usage());
        if (list.usage().vertices > heaviestVertices)
        {
            heaviestVertices = list.usage().vertices;
            heaviest = scenario.name;
        }
    }
    for (int frame = 0; frame < 120; ++frame)
    {
        vizDrawList::VizDrawList list(measuring);
        runPass(swingScenario(frame, kOwnKey), vizDrawList::DrawListRenderer(list, kOwnKey));
        CHECK(list.overflowCount() == 0u);
        perBrawler = maxOf(perBrawler, list.usage());
    }
    vizDrawList::VizDrawListCapacity crowdPeak{};
    Crowd crowd;
    vizDrawList::VizDrawList crowdList(measuring);
    vizDrawList::VizDrawList defaultList;
    for (int frame = 0; frame < 120; ++frame)
    {
        setCrowdFrame(crowd, frame);
        crowdList.clear();
        drawCrowd(crowd, [&crowdList](unsigned int key) { return vizDrawList::DrawListRenderer(crowdList, key); });
        CHECK(crowdList.overflowCount() == 0u);
        crowdPeak = maxOf(crowdPeak, crowdList.usage());
        setCrowdFrame(crowd, frame);
        defaultList.clear();
        drawCrowd(crowd, [&defaultList](unsigned int key) { return vizDrawList::DrawListRenderer(defaultList, key); });
        CHECK(defaultList.overflowCount() == 0u);
    }
    printCapacity("perBrawlerPeak", perBrawler);
    printCapacity("eightBrawlerPeak", crowdPeak);
    printCapacity("kPerBrawlerCapacity", vizDrawList::kPerBrawlerCapacity);
    printCapacity("kDefaultCapacity", vizDrawList::kDefaultCapacity);
    std::printf("[PresentationDrawList.capacity] heaviest case %s (%u vertices)\n", heaviest.c_str(), heaviestVertices);
    CHECK(fits(perBrawler, vizDrawList::kPerBrawlerCapacity));
    CHECK(fits(crowdPeak, vizDrawList::kDefaultCapacity));
}

TEST_CASE("PresentationDrawList.AFullListRefusesWholeCommandsAndCountsThem", "[CharacterViz][PresentationDrawList]")
{
    using namespace presentationDrawListTest;
    vizDrawList::VizDrawList list(vizDrawList::VizDrawListCapacity{3u, 4u, 4u, 12u, 1u, 1u, 1u, 1u, 1u});
    const vizDrawList::DrawListRenderer renderer(list, kOwnKey);
    renderer.drawCircleArc(kRoot, simFrame::kForward, 1.f, 0.5f, 2u, 0.03f);
    renderer.drawCircleArc(kRoot, simFrame::kForward, 1.f, 0.5f, 2u, 0.03f);
    renderer.drawMesh({kRoot, kRoot, kRoot, kRoot, kRoot}, {0u, 1u, 2u}, 1u, 45u);
    renderer.drawTriangle(kRoot, kRoot, kRoot, 1u);
    renderer.drawSphere(kRoot, 0.1f, 2u);
    renderer.drawSphere(kRoot, 0.1f, 2u);
    renderer.drawLine(kRoot, kRoot, 3u, 0.01f);
    CHECK(list.overflowCount() == 4u);
    CHECK(list.commands().size() == 3u);
    CHECK(list.arcs().size() == 1u);
    CHECK(list.lines().size() == vizDrawList::kArcSegments);
    CHECK(list.batches().size() == 1u);
    CHECK(list.vertices().size() == 3u);
    CHECK(list.spheres().size() == 1u);
    list.clear();
    CHECK(list.overflowCount() == 0u);
    CHECK(list.commands().empty());
}

TEST_CASE("PresentationDrawList.Timing", "[.][PresentationDrawListTiming]")
{
    using namespace presentationDrawListTest;
    constexpr int kWarmUp = 60;
    constexpr int kFrames = 2000;
    Crowd crowd;
    vizDrawList::VizDrawList list;
    std::vector<double> withList;
    std::vector<double> withNull;
    std::vector<double> decodeTimes;
    std::size_t commands = 0u;
    NullRenderer sink;
    for (int frame = 0; frame < kWarmUp + kFrames; ++frame)
    {
        setCrowdFrame(crowd, frame % 120);
        const auto t0 = std::chrono::steady_clock::now();
        drawCrowd(crowd, [](unsigned int) { return NullRenderer{}; });
        const auto t1 = std::chrono::steady_clock::now();
        list.clear();
        drawCrowd(crowd, [&list](unsigned int key) { return vizDrawList::DrawListRenderer(list, key); });
        const auto t2 = std::chrono::steady_clock::now();
        vizDrawList::replay(list, sink);
        const auto t3 = std::chrono::steady_clock::now();
        if (frame >= kWarmUp)
        {
            withNull.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
            withList.push_back(std::chrono::duration<double, std::micro>(t2 - t1).count());
            decodeTimes.push_back(std::chrono::duration<double, std::micro>(t3 - t2).count());
            commands += list.commands().size();
        }
    }
    std::vector<double> encode;
    for (std::size_t i = 0; i < withList.size(); ++i)
        encode.push_back(withList[i] - withNull[i]);
    const auto stat = [](std::vector<double> values, double quantile) {
        std::sort(values.begin(), values.end());
        return values[static_cast<std::size_t>(quantile * static_cast<double>(values.size() - 1u))];
    };
    std::printf("[PresentationDrawList.timing] brawlers=%u frames=%d commandsPerFrame=%.1f passWithNullRenderer median=%.2f p99=%.2f us; "
                "passWithDrawList median=%.2f p99=%.2f us; encode(added) median=%.2f p99=%.2f us; decode(replay) median=%.2f p99=%.2f us\n",
        kCrowdSize, kFrames, static_cast<double>(commands) / kFrames, stat(withNull, 0.5), stat(withNull, 0.99), stat(withList, 0.5),
        stat(withList, 0.99), stat(encode, 0.5), stat(encode, 0.99), stat(decodeTimes, 0.5), stat(decodeTimes, 0.99));
    CHECK(list.overflowCount() == 0u);
}

#endif // WITH_LOW_LEVEL_TESTS
