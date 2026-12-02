// SPDX-License-Identifier: BUSL-1.1
// docs/BrawlerDriftRigTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <optional>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "glm/gtc/matrix_transform.hpp"
#include "OGBrawler/BrawlerComposition.h"
#include "OGBrawler/BrawlerStdTraits.h"
#include "OGBrawler/CollisionCategoryConstants.h"
#include "OGBrawler/SimulatableBrawler.h"
#include "OGSimHostStd/StdPlatform.h"
#include "OGSimulation/BodySlotOccupancy.h"
#include "OGSimulation/CorrectionCache.h"
#include "OGSimulation/SimulationComposite.h"
#include "OGSimulation/SimulationTimeContext.h"
#include "OGSimulation/StaticBatch.h"
#include "OGSimulation/StaticGeometry.h"
#include "OGSimulation/StaticStreamPolicy.h"
#include "OGSimulation/WorldAnchor.h"
#include "OGSimulationJolt/JoltContactCounter.h"
#include "OGSimulationJolt/JoltPhysicsFactory.h"
#include "OGSimulationJolt/JoltRuntime.h"
#include "OGSimulationJolt/JoltSpatialQueryAdapter.h"
#include "OGSimulationJolt/JoltTickWorldHost.h"
#include "OGSimulationJolt/JoltWorld.h"
#include "OGSimulationJolt/StdJoltEngineTraits.h"
#include "OGTickDriver/StreamedStaticSlots.h"

namespace
{
using EngineTraits = StdJoltEngineTraits<ogsimhoststd::Engine, &ogsimhoststd::logLine>;
using Traits = BrawlerStdTraits<EngineTraits>;
using Composition = Traits::Composition;
using Storage = Composition::Storage;
using Executor = Composition::IntegrationExec;
using Systems = Composition::SystemsExec;
using HitDetection = Composition::HitDetectionSystem;
using StaticData = simulatableBrawler::StaticData;

static_assert(std::is_same_v<Composition, BrawlerComposition<EngineTraits>>,
	"the drift rig steps BrawlerStdTraits' composition over og-simulation-jolt's StdJoltEngineTraits");

constexpr uint32_t kTicks = 1200u;
constexpr float kDtSeconds = 1.f / 60.f;
constexpr uint32_t kCells = 64u;
constexpr double kChunkMetres = static_cast<double>(kCells);
constexpr uint32_t kGridK = 8u;
constexpr uint32_t kBodiesPerSlot = 1u;
constexpr int64_t kTileCells = 192;
constexpr double kTileMetres = static_cast<double>(kTileCells);
constexpr double kTestAnchor = 29952.0;
constexpr double kSlotAlignedAnchor = 29184.0;
constexpr double kDropClearance = 3.06;
constexpr float kPitHeight = -30.f;
constexpr unsigned int kIdA = 1u;
constexpr unsigned int kIdB = 2u;
constexpr uint32_t kSwingRight = 661u;
constexpr uint32_t kSwingLeft = 711u;
constexpr uint32_t kSwingKnockback = 761u;
constexpr uint32_t kSwingAway = 811u;
constexpr uint32_t kWalkToPit = 861u;
constexpr uint64_t kFnvOffset = 0xcbf29ce484222325ull;
constexpr uint64_t kFnvPrime = 0x100000001b3ull;

static_assert(static_cast<int64_t>(kTestAnchor) % kTileCells == 0 && kTileCells % kCells == 0,
	"the tile period divides the test anchor, so the terrain under an anchored or offset run is the origin's");
static_assert(468 % (kTileCells / kCells) == 0, "the tile period P divides 29 952 / 64 = 468");
static_assert(static_cast<int64_t>(kSlotAlignedAnchor) % (kTileCells * kGridK) == 0,
	"the slot-aligned anchor is a whole number of tiles and of K = 8 slot rows, so its chunks take the origin's slots");
static_assert(Traits::kMappedCategories == 0x3Fu, "gate 14's terrain blocks the six categories of Unreal's Jolt binding table");

constexpr uint64_t fnv(const uint8_t* data, std::size_t count, uint64_t hash = kFnvOffset)
{
	for (std::size_t index = 0u; index < count; ++index)
		hash = (hash ^ data[index]) * kFnvPrime;
	return hash;
}

static_assert(fnv(nullptr, 0u) == 0xcbf29ce484222325ull
		&& [] { const uint8_t a = 'a'; return fnv(&a, 1u); }() == 0xaf63dc4c8601ec8cull,
	"the state hash is FNV-1a 64, gate 14's: the empty input and \"a\" give the published vectors");

double triangleWave(double x)
{
	const double fraction = x - std::floor(x);
	return 2.0 * std::fabs(fraction - 0.5);
}

int64_t wrapped(int64_t index)
{
	const int64_t remainder = index % kTileCells;
	return remainder < 0 ? remainder + kTileCells : remainder;
}

float tileHeight(int64_t i, int64_t j)
{
	const int64_t u = wrapped(i);
	const int64_t v = wrapped(j);
	if (u >= 0 && u <= 2 && v >= 3 && v <= 8)
		return kPitHeight;
	const double h = 1.5 * triangleWave(static_cast<double>(u) / 48.0) + 1.0 * triangleWave(static_cast<double>(v) / 64.0)
		+ 0.5 * triangleWave(static_cast<double>(u) / 12.0 + static_cast<double>(v) / 16.0);
	return static_cast<float>(h);
}

double groundAt(double x, double z)
{
	const int64_t i = static_cast<int64_t>(std::floor(x));
	const int64_t j = static_cast<int64_t>(std::floor(z));
	const double fx = x - static_cast<double>(i);
	const double fz = z - static_cast<double>(j);
	const double h00 = tileHeight(i, j);
	const double h10 = tileHeight(i + 1, j);
	const double h01 = tileHeight(i, j + 1);
	const double h11 = tileHeight(i + 1, j + 1);
	return fz >= fx ? h00 + fz * (h01 - h00) + fx * (h11 - h01) : h00 + fz * (h11 - h10) + fx * (h10 - h00);
}

struct RunSpec
{
	std::string tag;
	glm::dvec3 anchor{ 0.0 };
	double offset = 0.0;
	bool cornerInWorld = false;
};

struct BrawlerTick
{
	glm::vec3 position{ 0.f };
	glm::vec3 bodyVelocity{ 0.f };
	glm::vec3 moveVelocity{ 0.f };
	uint32_t movementFlags = 0u;
	uint32_t machineState = 0u;
	uint32_t ringoutFlags = 0u;
	uint32_t respawnAtTick = 0u;
	uint32_t hits = 0u;
	uint32_t guardBlocks = 0u;
	uint32_t inboundHit = 0u;
	uint32_t inboundBlocked = 0u;
	uint64_t stateHash = 0u;
};

struct TickRecord
{
	uint32_t tick = 0u;
	uint64_t joltHash = 0u;
	uint32_t contactsAdded = 0u;
	uint32_t manifolds = 0u;
	std::array<BrawlerTick, 2> brawlers{};
};

struct RunResult
{
	RunSpec spec;
	glm::dvec3 simOffset{ 0.0 };
	std::vector<TickRecord> ticks;
};

void logRigProblems(const char* line)
{
	if (std::strncmp(line, "JoltRuntime: ", 13) != 0)
		std::fprintf(stderr, "%s\n", line);
}

struct RuntimeLease
{
	RuntimeLease() : runtime(JoltRuntime::acquire(&logRigProblems)) {}
	~RuntimeLease() { JoltRuntime::release(); }
	RuntimeLease(const RuntimeLease&) = delete;
	RuntimeLease& operator=(const RuntimeLease&) = delete;

	JoltRuntime& runtime;
};

CollisionCategories terrainCategories()
{
	return CollisionCategories::single(collisionCategory::world);
}

CollisionCategories terrainBlocking()
{
	return CollisionCategories{ Traits::kMappedCategories };
}

StaticWorldDescription heightFieldBatch(const WorldAnchor& anchor, int32_t cx, int32_t cz)
{
	const uint32_t side = kCells + 1u;
	const int64_t i0 = static_cast<int64_t>(cx) * kCells;
	const int64_t j0 = static_cast<int64_t>(cz) * kCells;
	StaticHeightField field;
	field.samplesPerSide = side;
	field.spacing = 1.f;
	field.heights.resize(static_cast<std::size_t>(side) * side);
	for (uint32_t row = 0u; row < side; ++row)
	{
		for (uint32_t column = 0u; column < side; ++column)
		{
			const double worldHeight = static_cast<double>(tileHeight(i0 + column, j0 + row));
			field.heights[static_cast<std::size_t>(row) * side + column] =
				anchor.toSim(glm::dvec3(anchor.world.x, worldHeight, anchor.world.z)).y;
		}
	}

	const glm::vec3 corner = anchor.toSim(glm::dvec3(static_cast<double>(cx) * kChunkMetres, anchor.world.y,
		static_cast<double>(cz) * kChunkMetres));
	StaticShapeDescriptor descriptor;
	descriptor.shape = std::move(field);
	descriptor.localToWorld = glm::translate(glm::mat4(1.f), corner);
	descriptor.categories = terrainCategories();
	descriptor.blockingCategories = terrainBlocking();
	descriptor.stableKey = gridBatchKey(cx, cz).value;

	StaticWorldDescription batch;
	batch.shapes.push_back(std::move(descriptor));
	return batch;
}

struct TerrainBatch
{
	uint32_t slot = 0u;
	StaticWorldDescription batch;
};

std::vector<TerrainBatch> terrainOf(const RunSpec& spec)
{
	const WorldAnchor anchor = spec.cornerInWorld ? WorldAnchor{} : WorldAnchor{ spec.anchor };
	const GridSlotAssigner slots{ kGridK, 0u };
	const int32_t centre = static_cast<int32_t>(std::floor(spec.offset / kChunkMetres));
	std::vector<TerrainBatch> batches;
	for (int32_t cz = centre - 1; cz <= centre + 1; ++cz)
	{
		for (int32_t cx = centre - 1; cx <= centre + 1; ++cx)
			batches.push_back(TerrainBatch{ slots.slotOf(cx, cz), heightFieldBatch(anchor, cx, cz) });
	}
	return batches;
}

StreamedStaticConfig streamedConfig()
{
	StreamedStaticConfig streamed;
	streamed.slots = kGridK * kGridK;
	streamed.bodiesPerSlot = kBodiesPerSlot;
	streamed.layerKeys.push_back(StreamedStaticLayerKey{ terrainCategories(), terrainBlocking() });
	return streamed;
}

JoltWorldConfig worldConfigOf(const std::vector<SlotBodyTemplate>& slotTemplate, const StaticWorldDescription& queryable,
	const StaticWorldDescription& physicsOnly, const StaticData& staticData)
{
	JoltWorldConfig config = joltTickWorldHost::stepWorldConfigOf(slotTemplate, queryable, physicsOnly, 1u,
		brawlerStdTraits::worldGravity(staticData.m_movementStaticData.gravity));
	joltTickWorldHost::addStreamedStatics(config, streamedConfig(), queryable.shapes.size() + physicsOnly.shapes.size());
	return config;
}

simulatableBrawler::PlayerInput inputOf(glm::vec3 aim, glm::vec3 move, glm::vec2 stick, bool attack, bool guard)
{
	simulatableBrawler::PlayerInput input = simulatableBrawler::getZeroPlayerInput();
	input.aimDirection = aim;
	input.moveStick = stick;
	input.moveDirectionWorld = move;
	input.attackLeft = attack;
	input.flags = guard ? brawlerMovementSimulation::kInputFlagHoldGuard : uint8_t(0u);
	return input;
}

simulatableBrawler::PlayerInput walking(float x, float z)
{
	return inputOf(glm::vec3(x, 0.f, z), glm::vec3(x, 0.f, z), glm::vec2(x, -z), false, false);
}

constexpr glm::vec3 kIdleAim{ 0.f, 0.f, -1.f };
constexpr glm::vec3 kTowardB{ 1.f, 0.f, -0.f };
constexpr glm::vec3 kTowardA{ -1.f, 0.f, -0.f };
constexpr glm::vec3 kAlong{ 0.f, 0.f, -1.f };
constexpr glm::vec3 kBack{ 0.f, 0.f, 1.f };
constexpr glm::vec3 kStill{ 0.f, 0.f, -0.f };
constexpr glm::vec3 kGuardBlocksRight{ -0.8253356f, 0.f, -0.5646425f };
constexpr glm::vec3 kGuardBlocksLeft{ -0.8253356f, 0.f, 0.5646425f };

simulatableBrawler::PlayerInput inputA(uint32_t tick)
{
	if (tick >= 121u && tick <= 240u)
		return walking(-1.f, 0.f);
	if (tick >= 241u && tick <= 360u)
		return walking(0.f, -1.f);
	if (tick >= 361u && tick <= 480u)
		return walking(1.f, 0.f);
	if (tick >= 481u && tick <= 600u)
		return walking(0.f, 1.f);
	if (tick == kSwingRight || tick == kSwingKnockback)
		return inputOf(kTowardB, kAlong, glm::vec2(1.f, 0.f), true, false);
	if (tick == kSwingLeft)
		return inputOf(kTowardB, kBack, glm::vec2(-1.f, 0.f), true, false);
	if (tick == kSwingAway)
		return inputOf(kTowardA, kStill, glm::vec2(0.f), true, false);
	if (tick >= kWalkToPit)
		return walking(0.f, 1.f);
	if (tick > 600u)
		return inputOf(kTowardB, kStill, glm::vec2(0.f), false, false);
	return inputOf(kIdleAim, kStill, glm::vec2(0.f), false, false);
}

simulatableBrawler::PlayerInput inputB(uint32_t tick)
{
	if (tick >= kSwingRight - 5u && tick <= kSwingLeft - 6u)
		return inputOf(kGuardBlocksRight, kStill, glm::vec2(0.f), false, true);
	if (tick >= kSwingLeft - 5u && tick <= kSwingKnockback - 6u)
		return inputOf(kGuardBlocksLeft, kStill, glm::vec2(0.f), false, true);
	if (tick >= kSwingKnockback - 5u)
		return inputOf(kTowardB, kStill, glm::vec2(0.f), false, false);
	return inputOf(kTowardA, kStill, glm::vec2(0.f), false, false);
}

class Rig
{
public:
	explicit Rig(const RunSpec& spec)
		: m_spec(spec)
		, m_anchor{ spec.anchor }
		, m_slotTemplate(joltTickWorldHost::slotTemplateOf<SimulatableBrawler>())
		, m_world(m_lease.runtime, worldConfigOf(m_slotTemplate, m_queryable, m_physicsOnly, m_staticData), &logRigProblems)
		, m_statics(joltTickWorldHost::buildStatics(m_world, m_queryable, m_physicsOnly, &logRigProblems))
		, m_firstStreamedBody(m_world.reserveStaticBodyIds(streamedConfig().slots * streamedConfig().bodiesPerSlot))
		, m_bodies(m_world)
		, m_query(m_world, &logRigProblems, JoltSpatialQueryConfig{ Traits::kMappedCategories })
		, m_systems(std::piecewise_construct, HitDetection(m_bodies, m_query), brawlerHitRouting::System{},
			  brawlerRingout::ScoreSystem{}, brawlerRingout::RespawnSlotSystem{})
		, m_executor(m_storage, m_staticData, m_bodies, m_query)
	{
		m_query.excludeStaticBodiesFromQueries(m_statics.physicsOnly);
		const uint32_t bodiesPerSlot = streamedConfig().bodiesPerSlot;
		for (const TerrainBatch& terrain : terrainOf(spec))
		{
			const StreamedStaticCreateResult created = joltTickWorldHost::buildStreamedBatch(m_world, &logRigProblems,
				m_firstStreamedBody + terrain.slot * bodiesPerSlot, bodiesPerSlot, terrain.batch);
			OG_CHECK(created.bodiesCreated == 1u, "drift rig: every terrain chunk is one streamed body");
		}
		m_world.physics().SetContactListener(&m_contacts);
		const glm::vec3 spawnA = spawnAt(1.0, 1.0);
		const glm::vec3 spawnB = spawnAt(2.8, 1.0);
		m_staticData.m_ringoutStaticData.spawnPoints[0] = spawnA;
		m_staticData.m_ringoutStaticData.spawnPoints[1] = spawnB;
		add(kIdA, 0u, spawnA);
		add(kIdB, 1u, spawnB);
	}

	glm::dvec3 simOffset() const
	{
		return glm::dvec3(m_spec.offset, 0.0, m_spec.offset) - glm::dvec3(m_spec.anchor.x, 0.0, m_spec.anchor.z);
	}

	TickRecord record(uint32_t tick, const JoltContactStepCounts& contacts) const
	{
		TickRecord out;
		out.tick = tick;
		out.joltHash = m_world.stateHash(tick).value_or(0u);
		out.contactsAdded = contacts.added;
		out.manifolds = contacts.manifolds();
		for (std::size_t index = 0u; index < 2u; ++index)
			out.brawlers[index] = brawlerTick(index == 0u ? kIdA : kIdB);
		return out;
	}

	TickRecord step(uint32_t tick)
	{
		const SimulationTimeStep timeStep(tick, false, StepKind::Normal, kDtSeconds);
		Executor::ResolvedInputsType inputs;
		auto& byId = std::get<std::unordered_map<unsigned int, simulatableBrawler::PlayerInput>>(inputs);
		byId.emplace(kIdA, inputA(tick));
		byId.emplace(kIdB, inputB(tick));
		m_systems.firePreIntegrate(timeStep, m_storage, m_staticData, true);
		noteDetections();
		m_executor.integrateAll(timeStep, inputs);
		m_systems.firePostIntegrate(timeStep, m_storage, m_staticData, true);
		m_world.step(kDtSeconds);
		m_executor.captureBodyStatesAll();
		m_world.saveTick(tick);
		return record(tick, m_contacts.drain());
	}

private:
	glm::vec3 spawnAt(double localX, double localZ) const
	{
		const double worldX = m_spec.offset + localX;
		const double worldZ = m_spec.offset + localZ;
		return m_anchor.toSim(glm::dvec3(worldX, groundAt(worldX, worldZ) + kDropClearance, worldZ));
	}

	void add(unsigned int id, uint32_t slot, const glm::vec3& spawn)
	{
		SimulatableBrawler brawler(m_staticData);
		JoltPhysicsFactory factory(m_bodies, m_slotTemplate, slot, id, JoltPhysicsFactoryOptions{},
			[this](BodyId body, uint32_t shapeIndex, std::optional<BodyId> rootBodyId)
			{
				return m_query.registerShape(body, shapeIndex, rootBodyId);
			});
		const BodyId parentBodyId = factory.parentBodyId();
		brawler.editPhysicsComposite().forEach([&](auto& decl)
		{
			using D = std::decay_t<decltype(decl)>;
			const auto& subStaticData = D::staticDataOf(m_staticData);
			auto created = factory.createPhysicalObject(D::descriptor(), D::name);
			decl.bindings.ownBodyId = created.bodyId;
			decl.bindings.parentBodyId = parentBodyId;
			decl.bindings.attachmentOffset = D::attachmentOffset(subStaticData);
			decl.bindings.shapeIds = std::move(created.shapeIds);
			for (const auto& volume : D::queryVolumes(subStaticData))
				decl.bindings.queryVolumeIds.push_back(m_query.registerVolume(volume, parentBodyId));
		});
		const BodyId capsule = brawler.getPhysicsComposite().get<brawlerMovementSimulation::PhysicsDeclaration>().bindings.ownBodyId;
		OG_CHECK(capsule == parentBodyId, "drift rig: the movement declaration's body is the slot's root capsule");
		brawler.setCharacterBindings({ capsule });
		auto& movement = brawler.editAllState().editState().edit<brawlerMovementSimulation::InitialConditions>();
		movement.teleportPending = 1u;
		movement.teleportPos = spawn;
		brawler.editAllState().editState().edit<brawlerRingout::InitialConditions>().spawnSlot = m_spawnSlots.acquire(id);
		m_storage.add<SimulatableBrawler>(id, std::move(brawler));
		m_systems.notifyCharacterRegistered(id, m_storage, m_staticData, true);
		m_occupancy.occupied.set(slot);
		m_world.applyBodySlotOccupancy(m_occupancy);
	}

	void noteDetections()
	{
		for (const unsigned int id : { kIdA, kIdB })
		{
			const auto& derived = m_storage.get<SimulatableBrawler>(id).getAllState().getDerivedState();
			const auto& radial = derived.get<dAttackRadialSimulation::DerivedState>();
			m_hits[id] += static_cast<uint32_t>(radial.getHitsThisTick().size());
			m_guardBlocks[id] += radial.getGuardBlockedThisTick() ? 1u : 0u;
		}
	}

	BrawlerTick brawlerTick(unsigned int id) const
	{
		const SimulatableBrawler& brawler = m_storage.get<SimulatableBrawler>(id);
		const auto& state = brawler.getAllState().getState();
		const auto& derived = brawler.getAllState().getDerivedState();
		const auto& movement = state.get<brawlerMovementSimulation::State>();
		BrawlerTick out;
		out.position = movement.bodyState.position;
		out.bodyVelocity = movement.bodyState.linearVelocity;
		out.moveVelocity = movement.velocity;
		out.movementFlags = movement.flags;
		out.machineState = static_cast<uint32_t>(state.get<dAttackMachineSimulation::State>().m_currentState);
		const auto& ringout = state.get<brawlerRingout::State>();
		out.ringoutFlags = ringout.flags;
		out.respawnAtTick = ringout.respawnAtTick;
		out.hits = m_hits.count(id) != 0u ? m_hits.at(id) : 0u;
		out.guardBlocks = m_guardBlocks.count(id) != 0u ? m_guardBlocks.at(id) : 0u;
		const auto& inbound = derived.get<brawlerInboundHit::DerivedState>();
		out.inboundHit = inbound.wasHitThisTick ? 1u : 0u;
		out.inboundBlocked = inbound.wasGuardBlockedThisTick ? 1u : 0u;
		ChecksumByteBuffer bytes;
		writeCompositeToSyncedBuffer(state, bytes, 0u);
		out.stateHash = fnv(bytes.data(), bytes.size());
		return out;
	}

	RunSpec m_spec;
	WorldAnchor m_anchor;
	RuntimeLease m_lease;
	JoltWorldAccessScope m_accessScope;
	StaticData m_staticData;
	std::vector<SlotBodyTemplate> m_slotTemplate;
	StaticWorldDescription m_queryable;
	StaticWorldDescription m_physicsOnly;
	JoltContactCounter m_contacts;
	JoltWorld m_world;
	JoltTickStaticBodies m_statics;
	uint32_t m_firstStreamedBody = 0u;
	JoltPhysicsBodyAdapter m_bodies;
	JoltSpatialQueryAdapter m_query;
	Storage m_storage;
	Systems m_systems;
	Executor m_executor;
	BodySlotOccupancy m_occupancy;
	brawlerRingout::SpawnSlotAllocator m_spawnSlots;
	std::unordered_map<unsigned int, uint32_t> m_hits;
	std::unordered_map<unsigned int, uint32_t> m_guardBlocks;
};

RunResult runRig(const RunSpec& spec)
{
	RunResult result;
	result.spec = spec;
	Rig rig(spec);
	result.simOffset = rig.simOffset();
	result.ticks.reserve(kTicks + 1u);
	result.ticks.push_back(rig.record(0u, JoltContactStepCounts{}));
	for (uint32_t tick = 1u; tick <= kTicks; ++tick)
		result.ticks.push_back(rig.step(tick));
	return result;
}

std::optional<std::string> environmentValue(const char* name)
{
#if defined(_MSC_VER)
	char* value = nullptr;
	std::size_t length = 0;
	if (_dupenv_s(&value, &length, name) != 0 || value == nullptr)
		return std::nullopt;
	std::string text(value);
	std::free(value);
	return text;
#else
	const char* value = std::getenv(name);
	return value != nullptr ? std::optional<std::string>(value) : std::nullopt;
#endif
}

bool poisoned(const char* name)
{
	return environmentValue("OGB_DRIFT_POISON").value_or("") == name;
}

std::FILE* openForWriting(const std::string& path)
{
	std::FILE* file = nullptr;
#if defined(_MSC_VER)
	if (fopen_s(&file, path.c_str(), "wb") != 0)
		file = nullptr;
#else
	file = std::fopen(path.c_str(), "wb");
#endif
	return file;
}

bool writeCsv(const std::string& path, const RunResult& run)
{
	std::FILE* const file = openForWriting(path);
	if (file == nullptr)
		return false;
	std::fprintf(file, "# tag=%s anchor=%.17g,%.17g,%.17g offset=%.17g simOffset=%.17g,%.17g,%.17g ticks=%u dt=%.9g\n",
		run.spec.tag.c_str(), run.spec.anchor.x, run.spec.anchor.y, run.spec.anchor.z, run.spec.offset, run.simOffset.x,
		run.simOffset.y, run.simOffset.z, kTicks, static_cast<double>(kDtSeconds));
	std::fprintf(file, "tick,jolt,added,manifolds");
	for (const char* who : { "a", "b" })
		std::fprintf(file, ",%s_px,%s_py,%s_pz,%s_vx,%s_vy,%s_vz,%s_mvx,%s_mvy,%s_mvz,%s_flags,%s_machine,%s_ringout,%s_respawn,"
						   "%s_hits,%s_blocks,%s_inhit,%s_inblocked,%s_hash",
			who, who, who, who, who, who, who, who, who, who, who, who, who, who, who, who, who, who);
	std::fprintf(file, "\n");
	for (const TickRecord& tick : run.ticks)
	{
		std::fprintf(file, "%u,%016llx,%u,%u", tick.tick, static_cast<unsigned long long>(tick.joltHash), tick.contactsAdded,
			tick.manifolds);
		for (const BrawlerTick& b : tick.brawlers)
		{
			std::fprintf(file, ",%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u,%u,%u,%u,%u,%u,%u,%u,%016llx",
				static_cast<double>(b.position.x), static_cast<double>(b.position.y), static_cast<double>(b.position.z),
				static_cast<double>(b.bodyVelocity.x), static_cast<double>(b.bodyVelocity.y), static_cast<double>(b.bodyVelocity.z),
				static_cast<double>(b.moveVelocity.x), static_cast<double>(b.moveVelocity.y), static_cast<double>(b.moveVelocity.z),
				b.movementFlags, b.machineState, b.ringoutFlags, b.respawnAtTick, b.hits, b.guardBlocks, b.inboundHit,
				b.inboundBlocked, static_cast<unsigned long long>(b.stateHash));
		}
		std::fprintf(file, "\n");
	}
	return std::fclose(file) == 0;
}

std::optional<uint32_t> firstDifferingTick(const RunResult& a, const RunResult& b)
{
	for (std::size_t index = 0u; index < a.ticks.size() && index < b.ticks.size(); ++index)
	{
		const TickRecord& x = a.ticks[index];
		const TickRecord& y = b.ticks[index];
		if (x.joltHash != y.joltHash || x.brawlers[0].stateHash != y.brawlers[0].stateHash
			|| x.brawlers[1].stateHash != y.brawlers[1].stateHash)
			return x.tick;
	}
	if (a.ticks.size() != b.ticks.size())
		return static_cast<uint32_t>(std::min(a.ticks.size(), b.ticks.size()));
	return std::nullopt;
}

struct TickHashes
{
	uint64_t jolt = 0u;
	uint64_t stateA = 0u;
	uint64_t stateB = 0u;

	bool operator==(const TickHashes&) const = default;
};

using HashTrace = std::vector<TickHashes>;

HashTrace hashTraceOf(const RunResult& run)
{
	HashTrace trace;
	trace.reserve(run.ticks.size());
	for (const TickRecord& tick : run.ticks)
		trace.push_back(TickHashes{ tick.joltHash, tick.brawlers[0].stateHash, tick.brawlers[1].stateHash });
	return trace;
}

bool writeHashes(const std::string& path, const std::vector<RunResult>& runs)
{
	std::FILE* const file = openForWriting(path);
	if (file == nullptr)
		return false;
	std::fprintf(file, "# brawler drift rig per-tick hashes: ticks=%u dt=%.9g runs=%zu\n", kTicks, static_cast<double>(kDtSeconds),
		runs.size());
	std::fprintf(file, "tag,tick,jolt,a_state,b_state\n");
	for (const RunResult& run : runs)
	{
		for (const TickRecord& tick : run.ticks)
		{
			std::fprintf(file, "%s,%u,%016llx,%016llx,%016llx\n", run.spec.tag.c_str(), tick.tick,
				static_cast<unsigned long long>(tick.joltHash), static_cast<unsigned long long>(tick.brawlers[0].stateHash),
				static_cast<unsigned long long>(tick.brawlers[1].stateHash));
		}
	}
	return std::fclose(file) == 0;
}

std::optional<std::map<std::string, HashTrace>> readHashes(const std::string& path)
{
	std::ifstream file(path);
	if (!file)
		return std::nullopt;
	std::map<std::string, HashTrace> traces;
	std::string line;
	while (std::getline(file, line))
	{
		if (!line.empty() && line.back() == '\r')
			line.pop_back();
		if (line.empty() || line[0] == '#' || line.rfind("tag,", 0) == 0)
			continue;
		std::vector<std::string> fields;
		std::size_t start = 0u;
		for (std::size_t comma = line.find(','); comma != std::string::npos; comma = line.find(',', start))
		{
			fields.push_back(line.substr(start, comma - start));
			start = comma + 1u;
		}
		fields.push_back(line.substr(start));
		if (fields.size() != 5u)
			return std::nullopt;
		HashTrace& trace = traces[fields[0]];
		if (std::stoul(fields[1]) != trace.size())
			return std::nullopt;
		trace.push_back(TickHashes{ std::stoull(fields[2], nullptr, 16), std::stoull(fields[3], nullptr, 16),
			std::stoull(fields[4], nullptr, 16) });
	}
	return traces;
}

struct TraceDifference
{
	uint32_t tick = 0u;
	std::string what;
};

std::optional<TraceDifference> firstDifference(const HashTrace& reference, const HashTrace& candidate)
{
	for (std::size_t index = 0u; index < reference.size() && index < candidate.size(); ++index)
	{
		const TickHashes& x = reference[index];
		const TickHashes& y = candidate[index];
		if (x == y)
			continue;
		std::string what;
		for (const auto& [name, differs] : { std::pair{ "jolt", x.jolt != y.jolt }, std::pair{ "a_state", x.stateA != y.stateA },
				 std::pair{ "b_state", x.stateB != y.stateB } })
		{
			if (differs)
				what += what.empty() ? name : std::string("+") + name;
		}
		return TraceDifference{ static_cast<uint32_t>(index), what };
	}
	if (reference.size() != candidate.size())
		return TraceDifference{ static_cast<uint32_t>(std::min(reference.size(), candidate.size())), "length" };
	return std::nullopt;
}

} // namespace

TEST_CASE("BrawlerDriftRig: a brawler anchored at the test anchor steps bit-identically to one anchored at the origin",
	"[.][brawler_drift]")
{
	const RunResult origin = runRig(RunSpec{ "anchored_0", glm::dvec3(0.0), 0.0 });
	const RunResult anchored = runRig(RunSpec{ "anchored_29952", glm::dvec3(kTestAnchor, 0.0, kTestAnchor), kTestAnchor,
		poisoned("corner_world") });

	REQUIRE(origin.ticks.size() == kTicks + 1u);
	REQUIRE(anchored.ticks.size() == kTicks + 1u);
	REQUIRE(anchored.simOffset == glm::dvec3(0.0));
	REQUIRE(origin.ticks.back().joltHash != 0u);

	const TickRecord& last = origin.ticks.back();
	INFO("origin run, tick 1200: A at (" << last.brawlers[0].position.x << ", " << last.brawlers[0].position.y << ", "
		 << last.brawlers[0].position.z << "), A hits " << last.brawlers[0].hits << ", B blocks " << last.brawlers[1].guardBlocks
		 << ", A ringout flags " << last.brawlers[0].ringoutFlags);
	CHECK(last.brawlers[0].hits >= 1u);
	CHECK(last.brawlers[0].ringoutFlags + last.brawlers[0].respawnAtTick != 0u);

	const std::optional<uint32_t> differing = firstDifferingTick(origin, anchored);
	INFO("test anchor: first tick whose state or Jolt hash differs: "
		 << (differing.has_value() ? std::to_string(*differing) : std::string("none")));
	CHECK_FALSE(differing.has_value());

	const RunResult aligned = runRig(RunSpec{ "anchored_29184", glm::dvec3(kSlotAlignedAnchor, 0.0, kSlotAlignedAnchor),
		kSlotAlignedAnchor });
	const std::optional<uint32_t> alignedDiffering = firstDifferingTick(origin, aligned);
	INFO("slot-aligned anchor: first tick whose state or Jolt hash differs: "
		 << (alignedDiffering.has_value() ? std::to_string(*alignedDiffering) : std::string("none")));
	CHECK_FALSE(alignedDiffering.has_value());
}

TEST_CASE("BrawlerDriftRig: the sweep writes one trace per run", "[.][brawler_drift_sweep]")
{
	const std::optional<std::string> out = environmentValue("OGB_DRIFT_OUT");
	REQUIRE(out.has_value());
	std::vector<RunSpec> runs{
		RunSpec{ "anchored_0", glm::dvec3(0.0), 0.0 },
		RunSpec{ "anchored_29952", glm::dvec3(kTestAnchor, 0.0, kTestAnchor), kTestAnchor },
	};
	for (const double offset : { 0.0, 384.0, 960.0, 1920.0, 3840.0, 4992.0, 7872.0, 9984.0, 14976.0, 16128.0, 24960.0, 29952.0,
			 32064.0, 34944.0, 49920.0 })
	{
		REQUIRE(std::fmod(offset, kTileMetres) == 0.0);
		runs.push_back(RunSpec{ "unanchored_" + std::to_string(static_cast<long long>(offset)), glm::dvec3(0.0), offset });
		if (offset != 0.0 && offset != kTestAnchor)
			runs.push_back(RunSpec{ "anchored_" + std::to_string(static_cast<long long>(offset)), glm::dvec3(offset, 0.0, offset),
				offset });
	}
	runs.push_back(RunSpec{ "anchored_29184", glm::dvec3(kSlotAlignedAnchor, 0.0, kSlotAlignedAnchor), kSlotAlignedAnchor });
	for (const RunSpec& spec : runs)
	{
		const RunResult run = runRig(spec);
		const std::string path = *out + "/" + spec.tag + ".csv";
		INFO(path);
		REQUIRE(writeCsv(path, run));
		std::printf("[DriftRig.Run] tag=%s ticks=%zu lastJolt=%016llx\n", spec.tag.c_str(), run.ticks.size(),
			static_cast<unsigned long long>(run.ticks.back().joltHash));
	}
}

TEST_CASE("BrawlerDriftRig: the per-tick hashes of the origin and the test anchor are written and match a reference",
	"[.][brawler_drift_hashes]")
{
	const std::vector<RunResult> runs{
		runRig(RunSpec{ "anchored_0", glm::dvec3(0.0), 0.0 }),
		runRig(RunSpec{ "anchored_29952", glm::dvec3(kTestAnchor, 0.0, kTestAnchor), kTestAnchor }),
	};
	for (const RunResult& run : runs)
	{
		REQUIRE(run.ticks.size() == kTicks + 1u);
		std::printf("[DriftRig.Hashes] tag=%s ticks=%zu lastJolt=%016llx lastA=%016llx lastB=%016llx\n", run.spec.tag.c_str(),
			run.ticks.size(), static_cast<unsigned long long>(run.ticks.back().joltHash),
			static_cast<unsigned long long>(run.ticks.back().brawlers[0].stateHash),
			static_cast<unsigned long long>(run.ticks.back().brawlers[1].stateHash));
	}
	REQUIRE(runs[0].ticks.back().joltHash != 0u);

	const std::optional<TraceDifference> anchors = firstDifference(hashTraceOf(runs[0]), hashTraceOf(runs[1]));
	INFO("anchored_29952 against anchored_0: first differing tick "
		 << (anchors.has_value() ? std::to_string(anchors->tick) + " (" + anchors->what + ")" : std::string("none")));
	CHECK_FALSE(anchors.has_value());

	if (const std::optional<std::string> out = environmentValue("OGB_DRIFT_HASHES"))
	{
		INFO(*out);
		REQUIRE(writeHashes(*out, runs));
		std::printf("[DriftRig.Hashes] wrote %s\n", out->c_str());
	}

	if (const std::optional<std::string> referencePath = environmentValue("OGB_DRIFT_REFERENCE"))
	{
		INFO("reference " << *referencePath);
		const std::optional<std::map<std::string, HashTrace>> reference = readHashes(*referencePath);
		REQUIRE(reference.has_value());
		for (const RunResult& run : runs)
		{
			const auto found = reference->find(run.spec.tag);
			REQUIRE(found != reference->end());
			const std::optional<TraceDifference> difference = firstDifference(found->second, hashTraceOf(run));
			const std::string verdict = difference.has_value()
				? "first differing tick " + std::to_string(difference->tick) + " (" + difference->what + ")"
				: std::string("none differ");
			std::printf("[DriftRig.Compare] tag=%s reference ticks=%zu candidate ticks=%zu: %s\n", run.spec.tag.c_str(),
				found->second.size(), run.ticks.size(), verdict.c_str());
			INFO(run.spec.tag << ": " << verdict);
			CHECK_FALSE(difference.has_value());
		}
	}
}

#endif
