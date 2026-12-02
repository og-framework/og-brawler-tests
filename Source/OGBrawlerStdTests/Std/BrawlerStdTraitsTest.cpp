// SPDX-License-Identifier: BUSL-1.1
#if WITH_LOW_LEVEL_TESTS

#include "OGBrawler/BrawlerStdTraits.h"

#include "catch_amalgamated.hpp"

#include "OGBrawler/BrawlerComposition.h"
#include "OGBrawler/BrawlerRoster.h"
#include "OGBrawler/BrawlerStdGame.h"
#include "OGBrawler/CollisionCategoryConstants.h"
#include "OGBrawler/SimulatableBrawler.h"
#include "OGNet/Endpoint/EndpointConfig.h"
#include "OGSimHostStd/StdSessionHost.h"
#include "OGSimHostStd/StdSessionLink.h"
#include "OGSimSession/SessionEngine.h"
#include "OGSimulation/SimulationNetSync.h"
#include "OGSimulation/StaticGeometry.h"
#include "OGSimulationJolt/StdJoltEngineTraits.h"
#include "VirtualNetwork.h"
#include "glm/gtc/matrix_transform.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

CATCH_REGISTER_TAG_ALIAS("[@og]", "[BrawlerStdTraits]")

template <>
struct SimulatableOwnerTraits<SimulatableBrawler>
{
	using PredictionOwnerType = ogsimhoststd::Channel<SimulatableBrawler>;
	using AuthorityOwnerType  = ogsimhoststd::Channel<SimulatableBrawler>;
};

namespace brawlerStdTraitsTest
{
using EngineTraits = StdJoltEngineTraits<ogsimhoststd::Engine, &ogsimhoststd::logLine>;
using Traits       = BrawlerStdTraits<EngineTraits>;

struct NetConfig
{
	static constexpr int tickFrequencyHz = 60;
};

struct GameTraits : Traits
{
	using Game      = BrawlerStdGame<EngineTraits>;
	using NetConfig = brawlerStdTraitsTest::NetConfig;
};

using Peer   = ogsimhoststd::StdSessionHost<GameTraits>;
using Entity = Peer::Entity;

static_assert(std::is_same_v<Traits::Composition, BrawlerComposition<EngineTraits>>,
	"BrawlerStdTraits names task 1's composition over the engine traits it is given");
static_assert(std::is_same_v<Traits::WorldConfig, JoltTickWorldHostConfig>,
	"BrawlerStdTraits builds og-simulation-jolt's world host config when it is given StdJoltEngineTraits");
static_assert(Traits::kParkSnap == 500.f, "Unreal's BrawlerJoltBindingUImpl::kParkSnap is -0.5 * kParkHeight = 500");
static_assert(Traits::kMappedCategories == 0x3Fu, "the six categories of Unreal's Jolt binding table");

constexpr std::uint8_t  kServerHostIndex = 1u;
constexpr std::uint8_t  kClientHostIndex = 10u;
constexpr std::uint16_t kServerPort      = 7777u;
constexpr double        kFrameSeconds    = 0.01;
constexpr double        kGiveUpSeconds   = 20.0;
constexpr double        kWarmupSeconds   = 2.0;
constexpr std::uint32_t kFramesAfterRegistration = 150u;

class MapConfig
{
public:
	std::optional<int32_t> readInt(const char* key) const
	{
		const auto found = m_values.find(key);
		return found != m_values.end() ? std::optional<int32_t>(std::stoi(found->second)) : std::nullopt;
	}

	std::optional<double> readDouble(const char* key) const
	{
		const auto found = m_values.find(key);
		return found != m_values.end() ? std::optional<double>(std::stod(found->second)) : std::nullopt;
	}

	std::optional<std::string> readString(const char* key) const
	{
		const auto found = m_values.find(key);
		return found != m_values.end() ? std::optional<std::string>(found->second) : std::nullopt;
	}

private:
	std::map<std::string, std::string> m_values{ { "RelayDelayFloorTicks", "6" }, { "ResimTriggerPolicy", "OnDisagreement" },
		{ "RedundancyFrames", "3" }, { "RelayResendEntries", "2" }, { "ClockDilation", "On" }, { "ClockDilationSetpoint", "Common" } };
};

static_assert(ogsession::ConfigSource<MapConfig>);

inline ognet::EndpointConfig endpointConfig(ognet::Role role)
{
	ognet::EndpointConfig config;
	config.role = role;
	if (role == ognet::Role::Server)
		config.bind.port = kServerPort;
	config.buildIdentity.fill(0x4Bu);
	return config;
}

inline StaticWorldDescription floorWorld()
{
	StaticShapeDescriptor floor;
	floor.shape = StaticBox{ glm::vec3(15.f, 0.5f, 15.f) };
	floor.localToWorld = glm::translate(glm::mat4(1.f), simFrame::withHeight(glm::vec3(0.f), -0.5f));
	floor.categories = CollisionCategories::single(collisionCategory::world);
	floor.blockingCategories = CollisionCategories{ Traits::kMappedCategories };
	floor.stableKey = 1u;
	StaticWorldDescription description;
	description.shapes.push_back(floor);
	return description;
}

inline const Traits::StaticData& prototypeStaticData()
{
	static const Traits::StaticData staticData = Traits::makeStaticData();
	return staticData;
}

inline SimulatableBrawler prototypeOf(std::uint32_t)
{
	return Traits::makeSimulatable(prototypeStaticData());
}

class PeerLog
{
public:
	ogsimhoststd::PeerContext context{ [this](const char* line) { add(line); } };

	void add(const char* line)
	{
		const std::lock_guard<std::mutex> lock(m_mutex);
		m_lines.emplace_back(line);
	}

	std::vector<std::string> lines() const
	{
		const std::lock_guard<std::mutex> lock(m_mutex);
		return m_lines;
	}

private:
	mutable std::mutex       m_mutex;
	std::vector<std::string> m_lines;
};

struct Sample
{
	std::uint32_t tick = 0u;
	bool          applied = false;
	glm::vec3     position{ 0.f };
};

struct PeerResult
{
	std::uint32_t       ownId = 0u;
	bool                registered = false;
	std::uint32_t       refusals = 0u;
	std::vector<Sample> samples;
};

inline Sample sampleOf(Peer& peer, std::uint32_t simId)
{
	Sample sample;
	if (const auto* const snapshot = peer.runtime().getDisplaySnapshot())
		sample.tick = snapshot->clock.predictionTick;
	const std::map<std::uint32_t, ogsimhoststd::Pose> poses = peer.renderSink().poses();
	const auto pose = poses.find(simId);
	if (pose != poses.end())
	{
		sample.applied = pose->second.applied;
		sample.position = pose->second.position;
	}
	return sample;
}

template <typename DoneF>
bool frameUntil(Peer& peer, DoneF&& done)
{
	const double giveUp = ogsimhoststd::monotonicSeconds() + kGiveUpSeconds;
	double last = ogsimhoststd::monotonicSeconds();
	while (!done())
	{
		if (ogsimhoststd::monotonicSeconds() > giveUp)
			return false;
		std::this_thread::sleep_for(std::chrono::duration<double>(kFrameSeconds));
		const double now = ogsimhoststd::monotonicSeconds();
		peer.frame(now - last);
		last = now;
	}
	return true;
}

struct Run
{
	ognet::test::VirtualNetwork network{ ognet::test::NetworkMode::Steady };
	PeerLog                     authorityLog;
	PeerLog                     clientLog;
	PeerResult                  authority;
	PeerResult                  client;
	std::atomic<bool>           authorityUp{ false };
	std::atomic<bool>           clientDone{ false };
	bool                        authorityFramed = false;
	bool                        clientFramed = false;
};

constexpr std::uint32_t kStandingSamples = 30u;
constexpr float         kStandingMinY    = 1.0f;
constexpr float         kStandingMaxY    = 1.12f;

struct Standing
{
	std::uint32_t samples = 0u;
	float         minY = 0.f;
	float         maxY = 0.f;
};

inline Standing standingOf(const std::vector<Sample>& samples)
{
	Standing standing;
	if (samples.size() < kStandingSamples)
		return standing;
	standing.minY = samples.back().position.y;
	standing.maxY = samples.back().position.y;
	for (std::size_t index = samples.size() - kStandingSamples; index < samples.size(); ++index)
	{
		if (!samples[index].applied)
			continue;
		++standing.samples;
		standing.minY = std::min(standing.minY, samples[index].position.y);
		standing.maxY = std::max(standing.maxY, samples[index].position.y);
	}
	return standing;
}

struct LogCounts
{
	std::uint32_t registered = 0u;
	std::uint32_t stepsAfterRegistration = 0u;
	std::uint32_t brawlerLines = 0u;
	std::uint32_t backendLines = 0u;
	std::uint32_t queryErrors = 0u;
};

inline LogCounts countLines(const std::vector<std::string>& lines, const std::string& registeredLine)
{
	const std::string backendLine = "[SimHost.Backend] backend=jolt fingerprint=" + std::string(Traits::backendFingerprint());
	LogCounts counts;
	for (const std::string& line : lines)
	{
		counts.registered += line.find(registeredLine) != std::string::npos ? 1u : 0u;
		counts.stepsAfterRegistration += counts.registered > 0u && line.find("[AuthoritySimulation] tick=") != std::string::npos ? 1u : 0u;
		counts.brawlerLines += line.find("[Machine.integrate] id=1 ") != std::string::npos ? 1u : 0u;
		counts.backendLines += line.find(backendLine) != std::string::npos ? 1u : 0u;
		counts.queryErrors += line.find("[SpatialQuery.") != std::string::npos ? 1u : 0u;
	}
	return counts;
}

inline void runAuthority(Run& run)
{
	const ogsimhoststd::PeerScope scope(run.authorityLog.context);
	Peer peer(run.network.addHost(kServerHostIndex), endpointConfig(ognet::Role::Server));
	if (!peer.open(std::nullopt))
		return;
	peer.startSession(MapConfig{}, floorWorld());
	run.authorityUp.store(true);
	run.authorityFramed = frameUntil(peer, [&]
	{
		peer.admitConnections([](const ogsimhoststd::ConnectionChange&) {});
		run.authority.registered = run.authority.registered || peer.registered(1u);
		if (peer.registered(1u))
			run.authority.samples.push_back(sampleOf(peer, 1u));
		return run.clientDone.load();
	});
	run.authority.refusals = peer.refusals();
	peer.close();
	peer.stopSession();
}

inline void runClient(Run& run)
{
	const ogsimhoststd::PeerScope scope(run.clientLog.context);
	Peer peer(run.network.addHost(kClientHostIndex), endpointConfig(ognet::Role::Client));
	if (!peer.open(ognet::test::virtualHostAddress(kServerHostIndex, kServerPort)))
		return;
	const auto ownEntry = [&]() -> const ogsimnet::RosterEntry*
	{
		for (const ogsimnet::RosterEntry& entry : peer.lanes().client()->roster().entries())
		{
			if (entry.isLocal())
				return &entry;
		}
		return nullptr;
	};
	if (frameUntil(peer, [&] { return ownEntry() != nullptr && peer.lanes().client()->heldClockSample().has_value(); }))
	{
		run.client.ownId = ownEntry()->simId;
		peer.startSession(MapConfig{}, floorWorld());
		peer.addEntity(Entity{ run.client.ownId, kInvalidSimConnection, true, prototypeOf(run.client.ownId),
			peer.mailboxProvider(run.client.ownId) });
		std::uint32_t framesRegistered = 0u;
		run.clientFramed = frameUntil(peer, [&]
		{
			if (peer.registered(run.client.ownId))
			{
				run.client.registered = true;
				run.client.samples.push_back(sampleOf(peer, run.client.ownId));
				++framesRegistered;
			}
			return framesRegistered >= kFramesAfterRegistration;
		});
	}
	run.client.refusals = peer.refusals();
	run.clientDone.store(true);
	peer.close();
	peer.stopSession();
}
} // namespace brawlerStdTraitsTest

TEST_CASE("BrawlerStdTraits.AnAuthorityAndAClientStepAndRegisterABrawlerOverStdJoltWithoutUnreal", "[BrawlerStdTraits]")
{
	using namespace brawlerStdTraitsTest;

	const Traits::StaticData staticData = Traits::makeStaticData();
	const JoltTickWorldHostConfig config = Traits::worldConfig(true, staticData);
	CHECK(config.isAuthority);
	CHECK_FALSE(config.runInline);
	CHECK_FALSE(config.contactCounts);
	CHECK(config.mappedCategories == 0x3Fu);
	CHECK(config.log == &EngineTraits::logEngineMessage);
	CHECK(std::bit_cast<std::uint32_t>(config.gravity.x) == 0u);
	CHECK(config.gravity.y == -9.8f);
	CHECK(std::bit_cast<std::uint32_t>(config.gravity.z) == 0u);
	CHECK_FALSE(Traits::worldConfig(false, staticData).isAuthority);
	CHECK(std::string(Traits::backendToken()) == std::string(EngineTraits::kName) + ":" + std::string(Traits::backendFingerprint()));

	Run run;
	std::thread authority([&] { runAuthority(run); });
	const double giveUp = ogsimhoststd::monotonicSeconds() + kGiveUpSeconds;
	while (!run.authorityUp.load() && ogsimhoststd::monotonicSeconds() < giveUp)
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	std::this_thread::sleep_for(std::chrono::duration<double>(kWarmupSeconds));
	std::thread client([&] { runClient(run); });
	client.join();
	authority.join();

	const std::vector<std::string> authorityLines = run.authorityLog.lines();
	const std::vector<std::string> clientLines = run.clientLog.lines();
	const LogCounts authorityCounts = countLines(authorityLines, "tryRegister: registered simulatable id=1 isAuthority=1");
	const LogCounts clientCounts = countLines(clientLines, "tryRegister: registered simulatable id=1 isAuthority=0");
	const Standing authorityStanding = standingOf(run.authority.samples);
	const Standing clientStanding = standingOf(run.client.samples);
	const std::uint32_t clientTicks = run.client.samples.empty() ? 0u
		: run.client.samples.back().tick - run.client.samples.front().tick;
	INFO("authority: " << authorityLines.size() << " log lines, registered=" << authorityCounts.registered << ", steps after it="
		<< authorityCounts.stepsAfterRegistration << ", brawler log lines=" << authorityCounts.brawlerLines << ", backend lines="
		<< authorityCounts.backendLines << ", query errors=" << authorityCounts.queryErrors << ", pose y " << authorityStanding.minY
		<< ".." << authorityStanding.maxY << " over " << authorityStanding.samples << " samples");
	INFO("client: " << clientLines.size() << " log lines, own id " << run.client.ownId << ", registered=" << clientCounts.registered
		<< ", predicted ticks " << clientTicks << ", query errors=" << clientCounts.queryErrors << ", pose y " << clientStanding.minY
		<< ".." << clientStanding.maxY << " over " << clientStanding.samples << " samples");

	CHECK(run.authorityFramed);
	CHECK(run.clientFramed);
	CHECK(run.client.ownId == 1u);
	CHECK(run.client.registered);
	CHECK(run.authority.registered);
	CHECK(run.authority.refusals + run.client.refusals == 0u);
	CHECK(authorityCounts.registered == 1u);
	CHECK(clientCounts.registered == 1u);
	CHECK(authorityCounts.stepsAfterRegistration >= kFramesAfterRegistration / 2u);
	CHECK(clientTicks >= kFramesAfterRegistration / 2u);
	CHECK(authorityCounts.brawlerLines > 0u);
	CHECK(authorityCounts.backendLines == 1u);
	CHECK(authorityCounts.queryErrors + clientCounts.queryErrors == 0u);
	CHECK(authorityStanding.samples == kStandingSamples);
	CHECK(authorityStanding.minY >= kStandingMinY);
	CHECK(authorityStanding.maxY <= kStandingMaxY);
	CHECK(clientStanding.samples == kStandingSamples);
	CHECK(clientStanding.minY >= kStandingMinY);
	CHECK(clientStanding.maxY <= kStandingMaxY);
}

namespace brawlerStdGameTest
{
using StdGame    = BrawlerStdGame<brawlerStdTraitsTest::EngineTraits>;
using StaticData = StdGame::StaticData;
using brawlerRingout::SpawnSlotAllocator;

class LogCapture
{
public:
	LogCapture()
		: m_previous(ogblog::g_sink)
	{
		ogblog::setGlobal([this](const char* line) { m_lines.emplace_back(line); });
	}

	~LogCapture() { ogblog::setGlobal(m_previous); }

	LogCapture(const LogCapture&) = delete;
	LogCapture& operator=(const LogCapture&) = delete;

	std::uint32_t count(const std::string& text) const
	{
		std::uint32_t found = 0u;
		for (const std::string& line : m_lines)
			found += line.find(text) != std::string::npos ? 1u : 0u;
		return found;
	}

	std::uint32_t exact(const std::string& text) const
	{
		std::uint32_t found = 0u;
		for (const std::string& line : m_lines)
			found += line == text ? 1u : 0u;
		return found;
	}

private:
	std::function<void(const char*)> m_previous;
	std::vector<std::string>         m_lines;
};

inline std::unique_ptr<SimulatableBrawler> brawlerWithBody(std::uint32_t bodyId)
{
	auto brawler = std::make_unique<SimulatableBrawler>(brawlerStdTraitsTest::prototypeStaticData());
	PhysicsRuntimeBindings& bindings =
		brawler->editPhysicsComposite().edit<brawlerMovementSimulation::PhysicsDeclaration>().bindings;
	bindings.ownBodyId    = BodyId{ bodyId };
	bindings.parentBodyId = BodyId{ bodyId };
	return brawler;
}

inline const brawlerMovementSimulation::InitialConditions& movementIC(const SimulatableBrawler& brawler)
{
	return brawler.getAllState().getState().get<brawlerMovementSimulation::InitialConditions>();
}

inline std::uint32_t spawnSlotIC(const SimulatableBrawler& brawler)
{
	return brawler.getAllState().getState().get<brawlerRingout::InitialConditions>().spawnSlot;
}

inline bool bitEqual(const glm::vec3& a, const glm::vec3& b)
{
	return std::bit_cast<std::uint32_t>(a.x) == std::bit_cast<std::uint32_t>(b.x)
		&& std::bit_cast<std::uint32_t>(a.y) == std::bit_cast<std::uint32_t>(b.y)
		&& std::bit_cast<std::uint32_t>(a.z) == std::bit_cast<std::uint32_t>(b.z);
}

inline bool bitEqual(const std::optional<glm::vec3>& a, const glm::vec3& b)
{
	return a.has_value() && bitEqual(*a, b);
}

inline SimulatableBrawler::StateType authorityStateAt(const glm::vec3& position, const std::optional<glm::vec3>& pendingTeleport)
{
	SimulatableBrawler::StateType state = brawlerStdTraitsTest::prototypeOf(0u).getAllState().getState();
	state.edit<brawlerMovementSimulation::State>().bodyState.position = position;
	brawlerMovementSimulation::InitialConditions& ic = state.edit<brawlerMovementSimulation::InitialConditions>();
	ic.teleportPending = pendingTeleport.has_value() ? 1u : 0u;
	ic.teleportPos     = pendingTeleport.value_or(glm::vec3(0.f));
	return state;
}

inline std::vector<brawlerRingout::LevelSpawnPoint> threePlacements()
{
	return {
		brawlerRingout::LevelSpawnPoint{ "b", glm::vec3(1.f, 2.f, 1.f) },
		brawlerRingout::LevelSpawnPoint{ "a", glm::vec3(2.f, 2.f, 2.f) },
		brawlerRingout::LevelSpawnPoint{ "low", glm::vec3(0.f, -4.5f, 0.f) },
	};
}
} // namespace brawlerStdGameTest

TEST_CASE("BrawlerStdGame.TheConfigsKillPlaneIsWrittenBeforeTheSeedReadsIt", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	const std::vector<brawlerRingout::LevelSpawnPoint> placement{ { "p", glm::vec3(0.f, -2.5f, 0.f) } };
	const brawlerRingout::StaticData authored;

	{
		LogCapture log;
		StdGame game(BrawlerStdGameConfig{ placement, -3.f });
		StaticData staticData;
		game.beforeWorldBuild(true, false, staticData);
		game.afterSessionConfigured(true);
		CHECK(staticData.m_ringoutStaticData.killPlaneHeight == -3.f);
		CHECK(bitEqual(staticData.m_ringoutStaticData.spawnPoints[0], authored.spawnPoints[0]));
		CHECK(log.count("REJECTED p at ") == 1u);
		CHECK(log.count("1 placement(s) given, 1 rejected, 0 slot(s) filled, 8 left authored") == 1u);
	}
	{
		LogCapture log;
		StdGame game(BrawlerStdGameConfig{ placement, std::nullopt });
		StaticData staticData;
		game.beforeWorldBuild(true, false, staticData);
		game.afterSessionConfigured(true);
		CHECK(staticData.m_ringoutStaticData.killPlaneHeight == authored.killPlaneHeight);
		CHECK(authored.killPlaneHeight == -5.f);
		CHECK(bitEqual(staticData.m_ringoutStaticData.spawnPoints[0], glm::vec3(0.f, -2.5f, 0.f)));
		CHECK(log.count("REJECTED") == 0u);
		CHECK(log.count("1 placement(s) given, 0 rejected, 1 slot(s) filled, 7 left authored") == 1u);
	}
}

TEST_CASE("BrawlerStdGame.TheAuthoritysBodiesCreatedStampsTakesASlotAndTeleportsToItsPoint", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	LogCapture log;
	StdGame game;
	StaticData staticData;
	game.beforeWorldBuild(true, false, staticData);
	const std::unique_ptr<SimulatableBrawler> first = brawlerWithBody(11u);
	const std::unique_ptr<SimulatableBrawler> second = brawlerWithBody(12u);

	game.afterBodiesCreated(*first, 1u, true);
	game.afterBodiesCreated(*second, 2u, true);

	const std::array<glm::vec3, brawlerRingout::kMaxSpawnPoints>& points = staticData.m_ringoutStaticData.spawnPoints;
	CHECK(game.roster().spawnSlotOf(1u) == 0u);
	CHECK(game.roster().spawnSlotOf(2u) == 1u);
	CHECK(spawnSlotIC(*first) == 0u);
	CHECK(spawnSlotIC(*second) == 1u);
	CHECK(first->getCharacterBindings().capsuleBodyId.value == 11u);
	CHECK(second->getCharacterBindings().capsuleBodyId.value == 12u);
	CHECK(movementIC(*first).teleportPending == 1u);
	CHECK(movementIC(*second).teleportPending == 1u);
	CHECK_FALSE(bitEqual(points[0], points[1]));
	CHECK(bitEqual(movementIC(*first).teleportPos, points[0]));
	CHECK(bitEqual(movementIC(*second).teleportPos, points[1]));
	CHECK(bitEqual(game.spawnPositionOf(1u), points[0]));
	CHECK(bitEqual(game.spawnPositionOf(2u), points[1]));
	CHECK(log.exact("tryRegister: ring-out spawnSlot=0 assigned to id=1") == 1u);
	CHECK(log.exact("tryRegister: ring-out spawnSlot=1 assigned to id=2") == 1u);
	CHECK(log.count("[Ringout.spawnSlot]") == 0u);
}

TEST_CASE("BrawlerStdGame.AClientsBodiesCreatedStampsTheBindingsOnly", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	LogCapture log;
	StdGame game;
	StaticData staticData;
	game.beforeWorldBuild(false, false, staticData);
	const std::unique_ptr<SimulatableBrawler> brawler = brawlerWithBody(7u);

	game.afterBodiesCreated(*brawler, 1u, false);

	CHECK(brawler->getCharacterBindings().capsuleBodyId.value == 7u);
	CHECK(movementIC(*brawler).teleportPending == 0u);
	CHECK(spawnSlotIC(*brawler) == 0u);
	CHECK(game.roster().spawnSlotOf(1u) == SpawnSlotAllocator::kNoFreeSlot);
	CHECK_FALSE(game.spawnPositionOf(1u).has_value());
	CHECK(log.count("tryRegister:") == 0u);
}

TEST_CASE("BrawlerStdGame.AClientStartsFromTheAuthoritysPosition", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	LogCapture log;
	StdGame game;
	StaticData staticData;
	game.beforeWorldBuild(false, false, staticData);
	const std::unique_ptr<SimulatableBrawler> brawler = brawlerWithBody(7u);
	game.afterBodiesCreated(*brawler, 3u, false);
	REQUIRE(movementIC(*brawler).teleportPending == 0u);
	REQUIRE_FALSE(game.spawnPositionOf(3u).has_value());

	const glm::vec3 p(4.25f, 1.0625f, -7.5f);
	const SimulatableBrawler::StateType authority = authorityStateAt(p, std::nullopt);
	CHECK(bitEqual(StdGame::authorityStartOf(authority), p));
	game.startFromAuthority(*brawler, 3u, authority, 412u);

	CHECK(movementIC(*brawler).teleportPending == 1u);
	CHECK(bitEqual(movementIC(*brawler).teleportPos, p));
	CHECK(bitEqual(game.spawnPositionOf(3u), p));
	CHECK(game.roster().spawnSlotOf(3u) == SpawnSlotAllocator::kNoFreeSlot);
	CHECK(log.exact("[Brawler.ClientStart] id=3 authorityTick=412 to=(4.2500, 1.0625, -7.5000)") == 1u);

	game.onUnregistered(3u);
	CHECK_FALSE(game.spawnPositionOf(3u).has_value());
}

TEST_CASE("BrawlerStdGame.AClientStartsAtTheAuthoritysPendingTeleportTarget", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	LogCapture log;
	StdGame game;
	StaticData staticData;
	game.beforeWorldBuild(false, false, staticData);
	const std::unique_ptr<SimulatableBrawler> brawler = brawlerWithBody(7u);
	game.afterBodiesCreated(*brawler, 4u, false);

	const glm::vec3 p(4.25f, 1.0625f, -7.5f);
	const glm::vec3 q(-3.f, 2.f, 3.f);
	const SimulatableBrawler::StateType authority = authorityStateAt(p, q);
	CHECK(bitEqual(StdGame::authorityStartOf(authority), q));
	game.startFromAuthority(*brawler, 4u, authority, 9u);

	CHECK(movementIC(*brawler).teleportPending == 1u);
	CHECK(bitEqual(movementIC(*brawler).teleportPos, q));
	CHECK_FALSE(bitEqual(movementIC(*brawler).teleportPos, p));
	CHECK(bitEqual(game.spawnPositionOf(4u), q));
	CHECK(log.exact("[Brawler.ClientStart] id=4 authorityTick=9 to=(-3.0000, 2.0000, 3.0000)") == 1u);
}

TEST_CASE("BrawlerStdGame.TheNinthAuthorityBrawlerHoldsNoSlotAndGetsNoTeleport", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	LogCapture log;
	StdGame game;
	StaticData staticData;
	game.beforeWorldBuild(true, false, staticData);
	std::vector<std::unique_ptr<SimulatableBrawler>> brawlers;
	for (std::uint32_t id = 1u; id <= 9u; ++id)
	{
		brawlers.push_back(brawlerWithBody(id));
		game.afterBodiesCreated(*brawlers.back(), id, true);
	}

	const SimulatableBrawler& ninth = *brawlers[8];
	CHECK(spawnSlotIC(ninth) == 8u);
	CHECK(game.roster().spawnSlotOf(9u) == SpawnSlotAllocator::kNoFreeSlot);
	CHECK(movementIC(ninth).teleportPending == 0u);
	CHECK_FALSE(game.spawnPositionOf(9u).has_value());
	CHECK(movementIC(*brawlers[7]).teleportPending == 1u);
	CHECK(log.exact("tryRegister: ring-out spawnSlot=8 assigned to id=9") == 1u);
	CHECK(log.exact("[Warning][Ringout.spawnSlot] id=9 holds no spawn slot (8)") == 1u);
	CHECK(log.count("[Ringout.spawnSlot]") == 1u);
}

TEST_CASE("BrawlerStdGame.ANoSlotBrawlerWithAPlacementStillTeleportsToIt", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	LogCapture log;
	StdGame game;
	StaticData staticData;
	game.beforeWorldBuild(true, false, staticData);
	const glm::vec3 q(7.25f, 3.5f, -11.75f);
	std::vector<std::unique_ptr<SimulatableBrawler>> brawlers;
	for (std::uint32_t id = 1u; id <= 8u; ++id)
	{
		brawlers.push_back(brawlerWithBody(id));
		game.afterBodiesCreated(*brawlers.back(), id, true);
	}
	REQUIRE(game.roster().spawnSlotOf(8u) == 7u);
	game.placeAt(9u, q);
	brawlers.push_back(brawlerWithBody(9u));
	game.afterBodiesCreated(*brawlers.back(), 9u, true);

	const SimulatableBrawler& ninth = *brawlers[8];
	CHECK(spawnSlotIC(ninth) == 8u);
	CHECK(game.roster().spawnSlotOf(9u) == SpawnSlotAllocator::kNoFreeSlot);
	CHECK(movementIC(ninth).teleportPending == 1u);
	CHECK(bitEqual(movementIC(ninth).teleportPos, q));
	CHECK(bitEqual(game.spawnPositionOf(9u), q));
	CHECK(log.exact("[Warning][Ringout.spawnSlot] id=9 holds no spawn slot (8)") == 1u);
	CHECK(log.count("[Ringout.spawnSlot]") == 1u);
}

TEST_CASE("BrawlerStdGame.UnregisterFreesTheSlotAndThePreDietCapWarnsPerCharacterAboveFour", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	{
		StdGame game;
		StaticData staticData;
		game.beforeWorldBuild(true, false, staticData);
		const std::unique_ptr<SimulatableBrawler> first = brawlerWithBody(1u);
		const std::unique_ptr<SimulatableBrawler> second = brawlerWithBody(2u);
		const std::unique_ptr<SimulatableBrawler> third = brawlerWithBody(3u);
		game.afterBodiesCreated(*first, 1u, true);
		game.afterBodiesCreated(*second, 2u, true);
		REQUIRE(game.roster().spawnSlotOf(1u) == 0u);

		game.onUnregistered(1u);
		game.afterBodiesCreated(*third, 3u, true);

		CHECK(game.roster().spawnSlotOf(1u) == SpawnSlotAllocator::kNoFreeSlot);
		CHECK(game.roster().spawnSlotOf(3u) == 0u);
		CHECK(spawnSlotIC(*third) == 0u);
		CHECK(bitEqual(movementIC(*third).teleportPos, staticData.m_ringoutStaticData.spawnPoints[0]));
	}
	{
		LogCapture log;
		StdGame game;
		StaticData staticData;
		game.beforeWorldBuild(true, false, staticData);
		for (std::uint32_t id = 1u; id <= 4u; ++id)
			game.afterRegistered(id, true);
		CHECK(log.count("[PreDietCap]") == 0u);

		game.afterRegistered(5u, true);
		CHECK(log.count("[PreDietCap] character 5 exceeds pre-diet cap 4") == 1u);
		CHECK(log.exact("[Warning][PreDietCap] character 5 exceeds pre-diet cap 4 - input-loss margins unsafe (T44/T38 sec. 16); "
						"land item 40") == 1u);

		game.afterRegistered(6u, true);
		CHECK(log.count("[PreDietCap] character 6 exceeds pre-diet cap 4") == 1u);
		CHECK(log.count("[PreDietCap]") == 2u);
	}
}

TEST_CASE("BrawlerStdGame.PlaceAtReplacesTheSlotsPointAndUnregisterErasesIt", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	StdGame game;
	StaticData staticData;
	game.beforeWorldBuild(true, false, staticData);
	const std::array<glm::vec3, brawlerRingout::kMaxSpawnPoints>& points = staticData.m_ringoutStaticData.spawnPoints;
	const glm::vec3 q(5.5f, 3.f, -6.25f);
	const glm::vec3 r(9.f, 4.f, 9.f);
	const std::unique_ptr<SimulatableBrawler> first = brawlerWithBody(1u);
	const std::unique_ptr<SimulatableBrawler> second = brawlerWithBody(2u);
	const std::unique_ptr<SimulatableBrawler> seventh = brawlerWithBody(7u);

	game.placeAt(2u, glm::vec3(-4.f, 2.5f, 8.f));
	game.placeAt(2u, q);
	game.afterBodiesCreated(*first, 1u, true);
	game.afterBodiesCreated(*second, 2u, true);

	CHECK(game.roster().spawnSlotOf(2u) == 1u);
	CHECK(spawnSlotIC(*second) == 1u);
	CHECK(movementIC(*second).teleportPending == 1u);
	CHECK(bitEqual(movementIC(*second).teleportPos, q));
	CHECK(bitEqual(game.spawnPositionOf(2u), q));
	CHECK(bitEqual(movementIC(*first).teleportPos, points[0]));
	CHECK(bitEqual(game.spawnPositionOf(1u), points[0]));

	game.placeAt(7u, r);
	game.onUnregistered(7u);
	game.afterBodiesCreated(*seventh, 7u, true);

	CHECK(game.roster().spawnSlotOf(7u) == 2u);
	CHECK(bitEqual(movementIC(*seventh).teleportPos, points[2]));
	CHECK_FALSE(bitEqual(movementIC(*seventh).teleportPos, r));
	CHECK(bitEqual(game.spawnPositionOf(7u), points[2]));
}

TEST_CASE("BrawlerStdGame.SpawnPositionOfIsTheTeleportWrittenUntilUnregistered", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	StdGame game;
	StaticData staticData;
	game.beforeWorldBuild(true, false, staticData);
	const std::unique_ptr<SimulatableBrawler> brawler = brawlerWithBody(1u);
	REQUIRE_FALSE(game.spawnPositionOf(1u).has_value());

	game.afterBodiesCreated(*brawler, 1u, true);
	REQUIRE(movementIC(*brawler).teleportPending == 1u);
	CHECK(bitEqual(game.spawnPositionOf(1u), movementIC(*brawler).teleportPos));

	game.onUnregistered(1u);
	CHECK_FALSE(game.spawnPositionOf(1u).has_value());
}

TEST_CASE("BrawlerStdGame.AfterSessionConfiguredLogsTheSeed", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdGameTest;

	LogCapture log;
	StdGame game(BrawlerStdGameConfig{ threePlacements(), std::nullopt });
	StaticData staticData;
	game.beforeWorldBuild(true, false, staticData);
	game.afterSessionConfigured(true);

	CHECK(log.exact("[Warning][Ringout.spawnPoints] seeded from the host: 3 placement(s) given, 1 rejected, 2 slot(s) filled, "
					"6 left authored (isAuthority=1)") == 1u);
	CHECK(log.count("[Warning][Ringout.spawnPoints] REJECTED low at (0.0000, -4.5000, 0.0000), height -4.5000 m") == 1u);
	CHECK(log.count("REJECTED") == 1u);
	CHECK(log.exact("[Warning][Ringout.spawnPoints]   slot 0 -> (2.0000, 2.0000, 2.0000) [level]") == 1u);
	CHECK(log.exact("[Warning][Ringout.spawnPoints]   slot 1 -> (1.0000, 2.0000, 1.0000) [level]") == 1u);
	CHECK(log.exact("[Warning][Ringout.spawnPoints]   slot 2 -> (2.0000, 2.0000, 2.0000) [authored]") == 1u);
	CHECK(log.count("[authored]") == 6u);
	CHECK(log.count("[Warning][Ringout.spawnPoints]   slot ") == 8u);
}

TEST_CASE("BrawlerStdGame.TheGameIsConstructibleBothWaysAndCarriesTheParkSnap", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using brawlerStdGameTest::StdGame;

	STATIC_REQUIRE(StdGame::kParkSnap == 500.f);
	STATIC_REQUIRE(std::is_default_constructible_v<StdGame>);
	STATIC_REQUIRE(std::is_constructible_v<StdGame, BrawlerStdGameConfig>);
	STATIC_REQUIRE(std::is_base_of_v<BrawlerStdTraits<brawlerStdTraitsTest::EngineTraits>, StdGame>);
}

namespace brawlerStdSessionTest
{
using brawlerStdTraitsTest::GameTraits;
using brawlerStdTraitsTest::PeerLog;

struct Seed
{
	std::uint32_t simId = 0u;
	glm::vec3     position{ 0.f };
};

class RecordingPoseTable : public ogsimhoststd::PoseTable
{
public:
	void seed(std::uint32_t simId, const glm::vec3& position)
	{
		{
			const std::lock_guard<std::mutex> lock(m_seedMutex);
			m_seeds.push_back(Seed{ simId, position });
		}
		ogsimhoststd::PoseTable::seed(simId, position);
	}

	std::vector<Seed> seeds() const
	{
		const std::lock_guard<std::mutex> lock(m_seedMutex);
		return m_seeds;
	}

private:
	mutable std::mutex m_seedMutex;
	std::vector<Seed>  m_seeds;
};

static_assert(TickDriverRenderSink<RecordingPoseTable>, "the recording pose table is still a render sink");

using SessionPeer   = ogsimhoststd::StdSessionHost<GameTraits, RecordingPoseTable>;
using SessionEntity = SessionPeer::Entity;

static_assert(ogsimhoststd::StdGameClientStartHookWellFormed<SessionPeer::Game, SessionPeer::Simulatable>,
	"BrawlerStdGame::startFromAuthority is og-sim-host's optional client start hook, callable as startFromAuthority(simulatable, "
	"simId, const StateType&, authorityTick) -> void; BrawlerStdGame.h is a template on its engine traits, so the hook is checked "
	"here, on the session test's concrete game (og-brawler-bevy task 76c)");

constexpr std::uint8_t  kClientAHostIndex  = 10u;
constexpr std::uint8_t  kClientBHostIndex  = 11u;
constexpr std::uint8_t  kClientCHostIndex  = 12u;
constexpr std::uint32_t kMaxSimId          = 4u;
constexpr std::uint32_t kStandingFrames    = 150u;
constexpr int           kStages            = 3;
constexpr float         kAuthorityPoseBound = 1e-4f;
constexpr float         kClientPoseBound    = 1e-3f;
const glm::vec3         kSpawn00(3.f, 2.f, -3.f);
const glm::vec3         kSpawn01(-3.f, 2.f, 3.f);

inline BrawlerStdGameConfig spawnConfig()
{
	return BrawlerStdGameConfig{
		{
			brawlerRingout::LevelSpawnPoint{ "spawn_00", kSpawn00 },
			brawlerRingout::LevelSpawnPoint{ "spawn_01", kSpawn01 },
			brawlerRingout::LevelSpawnPoint{ "spawn_02", glm::vec3(0.f, -4.5f, 0.f) },
		},
		std::nullopt,
	};
}

struct SessionPeerState
{
	PeerLog                                  log;
	std::uint32_t                            ownId = 0u;
	std::atomic<bool>                        up{ false };
	std::atomic<bool>                        ownRegistered{ false };
	std::atomic<bool>                        leave{ false };
	std::atomic<std::uint32_t>               registeredMask{ 0u };
	std::atomic<std::uint32_t>               frames{ 0u };
	std::atomic<int>                         captureRequest{ 0 };
	std::atomic<int>                         captured{ 0 };
	std::map<std::uint32_t, glm::vec3>       poses[kStages];
	std::map<std::uint32_t, std::uint32_t>   slots[kStages];
	std::atomic<bool>                        sawTheLeave{ false };
	std::uint32_t                            slotAtTheLeave = 0u;
	bool                                     seeded = false;
	std::vector<Seed>                        seeds;
	std::uint32_t                            refusals = 0u;
};

struct SessionRun
{
	ognet::test::VirtualNetwork network{ ognet::test::NetworkMode::Steady };
	SessionPeerState            authority;
	SessionPeerState            clientA;
	SessionPeerState            clientB;
	SessionPeerState            clientC;
	std::atomic<bool>           stop{ false };
	std::atomic<int>            clientsRunning{ 0 };
};

inline std::uint32_t bitOf(std::uint32_t simId)
{
	return 1u << simId;
}

inline void serviceFrame(SessionPeer& peer, SessionPeerState& state)
{
	std::uint32_t mask = 0u;
	for (std::uint32_t simId = 1u; simId <= kMaxSimId; ++simId)
		mask |= peer.registered(simId) ? bitOf(simId) : 0u;
	state.registeredMask.store(mask);
	const int request = state.captureRequest.load();
	if (request > state.captured.load())
	{
		const std::map<std::uint32_t, ogsimhoststd::Pose> poses = peer.renderSink().poses();
		for (const auto& [simId, pose] : poses)
		{
			if (pose.applied)
				state.poses[request][simId] = pose.position;
		}
		for (std::uint32_t simId = 1u; simId <= kMaxSimId; ++simId)
			state.slots[request][simId] = peer.game().roster().spawnSlotOf(simId);
		state.seeded = peer.game().roster().seeded();
		state.captured.store(request);
	}
	++state.frames;
}

constexpr double kSessionGiveUpSeconds = 120.0;

template <typename DoneF>
bool frameSessionUntil(SessionPeer& peer, SessionPeerState& state, DoneF&& done)
{
	const double giveUp = ogsimhoststd::monotonicSeconds() + kSessionGiveUpSeconds;
	double last = ogsimhoststd::monotonicSeconds();
	while (!done())
	{
		if (ogsimhoststd::monotonicSeconds() > giveUp)
			return false;
		std::this_thread::sleep_for(std::chrono::duration<double>(brawlerStdTraitsTest::kFrameSeconds));
		const double now = ogsimhoststd::monotonicSeconds();
		peer.frame(now - last);
		last = now;
		serviceFrame(peer, state);
	}
	return true;
}

inline void runSessionAuthority(SessionRun& run)
{
	SessionPeerState& state = run.authority;
	const ogsimhoststd::PeerScope scope(state.log.context);
	SessionPeer peer(run.network.addHost(brawlerStdTraitsTest::kServerHostIndex),
		brawlerStdTraitsTest::endpointConfig(ognet::Role::Server), spawnConfig());
	if (!peer.open(std::nullopt))
		return;
	peer.startSession(brawlerStdTraitsTest::MapConfig{}, brawlerStdTraitsTest::floorWorld());
	state.up.store(true);
	bool knew1 = false;
	frameSessionUntil(peer, state, [&]
	{
		peer.admitConnections([](const ogsimhoststd::ConnectionChange&) {});
		knew1 = knew1 || peer.known(1u);
		if (knew1 && !peer.known(1u) && !state.sawTheLeave.load())
		{
			state.slotAtTheLeave = peer.game().roster().spawnSlotOf(1u);
			state.sawTheLeave.store(true);
		}
		return run.stop.load() && run.clientsRunning.load() == 0;
	});
	state.seeds = peer.renderSink().seeds();
	state.refusals = peer.refusals();
	peer.close();
	peer.stopSession();
}

inline void runSessionClient(SessionRun& run, SessionPeerState& state, std::uint8_t hostIndex)
{
	const ogsimhoststd::PeerScope scope(state.log.context);
	SessionPeer peer(run.network.addHost(hostIndex), brawlerStdTraitsTest::endpointConfig(ognet::Role::Client), spawnConfig());
	if (!peer.open(ognet::test::virtualHostAddress(brawlerStdTraitsTest::kServerHostIndex, brawlerStdTraitsTest::kServerPort)))
		return;
	std::optional<std::uint32_t> ownId;
	const bool joined = frameSessionUntil(peer, state, [&]
	{
		for (const ogsimnet::RosterEntry& entry : peer.lanes().client()->roster().entries())
		{
			if (entry.isLocal())
				ownId = entry.simId;
		}
		return ownId.has_value() && peer.lanes().client()->heldClockSample().has_value();
	});
	if (joined)
	{
		state.ownId = *ownId;
		peer.startSession(brawlerStdTraitsTest::MapConfig{}, brawlerStdTraitsTest::floorWorld());
		peer.addEntity(SessionEntity{ state.ownId, kInvalidSimConnection, true, brawlerStdTraitsTest::prototypeOf(state.ownId),
			peer.mailboxProvider(state.ownId) });
		state.up.store(true);
		frameSessionUntil(peer, state, [&]
		{
			for (std::uint32_t simId = 1u; simId <= kMaxSimId; ++simId)
			{
				if (simId != state.ownId && !peer.known(simId) && peer.runtime().bindStep(simId, false) == ogsimnet::BindStep::Ready)
					peer.addEntity(SessionEntity{ simId, kInvalidSimConnection, false, brawlerStdTraitsTest::prototypeOf(simId), {} });
			}
			state.ownRegistered.store(state.ownRegistered.load() || peer.registered(state.ownId));
			return state.leave.load() || run.stop.load();
		});
		state.seeds = peer.renderSink().seeds();
	}
	state.refusals = peer.refusals();
	peer.close();
	peer.stopSession();
	--run.clientsRunning;
}

template <typename PredicateF>
bool waitUntil(PredicateF&& predicate)
{
	const double giveUp = ogsimhoststd::monotonicSeconds() + 60.0;
	while (!predicate())
	{
		if (ogsimhoststd::monotonicSeconds() > giveUp)
			return false;
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	return true;
}

inline bool captureStanding(int stage, std::uint32_t wanted, std::initializer_list<SessionPeerState*> peers)
{
	const bool registered = waitUntil([&]
	{
		for (const SessionPeerState* const peer : peers)
		{
			if ((peer->registeredMask.load() & wanted) != wanted)
				return false;
		}
		return true;
	});
	std::vector<std::uint32_t> startFrames;
	for (const SessionPeerState* const peer : peers)
		startFrames.push_back(peer->frames.load());
	const bool stood = waitUntil([&]
	{
		std::size_t index = 0u;
		for (const SessionPeerState* const peer : peers)
		{
			if (peer->frames.load() < startFrames[index++] + kStandingFrames)
				return false;
		}
		return true;
	});
	for (SessionPeerState* const peer : peers)
		peer->captureRequest.store(stage);
	const bool captured = waitUntil([&]
	{
		for (const SessionPeerState* const peer : peers)
		{
			if (peer->captured.load() < stage)
				return false;
		}
		return true;
	});
	return registered && stood && captured;
}

struct Deviation
{
	float max = 0.f;
	bool  present = true;
};

inline void measure(Deviation& deviation, const std::map<std::uint32_t, glm::vec3>& poses, std::uint32_t simId, const glm::vec3& spawn)
{
	const auto pose = poses.find(simId);
	if (pose == poses.end())
	{
		deviation.present = false;
		return;
	}
	deviation.max = std::max(deviation.max, std::max(std::fabs(pose->second.x - spawn.x), std::fabs(pose->second.z - spawn.z)));
}

inline std::uint32_t slotOf(const SessionPeerState& state, int stage, std::uint32_t simId)
{
	const auto slot = state.slots[stage].find(simId);
	return slot != state.slots[stage].end() ? slot->second : brawlerRingout::SpawnSlotAllocator::kNoFreeSlot + 1u;
}

inline glm::vec3 poseOf(const std::map<std::uint32_t, glm::vec3>& poses, std::uint32_t simId)
{
	const auto pose = poses.find(simId);
	return pose != poses.end() ? pose->second : glm::vec3(std::numeric_limits<float>::quiet_NaN());
}

inline std::uint32_t exactLines(const PeerLog& log, const std::string& text)
{
	std::uint32_t count = 0u;
	for (const std::string& line : log.lines())
		count += line == text ? 1u : 0u;
	return count;
}

inline std::uint32_t linesContaining(const PeerLog& log, const std::string& text)
{
	std::uint32_t count = 0u;
	for (const std::string& line : log.lines())
		count += line.find(text) != std::string::npos ? 1u : 0u;
	return count;
}

inline bool seededAt(const std::vector<Seed>& seeds, std::uint32_t simId, const glm::vec3& position)
{
	std::uint32_t found = 0u;
	for (const Seed& seed : seeds)
	{
		if (seed.simId == simId)
			found += brawlerStdGameTest::bitEqual(seed.position, position) ? 1u : 100u;
	}
	return found == 1u;
}

inline std::uint32_t seedsOffTheOrigin(const std::vector<Seed>& seeds)
{
	std::uint32_t off = 0u;
	for (const Seed& seed : seeds)
		off += brawlerStdGameTest::bitEqual(seed.position, glm::vec3(0.f)) ? 0u : 1u;
	return off;
}

inline std::string seedsText(const std::vector<Seed>& seeds)
{
	std::string text;
	for (const Seed& seed : seeds)
	{
		text += (text.empty() ? "" : ", ") + std::to_string(seed.simId) + "@(" + std::to_string(seed.position.x) + ", "
			+ std::to_string(seed.position.y) + ", " + std::to_string(seed.position.z) + ")";
	}
	return text;
}
} // namespace brawlerStdSessionTest

TEST_CASE("BrawlerStdGame.TheStdPortsPresentControlsAreTheDefaultsWithTheBrawlersParkSnap", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdTraitsTest;

	ognet::test::VirtualNetwork network{ ognet::test::NetworkMode::Steady };
	PeerLog log;
	const ogsimhoststd::PeerScope scope(log.context);
	Peer peer(network.addHost(kServerHostIndex), endpointConfig(ognet::Role::Server));
	const PresentControls controls = peer.core().port().presentControls();
	const PresentControls defaults{};
	CHECK(std::bit_cast<std::uint32_t>(controls.delaySteps) == std::bit_cast<std::uint32_t>(defaults.delaySteps));
	CHECK(controls.newestOnly == defaults.newestOnly);
	CHECK(std::bit_cast<std::uint32_t>(controls.correctionSeconds) == std::bit_cast<std::uint32_t>(defaults.correctionSeconds));
	CHECK(std::bit_cast<std::uint32_t>(controls.maxCorrection) == std::bit_cast<std::uint32_t>(defaults.maxCorrection));
	CHECK(std::bit_cast<std::uint32_t>(controls.desyncSeconds) == std::bit_cast<std::uint32_t>(defaults.desyncSeconds));
	CHECK(controls.traceFrames == defaults.traceFrames);
	CHECK(controls.parkSnap == 500.f);
	CHECK(std::bit_cast<std::uint32_t>(controls.parkSnap) == std::bit_cast<std::uint32_t>(GameTraits::Game::kParkSnap));
}

TEST_CASE("BrawlerStdGame.ClientsJoinAtTheirSpawnSlotsAndALeaversSlotGoesToTheNextJoiner", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdSessionTest;

	SessionRun run;
	run.clientsRunning.store(3);
	std::thread authority([&] { runSessionAuthority(run); });
	const bool authorityUp = waitUntil([&] { return run.authority.up.load(); });
	std::this_thread::sleep_for(std::chrono::duration<double>(brawlerStdTraitsTest::kWarmupSeconds));
	std::thread clientA([&] { runSessionClient(run, run.clientA, kClientAHostIndex); });
	const bool aRegistered = waitUntil([&] { return run.clientA.ownRegistered.load(); });
	std::thread clientB([&] { runSessionClient(run, run.clientB, kClientBHostIndex); });
	const bool standing1 = captureStanding(1, bitOf(1u) | bitOf(2u), { &run.authority, &run.clientA, &run.clientB });
	run.clientA.leave.store(true);
	clientA.join();
	const bool sawTheLeave = waitUntil([&] { return run.authority.sawTheLeave.load(); });
	std::thread clientC([&] { runSessionClient(run, run.clientC, kClientCHostIndex); });
	const bool standing2 = captureStanding(2, bitOf(2u) | bitOf(3u), { &run.authority, &run.clientB, &run.clientC });
	run.stop.store(true);
	clientB.join();
	clientC.join();
	authority.join();

	const SessionPeerState& auth = run.authority;
	Deviation authorityDeviation;
	measure(authorityDeviation, auth.poses[1], 1u, kSpawn00);
	measure(authorityDeviation, auth.poses[1], 2u, kSpawn01);
	measure(authorityDeviation, auth.poses[2], 3u, kSpawn00);
	Deviation clientDeviation;
	for (const SessionPeerState* const client : { &run.clientA, &run.clientB })
	{
		measure(clientDeviation, client->poses[1], 1u, kSpawn00);
		measure(clientDeviation, client->poses[1], 2u, kSpawn01);
	}
	for (const SessionPeerState* const client : { &run.clientB, &run.clientC })
		measure(clientDeviation, client->poses[2], 3u, kSpawn00);
	const glm::vec3 authority1 = poseOf(auth.poses[1], 1u);
	const glm::vec3 authority2 = poseOf(auth.poses[1], 2u);
	const glm::vec3 authority3 = poseOf(auth.poses[2], 3u);
	INFO("ids A " << run.clientA.ownId << ", B " << run.clientB.ownId << ", C " << run.clientC.ownId << "; A registered "
		<< aRegistered << ", standing " << standing1 << "/" << standing2 << ", saw the leave " << sawTheLeave);
	INFO("authority poses: id 1 (" << authority1.x << ", " << authority1.z << "), id 2 (" << authority2.x << ", " << authority2.z
		<< "), id 3 (" << authority3.x << ", " << authority3.z << "); slots " << slotOf(auth, 1, 1u) << ", "
		<< slotOf(auth, 1, 2u) << ", at the leave " << auth.slotAtTheLeave << ", id 3 " << slotOf(auth, 2, 3u));
	INFO("seeds: authority [" << seedsText(auth.seeds) << "], A [" << seedsText(run.clientA.seeds) << "], B ["
		<< seedsText(run.clientB.seeds) << "], C [" << seedsText(run.clientC.seeds) << "]");
	WARN("[BrawlerStdSession.Poses] max |dx|, |dz| from the spawn point: authority " << authorityDeviation.max << " m, clients "
		<< clientDeviation.max << " m");

	REQUIRE(authorityUp);
	REQUIRE(standing1);
	REQUIRE(sawTheLeave);
	REQUIRE(standing2);
	CHECK(run.clientA.ownId == 1u);
	CHECK(run.clientB.ownId == 2u);
	CHECK(run.clientC.ownId == 3u);
	CHECK(auth.refusals + run.clientA.refusals + run.clientB.refusals + run.clientC.refusals == 0u);

	CHECK(slotOf(auth, 1, 1u) == 0u);
	CHECK(slotOf(auth, 1, 2u) == 1u);
	CHECK(exactLines(auth.log, "tryRegister: ring-out spawnSlot=0 assigned to id=1") == 1u);
	CHECK(exactLines(auth.log, "tryRegister: ring-out spawnSlot=1 assigned to id=2") == 1u);
	CHECK(authorityDeviation.present);
	CHECK(clientDeviation.present);
	CHECK(authorityDeviation.max <= kAuthorityPoseBound);
	CHECK(clientDeviation.max <= kClientPoseBound);

	CHECK(auth.slotAtTheLeave == brawlerRingout::SpawnSlotAllocator::kNoFreeSlot);
	CHECK(slotOf(auth, 2, 1u) == brawlerRingout::SpawnSlotAllocator::kNoFreeSlot);
	CHECK(slotOf(auth, 2, 3u) == 0u);
	CHECK(exactLines(auth.log, "tryRegister: ring-out spawnSlot=0 assigned to id=3") == 1u);
	CHECK(linesContaining(auth.log, "tryRegister: ring-out spawnSlot=") == 3u);

	const std::string clientSeedLine = "[Warning][Ringout.spawnPoints] seeded from the host: 3 placement(s) given, 1 rejected, 2 slot(s) "
		"filled, 6 left authored (isAuthority=0)";
	for (const SessionPeerState* const client : { &run.clientA, &run.clientB, &run.clientC })
	{
		CHECK(client->seeded);
		CHECK(exactLines(client->log, clientSeedLine) == 1u);
	}
	CHECK(auth.seeded);
	CHECK(exactLines(auth.log, "[Warning][Ringout.spawnPoints] seeded from the host: 3 placement(s) given, 1 rejected, 2 slot(s) "
		"filled, 6 left authored (isAuthority=1)") == 1u);

	CHECK(seededAt(auth.seeds, 1u, kSpawn00));
	CHECK(seededAt(auth.seeds, 2u, kSpawn01));
	CHECK(seededAt(auth.seeds, 3u, kSpawn00));
	CHECK(auth.seeds.size() == 3u);
	for (const SessionPeerState* const client : { &run.clientA, &run.clientB, &run.clientC })
	{
		CHECK(!client->seeds.empty());
		CHECK(seedsOffTheOrigin(client->seeds) == 0u);
	}
}


namespace brawlerStdJoinerTest
{
using brawlerStdSessionTest::SessionPeer;
using brawlerStdSessionTest::SessionEntity;

constexpr float         kJoinerBound          = 2.f;
constexpr std::uint32_t kPrimaryStandFrames   = 60u;
constexpr double        kJoinerGiveUpSeconds  = 60.0;

struct JoinerRun
{
	ognet::test::VirtualNetwork network{ ognet::test::NetworkMode::Steady };
	brawlerStdTraitsTest::PeerLog authorityLog;
	brawlerStdTraitsTest::PeerLog clientLog;
	std::atomic<bool>             authorityUp{ false };
	std::atomic<bool>             stop{ false };
	std::uint32_t                 primaryId = 0u;
	std::uint32_t                 joinerId = 0u;
	std::optional<glm::vec3>      primaryAtFirstJoinerPose;
	std::optional<glm::vec3>      joinerFirstPose;
	std::optional<glm::vec3>      joinerSeed;
	std::uint32_t                 joinerSlot = brawlerRingout::SpawnSlotAllocator::kNoFreeSlot;
	std::atomic<bool>             clientSawTheJoiner{ false };
	std::atomic<bool>             posed{ false };
	std::atomic<double>           joinerRegisteredAt{ 0.0 };
	std::map<std::uint32_t, glm::vec3> authorityFirstPoses;
	std::map<std::uint32_t, glm::vec3> authorityFinalPoses;
	brawlerStdTraitsTest::PeerLog      lateClientLog;
	std::uint32_t                      lateOwnId = 0u;
	std::map<std::uint32_t, glm::vec3> lateFirstPoses;
	std::atomic<bool>                  lateSawEveryBrawler{ false };
};

inline ogsession::LocalPlayerAdmissionConfig fourPerConnection()
{
	ogsession::LocalPlayerAdmissionConfig config;
	config.maxPerConnection = 4u;
	return config;
}

inline void runJoinerAuthority(JoinerRun& run)
{
	const ogsimhoststd::PeerScope scope(run.authorityLog.context);
	SessionPeer peer(run.network.addHost(brawlerStdTraitsTest::kServerHostIndex),
		brawlerStdTraitsTest::endpointConfig(ognet::Role::Server), brawlerStdSessionTest::spawnConfig());
	if (!peer.open(std::nullopt))
		return;
	peer.startSession(brawlerStdTraitsTest::MapConfig{}, brawlerStdTraitsTest::floorWorld(), fourPerConnection());
	run.authorityUp.store(true);
	const double giveUp = ogsimhoststd::monotonicSeconds() + kJoinerGiveUpSeconds;
	double last = ogsimhoststd::monotonicSeconds();
	while (!run.stop.load() && ogsimhoststd::monotonicSeconds() < giveUp)
	{
		std::this_thread::sleep_for(std::chrono::duration<double>(brawlerStdTraitsTest::kFrameSeconds));
		const double now = ogsimhoststd::monotonicSeconds();
		peer.frame(now - last);
		last = now;
		peer.forEachSeat([&](SimConnectionId, std::uint8_t localIndex, std::uint32_t simId)
		{
			if (localIndex == 0u && run.primaryId == 0u)
				run.primaryId = simId;
			else if (localIndex == 1u)
				run.joinerId = simId;
		});
		const std::map<std::uint32_t, ogsimhoststd::Pose> poses = peer.renderSink().poses();
		for (const auto& [simId, pose] : poses)
		{
			if (pose.applied)
				run.authorityFirstPoses.try_emplace(simId, pose.position);
		}
		if (run.joinerId != 0u && run.joinerRegisteredAt.load() == 0.0 && peer.registered(run.joinerId))
			run.joinerRegisteredAt.store(ogsimhoststd::monotonicSeconds());
		if (run.joinerId == 0u || run.joinerFirstPose.has_value())
			continue;
		const auto joiner = poses.find(run.joinerId);
		const auto primary = poses.find(run.primaryId);
		if (joiner == poses.end() || !joiner->second.applied || primary == poses.end())
			continue;
		run.joinerFirstPose = joiner->second.position;
		run.primaryAtFirstJoinerPose = primary->second.position;
		run.joinerSlot = peer.game().roster().spawnSlotOf(run.joinerId);
		for (const brawlerStdSessionTest::Seed& seed : peer.renderSink().seeds())
		{
			if (seed.simId == run.joinerId)
				run.joinerSeed = seed.position;
		}
		run.posed.store(true);
	}
	for (const auto& [simId, pose] : peer.renderSink().poses())
	{
		if (pose.applied)
			run.authorityFinalPoses[simId] = pose.position;
	}
	peer.close();
	peer.stopSession();
}

inline void runJoinerClient(JoinerRun& run)
{
	const ogsimhoststd::PeerScope scope(run.clientLog.context);
	SessionPeer peer(run.network.addHost(brawlerStdSessionTest::kClientAHostIndex),
		brawlerStdTraitsTest::endpointConfig(ognet::Role::Client), brawlerStdSessionTest::spawnConfig());
	if (!peer.open(ognet::test::virtualHostAddress(brawlerStdTraitsTest::kServerHostIndex, brawlerStdTraitsTest::kServerPort)))
		return;
	std::optional<std::uint32_t> ownId;
	brawlerStdSessionTest::SessionPeerState state;
	const bool joined = brawlerStdSessionTest::frameSessionUntil(peer, state, [&]
	{
		for (const ogsimnet::RosterEntry& entry : peer.lanes().client()->roster().entries())
		{
			if (entry.isLocal() && entry.localIndex == 0u)
				ownId = entry.simId;
		}
		return (ownId.has_value() && peer.lanes().client()->heldClockSample().has_value()) || run.stop.load();
	}) && ownId.has_value();
	if (joined)
	{
		peer.startSession(brawlerStdTraitsTest::MapConfig{}, brawlerStdTraitsTest::floorWorld());
		std::uint32_t framesRegistered = 0u;
		bool requested = false;
		const double giveUp = ogsimhoststd::monotonicSeconds() + kJoinerGiveUpSeconds;
		double last = ogsimhoststd::monotonicSeconds();
		while (!run.stop.load() && ogsimhoststd::monotonicSeconds() < giveUp)
		{
			std::this_thread::sleep_for(std::chrono::duration<double>(brawlerStdTraitsTest::kFrameSeconds));
			const double now = ogsimhoststd::monotonicSeconds();
			peer.frame(now - last);
			last = now;
			peer.adoptRoster(&brawlerStdTraitsTest::prototypeOf, [&peer](std::uint32_t simId) { return peer.mailboxProvider(simId); });
			framesRegistered += peer.registered(*ownId) ? 1u : 0u;
			if (!requested && framesRegistered >= kPrimaryStandFrames)
				requested = peer.lanes().sendLocalPlayerRequest(ogsimnet::LocalPlayerOp::Join, 1u);
			peer.forEachRosterEntry([&](const ogsimnet::RosterEntry& entry)
			{
				if (entry.localIndex == 1u && peer.registered(entry.simId))
					run.clientSawTheJoiner.store(true);
			});
		}
	}
	peer.close();
	peer.stopSession();
}

constexpr double      kLateClientAfterJoinerSeconds = 1.0;
constexpr std::size_t kLateClientBrawlers           = 3u;
constexpr float       kLateStartBound               = 0.25f;

inline void runLateClient(JoinerRun& run)
{
	const ogsimhoststd::PeerScope scope(run.lateClientLog.context);
	SessionPeer peer(run.network.addHost(brawlerStdSessionTest::kClientBHostIndex),
		brawlerStdTraitsTest::endpointConfig(ognet::Role::Client), brawlerStdSessionTest::spawnConfig());
	peer.startClientsAtAuthority();
	if (!peer.open(ognet::test::virtualHostAddress(brawlerStdTraitsTest::kServerHostIndex, brawlerStdTraitsTest::kServerPort)))
		return;
	std::optional<std::uint32_t> ownId;
	brawlerStdSessionTest::SessionPeerState state;
	const bool joined = brawlerStdSessionTest::frameSessionUntil(peer, state, [&]
	{
		for (const ogsimnet::RosterEntry& entry : peer.lanes().client()->roster().entries())
		{
			if (entry.isLocal() && entry.localIndex == 0u)
				ownId = entry.simId;
		}
		return (ownId.has_value() && peer.lanes().client()->heldClockSample().has_value()) || run.stop.load();
	}) && ownId.has_value();
	if (joined)
	{
		run.lateOwnId = *ownId;
		peer.startSession(brawlerStdTraitsTest::MapConfig{}, brawlerStdTraitsTest::floorWorld());
		const double giveUp = ogsimhoststd::monotonicSeconds() + kJoinerGiveUpSeconds;
		double last = ogsimhoststd::monotonicSeconds();
		while (!run.stop.load() && ogsimhoststd::monotonicSeconds() < giveUp)
		{
			std::this_thread::sleep_for(std::chrono::duration<double>(brawlerStdTraitsTest::kFrameSeconds));
			const double now = ogsimhoststd::monotonicSeconds();
			peer.frame(now - last);
			last = now;
			peer.adoptRoster(&brawlerStdTraitsTest::prototypeOf, [&peer](std::uint32_t simId) { return peer.mailboxProvider(simId); });
			for (const auto& [simId, pose] : peer.renderSink().poses())
			{
				if (pose.applied)
					run.lateFirstPoses.try_emplace(simId, pose.position);
			}
			if (run.lateFirstPoses.size() >= kLateClientBrawlers && run.lateFirstPoses.contains(*ownId))
				run.lateSawEveryBrawler.store(true);
		}
	}
	peer.close();
	peer.stopSession();
}

inline glm::vec3 poseOrNaN(const std::map<std::uint32_t, glm::vec3>& poses, std::uint32_t simId)
{
	const auto pose = poses.find(simId);
	return pose != poses.end() ? pose->second : glm::vec3(std::numeric_limits<float>::quiet_NaN());
}

inline float planarDistance(const glm::vec3& a, const glm::vec3& b)
{
	const float dx = a.x - b.x;
	const float dz = a.z - b.z;
	return std::sqrt(dx * dx + dz * dz);
}
} // namespace brawlerStdJoinerTest

TEST_CASE("BrawlerStdGame.AJoinerOfIndexOneStandsBesideItsPrimaryAtItsFirstAuthorityPose", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdJoinerTest;

	JoinerRun run;
	std::thread authority([&] { runJoinerAuthority(run); });
	const bool up = brawlerStdSessionTest::waitUntil([&] { return run.authorityUp.load(); });
	std::this_thread::sleep_for(std::chrono::duration<double>(brawlerStdTraitsTest::kWarmupSeconds));
	std::thread client([&] { runJoinerClient(run); });
	const bool posed = brawlerStdSessionTest::waitUntil([&] { return run.posed.load() && run.clientSawTheJoiner.load(); });
	run.stop.store(true);
	client.join();
	authority.join();

	const glm::vec3 primary = run.primaryAtFirstJoinerPose.value_or(glm::vec3(std::numeric_limits<float>::quiet_NaN()));
	const glm::vec3 joiner = run.joinerFirstPose.value_or(glm::vec3(std::numeric_limits<float>::quiet_NaN()));
	INFO("primary id " << run.primaryId << " at (" << primary.x << ", " << primary.y << ", " << primary.z << "); joiner id "
		<< run.joinerId << " first at (" << joiner.x << ", " << joiner.y << ", " << joiner.z << "), slot " << run.joinerSlot
		<< ", seeded " << run.joinerSeed.has_value() << "; the client registered it " << run.clientSawTheJoiner.load());
	WARN("[BrawlerStdSession.Joiner] distance from the primary at the joiner's first authority pose: "
		<< planarDistance(joiner, primary) << " m (3D " << glm::length(joiner - primary) << " m)");
	REQUIRE(up);
	REQUIRE(posed);
	CHECK(run.primaryId == 1u);
	CHECK(run.joinerId == 2u);
	CHECK(run.joinerSlot == 1u);
	CHECK(glm::length(joiner - primary) <= kJoinerBound);
	REQUIRE(run.joinerSeed.has_value());
	CHECK(glm::length(*run.joinerSeed - primary) <= kJoinerBound);
	CHECK(glm::length(joiner - brawlerStdSessionTest::kSpawn01) > kJoinerBound);
}

TEST_CASE("BrawlerStdGame.ALateClientStartsEveryBrawlerAtTheAuthoritysPosition", "[BrawlerStdTraits][BrawlerStdGame]")
{
	using namespace brawlerStdJoinerTest;

	JoinerRun run;
	std::thread authority([&] { runJoinerAuthority(run); });
	const bool up = brawlerStdSessionTest::waitUntil([&] { return run.authorityUp.load(); });
	std::this_thread::sleep_for(std::chrono::duration<double>(brawlerStdTraitsTest::kWarmupSeconds));
	std::thread clientA([&] { runJoinerClient(run); });
	const bool joinerRegistered = brawlerStdSessionTest::waitUntil([&] { return run.joinerRegisteredAt.load() > 0.0; });
	const bool joinerStood = brawlerStdSessionTest::waitUntil([&]
	{
		return ogsimhoststd::monotonicSeconds() >= run.joinerRegisteredAt.load() + kLateClientAfterJoinerSeconds;
	});
	std::thread clientB([&] { runLateClient(run); });
	const bool sawEveryBrawler = brawlerStdSessionTest::waitUntil([&] { return run.lateSawEveryBrawler.load(); });
	run.stop.store(true);
	clientB.join();
	clientA.join();
	authority.join();

	const glm::vec3 primaryOnB = poseOrNaN(run.lateFirstPoses, run.primaryId);
	const glm::vec3 joinerOnB = poseOrNaN(run.lateFirstPoses, run.joinerId);
	const glm::vec3 ownOnB = poseOrNaN(run.lateFirstPoses, run.lateOwnId);
	const glm::vec3 primaryFinal = poseOrNaN(run.authorityFinalPoses, run.primaryId);
	const glm::vec3 joinerFinal = poseOrNaN(run.authorityFinalPoses, run.joinerId);
	const glm::vec3 ownFirst = poseOrNaN(run.authorityFirstPoses, run.lateOwnId);
	INFO("ids: primary " << run.primaryId << ", joiner " << run.joinerId << ", B " << run.lateOwnId << "; joiner registered "
		<< joinerRegistered << ", stood " << joinerStood << ", B saw every brawler " << sawEveryBrawler);
	INFO("on B, first applied: primary (" << primaryOnB.x << ", " << primaryOnB.y << ", " << primaryOnB.z << "), joiner ("
		<< joinerOnB.x << ", " << joinerOnB.y << ", " << joinerOnB.z << "), own (" << ownOnB.x << ", " << ownOnB.y << ", "
		<< ownOnB.z << ")");
	INFO("on the authority: primary final (" << primaryFinal.x << ", " << primaryFinal.y << ", " << primaryFinal.z
		<< "), joiner final (" << joinerFinal.x << ", " << joinerFinal.y << ", " << joinerFinal.z << "), B's id first ("
		<< ownFirst.x << ", " << ownFirst.y << ", " << ownFirst.z << ")");
	WARN("[BrawlerStdSession.LateClient] B's first poses from the authority's: primary " << glm::length(primaryOnB - primaryFinal)
		<< " m, joiner " << glm::length(joinerOnB - joinerFinal) << " m, own " << planarDistance(ownOnB, ownFirst)
		<< " m planar; B's [Brawler.ClientStart] lines "
		<< brawlerStdSessionTest::linesContaining(run.lateClientLog, "[Brawler.ClientStart] id="));
	REQUIRE(up);
	REQUIRE(joinerRegistered);
	REQUIRE(sawEveryBrawler);
	CHECK(run.primaryId == 1u);
	CHECK(run.joinerId == 2u);
	CHECK(run.lateOwnId == 3u);
	CHECK(glm::length(primaryOnB - primaryFinal) <= kLateStartBound);
	CHECK(glm::length(joinerOnB - joinerFinal) <= kLateStartBound);
	CHECK(glm::length(joinerOnB - brawlerStdSessionTest::kSpawn01) > kJoinerBound);
	CHECK(glm::length(joinerOnB) > kJoinerBound);
	CHECK(planarDistance(ownOnB, ownFirst) <= kLateStartBound);
}

#endif // WITH_LOW_LEVEL_TESTS
