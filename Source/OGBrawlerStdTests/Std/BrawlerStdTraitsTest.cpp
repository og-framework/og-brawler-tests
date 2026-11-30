// SPDX-License-Identifier: BUSL-1.1
#if WITH_LOW_LEVEL_TESTS

#include "OGBrawler/BrawlerStdTraits.h"

#include "catch_amalgamated.hpp"

#include "OGBrawler/BrawlerComposition.h"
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
#include <atomic>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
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
	using Game      = Traits;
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
	peer.open(std::nullopt);
	peer.startSession(MapConfig{}, floorWorld());
	run.authorityUp.store(true);
	run.authorityFramed = frameUntil(peer, [&]
	{
		peer.admitConnections(&prototypeOf, [](const ogsimhoststd::ConnectionChange&) {});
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
	peer.open(ognet::test::virtualHostAddress(kServerHostIndex, kServerPort));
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

#endif // WITH_LOW_LEVEL_TESTS
