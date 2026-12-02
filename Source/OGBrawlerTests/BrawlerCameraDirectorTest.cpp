// SPDX-License-Identifier: BUSL-1.1
// docs/BrawlerCameraDirectorTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/DAttackCamera.h"
#include "OGBrawler/Presentation/BrawlerCameraDirector.h"
#include "OGBrawler/Presentation/OrbitCameraView.h"

#include "glm/geometric.hpp"
#include "glm/gtc/quaternion.hpp"
#include "glm/vec2.hpp"
#include "glm/vec3.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <optional>
#include <vector>

#if __has_include("Math/UnrealMathUtility.h")
#include "CoreMinimal.h"
#include "OGBrawlerUnreal/CameraMathUImpl.h"
#define OG_CAMERA_DIRECTOR_TEST_HAS_UNREAL_MATH 1
#else
#define OG_CAMERA_DIRECTOR_TEST_HAS_UNREAL_MATH 0
#endif

namespace brawlerCameraDirectorTest
{
using brawlerCameraDirector::CameraView;
using GlmDirector = brawlerCameraDirector::Director<brawlerCameraDirector::GlmCameraMath>;

constexpr float kDeltaSeconds = 1.f / 60.f;
constexpr int kFrames = 240;
constexpr double kPi = 3.14159265358979323846;

constexpr std::uint64_t kGoldenSolo = 0xd6487961352f3fe9ull;
constexpr std::uint64_t kGoldenSharedTwo = 0x838c1312e98966e5ull;
constexpr std::uint64_t kGoldenSharedFour = 0x3d788adcab73f55aull;
constexpr std::uint64_t kGoldenSoloSharedSolo = 0x5964c33826b7eeeaull;
constexpr std::uint64_t kGoldenSoloInvertedMouseX = 0xe22a3abb1f02900cull;

struct Hash
{
	std::uint64_t value = 0xcbf29ce484222325ull;

	void bytes(const void* data, std::size_t size)
	{
		const unsigned char* p = static_cast<const unsigned char*>(data);
		for (std::size_t i = 0; i < size; ++i)
		{
			value ^= p[i];
			value *= 0x100000001b3ull;
		}
	}

	void f(float x) { bytes(&x, sizeof x); }

	void view(const std::optional<brawlerCameraDirector::View>& v)
	{
		const std::uint8_t present = v.has_value() ? 1u : 0u;
		bytes(&present, 1);
		if (!v.has_value())
			return;
		const std::uint8_t flags = static_cast<std::uint8_t>((v->mode == CameraView::Shared ? 1u : 0u)
			| (v->blending ? 2u : 0u) | (v->reseeded ? 4u : 0u));
		bytes(&flags, 1);
		f(v->eye.x); f(v->eye.y); f(v->eye.z);
		f(v->rotation.w); f(v->rotation.x); f(v->rotation.y); f(v->rotation.z);
		f(v->horizontalFovDeg); f(v->verticalFovDeg); f(v->boomLengthMetres);
	}
};

glm::vec3 walkPosition(std::uint64_t key, int frame)
{
	const float t = static_cast<float>(frame) * kDeltaSeconds;
	const float k = static_cast<float>(key);
	return glm::vec3(3.f * k + 1.5f * t, 0.9f, -2.f * k + std::sin(0.5f * t + k) * 4.f);
}

brawlerCameraDirector::LocalBrawler brawlerAt(std::uint64_t key, int frame)
{
	brawlerCameraDirector::LocalBrawler brawler;
	brawler.key = key;
	brawler.position = walkPosition(key, frame);
	brawler.boomPivot = brawler.position + glm::vec3(0.f, 0.6f, 0.f);
	const bool looking = frame >= 30 && frame < 90;
	const bool aiming = frame >= 120 && frame < 160;
	brawler.controls.blockLook = looking || aiming;
	brawler.controls.lookUnits = looking ? glm::vec2(4.f, frame < 60 ? 1.5f : -1.f) : glm::vec2(0.f);
	brawler.controls.aimStick = aiming ? glm::vec2(0.3f, -0.8f) : glm::vec2(0.f);
	if (frame >= 100)
	{
		const bool supported = frame < 140 || frame >= 200;
		brawler.ground = brawlerCameraDirector::SoloGround{ glm::normalize(glm::vec3(0.2f, 0.f, 1.f)), supported };
	}
	return brawler;
}

using Roster = std::function<std::vector<std::uint64_t>(int)>;

std::uint64_t runScript(const brawlerCameraDirector::Settings& settings, const Roster& roster,
	std::vector<std::optional<brawlerCameraDirector::View>>* views = nullptr)
{
	GlmDirector director(settings);
	Hash hash;
	for (int frame = 0; frame < kFrames; ++frame)
	{
		brawlerCameraDirector::FrameInput input;
		input.deltaSeconds = kDeltaSeconds;
		input.aspect = 16.f / 9.f;
		for (const std::uint64_t key : roster(frame))
			input.brawlers.push_back(brawlerAt(key, frame));
		const std::optional<brawlerCameraDirector::View> view = director.step(input);
		hash.view(view);
		if (views != nullptr)
			views->push_back(view);
	}
	return hash.value;
}

const Roster kSoloRoster = [](int) { return std::vector<std::uint64_t>{ 1u }; };
const Roster kSharedTwoRoster = [](int) { return std::vector<std::uint64_t>{ 1u, 2u }; };
const Roster kSharedFourRoster = [](int) { return std::vector<std::uint64_t>{ 1u, 2u, 3u, 4u }; };
const Roster kSoloSharedSoloRoster = [](int frame)
{
	if (frame >= 60 && frame < 150)
		return std::vector<std::uint64_t>{ 1u, 2u };
	return std::vector<std::uint64_t>{ 1u };
};

brawlerCameraDirector::Settings soloNudged()
{
	brawlerCameraDirector::Settings settings;
	settings.orbit.boomLengthAtTargetPitch = std::nextafter(settings.orbit.boomLengthAtTargetPitch, 1.e9f);
	return settings;
}

brawlerCameraDirector::Settings sharedNudged()
{
	brawlerCameraDirector::Settings settings;
	settings.iso.follow.posLerp = std::nextafter(settings.iso.follow.posLerp, 1.e9f);
	return settings;
}

glm::dvec3 simOfUe(double x, double y, double z)
{
	return glm::dvec3(y, z, -x);
}

struct HandSpringArm
{
	glm::dvec3 eye;
	glm::dvec3 forward;
	glm::dvec3 right;
	glm::dvec3 up;
};

HandSpringArm handSpringArm(double viewPitchDeg, double viewYawDeg, double boomCm, const glm::dvec3& pivotSim)
{
	const double pitch = -viewPitchDeg * kPi / 180.0;
	const double yaw = viewYawDeg * kPi / 180.0;
	const glm::dvec3 forwardUe(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch));
	const glm::dvec3 rightUe(-std::sin(yaw), std::cos(yaw), 0.0);
	const glm::dvec3 upUe = glm::cross(forwardUe, rightUe);
	const glm::dvec3 pivotUe(-pivotSim.z * 100.0, pivotSim.x * 100.0, pivotSim.y * 100.0);
	const glm::dvec3 eyeUe = pivotUe - forwardUe * boomCm;
	HandSpringArm arm;
	arm.eye = simOfUe(eyeUe.x, eyeUe.y, eyeUe.z) / 100.0;
	arm.forward = simOfUe(forwardUe.x, forwardUe.y, forwardUe.z);
	arm.right = simOfUe(rightUe.x, rightUe.y, rightUe.z);
	arm.up = simOfUe(upUe.x, upUe.y, upUe.z);
	return arm;
}

void checkNear(const glm::vec3& actual, const glm::dvec3& expected, double tolerance)
{
	INFO("actual (" << actual.x << ", " << actual.y << ", " << actual.z << ") expected (" << expected.x << ", " << expected.y << ", "
		<< expected.z << ")");
	CHECK(std::abs(static_cast<double>(actual.x) - expected.x) <= tolerance);
	CHECK(std::abs(static_cast<double>(actual.y) - expected.y) <= tolerance);
	CHECK(std::abs(static_cast<double>(actual.z) - expected.z) <= tolerance);
}

std::uint32_t bitsOf(float x)
{
	std::uint32_t bits = 0u;
	std::memcpy(&bits, &x, sizeof bits);
	return bits;
}

std::uint64_t bitsOf(double x)
{
	std::uint64_t bits = 0u;
	std::memcpy(&bits, &x, sizeof bits);
	return bits;
}
} // namespace brawlerCameraDirectorTest

using namespace brawlerCameraDirectorTest;

TEST_CASE("BrawlerCameraDirector.TheSettingsDefaultsAreTheShippedValuesAndTheSightReadout", "[CharacterViz][CameraDirector]")
{
	const brawlerCameraDirector::Settings settings;
	CHECK(settings.iso.pitchDeg == -60.f);
	CHECK(settings.iso.yawDeg == 0.f);
	CHECK(settings.iso.framing.fovDeg == 11.33f);
	CHECK(settings.iso.framing.fovAxis == dAttackCameraBehaviour::kFovAxis);
	CHECK(settings.iso.framing.marginH == 400.f);
	CHECK(settings.iso.framing.marginV == 300.f);
	CHECK(settings.iso.framing.minDist == 2000.f);
	CHECK(settings.iso.framing.maxDist == 25000.f);
	CHECK(settings.iso.matchSolo);
	CHECK(settings.iso.follow.deadzone == 100.f);
	CHECK(settings.iso.follow.stopCm == 10.f);
	CHECK(settings.iso.follow.posLerp == 6.f);
	CHECK(settings.viewBlendSeconds == 0.25f);
	CHECK_FALSE(settings.invertMouseX);

	const float aspect = 16.f / 9.f;
	const dAttackCameraBehaviour::CameraSight sight = dAttackCameraBehaviour::cameraSight(settings.orbit, settings.iso.matchSolo,
		settings.iso.framing, aspect, 0.f, 0.f);
	CHECK(std::abs(sight.soloBoom / 100.f - 25.000f) <= 0.0005f);
	CHECK(std::abs(sight.soloHorizontalFovDeg - 65.810f) <= 0.0005f);
	CHECK(std::abs(sight.soloVerticalFovDeg - 40.000f) <= 0.0005f);
	CHECK(std::abs(dAttackCameraBehaviour::horizontalFovDeg(settings.orbit.fovDegAtHorizon, settings.orbit.fovAxis, aspect) - 89.160f)
		<= 0.0005f);
	CHECK(std::abs(dAttackCameraBehaviour::horizontalFovDeg(sight.iso.fovDeg, sight.iso.fovAxis, aspect) - 65.810f) <= 0.0005f);
	CHECK(std::abs(sight.iso.marginH / 100.f - 16.176f) <= 0.0005f);
	CHECK(std::abs(sight.iso.marginV / 100.f - 9.099f) <= 0.0005f);
}

TEST_CASE("BrawlerCameraDirector.NoLocalBrawlerHasNoViewOneIsSoloTwoOrMoreAreShared", "[CharacterViz][CameraDirector]")
{
	CHECK_FALSE(brawlerCameraDirector::viewFor(0u).has_value());
	CHECK(brawlerCameraDirector::viewFor(1u) == CameraView::Solo);
	CHECK(brawlerCameraDirector::viewFor(2u) == CameraView::Shared);
	CHECK(brawlerCameraDirector::viewFor(4u) == CameraView::Shared);
}

TEST_CASE("BrawlerCameraDirector.TheSoloCameraReseedsOnlyWhenLeavingTheSharedViewWithNoBlendToItPending", "[CharacterViz][CameraDirector]")
{
	int reseeds = 0;
	for (int bits = 0; bits < 8; ++bits)
	{
		const bool own = (bits & 1) != 0;
		const bool shared = (bits & 2) != 0;
		const bool pending = (bits & 4) != 0;
		const bool reseed = brawlerCameraDirector::reseedsSoloCamera(own, shared, pending);
		CHECK(reseed == (own && shared && !pending));
		reseeds += reseed ? 1 : 0;
	}
	CHECK(reseeds == 1);
}

TEST_CASE("BrawlerCameraDirector.GoldenSolo", "[CharacterViz][CameraDirector]")
{
	std::vector<std::optional<brawlerCameraDirector::View>> views;
	CHECK(runScript(brawlerCameraDirector::Settings{}, kSoloRoster, &views) == kGoldenSolo);
	CHECK(runScript(soloNudged(), kSoloRoster) != kGoldenSolo);
	REQUIRE(views.size() == static_cast<std::size_t>(kFrames));
	REQUIRE((views[29].has_value() && views[89].has_value() && views[119].has_value() && views[159].has_value()));
	CHECK(views[89]->boomLengthMetres < views[29]->boomLengthMetres);
	CHECK(views[159]->rotation != views[119]->rotation);
}

TEST_CASE("BrawlerCameraDirector.GoldenSoloWithInvertedMouseX", "[CharacterViz][CameraDirector]")
{
	brawlerCameraDirector::Settings inverted;
	inverted.invertMouseX = true;
	CHECK(runScript(inverted, kSoloRoster) == kGoldenSoloInvertedMouseX);
	CHECK(kGoldenSoloInvertedMouseX != kGoldenSolo);
}

TEST_CASE("BrawlerCameraDirector.GoldenSharedWithTwoBrawlers", "[CharacterViz][CameraDirector]")
{
	CHECK(runScript(brawlerCameraDirector::Settings{}, kSharedTwoRoster) == kGoldenSharedTwo);
	CHECK(runScript(sharedNudged(), kSharedTwoRoster) != kGoldenSharedTwo);
}

TEST_CASE("BrawlerCameraDirector.GoldenSharedWithFourBrawlers", "[CharacterViz][CameraDirector]")
{
	CHECK(runScript(brawlerCameraDirector::Settings{}, kSharedFourRoster) == kGoldenSharedFour);
	CHECK(runScript(sharedNudged(), kSharedFourRoster) != kGoldenSharedFour);
}

TEST_CASE("BrawlerCameraDirector.GoldenSoloSharedSolo", "[CharacterViz][CameraDirector]")
{
	CHECK(runScript(brawlerCameraDirector::Settings{}, kSoloSharedSoloRoster) == kGoldenSoloSharedSolo);
	CHECK(runScript(soloNudged(), kSoloSharedSoloRoster) != kGoldenSoloSharedSolo);
	CHECK(runScript(sharedNudged(), kSoloSharedSoloRoster) != kGoldenSoloSharedSolo);
}

TEST_CASE("BrawlerCameraDirector.GoldenSurvey", "[.][CameraDirectorSurvey]")
{
	std::printf("solo 0x%016llxull\n", static_cast<unsigned long long>(runScript(brawlerCameraDirector::Settings{}, kSoloRoster)));
	std::printf("sharedTwo 0x%016llxull\n",
		static_cast<unsigned long long>(runScript(brawlerCameraDirector::Settings{}, kSharedTwoRoster)));
	std::printf("sharedFour 0x%016llxull\n",
		static_cast<unsigned long long>(runScript(brawlerCameraDirector::Settings{}, kSharedFourRoster)));
	std::printf("soloSharedSolo 0x%016llxull\n",
		static_cast<unsigned long long>(runScript(brawlerCameraDirector::Settings{}, kSoloSharedSoloRoster)));
	brawlerCameraDirector::Settings inverted;
	inverted.invertMouseX = true;
	std::printf("soloInvertedMouseX 0x%016llxull\n", static_cast<unsigned long long>(runScript(inverted, kSoloRoster)));
}

TEST_CASE("BrawlerCameraDirector.AJoinSwitchesToSharedOnTheSecondBrawlersFirstPose", "[CharacterViz][CameraDirector]")
{
	std::vector<std::optional<brawlerCameraDirector::View>> views;
	runScript(brawlerCameraDirector::Settings{}, kSoloSharedSoloRoster, &views);
	for (int frame = 0; frame < 60; ++frame)
	{
		REQUIRE(views[frame].has_value());
		CHECK(views[frame]->mode == CameraView::Solo);
		CHECK_FALSE(views[frame]->blending);
	}
	REQUIRE(views[60].has_value());
	CHECK(views[60]->mode == CameraView::Shared);
	CHECK(views[60]->blending);
	CHECK(views[60]->boomLengthMetres == 0.f);
	const int blendFrames = static_cast<int>(std::ceil(0.25f / kDeltaSeconds));
	CHECK_FALSE(views[60 + blendFrames]->blending);
	CHECK(views[60 + blendFrames]->mode == CameraView::Shared);
}

TEST_CASE("BrawlerCameraDirector.ALeaveSwitchesToSoloAndReseedsTheSoloCamera", "[CharacterViz][CameraDirector]")
{
	std::vector<std::optional<brawlerCameraDirector::View>> views;
	runScript(brawlerCameraDirector::Settings{}, kSoloSharedSoloRoster, &views);
	int reseeds = 0;
	for (const auto& view : views)
		reseeds += view.has_value() && view->reseeded ? 1 : 0;
	CHECK(reseeds == 1);
	REQUIRE(views[150].has_value());
	CHECK(views[150]->reseeded);
	CHECK(views[150]->mode == CameraView::Solo);
	CHECK(views[150]->blending);
	CHECK(views[150]->boomLengthMetres > 0.f);
	CHECK_FALSE(views[239]->blending);
}

TEST_CASE("BrawlerCameraDirector.ARefusedJoinStaysSolo", "[CharacterViz][CameraDirector]")
{
	std::vector<std::optional<brawlerCameraDirector::View>> refused;
	CHECK(runScript(brawlerCameraDirector::Settings{}, kSoloRoster, &refused) == kGoldenSolo);
	for (std::size_t frame = 0; frame < refused.size(); ++frame)
	{
		REQUIRE(refused[frame].has_value());
		CHECK(refused[frame]->mode == CameraView::Solo);
		CHECK_FALSE(refused[frame]->blending);
		CHECK_FALSE(refused[frame]->reseeded);
	}
}

TEST_CASE("BrawlerCameraDirector.TheSoloEyeIsOrbitCameraViewsEyeOfTheBoom", "[CharacterViz][CameraDirector]")
{
	GlmDirector director;
	brawlerCameraDirector::FrameInput input;
	input.deltaSeconds = kDeltaSeconds;
	input.brawlers.push_back(brawlerAt(1u, 0));
	const std::optional<brawlerCameraDirector::View> view = director.step(input);
	REQUIRE(view.has_value());
	const brawlerCameraDirector::SoloSeed seed =
		brawlerCameraDirector::soloSeed(director.settings().iso.pitchDeg, director.settings().iso.yawDeg, director.settings().orbit);
	const brawlerCameraDirector::SoloBoom boom =
		brawlerCameraDirector::soloBoom(seed.state, seed.targetPitchDeg, director.settings().orbit, input.aspect);
	const orbitCameraView::EyePose pose =
		orbitCameraView::eyePose(boom.view.pitchDeg, boom.view.yawDeg, boom.armLength, input.brawlers.front().boomPivot);
	checkNear(view->eye, glm::dvec3(pose.eye), 1.e-4);
	checkNear(view->rotation * glm::vec3(0.f, 0.f, -1.f), glm::dvec3(pose.forward), 1.e-5);
	CHECK(view->boomLengthMetres * 100.f == boom.armLength);
	CHECK(view->horizontalFovDeg == boom.renderedFovDeg);
}

TEST_CASE("BrawlerCameraDirector.OrbitCameraViewIsUnrealsSpringArmEndAtFourCorners", "[CharacterViz][CameraDirector]")
{
	const glm::vec3 pivot(3.5f, 7.25f, -11.f);
	const struct
	{
		float pitchDeg;
		float yawDeg;
		float boomCm;
	} corners[] = { { 10.f, 0.f, 2500.f }, { 80.f, 90.f, 550.f }, { 45.f, -135.f, 1200.f }, { 60.f, 200.f, 2500.f } };
	for (const auto& corner : corners)
	{
		INFO("pitch " << corner.pitchDeg << " yaw " << corner.yawDeg);
		const orbitCameraView::EyePose pose = orbitCameraView::eyePose(corner.pitchDeg, corner.yawDeg, corner.boomCm, pivot);
		const HandSpringArm arm = handSpringArm(corner.pitchDeg, corner.yawDeg, corner.boomCm, glm::dvec3(pivot));
		checkNear(pose.eye, arm.eye, 1.e-4);
		checkNear(pose.forward, arm.forward, 1.e-6);
		checkNear(pose.rotation * glm::vec3(0.f, 0.f, -1.f), arm.forward, 1.e-5);
		checkNear(pose.rotation * glm::vec3(1.f, 0.f, 0.f), arm.right, 1.e-5);
		checkNear(pose.rotation * glm::vec3(0.f, 1.f, 0.f), arm.up, 1.e-5);
		CHECK(std::abs(glm::length(pose.eye - pivot) * 100.f - corner.boomCm) <= 0.05f);
		CHECK(arm.up.y > 0.0);
	}
}

#if OG_CAMERA_DIRECTOR_TEST_HAS_UNREAL_MATH
TEST_CASE("BrawlerCameraDirector.TheGlmPolicyFramesAGroupBitForBitAsUnrealsKernels", "[CharacterViz][CameraDirector]")
{
	using brawlerCameraDirector::GlmCameraMath;
	using cameraMathUImpl::UnrealCameraMath;
	const brawlerCameraDirector::Settings settings;
	const brawlerCameraDirector::SharedLens lens =
		brawlerCameraDirector::sharedLens(settings.iso.matchSolo, settings.iso.framing, settings.orbit, 16.f / 9.f);
	const double rotators[][2] = { { -60.0, 0.0 }, { -45.0, 30.0 }, { -75.5, -120.25 }, { -10.0, 359.0 } };
	int compared = 0;
	for (const auto& rotator : rotators)
	{
		const FQuat ueQuat = FRotator(rotator[0], rotator[1], 0.0).Quaternion();
		const GlmCameraMath::Quat glmQuat{ ueQuat.X, ueQuat.Y, ueQuat.Z, ueQuat.W };
		const GlmCameraMath::Quat glmOwn = GlmCameraMath::quatOfRotator(rotator[0], rotator[1], 0.0);
		CHECK(std::abs(glmOwn.X - ueQuat.X) <= 1.e-15);
		CHECK(std::abs(glmOwn.Y - ueQuat.Y) <= 1.e-15);
		CHECK(std::abs(glmOwn.Z - ueQuat.Z) <= 1.e-15);
		CHECK(std::abs(glmOwn.W - ueQuat.W) <= 1.e-15);
		for (int count = 1; count <= 4; ++count)
		{
			TArray<FVector> uePoints;
			GlmCameraMath::Points glmPoints;
			for (int i = 0; i < count; ++i)
			{
				const glm::dvec3 p(1234.5 * i - 777.25, -456.75 * i * i + 91.5, 88.0 + 17.125 * i);
				uePoints.Add(FVector(p.x, p.y, p.z));
				glmPoints.push_back(GlmCameraMath::Vector(p.x, p.y, p.z));
			}
			for (const bool tracking : { false, true })
			{
				const FVector ueCurrent(-300.5, 1200.25, 4500.0);
				const auto ue = brawlerCameraDirector::frameGroup<UnrealCameraMath>(uePoints, ueQuat, ueQuat.GetForwardVector(), ueCurrent,
					tracking, kDeltaSeconds, lens.framing, 16.f / 9.f, settings.iso.follow);
				const auto gl = brawlerCameraDirector::frameGroup<GlmCameraMath>(glmPoints, glmQuat, glmQuat.GetForwardVector(),
					GlmCameraMath::Vector(ueCurrent.X, ueCurrent.Y, ueCurrent.Z), tracking, kDeltaSeconds, lens.framing, 16.f / 9.f,
					settings.iso.follow);
				const FVector ueForward = ueQuat.GetForwardVector();
				const GlmCameraMath::Vector glmForward = glmQuat.GetForwardVector();
				CHECK(bitsOf(ueForward.X) == bitsOf(glmForward.X));
				CHECK(bitsOf(ueForward.Y) == bitsOf(glmForward.Y));
				CHECK(bitsOf(ueForward.Z) == bitsOf(glmForward.Z));
				CHECK(bitsOf(ue.halfScreenH) == bitsOf(gl.halfScreenH));
				CHECK(bitsOf(ue.halfScreenV) == bitsOf(gl.halfScreenV));
				CHECK(bitsOf(ue.targetDistance) == bitsOf(gl.targetDistance));
				CHECK(bitsOf(ue.targetLocation.X) == bitsOf(gl.targetLocation.X));
				CHECK(bitsOf(ue.targetLocation.Y) == bitsOf(gl.targetLocation.Y));
				CHECK(bitsOf(ue.targetLocation.Z) == bitsOf(gl.targetLocation.Z));
				CHECK(ue.step.tracking == gl.step.tracking);
				CHECK(bitsOf(ue.step.position.x) == bitsOf(gl.step.position.x));
				CHECK(bitsOf(ue.step.position.y) == bitsOf(gl.step.position.y));
				CHECK(bitsOf(ue.step.position.z) == bitsOf(gl.step.position.z));
				++compared;
			}
		}
	}
	CHECK(compared == 32);
}
#endif

#endif
