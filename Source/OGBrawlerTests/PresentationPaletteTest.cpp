// SPDX-License-Identifier: BUSL-1.1
// docs/PresentationPaletteTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/Presentation/VizPalette.h"
#include "OGBrawler/SimCharacterId.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ios>
#include <iterator>
#include <limits>
#include <type_traits>

#if __has_include("Math/UnrealMathUtility.h")
#include "CoreMinimal.h"
#include "OGBrawlerUnreal/VizPaletteUImpl.h"
#define OG_PRESENTATION_PALETTE_TEST_HAS_UNREAL 1
#else
#define OG_PRESENTATION_PALETTE_TEST_HAS_UNREAL 0
#endif

namespace presentationPaletteTest
{

using namespace vizPalette;

static_assert(Srgb8Color::kSpace == ColorSpace::Srgb);
static_assert(LinearColor::kSpace == ColorSpace::Linear);
static_assert(!std::is_convertible_v<Srgb8Color, LinearColor>);
static_assert(!std::is_convertible_v<LinearColor, Srgb8Color>);
static_assert(std::is_same_v<std::remove_cv_t<std::remove_extent_t<decltype(kVizColors)>>, Srgb8Color>);
static_assert(std::is_same_v<std::remove_cv_t<std::remove_extent_t<decltype(kBrawlerPalette)>>, LinearColor>);

struct UnrealSrgb
{
    const char*  name;
    std::uint8_t r;
    std::uint8_t g;
    std::uint8_t b;
};

constexpr UnrealSrgb kUnrealIdToColor[] = {
    { "FColor::Red",        255u,   0u,   0u },
    { "FColor::Green",        0u, 255u,   0u },
    { "FColor::Blue",         0u,   0u, 255u },
    { "FColor::Yellow",     255u, 255u,   0u },
    { "FColor::Cyan",         0u, 255u, 255u },
    { "FColor::Magenta",    255u,   0u, 255u },
    { "FColor::Orange",     243u, 156u,  18u },
    { "FColor::Purple",     169u,   7u, 228u },
    { "FColor::Turquoise",   26u, 188u, 156u },
    { "FColor::Emerald",     46u, 204u, 113u },
    { "FColor::Silver",     189u, 195u, 199u },
    { "FColor::Silver",     189u, 195u, 199u },
    { "FColor::White",      255u, 255u, 255u },
    { "FColor::Black",        0u,   0u,   0u },
    { "FColor(249, 205, 9)", 249u, 205u,   9u },
};
static_assert(std::size(kUnrealIdToColor) == 15u);

constexpr float kCharacterFilePalette[10][3] = {
    { 0.90f, 0.20f, 0.20f },
    { 0.20f, 0.45f, 0.95f },
    { 0.95f, 0.75f, 0.10f },
    { 0.20f, 0.75f, 0.35f },
    { 0.70f, 0.30f, 0.85f },
    { 0.15f, 0.80f, 0.80f },
    { 0.95f, 0.50f, 0.15f },
    { 0.95f, 0.45f, 0.70f },
    { 0.55f, 0.75f, 0.20f },
    { 0.45f, 0.35f, 0.75f },
};

std::uint32_t bitsOf(float value)
{
    std::uint32_t bits = 0u;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

bool sameSrgb(const Srgb8Color& color, std::uint8_t r, std::uint8_t g, std::uint8_t b, std::uint8_t a)
{
    return color.r == r && color.g == g && color.b == b && color.a == a;
}

TEST_CASE("VizPalette.TheFifteenVizColorsAreUnrealsIdToColorConstants", "[CharacterViz][VizPalette]")
{
    REQUIRE(kVizColorCount == std::size(kUnrealIdToColor));
    for (std::size_t id = 0u; id < kVizColorCount; ++id)
    {
        const UnrealSrgb& unreal = kUnrealIdToColor[id];
        INFO("color id " << id << " = " << unreal.name);
        CHECK(sameSrgb(kVizColors[id], unreal.r, unreal.g, unreal.b, 255u));
        CHECK(sameSrgb(vizColor(static_cast<unsigned int>(id)), unreal.r, unreal.g, unreal.b, 255u));
    }
}

TEST_CASE("VizPalette.AnIdPastTheTableDrawsOpaqueBlack", "[CharacterViz][VizPalette]")
{
    CHECK(sameSrgb(kVizColorFallback, 0u, 0u, 0u, 255u));
    for (const unsigned int id : { 15u, 16u, 255u, 1000u, std::numeric_limits<unsigned int>::max() })
    {
        INFO("color id " << id);
        CHECK(sameSrgb(vizColor(id), 0u, 0u, 0u, 255u));
    }
}

TEST_CASE("VizPalette.TheTenTintsAreTheCharacterFilesPaletteBitForBit", "[CharacterViz][VizPalette]")
{
    REQUIRE(kBrawlerPaletteCount == 10);
    REQUIRE(std::size(kBrawlerPalette) == std::size(kCharacterFilePalette));
    for (std::size_t i = 0u; i < std::size(kBrawlerPalette); ++i)
    {
        INFO("tint " << i);
        CHECK(bitsOf(kBrawlerPalette[i].r) == bitsOf(kCharacterFilePalette[i][0]));
        CHECK(bitsOf(kBrawlerPalette[i].g) == bitsOf(kCharacterFilePalette[i][1]));
        CHECK(bitsOf(kBrawlerPalette[i].b) == bitsOf(kCharacterFilePalette[i][2]));
        CHECK(bitsOf(kBrawlerPalette[i].a) == bitsOf(1.0f));
    }
}

TEST_CASE("VizPalette.TintIndexForWrapsTheSimIdOverTheTenTints", "[CharacterViz][VizPalette]")
{
    for (unsigned int id = 1u; id <= 25u; ++id)
    {
        INFO("sim id " << id);
        CHECK(tintIndexFor(static_cast<SimCharacterId>(id)) == static_cast<std::int32_t>((id - 1u) % 10u));
    }
    CHECK(tintIndexFor(SimCharacterId::None) == 5);
}

#if OG_PRESENTATION_PALETTE_TEST_HAS_UNREAL

FColor preMoveIdToColor(unsigned int id)
{
    switch (id)
    {
    case 0:
        return FColor::Red;
    case 1:
        return FColor::Green;
    case 2:
        return FColor::Blue;
    case 3:
        return FColor::Yellow;
    case 4:
        return FColor::Cyan;
    case 5:
        return FColor::Magenta;
    case 6:
        return FColor::Orange;
    case 7:
        return FColor::Purple;
    case 8:
        return FColor::Turquoise;
    case 9:
        return FColor::Emerald;
    case 10:
        return FColor::Silver;
    case 11:
        return FColor::Silver;
    case 12:
        return FColor::White;
    case 13:
        return FColor::Black;
    case 14:
        return FColor(249, 205, 9);
    default:
        return FColor::Black;
    }
}

const FLinearColor kPreMoveBrawlerPalette[] = {
    FLinearColor(0.90f, 0.20f, 0.20f),
    FLinearColor(0.20f, 0.45f, 0.95f),
    FLinearColor(0.95f, 0.75f, 0.10f),
    FLinearColor(0.20f, 0.75f, 0.35f),
    FLinearColor(0.70f, 0.30f, 0.85f),
    FLinearColor(0.15f, 0.80f, 0.80f),
    FLinearColor(0.95f, 0.50f, 0.15f),
    FLinearColor(0.95f, 0.45f, 0.70f),
    FLinearColor(0.55f, 0.75f, 0.20f),
    FLinearColor(0.45f, 0.35f, 0.75f),
};

FLinearColor preMoveBrawlerColor(SimCharacterId id)
{
    if (id == SimCharacterId::None)
        return FLinearColor::White;
    return kPreMoveBrawlerPalette[(toStorageKey(id) - 1u) % static_cast<unsigned int>(UE_ARRAY_COUNT(kPreMoveBrawlerPalette))];
}

bool sameBits(const FLinearColor& a, const FLinearColor& b)
{
    return bitsOf(a.R) == bitsOf(b.R) && bitsOf(a.G) == bitsOf(b.G) && bitsOf(a.B) == bitsOf(b.B) && bitsOf(a.A) == bitsOf(b.A);
}

TEST_CASE("VizPalette.UnrealReturnsThePreMoveColorForEveryIdAndSimId", "[CharacterViz][VizPalette]")
{
    int compared = 0;
    for (unsigned int id = 0u; id <= 15u; ++id)
    {
        const FColor before = preMoveIdToColor(id);
        const FColor after  = vizPaletteUImpl::vizColor(id);
        INFO("color id " << id << ": before (" << int(before.R) << ", " << int(before.G) << ", " << int(before.B) << ", "
             << int(before.A) << ") after (" << int(after.R) << ", " << int(after.G) << ", " << int(after.B) << ", "
             << int(after.A) << ")");
        CHECK(after == before);
        CHECK(after.ToPackedARGB() == before.ToPackedARGB());
        ++compared;
    }
    for (unsigned int simId = 0u; simId <= 11u; ++simId)
    {
        const SimCharacterId id = static_cast<SimCharacterId>(simId);
        const FLinearColor before = preMoveBrawlerColor(id);
        const FLinearColor after  = vizPaletteUImpl::brawlerColor(id);
        INFO("sim id " << simId << ": before (" << std::hexfloat << before.R << ", " << before.G << ", " << before.B << ", "
             << before.A << ") after (" << after.R << ", " << after.G << ", " << after.B << ", " << after.A << ")");
        CHECK(sameBits(after, before));
        ++compared;
    }
    CHECK(compared == 16 + 12);
}

#endif

} // namespace presentationPaletteTest

#endif // WITH_LOW_LEVEL_TESTS
