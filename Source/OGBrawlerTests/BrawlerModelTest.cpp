// SPDX-License-Identifier: BUSL-1.1
// docs/BrawlerModelTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/CharacterVisualizationData.h"
#include "OGBrawler/Presentation/BrawlerModel.h"
#include "OGBrawler/Presentation/HumanoidTessellation.h"

#include <glm/gtc/constants.hpp>
#include <glm/gtc/quaternion.hpp>
#include "glm/geometric.hpp"
#include "glm/vec3.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace brawlerModelTest
{

constexpr std::int32_t kUnrealLatSegs = 12;
constexpr std::int32_t kUnrealLonSegs = 16;
constexpr std::size_t kUnrealVertices = 221;
constexpr std::size_t kUnrealTriangles = 384;
constexpr int kCountedTrianglesPerEllipsoid = 352;
constexpr float kCapsuleHalfHeight = 0.96f;
constexpr float kRideHeight = 0.1f;

glm::dvec3 handPoint(const glm::vec3& ue)
{
    return glm::dvec3(-static_cast<double>(ue.x), static_cast<double>(ue.z), -static_cast<double>(ue.y)) / 100.0;
}

glm::dvec3 handDirection(const glm::vec3& ue)
{
    return glm::dvec3(-static_cast<double>(ue.x), static_cast<double>(ue.z), -static_cast<double>(ue.y));
}

double distance(const glm::vec3& a, const glm::dvec3& b)
{
    return glm::length(glm::dvec3(a) - b);
}

struct WindingCount
{
    int along = 0;
    int opposite = 0;
    int skipped = 0;
};

template <class Position, class Normal>
WindingCount countWinding(std::size_t triangleCount, Position position, Normal normal)
{
    double largest = 0.0;
    for (std::size_t t = 0; t < triangleCount; ++t)
    {
        const glm::dvec3 a = position(t, 0), b = position(t, 1), c = position(t, 2);
        largest = std::max(largest, glm::length(glm::cross(b - a, c - a)));
    }
    WindingCount count;
    for (std::size_t t = 0; t < triangleCount; ++t)
    {
        const glm::dvec3 a = position(t, 0), b = position(t, 1), c = position(t, 2);
        const glm::dvec3 cross = glm::cross(b - a, c - a);
        if (glm::length(cross) < 1e-6 * largest)
        {
            ++count.skipped;
            continue;
        }
        const glm::dvec3 normalSum = normal(t, 0) + normal(t, 1) + normal(t, 2);
        if (glm::dot(cross, normalSum) > 0.0)
        {
            ++count.along;
        }
        else
        {
            ++count.opposite;
        }
    }
    return count;
}

WindingCount countModelWinding(const brawlerModel::BrawlerModel& model, const brawlerModel::ModelSection& section)
{
    const auto vertexOf = [&](std::size_t t, std::size_t k) { return model.indices[section.firstIndex + 3 * t + k]; };
    return countWinding(section.indexCount / 3,
        [&](std::size_t t, std::size_t k) { return glm::dvec3(model.positions[vertexOf(t, k)]); },
        [&](std::size_t t, std::size_t k) { return glm::dvec3(model.normals[vertexOf(t, k)]); });
}

WindingCount countAuthoredWinding(const humanoidTessellation::SectionGeometry& g)
{
    const auto vertexOf = [&](std::size_t t, std::size_t k) { return static_cast<std::size_t>(g.triangles[3 * t + k]); };
    return countWinding(g.triangles.size() / 3,
        [&](std::size_t t, std::size_t k) { return glm::dvec3(g.vertices[vertexOf(t, k)]); },
        [&](std::size_t t, std::size_t k) { return glm::dvec3(g.normals[vertexOf(t, k)]); });
}

humanoidTessellation::SectionGeometry unrealSection(std::size_t s)
{
    const HumanoidVisualization viz = humanoidVisualizationDefaults::buildDefault();
    const EllipsoidPart* const parts[3] = { &viz.head, &viz.torso, &viz.legs };
    humanoidTessellation::SectionGeometry g;
    humanoidTessellation::buildEllipsoidSection(*parts[s], kUnrealLatSegs, kUnrealLonSegs, g);
    return g;
}

ConvexHullPart chiralHull()
{
    ConvexHullPart hull;
    hull.corners = { glm::vec3(0.f, 0.f, 0.f), glm::vec3(10.f, 0.f, 0.f), glm::vec3(0.f, 20.f, 0.f), glm::vec3(0.f, 0.f, 30.f) };
    hull.triangles = { 0u, 1u, 2u, 0u, 3u, 1u, 0u, 2u, 3u, 1u, 3u, 2u };
    return hull;
}

TaperedCylinderPart cylinder(int segments)
{
    TaperedCylinderPart part;
    part.localOffset = glm::vec3(-4.f, 6.f, 90.f);
    part.localRotation = glm::normalize(glm::quat(0.8f, -0.2f, 0.4f, 0.1f));
    part.topRadius = 5.f;
    part.bottomRadius = 8.f;
    part.height = 20.f;
    part.segments = segments;
    return part;
}

} // namespace brawlerModelTest

using namespace brawlerModelTest;

TEST_CASE("BrawlerModel.HasThreeSectionsOf221VerticesAnd384Triangles", "[CharacterViz][BrawlerModel]")
{
    const brawlerModel::BrawlerModel model
        = brawlerModel::buildBrawlerModel(humanoidVisualizationDefaults::buildDefault(), kCapsuleHalfHeight, kRideHeight);
    REQUIRE(model.positions.size() == 3 * kUnrealVertices);
    REQUIRE(model.normals.size() == 3 * kUnrealVertices);
    REQUIRE(model.uvs.size() == 3 * kUnrealVertices);
    REQUIRE(model.tangents.size() == 3 * kUnrealVertices);
    REQUIRE(model.indices.size() == 3 * 3 * kUnrealTriangles);
    for (std::size_t s = 0; s < brawlerModel::kSectionCount; ++s)
    {
        CAPTURE(s);
        CHECK(model.sections[s].firstVertex == s * kUnrealVertices);
        CHECK(model.sections[s].vertexCount == kUnrealVertices);
        CHECK(model.sections[s].firstIndex == s * 3 * kUnrealTriangles);
        CHECK(model.sections[s].indexCount == 3 * kUnrealTriangles);
    }
    for (const std::uint32_t index : model.indices)
    {
        CHECK(index < model.positions.size());
    }
}

TEST_CASE("BrawlerModel.EveryVertexIsTheConvertedUnrealVertex", "[CharacterViz][BrawlerModel]")
{
    const brawlerModel::BrawlerModel model
        = brawlerModel::buildBrawlerModel(humanoidVisualizationDefaults::buildDefault(), kCapsuleHalfHeight, kRideHeight);
    int compared = 0;
    for (std::size_t s = 0; s < brawlerModel::kSectionCount; ++s)
    {
        const humanoidTessellation::SectionGeometry ue = unrealSection(s);
        const brawlerModel::ModelSection& section = model.sections[s];
        REQUIRE(ue.vertices.size() == section.vertexCount);
        for (std::size_t v = 0; v < ue.vertices.size(); ++v)
        {
            CAPTURE(s, v);
            const std::size_t m = section.firstVertex + v;
            CHECK(distance(model.positions[m], handPoint(ue.vertices[v])) <= 1e-6);
            CHECK(distance(model.normals[m], handDirection(ue.normals[v])) <= 1e-6);
            CHECK(distance(glm::vec3(model.tangents[m]), handDirection(ue.tangents[v].tangentX)) <= 1e-6);
            CHECK(model.uvs[m].x == ue.uvs[v].x);
            CHECK(model.uvs[m].y == ue.uvs[v].y);
            ++compared;
        }
        REQUIRE(ue.triangles.size() == section.indexCount);
        for (std::size_t i = 0; i < ue.triangles.size(); ++i)
        {
            CAPTURE(s, i);
            CHECK(model.indices[section.firstIndex + i] == section.firstVertex + static_cast<std::uint32_t>(ue.triangles[i]));
        }
    }
    CHECK(compared == static_cast<int>(3 * kUnrealVertices));
}

TEST_CASE("BrawlerModel.SectionsMeasureTheirAuthoredPartsWithin1mm", "[CharacterViz][BrawlerModel]")
{
    const HumanoidVisualization viz = humanoidVisualizationDefaults::buildDefault();
    const EllipsoidPart* const parts[3] = { &viz.head, &viz.torso, &viz.legs };
    const brawlerModel::BrawlerModel model = brawlerModel::buildBrawlerModel(viz, kCapsuleHalfHeight, kRideHeight);
    for (std::size_t s = 0; s < brawlerModel::kSectionCount; ++s)
    {
        CAPTURE(s);
        const brawlerModel::ModelSection& section = model.sections[s];
        glm::dvec3 lo(std::numeric_limits<double>::max()), hi(std::numeric_limits<double>::lowest());
        for (std::uint32_t v = section.firstVertex; v < section.firstVertex + section.vertexCount; ++v)
        {
            lo = glm::min(lo, glm::dvec3(model.positions[v]));
            hi = glm::max(hi, glm::dvec3(model.positions[v]));
        }
        const humanoidTessellation::SectionGeometry ue = unrealSection(s);
        glm::dvec3 ueLo(std::numeric_limits<double>::max()), ueHi(std::numeric_limits<double>::lowest());
        for (const glm::vec3& p : ue.vertices)
        {
            ueLo = glm::min(ueLo, handPoint(p));
            ueHi = glm::max(ueHi, handPoint(p));
        }
        const glm::vec3 r = parts[s]->radii;
        const glm::dvec3 authoredExtent(2.0 * r.x / 100.0, 2.0 * r.z / 100.0, 2.0 * r.y / 100.0);
        CHECK(glm::length((hi - lo) - (ueHi - ueLo)) <= 1e-3);
        CHECK(glm::length((hi + lo) * 0.5 - (ueHi + ueLo) * 0.5) <= 1e-3);
        CHECK(glm::length((hi - lo) - authoredExtent) <= 1e-3);
        CHECK(glm::length((hi + lo) * 0.5 - handPoint(parts[s]->localOffset)) <= 1e-3);
    }
}

TEST_CASE("BrawlerModel.FrontFacesAreCounterClockwiseInTheSimFrame", "[CharacterViz][BrawlerModel]")
{
    const brawlerModel::BrawlerModel model
        = brawlerModel::buildBrawlerModel(humanoidVisualizationDefaults::buildDefault(), kCapsuleHalfHeight, kRideHeight);
    for (std::size_t s = 0; s < brawlerModel::kSectionCount; ++s)
    {
        CAPTURE(s);
        const WindingCount sim = countModelWinding(model, model.sections[s]);
        CHECK(sim.along == kCountedTrianglesPerEllipsoid);
        CHECK(sim.opposite == 0);
        const WindingCount ue = countAuthoredWinding(unrealSection(s));
        CHECK(ue.opposite == kCountedTrianglesPerEllipsoid);
        CHECK(ue.along == 0);
    }
}

TEST_CASE("BrawlerModel.AChiralHullKeepsItsHandednessThroughTheConversion", "[CharacterViz][BrawlerModel]")
{
    humanoidTessellation::SectionGeometry hull;
    humanoidTessellation::buildConvexHullSection(chiralHull(), hull);
    brawlerModel::BrawlerModel model;
    const brawlerModel::ModelSection section = brawlerModel::appendAuthoredSection(hull, model);
    REQUIRE(section.vertexCount == 12u);

    for (std::size_t v = 0; v < hull.vertices.size(); ++v)
    {
        CAPTURE(v);
        CHECK(distance(model.positions[v], handPoint(hull.vertices[v])) <= 1e-6);
    }
    bool sawLeft = false, sawForward = false, sawUp = false;
    for (const glm::vec3& p : model.positions)
    {
        sawLeft = sawLeft || distance(p, glm::dvec3(-0.10, 0.0, 0.0)) <= 1e-6;
        sawForward = sawForward || distance(p, glm::dvec3(0.0, 0.0, -0.20)) <= 1e-6;
        sawUp = sawUp || distance(p, glm::dvec3(0.0, 0.30, 0.0)) <= 1e-6;
    }
    CHECK(sawLeft);
    CHECK(sawForward);
    CHECK(sawUp);

    const glm::dvec3 hullCentre = handPoint(glm::vec3(2.5f, 5.f, 7.5f));
    for (std::size_t t = 0; t < 4; ++t)
    {
        CAPTURE(t);
        const glm::dvec3 a(model.positions[model.indices[3 * t]]);
        const glm::dvec3 b(model.positions[model.indices[3 * t + 1]]);
        const glm::dvec3 c(model.positions[model.indices[3 * t + 2]]);
        const glm::dvec3 n(model.normals[model.indices[3 * t]]);
        CHECK(glm::dot(n, (a + b + c) / 3.0 - hullCentre) > 0.0);
    }
    const WindingCount sim = countModelWinding(model, section);
    CHECK(sim.along == 4);
    CHECK(sim.opposite == 0);
}

TEST_CASE("BrawlerModel.ATaperedCylinderConvertsWithCounterClockwiseFrontFaces", "[CharacterViz][BrawlerModel]")
{
    for (const int segments : { 2, 3, 16 })
    {
        CAPTURE(segments);
        humanoidTessellation::SectionGeometry g;
        humanoidTessellation::buildTaperedCylinderSection(cylinder(segments), g);
        brawlerModel::BrawlerModel model;
        const brawlerModel::ModelSection section = brawlerModel::appendAuthoredSection(g, model);
        const int s = std::max(segments, 3);
        const WindingCount sim = countModelWinding(model, section);
        CHECK(sim.along == 4 * s);
        CHECK(sim.opposite == 0);
        CHECK(sim.skipped == 0);
    }
}

TEST_CASE("BrawlerModel.TheTangentSignKeepsUnrealsBitangent", "[CharacterViz][BrawlerModel]")
{
    const brawlerModel::BrawlerModel model
        = brawlerModel::buildBrawlerModel(humanoidVisualizationDefaults::buildDefault(), kCapsuleHalfHeight, kRideHeight);
    for (std::size_t s = 0; s < brawlerModel::kSectionCount; ++s)
    {
        const humanoidTessellation::SectionGeometry ue = unrealSection(s);
        for (std::size_t v = 0; v < ue.vertices.size(); ++v)
        {
            CAPTURE(s, v);
            const std::size_t m = model.sections[s].firstVertex + v;
            const glm::dvec3 ueBitangent = glm::cross(glm::dvec3(ue.normals[v]), glm::dvec3(ue.tangents[v].tangentX))
                * (ue.tangents[v].flipTangentY ? -1.0 : 1.0);
            const glm::dvec3 simBitangent
                = glm::cross(glm::dvec3(model.normals[m]), glm::dvec3(glm::vec3(model.tangents[m]))) * static_cast<double>(model.tangents[m].w);
            CHECK(model.tangents[m].w == -1.f);
            CHECK(glm::length(simBitangent - handDirection(glm::vec3(ueBitangent))) <= 1e-5);
        }
    }
}

TEST_CASE("BrawlerModel.TheRootToModelOffsetDropsByHalfHeightPlusRideHeight", "[CharacterViz][BrawlerModel]")
{
    const brawlerModel::BrawlerModel model
        = brawlerModel::buildBrawlerModel(humanoidVisualizationDefaults::buildDefault(), kCapsuleHalfHeight, kRideHeight);
    CHECK(model.rootToModelOffset.x == 0.f);
    CHECK(model.rootToModelOffset.y == -(kCapsuleHalfHeight + kRideHeight));
    CHECK(model.rootToModelOffset.z == 0.f);
    const brawlerModel::ModelSection& head = model.sections[0];
    double lo = std::numeric_limits<double>::max(), hi = std::numeric_limits<double>::lowest();
    for (std::uint32_t v = head.firstVertex; v < head.firstVertex + head.vertexCount; ++v)
    {
        lo = std::min(lo, static_cast<double>(model.positions[v].y));
        hi = std::max(hi, static_cast<double>(model.positions[v].y));
    }
    CHECK(std::abs((lo + hi) * 0.5 + static_cast<double>(model.rootToModelOffset.y) - (1.70 - 1.06)) <= 1e-3);
}

TEST_CASE("HumanoidTessellation.TheBuildersKeepUnrealsCountsAndWinding", "[CharacterViz][BrawlerModel]")
{
    for (std::size_t s = 0; s < 3; ++s)
    {
        CAPTURE(s);
        const humanoidTessellation::SectionGeometry g = unrealSection(s);
        CHECK(g.vertices.size() == kUnrealVertices);
        CHECK(g.normals.size() == kUnrealVertices);
        CHECK(g.uvs.size() == kUnrealVertices);
        CHECK(g.tangents.size() == kUnrealVertices);
        CHECK(g.triangles.size() == 3 * kUnrealTriangles);
        int northPoleZeroArea = 0;
        for (std::size_t t = 0; t < static_cast<std::size_t>(kUnrealLonSegs); ++t)
        {
            const glm::vec3 a = g.vertices[static_cast<std::size_t>(g.triangles[6 * t])];
            const glm::vec3 b = g.vertices[static_cast<std::size_t>(g.triangles[6 * t + 1])];
            const glm::vec3 c = g.vertices[static_cast<std::size_t>(g.triangles[6 * t + 2])];
            northPoleZeroArea += glm::length(glm::cross(b - a, c - a)) == 0.f ? 1 : 0;
        }
        CHECK(northPoleZeroArea == kUnrealLonSegs);
    }

    humanoidTessellation::SectionGeometry hull;
    humanoidTessellation::buildConvexHullSection(chiralHull(), hull);
    CHECK(hull.vertices.size() == 12u);
    CHECK(hull.triangles.size() == 12u);
    const WindingCount hullWinding = countAuthoredWinding(hull);
    CHECK(hullWinding.opposite == 4);
    CHECK(hullWinding.along == 0);

    for (const int segments : { 2, 3, 16 })
    {
        CAPTURE(segments);
        humanoidTessellation::SectionGeometry g;
        humanoidTessellation::buildTaperedCylinderSection(cylinder(segments), g);
        const std::size_t n = static_cast<std::size_t>(std::max(segments, 3));
        CHECK(g.vertices.size() == 2 * (n + 1) + 2 * (n + 2));
        CHECK(g.triangles.size() == 3 * 4 * n);
        const WindingCount w = countAuthoredWinding(g);
        CHECK(w.opposite == static_cast<int>(4 * n));
        CHECK(w.along == 0);
    }
}

TEST_CASE("HumanoidTessellation.TheEllipsoidIsUnrealsFormulaWithTheLibmSineBitForBit", "[CharacterViz][BrawlerModel]")
{
    const HumanoidVisualization viz = humanoidVisualizationDefaults::buildDefault();
    const EllipsoidPart* const parts[3] = { &viz.head, &viz.torso, &viz.legs };
    int compared = 0;
    for (std::size_t s = 0; s < 3; ++s)
    {
        const humanoidTessellation::SectionGeometry g = unrealSection(s);
        const glm::vec3 radii = parts[s]->radii;
        const glm::quat rotation = parts[s]->localRotation;
        const glm::vec3 offset = parts[s]->localOffset;
        std::size_t k = 0;
        for (std::int32_t ring = 0; ring <= kUnrealLatSegs; ++ring)
        {
            const float v = static_cast<float>(ring) / static_cast<float>(kUnrealLatSegs);
            const float lat = v * glm::pi<float>();
            const float sinLat = std::sin(lat);
            const float cosLat = std::cos(lat);
            for (std::int32_t col = 0; col <= kUnrealLonSegs; ++col, ++k)
            {
                CAPTURE(s, ring, col);
                const float u = static_cast<float>(col) / static_cast<float>(kUnrealLonSegs);
                const float lon = u * 2.f * glm::pi<float>();
                const float sinLon = std::sin(lon);
                const float cosLon = std::cos(lon);
                const glm::vec3 dir(sinLat * cosLon, sinLat * sinLon, cosLat);
                const glm::vec3 localPos(dir.x * radii.x, dir.y * radii.y, dir.z * radii.z);
                const glm::vec3 localNormal = glm::normalize(glm::vec3(dir.x / radii.x, dir.y / radii.y, dir.z / radii.z));
                glm::vec3 localTangent(-sinLon * radii.x, cosLon * radii.y, 0.f);
                const float tangentLen = glm::length(localTangent);
                localTangent = (tangentLen > 1e-6f) ? (localTangent / tangentLen) : glm::vec3(1.f, 0.f, 0.f);
                const glm::vec3 position = rotation * localPos + offset;
                const glm::vec3 normal = rotation * localNormal;
                const glm::vec3 tangent = rotation * localTangent;
                REQUIRE(k < g.vertices.size());
                CHECK((g.vertices[k] == position));
                CHECK((g.normals[k] == normal));
                CHECK((g.tangents[k].tangentX == tangent));
                CHECK_FALSE(g.tangents[k].flipTangentY);
                CHECK(g.uvs[k].x == u);
                CHECK(g.uvs[k].y == v);
                ++compared;
            }
        }
    }
    CHECK(compared == static_cast<int>(3 * kUnrealVertices));
}

#endif // WITH_LOW_LEVEL_TESTS
