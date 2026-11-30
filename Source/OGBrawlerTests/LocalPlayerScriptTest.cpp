// SPDX-License-Identifier: BUSL-1.1
// docs/LocalPlayerScriptTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/LocalPlayers/LocalPlayerScript.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace localPlayerScriptTest
{

using namespace brawlerLocalPlayerScript;

struct ExpectedStep
{
    Op            op;
    std::uint32_t atMilliseconds;
};

std::vector<ExpectedStep> stepsOf(const Script& script)
{
    std::vector<ExpectedStep> steps;
    for (std::size_t i = 0u; i < script.count; ++i)
        steps.push_back(ExpectedStep{ script.steps[i].op, script.steps[i].atMilliseconds });
    return steps;
}

bool sameSteps(const std::vector<ExpectedStep>& a, const std::vector<ExpectedStep>& b)
{
    if (a.size() != b.size())
        return false;
    for (std::size_t i = 0u; i < a.size(); ++i)
    {
        if (a[i].op != b[i].op || a[i].atMilliseconds != b[i].atMilliseconds)
            return false;
    }
    return true;
}

struct RefusedCase
{
    std::string_view text;
    Refusal          refusal;
    std::size_t      index;
    std::string_view badToken;
};

} // namespace localPlayerScriptTest

TEST_CASE("LocalPlayerScript: accepted scripts parse to their steps", "[BrawlerJoinScreen][LocalPlayerScript]")
{
    using namespace brawlerLocalPlayerScript;
    using namespace localPlayerScriptTest;

    CHECK(parse("").off());
    CHECK(parse(" \t ").off());

    const Script example = parse("join@10;join@15;leave@30");
    REQUIRE(example.accepted());
    CHECK(sameSteps(stepsOf(example), { { Op::Join, 10'000u }, { Op::Join, 15'000u }, { Op::Leave, 30'000u } }));

    CHECK(sameSteps(stepsOf(parse(" join@0.5 ; leave@0.5 ;join@1.25 ")),
        { { Op::Join, 500u }, { Op::Leave, 500u }, { Op::Join, 1'250u } }));
    CHECK(sameSteps(stepsOf(parse("leave@0")), { { Op::Leave, 0u } }));
    CHECK(sameSteps(stepsOf(parse("join@3600")), { { Op::Join, kMaxMilliseconds } }));

    std::string sixteen;
    for (std::size_t i = 0u; i < kMaxSteps; ++i)
        sixteen += (i == 0u ? "" : ";") + std::string("join@") + std::to_string(i);
    CHECK(parse(sixteen).count == kMaxSteps);
}

TEST_CASE("LocalPlayerScript: a malformed script is refused and names its bad token", "[BrawlerJoinScreen][LocalPlayerScript]")
{
    using namespace brawlerLocalPlayerScript;
    using namespace localPlayerScriptTest;

    std::string seventeen;
    for (std::size_t i = 0u; i <= kMaxSteps; ++i)
        seventeen += (i == 0u ? "" : ";") + std::string("join@") + std::to_string(i);

    const std::vector<RefusedCase> cases = {
        { "join@10;jion@15;leave@30", Refusal::UnknownOp,    1u, "jion@15" },
        { "Join@10",                  Refusal::UnknownOp,    0u, "Join@10" },
        { "join@10;;leave@30",        Refusal::EmptyToken,   1u, "" },
        { "join@10;",                 Refusal::EmptyToken,   1u, "" },
        { "join",                     Refusal::NoTime,       0u, "join" },
        { "join@10;leave@",           Refusal::NoTime,       1u, "leave@" },
        { "join@ten",                 Refusal::BadTime,      0u, "join@ten" },
        { "join@-1",                  Refusal::BadTime,      0u, "join@-1" },
        { "join@.5",                  Refusal::BadTime,      0u, "join@.5" },
        { "join@5.",                  Refusal::BadTime,      0u, "join@5." },
        { "join@1.2345",              Refusal::BadTime,      0u, "join@1.2345" },
        { "join@1 0",                 Refusal::BadTime,      0u, "join@1 0" },
        { "join@3600.001",            Refusal::TimeTooLarge, 0u, "join@3600.001" },
        { "join@99999999999999999999", Refusal::TimeTooLarge, 0u, "join@99999999999999999999" },
        { "join@15;leave@10",         Refusal::OutOfOrder,   1u, "leave@10" },
        { seventeen,                  Refusal::TooManySteps, kMaxSteps, "join@16" },
    };

    for (const RefusedCase& refused : cases)
    {
        INFO("script: " << std::string(refused.text));
        const Script script = parse(refused.text);
        CHECK_FALSE(script.accepted());
        CHECK(script.refusal == refused.refusal);
        CHECK(script.badTokenIndex == refused.index);
        CHECK(std::string(refused.text.substr(script.badTokenOffset, script.badTokenLength)) == std::string(refused.badToken));
        CHECK(script.count == 0u);
        CHECK(dueStep(script, 0u, kMaxMilliseconds) == nullptr);
    }

    CHECK(std::string(refusalName(Refusal::UnknownOp)) == "UnknownOp");
    CHECK(std::string(refusalName(Refusal::TooManySteps)) == "TooManySteps");
}

TEST_CASE("LocalPlayerScript: steps fall due in order at their times", "[BrawlerJoinScreen][LocalPlayerScript]")
{
    using namespace brawlerLocalPlayerScript;
    using namespace localPlayerScriptTest;

    const Script script = parse("join@10;join@15;leave@30");
    REQUIRE(script.accepted());

    CHECK(dueStep(script, 0u, 9'999u) == nullptr);
    REQUIRE(dueStep(script, 0u, 10'000u) != nullptr);
    CHECK(dueStep(script, 0u, 10'000u) == &script.steps[0]);
    CHECK(dueStep(script, 1u, 14'999u) == nullptr);
    CHECK(dueStep(script, 1u, 40'000u) == &script.steps[1]);
    CHECK(dueStep(script, 2u, 30'000u)->op == Op::Leave);
    CHECK(dueStep(script, 3u, 40'000u) == nullptr);

    CHECK(dueStep(parse(""), 0u, kMaxMilliseconds) == nullptr);
}

TEST_CASE("LocalPlayerScript: wide text parses as its narrow spelling", "[BrawlerJoinScreen][LocalPlayerScript]")
{
    using namespace brawlerLocalPlayerScript;
    using namespace localPlayerScriptTest;

    const Script narrow = parse("join@10;join@15;leave@30");
    const Script wide   = parse(std::wstring_view(L"join@10;join@15;leave@30"));
    CHECK(sameSteps(stepsOf(narrow), stepsOf(wide)));

    const Script refused = parse(std::wstring_view(L"join@10;léave@15"));
    CHECK(refused.refusal == Refusal::UnknownOp);
    CHECK(refused.badTokenIndex == 1u);
    CHECK(refused.badTokenOffset == 8u);
    CHECK(refused.badTokenLength == 8u);
}

#endif // WITH_LOW_LEVEL_TESTS
