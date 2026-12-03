// SPDX-License-Identifier: BUSL-1.1
// docs/HudDrawListTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGBrawler/BrawlerControlsHud.h"
#include "OGBrawler/BrawlerJoinScreen.h"
#include "OGBrawler/BrawlerScoreboardVisualization.h"
#include "OGBrawler/InputMapping/GameInputMapping.h"
#include "OGBrawler/Presentation/HudDrawList.h"
#include "OGBrawler/SessionConstants.h"

#include "glm/vec2.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace hudDrawListTest
{

using hudDrawList::HudColor;
using hudDrawList::HudDrawList;

inline constexpr float kFixedAdvancePixels = 7.f;
inline constexpr float kFixedLineHeightPixels = 13.f;

struct FixedAdvanceMeasure
{
    glm::vec2 size(std::string_view text, std::uint32_t, float scale) const
    {
        return glm::vec2(static_cast<float>(text.size()) * kFixedAdvancePixels * scale, kFixedLineHeightPixels * scale);
    }
};

struct PairMeasure
{
    std::pair<float, float> size(std::string_view, std::uint32_t, float) const { return {0.f, 0.f}; }
};

static_assert(hudDrawList::TextMeasure<FixedAdvanceMeasure>);
static_assert(!hudDrawList::TextMeasure<PairMeasure>);

enum class CallKind : std::uint8_t
{
    Measure,
    Text,
    Rect,
    Line,
};

struct Call
{
    CallKind kind = CallKind::Measure;
    std::string text;
    HudColor color{};
    float a = 0.f;
    float b = 0.f;
    float c = 0.f;
    float d = 0.f;
    float e = 0.f;
    std::uint32_t font = 0u;
};

std::uint32_t bitsOf(float value)
{
    return std::bit_cast<std::uint32_t>(value);
}

bool sameColor(const HudColor& left, const HudColor& right)
{
    return bitsOf(left.r) == bitsOf(right.r) && bitsOf(left.g) == bitsOf(right.g) && bitsOf(left.b) == bitsOf(right.b)
        && bitsOf(left.a) == bitsOf(right.a);
}

bool sameCall(const Call& left, const Call& right)
{
    return left.kind == right.kind && left.text == right.text && sameColor(left.color, right.color)
        && bitsOf(left.a) == bitsOf(right.a) && bitsOf(left.b) == bitsOf(right.b) && bitsOf(left.c) == bitsOf(right.c)
        && bitsOf(left.d) == bitsOf(right.d) && bitsOf(left.e) == bitsOf(right.e) && left.font == right.font;
}

std::string describe(const Call& call)
{
    static const char* const kNames[] = {"measure", "text", "rect", "line"};
    char buffer[256];
    std::snprintf(buffer, sizeof(buffer), "%s '%s' color %08x %08x %08x %08x args %08x %08x %08x %08x %08x",
        kNames[static_cast<int>(call.kind)], call.text.c_str(), bitsOf(call.color.r), bitsOf(call.color.g),
        bitsOf(call.color.b), bitsOf(call.color.a), bitsOf(call.a), bitsOf(call.b), bitsOf(call.c), bitsOf(call.d),
        bitsOf(call.e));
    return buffer;
}

class LegacyCanvas
{
public:
    glm::vec2 measure(const std::string& text, float scale)
    {
        const glm::vec2 size = FixedAdvanceMeasure{}.size(text, hudDrawList::kHudSmallFont, scale);
        Call call;
        call.kind = CallKind::Measure;
        call.text = text;
        call.a = scale;
        call.b = size.x;
        call.c = size.y;
        m_calls.push_back(call);
        return size;
    }

    void text(const std::string& text, const HudColor& color, float x, float y, float scale)
    {
        Call call;
        call.kind = CallKind::Text;
        call.text = text;
        call.color = color;
        call.a = x;
        call.b = y;
        call.c = scale;
        m_calls.push_back(call);
    }

    void rect(const HudColor& color, float x, float y, float width, float height)
    {
        Call call;
        call.kind = CallKind::Rect;
        call.color = color;
        call.a = x;
        call.b = y;
        call.c = width;
        call.d = height;
        m_calls.push_back(call);
    }

    const std::vector<Call>& calls() const { return m_calls; }

private:
    std::vector<Call> m_calls;
};

HudColor linearColor(float r, float g, float b, float a)
{
    return HudColor{r, g, b, a};
}

void legacyScoreboard(LegacyCanvas& canvas, const std::vector<brawlerScoreboardVisualization::ScoreboardRow>& rows,
    float scale, float backgroundAlpha, float sizeX, float sizeY)
{
    using namespace brawlerScoreboardVisualization;

    if (rows.empty())
        return;

    const ScoreboardLayout layout = placedScoreboardLayout(ScoreboardLayout{}, scale, rows.size(), sizeX, sizeY);

    const std::size_t drawnRows = scoreboardDrawnRowCount(layout, rows.size());

    if (backgroundAlpha > 0.f)
    {
        canvas.rect(linearColor(kScoreboardBackdropInk.r, kScoreboardBackdropInk.g, kScoreboardBackdropInk.b, backgroundAlpha),
            layout.originX, layout.originY, layout.rowWidth, scoreboardHeight(layout, drawnRows));
    }

    for (std::size_t slot = 0u; slot < drawnRows; ++slot)
    {
        const ScoreboardRow& row = rows[slot];
        const ScoreboardInk ink = scoreboardRowInk(row.isDead);
        const HudColor color = linearColor(ink.r, ink.g, ink.b, 1.f);
        const float textY = scoreboardRowTopY(layout, slot) + layout.textOffsetY;

        const ScoreboardInk swatch = scoreboardRowSwatch(row);
        const ScoreboardSwatchRect swatchRect = scoreboardSwatchRect(layout, slot);
        canvas.rect(linearColor(swatch.r, swatch.g, swatch.b, 1.f), swatchRect.x, swatchRect.y, swatchRect.width,
            swatchRect.height);

        const std::string scoreText = std::to_string(row.score);
        const float scoreWidth = canvas.measure(scoreText, layout.textScale).x;
        canvas.text(scoreText, color, layout.originX + layout.scoreRightX - scoreWidth, textY, layout.textScale);

        if (scoreboardRowDrawsCountdown(row))
        {
            const std::string statusText = "OUT " + std::to_string(row.ticksUntilRespawn);
            const float statusWidth = canvas.measure(statusText, layout.textScale).x;
            canvas.text(statusText, color, layout.originX + layout.statusRightX - statusWidth, textY, layout.textScale);
        }
    }
}

void legacyControlsHud(LegacyCanvas& canvas, const dInput::MappingContext& context,
    const brawlerControlsHud::ControlsHudInput& input, float scale, float backgroundAlpha)
{
    using namespace brawlerControlsHud;

    const std::vector<IndicatorRow> rows = indicatorRows(context, input);
    const std::vector<std::string> legend = legendLines(context, input);
    const ControlsHudLayout layout = scaledControlsHudLayout(ControlsHudLayout{}, scale);
    const HudColor backdropColor = linearColor(kControlsHudBackdropInk.r, kControlsHudBackdropInk.g,
        kControlsHudBackdropInk.b, backgroundAlpha);
    const auto inkColor = [](const ControlsHudInk& ink) { return linearColor(ink.r, ink.g, ink.b, 1.f); };
    const auto paddedRightEdge = [&](const std::string& text, float x)
    {
        const float width = canvas.measure(text, layout.textScale).x;
        return x + width + layout.padding;
    };

    std::vector<std::string> keysTexts;
    std::vector<std::string> labelTexts;
    std::vector<std::string> stateTexts;
    float indicatorRight = layout.originX + indicatorPanelWidth(layout, input.legendOpen);
    for (const IndicatorRow& row : rows)
    {
        keysTexts.push_back(row.keys);
        labelTexts.push_back(row.label);
        stateTexts.push_back(row.state);
        indicatorRight = std::max(indicatorRight, paddedRightEdge(keysTexts.back(), indicatorKeysX(layout)));
        if (!row.label.empty())
            indicatorRight = std::max(indicatorRight, paddedRightEdge(labelTexts.back(), indicatorLabelX(layout)));
        if (!row.state.empty())
            indicatorRight = std::max(indicatorRight, paddedRightEdge(stateTexts.back(), indicatorStateX(layout)));
    }

    if (backgroundAlpha > 0.f)
    {
        canvas.rect(backdropColor, layout.originX, layout.originY, indicatorRight - layout.originX,
            indicatorHeight(layout, rows.size()));
    }

    for (std::size_t index = 0u; index < rows.size(); ++index)
    {
        const HudColor color = inkColor(controlsHudRowInk(rows[index].ink));
        const float topY = indicatorRowTopY(layout, index);

        canvas.text(keysTexts[index], color, indicatorKeysX(layout), topY, layout.textScale);
        if (!rows[index].label.empty())
            canvas.text(labelTexts[index], color, indicatorLabelX(layout), topY, layout.textScale);
        if (!rows[index].state.empty())
            canvas.text(stateTexts[index], color, indicatorStateX(layout), topY, layout.textScale);
    }

    if (legend.empty())
        return;

    std::vector<std::string> legendTexts;
    float legendRight = layout.originX + layout.legendWidth;
    for (const std::string& line : legend)
    {
        legendTexts.push_back(line);
        if (!line.empty())
            legendRight = std::max(legendRight, paddedRightEdge(legendTexts.back(), legendTextX(layout)));
    }

    if (backgroundAlpha > 0.f)
    {
        canvas.rect(backdropColor, layout.originX, legendTopY(layout, rows.size()), legendRight - layout.originX,
            legendHeight(layout, legend.size()));
    }

    const HudColor legendColor = inkColor(kControlsHudNormalInk);
    for (std::size_t index = 0u; index < legend.size(); ++index)
    {
        if (legend[index].empty())
            continue;
        canvas.text(legendTexts[index], legendColor, legendTextX(layout), legendLineTopY(layout, rows.size(), index),
            layout.textScale);
    }
}

void legacyJoinScreen(LegacyCanvas& canvas, const brawlerJoinScreen::JoinScreenModel& model, std::string_view buildLabel,
    float joinScale, float sizeX, float sizeY)
{
    using namespace brawlerJoinScreen;

    const auto inkColor = [](const JoinScreenInk& ink) { return linearColor(ink.r, ink.g, ink.b, 1.f); };

    const std::vector<JoinListEntry> entries = model.listEntries();
    const JoinScreenLayout layout = placedJoinScreenLayout(entries.size(), joinScale, sizeX, sizeY);
    const JoinFocus focus = model.focus();

    const auto drawLine = [&](const JoinScreenRect& rect, const std::string& text, const HudColor& color, float textScale)
    {
        canvas.text(text, color, rect.x + layout.textInsetX, rect.y + layout.textOffsetY, textScale);
    };

    canvas.rect(linearColor(kJoinScreenBackdropInk.r, kJoinScreenBackdropInk.g, kJoinScreenBackdropInk.b,
                    kJoinScreenBackdropAlpha),
        layout.panel.x, layout.panel.y, layout.panel.width, layout.panel.height);

    drawLine(layout.title, std::string(kJoinScreenTitle), inkColor(kJoinScreenTextInk), layout.titleTextScale);
    drawLine(layout.buildLabel, buildLabelLine(buildLabel), inkColor(kJoinScreenDimTextInk), layout.scale);

    for (std::size_t row = 0u; row < layout.listRowCount && row < entries.size(); ++row)
    {
        const JoinListEntry& entry = entries[row];
        const JoinScreenRect& rect = layout.listRows[row];
        const bool focused = focus.area == JoinFocusArea::List && focus.listIndex == row;

        if (focused)
            canvas.rect(inkColor(kJoinScreenFocusInk), rect.x, rect.y, layout.textInsetX * 0.5f, rect.height);

        const std::string label = entry.isThisPc ? entry.label + "   " + entry.address : entry.label;
        drawLine(rect, label, inkColor(focused ? kJoinScreenFocusInk : kJoinScreenTextInk), layout.scale);
    }

    const bool fieldFocused = focus.area == JoinFocusArea::Field;
    canvas.rect(inkColor(kJoinScreenFieldInk), layout.field.x, layout.field.y, layout.field.width, layout.field.height);
    drawLine(layout.field, model.field().text(), inkColor(kJoinScreenTextInk), layout.scale);

    if (fieldFocused && model.acceptsInput())
    {
        const float caretOffset = canvas.measure(std::string(model.field().textBeforeCursor()), layout.scale).x;
        const float caretWidth = layout.scale * 2.f;
        canvas.rect(inkColor(kJoinScreenFocusInk), layout.field.x + layout.textInsetX + caretOffset,
            layout.field.y + layout.textOffsetY, (caretWidth < 1.f) ? 1.f : caretWidth,
            layout.field.height - 2.f * layout.textOffsetY);
    }

    const bool buttonFocused = focus.area == JoinFocusArea::JoinButton;
    canvas.rect(inkColor(buttonFocused ? kJoinScreenFocusInk : kJoinScreenFieldInk), layout.joinButton.x, layout.joinButton.y,
        layout.joinButton.width, layout.joinButton.height);
    {
        const std::string buttonText(kJoinButtonLabel);
        const float textWidth = canvas.measure(buttonText, layout.scale).x;
        canvas.text(buttonText, inkColor(buttonFocused ? kJoinScreenBackdropInk : kJoinScreenTextInk),
            layout.joinButton.x + (layout.joinButton.width - textWidth) * 0.5f, layout.joinButton.y + layout.textOffsetY,
            layout.scale);
    }

    const JoinStatusLine status = model.statusLine(buildLabel);
    const HudColor statusColor = inkColor(joinStatusInk(status.tone));
    drawLine(layout.statusHeadline, status.text.headline, statusColor, layout.scale);
    drawLine(layout.statusDetail, status.text.detail, statusColor, layout.scale);

    drawLine(layout.hint, localCoopHintText(), inkColor(kJoinScreenDimTextInk), layout.scale);
}

void legacyNotice(LegacyCanvas& canvas, const std::string& notice, float joinScale, float sizeX, float sizeY)
{
    using namespace brawlerJoinScreen;

    const float scale = joinScale * sizeY / kJoinScreenReferenceCanvasHeight;
    const glm::vec2 size = canvas.measure(notice, scale);
    const float textWidth = size.x;
    const float textHeight = size.y;

    const float padding = 8.f * scale;
    const float x = (sizeX - textWidth) * 0.5f;
    const float y = sizeY * 0.12f;

    canvas.rect(linearColor(kJoinScreenBackdropInk.r, kJoinScreenBackdropInk.g, kJoinScreenBackdropInk.b,
                    kJoinScreenBackdropAlpha),
        x - padding, y - padding, textWidth + 2.f * padding, textHeight + 2.f * padding);
    canvas.text(notice, linearColor(kJoinScreenFocusInk.r, kJoinScreenFocusInk.g, kJoinScreenFocusInk.b, 1.f), x, y, scale);
}

struct PendingMeasure
{
    std::size_t position = 0u;
    Call call;
};

struct RecordingMeasure
{
    const HudDrawList& list;
    mutable std::vector<PendingMeasure> pending;

    glm::vec2 size(std::string_view text, std::uint32_t font, float scale) const
    {
        const glm::vec2 size = FixedAdvanceMeasure{}.size(text, font, scale);
        Call call;
        call.kind = CallKind::Measure;
        call.text = std::string(text);
        call.a = scale;
        call.b = size.x;
        call.c = size.y;
        call.font = font;
        pending.push_back(PendingMeasure{list.commands().size(), call});
        return size;
    }
};

struct CallCollector
{
    std::vector<Call>& calls;

    void rect(const hudDrawList::HudRect& rect)
    {
        Call call;
        call.kind = CallKind::Rect;
        call.color = rect.color;
        call.a = rect.x;
        call.b = rect.y;
        call.c = rect.width;
        call.d = rect.height;
        calls.push_back(call);
    }

    void line(const hudDrawList::HudLine& line)
    {
        Call call;
        call.kind = CallKind::Line;
        call.color = line.color;
        call.a = line.startX;
        call.b = line.startY;
        call.c = line.endX;
        call.d = line.endY;
        call.e = line.thickness;
        calls.push_back(call);
    }

    void text(const hudDrawList::HudText& text, std::string_view bytes)
    {
        Call call;
        call.kind = CallKind::Text;
        call.text = std::string(bytes);
        call.color = text.color;
        call.a = text.x;
        call.b = text.y;
        call.c = text.scale;
        call.font = text.font;
        calls.push_back(call);
    }
};

std::vector<Call> canvasCallsOf(const HudDrawList& list, const RecordingMeasure& measure)
{
    std::vector<Call> calls;
    CallCollector collector{calls};
    std::size_t written = 0u;
    for (std::size_t index = 0u; index <= list.commands().size(); ++index)
    {
        for (; written < measure.pending.size() && measure.pending[written].position == index; ++written)
            calls.push_back(measure.pending[written].call);
        if (index < list.commands().size())
            hudDrawList::drawCommand(list, index, collector);
    }
    return calls;
}

int firstDifference(const std::vector<Call>& legacy, const std::vector<Call>& now)
{
    const std::size_t shared = std::min(legacy.size(), now.size());
    for (std::size_t index = 0u; index < shared; ++index)
    {
        if (!sameCall(legacy[index], now[index]))
            return static_cast<int>(index);
    }
    return legacy.size() == now.size() ? -1 : static_cast<int>(shared);
}

const dInput::MappingContext& mappingContext()
{
    static const dInput::MappingContext context = dInput::gameMapping::buildDefaultContext();
    return context;
}

brawlerScoreboardVisualization::ScoreboardRow rowOf(unsigned int id, std::uint32_t score, bool isDead,
    std::uint32_t ticksUntilRespawn, float r, float g, float b)
{
    brawlerScoreboardVisualization::ScoreboardRow row;
    row.characterId = id;
    row.score = score;
    row.isDead = isDead;
    row.ticksUntilRespawn = ticksUntilRespawn;
    row.swatch = brawlerScoreboardVisualization::ScoreboardInk{r, g, b};
    return row;
}

std::vector<brawlerScoreboardVisualization::ScoreboardRow> rowsOf(std::size_t count)
{
    static constexpr std::uint32_t kScores[] = {0u, 7u, 42u, 123u, 4096u, 1u, 99u, 1000u, 5u, 31u};
    std::vector<brawlerScoreboardVisualization::ScoreboardRow> rows;
    for (std::size_t index = 0u; index < count; ++index)
    {
        const bool isDead = (index % 3u) == 1u;
        const std::uint32_t ticks = (index % 4u == 0u) ? 0u : static_cast<std::uint32_t>(17u * index + 3u);
        rows.push_back(rowOf(static_cast<unsigned int>(100u + index), kScores[index % std::size(kScores)], isDead, ticks,
            0.1f * static_cast<float>(index % 10u), 0.55f, 1.f - 0.07f * static_cast<float>(index)));
    }
    return rows;
}

struct CanvasSize
{
    float width = 0.f;
    float height = 0.f;
};

inline constexpr CanvasSize kCanvases[] = {{1280.f, 720.f}, {1920.f, 1080.f}, {640.f, 480.f}, {3440.f, 1440.f}, {0.f, 0.f}};

brawlerJoinScreen::RecentAddressList recentsOf(std::initializer_list<std::string_view> newestLast)
{
    brawlerJoinScreen::RecentAddressList recents;
    for (const std::string_view address : newestLast)
        recents.remember(address);
    return recents;
}

std::vector<std::pair<std::string, brawlerJoinScreen::JoinScreenModel>> joinModels()
{
    using namespace brawlerJoinScreen;
    std::vector<std::pair<std::string, JoinScreenModel>> models;

    models.emplace_back("empty, list focus", JoinScreenModel::start(RecentAddressList{}, "", false));

    JoinScreenModel recents = JoinScreenModel::start(recentsOf({"10.0.0.7:7777", "brawl.example.org:7777"}), "", false);
    models.emplace_back("recents, field focus", recents);

    JoinScreenModel typed = recents;
    typed.typeCharacter(u'9');
    typed.moveCursorLeft();
    typed.moveCursorLeft();
    models.emplace_back("typed, caret inside", typed);

    JoinScreenModel button = recents;
    button.navigate(JoinNavigation::Down);
    models.emplace_back("join button focus", button);

    JoinScreenModel list = recents;
    list.navigate(JoinNavigation::Up);
    models.emplace_back("list row focus", list);

    JoinScreenModel connecting = recents;
    connecting.requestJoin("10.0.0.7:7777");
    models.emplace_back("connecting", connecting);

    JoinScreenModel failed = connecting;
    failed.noteJoinFailed(JoinFailureReason::CannotReachServer, "");
    models.emplace_back("failed", failed);

    JoinScreenModel refused = connecting;
    refused.noteJoinFailed(JoinFailureReason::ServerRefused, "full");
    models.emplace_back("refused", refused);

    return models;
}

struct ScriptedState
{
    const char* name = "";
    hudDrawList::MatchHud hud;
};

std::vector<ScriptedState> scriptedStates()
{
    using brawlerControlsHud::CameraView;
    using brawlerControlsHud::MovementScheme;

    std::vector<ScriptedState> states;

    hudDrawList::MatchHud onePlayer;
    onePlayer.canvasWidth = 1280.f;
    onePlayer.canvasHeight = 720.f;
    onePlayer.scoreboard = hudDrawList::MatchHudScoreboard{{rowOf(1u, 0u, false, 0u, 0.9f, 0.25f, 0.2f)}};
    onePlayer.controls = hudDrawList::MatchHudControls{&mappingContext()};
    onePlayer.localCoopHint = brawlerJoinScreen::localCoopHintText();
    states.push_back(ScriptedState{"OnePlayer", onePlayer});

    hudDrawList::MatchHud twoLocal = onePlayer;
    twoLocal.scoreboard->rows.push_back(rowOf(2u, 3u, true, 37u, 0.2f, 0.45f, 0.95f));
    twoLocal.controls->input.view = CameraView::Shared;
    twoLocal.localCoopHint.reset();
    states.push_back(ScriptedState{"TwoLocalPlayers", twoLocal});

    hudDrawList::MatchHud capNotice = twoLocal;
    capNotice.scoreboard->rows.push_back(rowOf(3u, 12u, false, 0u, 0.3f, 0.9f, 0.3f));
    capNotice.scoreboard->rows.push_back(rowOf(4u, 1u, false, 0u, 0.95f, 0.85f, 0.2f));
    capNotice.localPlayerNotice =
        brawlerJoinScreen::localPlayerLimitNoticeText(og::brawler::session::maxLocalPlayersPerClient);
    states.push_back(ScriptedState{"CapNotice", capNotice});

    hudDrawList::MatchHud sessionFull = twoLocal;
    sessionFull.scoreboard->rows.push_back(rowOf(3u, 12u, false, 0u, 0.3f, 0.9f, 0.3f));
    sessionFull.localPlayerNotice =
        brawlerJoinScreen::localPlayerSessionFullNoticeText(og::brawler::session::maxPlayersPerServer);
    states.push_back(ScriptedState{"SessionFullNotice", sessionFull});

    hudDrawList::MatchHud legend = onePlayer;
    legend.canvasWidth = 1920.f;
    legend.canvasHeight = 1080.f;
    legend.scoreboard->scale = 2.f;
    legend.scoreboard->backgroundAlpha = 0.5f;
    legend.controls->input.scheme = MovementScheme::CameraRelative;
    legend.controls->input.cameraLookOn = true;
    legend.controls->input.legendOpen = true;
    legend.controls->scale = 1.5f;
    legend.controls->backgroundAlpha = 0.6f;
    legend.localCoopHint.reset();
    states.push_back(ScriptedState{"LegendOpenScaled", legend});

    return states;
}

std::uint64_t hashOfMeasures(const RecordingMeasure& measure)
{
    hudDrawList::HudHash hash;
    hash.mix(static_cast<std::uint32_t>(measure.pending.size()));
    for (const PendingMeasure& pending : measure.pending)
    {
        hash.mix(static_cast<std::uint32_t>(pending.position));
        hash.mix(pending.call.font);
        hash.mixFloat(pending.call.a);
        hash.mix(static_cast<std::uint32_t>(pending.call.text.size()));
        hash.mixBytes(pending.call.text);
    }
    return hash.value();
}

struct PinnedState
{
    const char* name;
    std::size_t commands;
    std::uint64_t listHash;
    std::uint64_t measureHash;
};

inline constexpr PinnedState kPinnedStates[] = {
    {"OnePlayer", 11u, 0x0ae82cd2223926ebull, 0x43cb2fccb36c494cull},
    {"TwoLocalPlayers", 11u, 0x7e25d3647bdb81afull, 0x8bc25e147f434b91ull},
    {"CapNotice", 17u, 0x2eb665be7559e8faull, 0xa677efceafbe10b9ull},
    {"SessionFullNotice", 15u, 0xe6c92550a277c4c8ull, 0x87f65a8092d01f00ull},
    {"LegendOpenScaled", 27u, 0xc8184210d862903cull, 0xf31d00b67113a07dull},
};

} // namespace hudDrawListTest

TEST_CASE("HudDrawList.TheScriptedStatesHashToThePinnedValues", "[CharacterViz][HudDrawList]")
{
    using namespace hudDrawListTest;
    const std::vector<ScriptedState> states = scriptedStates();
    int matched = 0;
    for (const ScriptedState& state : states)
    {
        HudDrawList list;
        const RecordingMeasure measure{list};
        hudDrawList::appendMatchHud(list, measure, state.hud);
        const std::uint64_t listHash = hudDrawList::hashOf(list);
        const std::uint64_t measureHash = hashOfMeasures(measure);
        bool pinnedAndEqual = false;
        for (const PinnedState& pinned : kPinnedStates)
        {
            if (std::string_view(pinned.name) == state.name)
            {
                INFO(state.name);
                CHECK(list.commands().size() == pinned.commands);
                CHECK(listHash == pinned.listHash);
                CHECK(measureHash == pinned.measureHash);
                pinnedAndEqual = list.commands().size() == pinned.commands && listHash == pinned.listHash
                    && measureHash == pinned.measureHash;
                ++matched;
            }
        }
        if (!pinnedAndEqual)
        {
            std::printf("    {\"%s\", %zuu, 0x%016llxull, 0x%016llxull},\n", state.name, list.commands().size(),
                static_cast<unsigned long long>(listHash), static_cast<unsigned long long>(measureHash));
        }
    }
    CHECK(std::size(kPinnedStates) == states.size());
    CHECK(matched == static_cast<int>(states.size()));
}

TEST_CASE("HudDrawList.OneRectMovedByOnePixelChangesTheHash", "[CharacterViz][HudDrawList]")
{
    using namespace hudDrawListTest;
    const ScriptedState state = scriptedStates().front();
    HudDrawList list;
    hudDrawList::appendMatchHud(list, FixedAdvanceMeasure{}, state.hud);
    REQUIRE(!list.rects().empty());

    int differing = 0;
    for (std::size_t moved = 0u; moved < list.rects().size(); ++moved)
    {
        for (int axis = 0; axis < 2; ++axis)
        {
            HudDrawList copy;
            std::size_t rectIndex = 0u;
            for (const hudDrawList::HudCommand& command : list.commands())
            {
                if (command.kind == hudDrawList::HudCommandKind::Rect)
                {
                    hudDrawList::HudRect rect = list.rects()[command.index];
                    if (rectIndex++ == moved)
                        (axis == 0 ? rect.x : rect.y) += 1.f;
                    copy.rect(rect.color, rect.x, rect.y, rect.width, rect.height);
                }
                else if (command.kind == hudDrawList::HudCommandKind::Text)
                {
                    const hudDrawList::HudText& text = list.texts()[command.index];
                    copy.text(list.textOf(text), text.color, text.x, text.y, text.font, text.scale);
                }
            }
            REQUIRE(copy.commands().size() == list.commands().size());
            CHECK(hudDrawList::hashOf(copy) != hudDrawList::hashOf(list));
            differing += hudDrawList::hashOf(copy) != hudDrawList::hashOf(list) ? 1 : 0;
        }
    }
    CHECK(differing == static_cast<int>(2u * list.rects().size()));
}

TEST_CASE("HudDrawList.TheScoreboardIsThePreMoveHudsCallSequence", "[CharacterViz][HudDrawList]")
{
    using namespace hudDrawListTest;
    int compared = 0;
    for (const CanvasSize& canvas : kCanvases)
    {
        for (const float scale : {0.25f, 1.f, 1.7f, 4.f})
        {
            for (const float alpha : {0.f, 0.35f, 1.f})
            {
                for (std::size_t count = 0u; count <= 10u; ++count)
                {
                    const auto rows = rowsOf(count);
                    LegacyCanvas legacy;
                    legacyScoreboard(legacy, rows, scale, alpha, canvas.width, canvas.height);
                    HudDrawList list;
                    const RecordingMeasure measure{list};
                    hudDrawList::appendScoreboard(list, measure, rows, scale, alpha, canvas.width, canvas.height);
                    const std::vector<Call> now = canvasCallsOf(list, measure);
                    const int difference = firstDifference(legacy.calls(), now);
                    INFO("canvas " << canvas.width << "x" << canvas.height << " scale " << scale << " alpha " << alpha
                                   << " rows " << count << " first difference " << difference << " of "
                                   << legacy.calls().size() << "/" << now.size());
                    if (difference >= 0 && static_cast<std::size_t>(difference) < legacy.calls().size())
                        INFO("legacy " << describe(legacy.calls()[static_cast<std::size_t>(difference)]));
                    CHECK(difference == -1);
                    compared += difference == -1 ? 1 : 0;
                }
            }
        }
    }
    CHECK(compared == 5 * 4 * 3 * 11);
}

TEST_CASE("HudDrawList.TheControlsHudIsThePreMoveHudsCallSequence", "[CharacterViz][HudDrawList]")
{
    using namespace hudDrawListTest;
    using brawlerControlsHud::CameraView;
    using brawlerControlsHud::ControlsHudInput;
    using brawlerControlsHud::MovementScheme;
    int compared = 0;
    int withLegend = 0;
    for (const MovementScheme scheme : {MovementScheme::CameraRelative, MovementScheme::AimRelative,
             MovementScheme::MoveRelativeAim, MovementScheme::AimRelativeSwapped})
    {
        for (const CameraView view : {CameraView::Solo, CameraView::Shared})
        {
            for (int flags = 0; flags < 8; ++flags)
            {
                ControlsHudInput input;
                input.scheme = scheme;
                input.view = view;
                input.cameraLookOn = (flags & 1) != 0;
                input.legendOpen = (flags & 2) != 0;
                input.legacyStickSwap = (flags & 4) != 0;
                for (const float scale : {0.25f, 1.f, 4.f})
                {
                    for (const float alpha : {0.f, 0.4f})
                    {
                        LegacyCanvas legacy;
                        legacyControlsHud(legacy, mappingContext(), input, scale, alpha);
                        HudDrawList list;
                        const RecordingMeasure measure{list};
                        hudDrawList::appendControlsHud(list, measure, mappingContext(), input, scale, alpha);
                        const std::vector<Call> now = canvasCallsOf(list, measure);
                        const int difference = firstDifference(legacy.calls(), now);
                        INFO("scheme " << static_cast<int>(scheme) << " view " << static_cast<int>(view) << " flags "
                                       << flags << " scale " << scale << " alpha " << alpha << " first difference "
                                       << difference << " of " << legacy.calls().size() << "/" << now.size());
                        CHECK(difference == -1);
                        compared += difference == -1 ? 1 : 0;
                        withLegend += (input.legendOpen && !now.empty()) ? 1 : 0;
                    }
                }
            }
        }
    }
    CHECK(compared == 4 * 2 * 8 * 3 * 2);
    CHECK(withLegend == 4 * 2 * 4 * 3 * 2);
}

TEST_CASE("HudDrawList.TheJoinScreenIsThePreMoveHudsCallSequence", "[CharacterViz][HudDrawList]")
{
    using namespace hudDrawListTest;
    int compared = 0;
    const auto models = joinModels();
    for (const auto& [name, model] : models)
    {
        for (const CanvasSize& canvas : kCanvases)
        {
            for (const float joinScale : {0.5f, 1.f, 2.5f})
            {
                for (const std::string_view buildLabel : {std::string_view(), std::string_view("v0.3.1")})
                {
                    LegacyCanvas legacy;
                    legacyJoinScreen(legacy, model, buildLabel, joinScale, canvas.width, canvas.height);
                    HudDrawList list;
                    const RecordingMeasure measure{list};
                    hudDrawList::appendJoinScreen(list, measure, model, buildLabel, joinScale, canvas.width, canvas.height);
                    const std::vector<Call> now = canvasCallsOf(list, measure);
                    const int difference = firstDifference(legacy.calls(), now);
                    INFO(name << " canvas " << canvas.width << "x" << canvas.height << " scale " << joinScale
                              << " first difference " << difference << " of " << legacy.calls().size() << "/"
                              << now.size());
                    CHECK(difference == -1);
                    compared += difference == -1 ? 1 : 0;
                }
            }
        }
    }
    CHECK(compared == static_cast<int>(models.size()) * 5 * 3 * 2);
}

TEST_CASE("HudDrawList.TheLocalPlayerNoticeIsThePreMoveHudsCallSequence", "[CharacterViz][HudDrawList]")
{
    using namespace hudDrawListTest;
    int compared = 0;
    const std::string notices[] = {
        brawlerJoinScreen::localPlayerLimitNoticeText(og::brawler::session::maxLocalPlayersPerClient),
        brawlerJoinScreen::localPlayerSessionFullNoticeText(og::brawler::session::maxPlayersPerServer),
        std::string(),
    };
    for (const std::string& notice : notices)
    {
        for (const CanvasSize& canvas : kCanvases)
        {
            for (const float joinScale : {0.5f, 1.f, 2.5f, 4.f})
            {
                LegacyCanvas legacy;
                legacyNotice(legacy, notice, joinScale, canvas.width, canvas.height);
                HudDrawList list;
                const RecordingMeasure measure{list};
                hudDrawList::appendLocalPlayerNotice(list, measure, notice, joinScale, canvas.width, canvas.height);
                const std::vector<Call> now = canvasCallsOf(list, measure);
                const int difference = firstDifference(legacy.calls(), now);
                INFO("notice '" << notice << "' canvas " << canvas.width << "x" << canvas.height << " scale " << joinScale
                                << " first difference " << difference);
                CHECK(difference == -1);
                compared += difference == -1 ? 1 : 0;
            }
        }
    }
    CHECK(compared == 3 * 5 * 4);
}

TEST_CASE("HudDrawList.ReplayDrawsEveryCommandInOrderWithItsOwnText", "[CharacterViz][HudDrawList]")
{
    using namespace hudDrawListTest;
    HudDrawList list;
    list.rect(HudColor{0.1f, 0.2f, 0.3f, 0.4f}, 1.f, 2.f, 3.f, 4.f);
    list.text("alpha", HudColor{1.f, 0.f, 0.f, 1.f}, 5.f, 6.f, hudDrawList::kHudSmallFont, 1.5f);
    list.line(HudColor{0.f, 1.f, 0.f, 1.f}, 7.f, 8.f, 9.f, 10.f, 2.f);
    list.text("", HudColor{0.f, 0.f, 1.f, 1.f}, 11.f, 12.f, hudDrawList::kHudSmallFont, 1.f);
    list.text("omega", HudColor{0.5f, 0.5f, 0.5f, 1.f}, 13.f, 14.f, 7u, 2.f);

    std::vector<Call> calls;
    CallCollector collector{calls};
    hudDrawList::replay(list, collector);

    REQUIRE(calls.size() == 5u);
    CHECK(calls[0].kind == CallKind::Rect);
    CHECK(calls[0].c == 3.f);
    CHECK(calls[1].kind == CallKind::Text);
    CHECK(calls[1].text == "alpha");
    CHECK(calls[1].c == 1.5f);
    CHECK(calls[2].kind == CallKind::Line);
    CHECK(calls[2].e == 2.f);
    CHECK(calls[3].kind == CallKind::Text);
    CHECK(calls[3].text.empty());
    CHECK(calls[4].text == "omega");
    CHECK(calls[4].font == 7u);
    CHECK(list.textBytes() == "alphaomega");

    list.clear();
    CHECK(list.commands().empty());
    CHECK(list.textBytes().empty());
    CHECK(hudDrawList::hashOf(list) == hudDrawList::hashOf(HudDrawList{}));
}

#endif // WITH_LOW_LEVEL_TESTS
