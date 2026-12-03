// SPDX-License-Identifier: BUSL-1.1
// docs/PresentationReplayTest-rationale.md
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#if __has_include("Math/UnrealMathUtility.h")

#include "CoreMinimal.h"

#include "OGBrawlerUnreal/CameraMathUImpl.h"
#include "OGBrawlerUnreal/PresentationRecordUImpl.h"

#include "OGBrawler/BrawlerControlsHud.h"
#include "OGBrawler/BrawlerJoinScreen.h"
#include "OGBrawler/BrawlerScoreboardVisualization.h"
#include "OGBrawler/DAttackCamera.h"
#include "OGBrawler/InputMapping/GameInputMapping.h"
#include "OGBrawler/Presentation/BrawlerCameraDirector.h"
#include "OGBrawler/Presentation/VizDrawList.h"

#include "glm/mat3x3.hpp"
#include "glm/vec2.hpp"
#include "glm/vec3.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace presentationReplayTest
{
using namespace presentationRecord;

constexpr std::uint32_t kTickGroupPrePhysics = 0u;
constexpr std::uint32_t kTickGroupDuringPhysics = 2u;
constexpr std::size_t kKeptFailures = 64u;
constexpr const char* kReplayDirVariable = "OG_PRESENTATION_REPLAY_DIR";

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

struct Report
{
	std::vector<std::string> failures;
	std::size_t failureCount = 0u;
	std::size_t frames = 0u;
	std::size_t comparisons = 0u;
	std::map<std::string, std::size_t, std::less<>> kinds;

	void fail(std::string message)
	{
		++failureCount;
		if (failures.size() < kKeptFailures)
			failures.push_back(std::move(message));
	}

	bool mentions(std::string_view text) const
	{
		return std::any_of(failures.begin(), failures.end(),
			[&](const std::string& failure) { return failure.find(text) != std::string::npos; });
	}

	std::size_t count(std::string_view kind) const
	{
		const auto found = kinds.find(kind);
		return (found == kinds.end()) ? 0u : found->second;
	}

	std::string summary() const
	{
		std::string text = "frames " + std::to_string(frames) + ", comparisons " + std::to_string(comparisons) + ", failures "
			+ std::to_string(failureCount) + ", records";
		for (const auto& [kind, n] : kinds)
			text += " " + kind + "=" + std::to_string(n);
		for (const std::string& failure : failures)
			text += "\n  " + failure;
		return text;
	}
};

struct Entry
{
	std::size_t line = 0u;
	Record record;
};

template <typename T>
std::string bitsOf(const T& value)
{
	T copy = value;
	LineWriter writer("");
	if constexpr (requires(LineWriter& w, T& v) { presentationRecord::fields(w, v); })
		presentationRecord::fields(writer, copy);
	else
		writer(copy);
	return writer.line();
}

template <typename RecordT>
concept PlacedRecord = requires(const RecordT& record) {
	record.where;
	RecordT::kSeam;
};

std::string_view kindOf(const Record& record)
{
	return std::visit([](const auto& r) { return std::decay_t<decltype(r)>::kKind; }, record);
}

std::optional<Placement> placementOf(const Record& record)
{
	return std::visit(
		[](const auto& r) -> std::optional<Placement>
		{
			if constexpr (PlacedRecord<std::decay_t<decltype(r)>>)
				return r.where;
			else
				return std::nullopt;
		},
		record);
}

void setPlacement(Record& record, const Placement& where)
{
	std::visit(
		[&](auto& r)
		{
			if constexpr (PlacedRecord<std::decay_t<decltype(r)>>)
				r.where = where;
		},
		record);
}

std::optional<Seam> seamOf(const Record& record)
{
	return std::visit(
		[](const auto& r) -> std::optional<Seam>
		{
			if constexpr (PlacedRecord<std::decay_t<decltype(r)>>)
				return std::decay_t<decltype(r)>::kSeam;
			else
				return std::nullopt;
		},
		record);
}

std::string encodeRecord(const Record& record)
{
	return std::visit([](const auto& r) { return encode(r); }, record);
}

std::string encodeUnplaced(Record record)
{
	setPlacement(record, Placement{});
	return encodeRecord(record);
}

std::string_view seamName(int seam)
{
	switch (seam)
	{
	case static_cast<int>(Seam::Camera): return "camera";
	case static_cast<int>(Seam::Visualization): return "visualization";
	case static_cast<int>(Seam::Hud): return "HUD";
	default: return "unknown";
	}
}

std::uint32_t pinnedTickGroup(Seam seam)
{
	switch (seam)
	{
	case Seam::Camera: return kTickGroupPrePhysics;
	case Seam::Visualization: return kTickGroupDuringPhysics;
	case Seam::Hud: return kNotTicked;
	}
	return kNotTicked;
}

std::string linePrefix(std::size_t line)
{
	return "line " + std::to_string(line) + ": ";
}

std::vector<Entry> parseLines(const std::vector<std::string>& lines, Report& report)
{
	std::vector<Entry> entries;
	entries.reserve(lines.size());
	for (std::size_t index = 0u; index < lines.size(); ++index)
	{
		std::string_view line = lines[index];
		if (!line.empty() && line.back() == '\r')
			line.remove_suffix(1u);
		if (line.empty())
			continue;
		std::optional<Record> record = decode(line);
		if (!record.has_value())
		{
			report.fail(linePrefix(index + 1u) + "format: the line does not decode: " + std::string(line.substr(0u, 48u)));
			continue;
		}
		++report.kinds[std::string(kindOf(*record))];
		entries.push_back(Entry{ index + 1u, std::move(*record) });
	}
	return entries;
}

void checkOrder(const std::vector<Entry>& entries, Report& report)
{
	if (entries.empty() || !std::holds_alternative<Header>(entries.front().record))
		report.fail("order: the recording does not start with its header");
	else if (std::get<Header>(entries.front().record).version != kFormatVersion)
		report.fail("format: version " + std::to_string(std::get<Header>(entries.front().record).version) + ", replay reads "
			+ std::to_string(kFormatVersion));

	std::optional<std::uint64_t> frame;
	std::uint32_t nextSeq = 0u;
	int lastSeam = -1;
	for (std::size_t index = 0u; index < entries.size(); ++index)
	{
		const Entry& entry = entries[index];
		const std::string prefix = linePrefix(entry.line);
		if (const FrameStart* start = std::get_if<FrameStart>(&entry.record))
		{
			if (frame.has_value() && start->frame <= *frame)
				report.fail(prefix + "order: frame " + std::to_string(start->frame) + " after frame " + std::to_string(*frame));
			frame = start->frame;
			nextSeq = 0u;
			lastSeam = -1;
			++report.frames;
			continue;
		}
		const std::optional<Placement> where = placementOf(entry.record);
		if (!where.has_value())
		{
			if (index != 0u)
				report.fail(prefix + "order: a second header");
			continue;
		}
		const Seam seam = *seamOf(entry.record);
		const std::string kind(kindOf(entry.record));
		if (!frame.has_value())
		{
			report.fail(prefix + "order: " + kind + " before the first frame");
			continue;
		}
		if (where->frame != *frame)
			report.fail(prefix + "order: " + kind + " is placed in frame " + std::to_string(where->frame) + " inside frame "
				+ std::to_string(*frame));
		if (where->seq != nextSeq)
			report.fail(prefix + "order: " + kind + " has sequence number " + std::to_string(where->seq) + ", expected "
				+ std::to_string(nextSeq));
		nextSeq = where->seq + 1u;
		if (where->tickGroup != pinnedTickGroup(seam))
			report.fail(prefix + "order: " + kind + " ran in tick group " + std::to_string(where->tickGroup) + ", pinned "
				+ std::to_string(pinnedTickGroup(seam)));
		if (static_cast<int>(seam) < lastSeam)
			report.fail(prefix + "order: " + kind + " (" + std::string(seamName(static_cast<int>(seam))) + ") comes after the "
				+ std::string(seamName(lastSeam)) + " seam in frame " + std::to_string(*frame));
		lastSeam = std::max(lastSeam, static_cast<int>(seam));
	}
}

struct CapturingRenderer
{
	std::vector<VizCall>* calls = nullptr;

	void push(vizDrawList::VizOp op, std::vector<glm::vec3> points, std::vector<float> scalars,
		std::vector<std::uint32_t> words) const
	{
		VizCall call;
		call.op = op;
		call.points = std::move(points);
		call.scalars = std::move(scalars);
		call.words = std::move(words);
		calls->push_back(std::move(call));
	}

	void drawLine(glm::vec3 start, glm::vec3 end, unsigned int colorId, float thickness) const
	{
		push(vizDrawList::VizOp::Line, { start, end }, { thickness }, { colorId });
	}

	void drawCircleArc(glm::vec3 center, glm::vec3 direction, float radius, float angle, unsigned int colorId,
		float thickness) const
	{
		push(vizDrawList::VizOp::CircleArc, { center, direction }, { radius, angle, thickness }, { colorId });
	}

	void drawTriangle(glm::vec3 one, glm::vec3 two, glm::vec3 three, unsigned int colorId) const
	{
		push(vizDrawList::VizOp::Triangle, { one, two, three }, {}, { colorId });
	}

	void drawPoint(glm::vec3 point) const
	{
		push(vizDrawList::VizOp::Point, { point }, {}, {});
	}

	void drawSphere(glm::vec3 position, float radius, unsigned int colorId, float lifetime) const
	{
		push(vizDrawList::VizOp::Sphere, { position }, { radius, lifetime }, { colorId });
	}

	void drawSolidBox(glm::vec3 position, const glm::mat3& rotation, glm::vec3 extents, unsigned int colorId) const
	{
		std::vector<float> columns;
		for (int column = 0; column < 3; ++column)
		{
			for (int row = 0; row < 3; ++row)
				columns.push_back(rotation[column][row]);
		}
		push(vizDrawList::VizOp::SolidBox, { position, extents }, std::move(columns), { colorId });
	}

	void drawMesh(const std::vector<glm::vec3>& vertices, const std::vector<unsigned int>& indices, unsigned int colorId,
		unsigned int alpha) const
	{
		std::vector<std::uint32_t> words{ colorId, alpha };
		words.insert(words.end(), indices.begin(), indices.end());
		push(vizDrawList::VizOp::Mesh, vertices, {}, std::move(words));
	}
};

bool feedDrawList(const vizDrawList::DrawListRenderer& renderer, const VizCall& call)
{
	const auto shaped = [&](std::size_t points, std::size_t scalars, std::size_t words)
	{ return call.points.size() == points && call.scalars.size() == scalars && call.words.size() == words; };
	switch (call.op)
	{
	case vizDrawList::VizOp::Line:
		if (!shaped(2u, 1u, 1u))
			return false;
		renderer.drawLine(call.points[0], call.points[1], call.words[0], call.scalars[0]);
		return true;
	case vizDrawList::VizOp::CircleArc:
		if (!shaped(2u, 3u, 1u))
			return false;
		renderer.drawCircleArc(call.points[0], call.points[1], call.scalars[0], call.scalars[1], call.words[0], call.scalars[2]);
		return true;
	case vizDrawList::VizOp::Triangle:
		if (!shaped(3u, 0u, 1u))
			return false;
		renderer.drawTriangle(call.points[0], call.points[1], call.points[2], call.words[0]);
		return true;
	case vizDrawList::VizOp::Point:
		if (!shaped(1u, 0u, 0u))
			return false;
		renderer.drawPoint(call.points[0]);
		return true;
	case vizDrawList::VizOp::Sphere:
		if (!shaped(1u, 2u, 1u))
			return false;
		renderer.drawSphere(call.points[0], call.scalars[0], call.words[0], call.scalars[1]);
		return true;
	case vizDrawList::VizOp::SolidBox:
	{
		if (!shaped(2u, 9u, 1u))
			return false;
		glm::mat3 rotation(1.f);
		for (int column = 0; column < 3; ++column)
		{
			for (int row = 0; row < 3; ++row)
				rotation[column][row] = call.scalars[static_cast<std::size_t>(column * 3 + row)];
		}
		renderer.drawSolidBox(call.points[0], rotation, call.points[1], call.words[0]);
		return true;
	}
	case vizDrawList::VizOp::Mesh:
	{
		if (!call.scalars.empty() || call.words.size() < 2u)
			return false;
		const std::vector<unsigned int> indices(call.words.begin() + 2, call.words.end());
		renderer.drawMesh(call.points, indices, call.words[0], call.words[1]);
		return true;
	}
	}
	return false;
}

const dInput::MappingContext& controlsMappingContext()
{
	static const dInput::MappingContext context = dInput::gameMapping::buildDefaultContext();
	return context;
}

class HudCanvas
{
public:
	HudCanvas(const HudBegin& begin, const std::vector<Record>& recorded)
		: m_begin(begin)
		, m_recorded(recorded)
	{
	}

	std::pair<float, float> measure(const std::string& text, float scale)
	{
		HudMeasure measure;
		measure.text = text;
		measure.font = m_begin.smallFont;
		measure.scale = scale;
		if (m_produced.size() < m_recorded.size())
		{
			if (const HudMeasure* recorded = std::get_if<HudMeasure>(&m_recorded[m_produced.size()]))
			{
				if (recorded->text == measure.text && recorded->font == measure.font && bitsOf(recorded->scale) == bitsOf(scale))
				{
					measure.width = recorded->width;
					measure.height = recorded->height;
				}
			}
		}
		m_produced.emplace_back(measure);
		return { measure.width, measure.height };
	}

	void text(const std::string& text, const LinearColor& color, float x, float y, float scale)
	{
		HudText call;
		call.text = text;
		call.color = color;
		call.x = x;
		call.y = y;
		call.font = m_begin.smallFont;
		call.scale = scale;
		call.scalePosition = false;
		m_produced.emplace_back(call);
	}

	void rect(const LinearColor& color, float x, float y, float width, float height)
	{
		HudRect call;
		call.color = color;
		call.x = x;
		call.y = y;
		call.width = width;
		call.height = height;
		m_produced.emplace_back(call);
	}

	const std::vector<Record>& produced() const { return m_produced; }

private:
	const HudBegin& m_begin;
	const std::vector<Record>& m_recorded;
	std::vector<Record> m_produced;
};

void drawScoreboard(HudCanvas& canvas, const HudBegin& begin, const HudSection& section)
{
	using namespace brawlerScoreboardVisualization;

	const std::vector<ScoreboardRow>& rows = section.rows;
	const ScoreboardLayout layout = placedScoreboardLayout(ScoreboardLayout{}, section.scale, rows.size(),
		static_cast<float>(begin.canvasX), static_cast<float>(begin.canvasY));
	const std::size_t drawnRows = scoreboardDrawnRowCount(layout, rows.size());
	if (section.backgroundAlpha > 0.f)
	{
		canvas.rect(LinearColor{ kScoreboardBackdropInk.r, kScoreboardBackdropInk.g, kScoreboardBackdropInk.b,
						section.backgroundAlpha },
			layout.originX, layout.originY, layout.rowWidth, scoreboardHeight(layout, drawnRows));
	}
	for (std::size_t slot = 0u; slot < drawnRows; ++slot)
	{
		const ScoreboardRow& row = rows[slot];
		const ScoreboardInk ink = scoreboardRowInk(row.isDead);
		const LinearColor color{ ink.r, ink.g, ink.b, 1.f };
		const float textY = scoreboardRowTopY(layout, slot) + layout.textOffsetY;
		const ScoreboardInk swatch = scoreboardRowSwatch(row);
		const ScoreboardSwatchRect swatchRect = scoreboardSwatchRect(layout, slot);
		canvas.rect(LinearColor{ swatch.r, swatch.g, swatch.b, 1.f }, swatchRect.x, swatchRect.y, swatchRect.width,
			swatchRect.height);
		const std::string scoreText = std::to_string(row.score);
		const float scoreWidth = canvas.measure(scoreText, layout.textScale).first;
		canvas.text(scoreText, color, layout.originX + layout.scoreRightX - scoreWidth, textY, layout.textScale);
		if (scoreboardRowDrawsCountdown(row))
		{
			const std::string statusText = "OUT " + std::to_string(row.ticksUntilRespawn);
			const float statusWidth = canvas.measure(statusText, layout.textScale).first;
			canvas.text(statusText, color, layout.originX + layout.statusRightX - statusWidth, textY, layout.textScale);
		}
	}
}

void drawControlsHud(HudCanvas& canvas, const HudSection& section)
{
	using namespace brawlerControlsHud;

	const ControlsHudInput& input = section.controls;
	const dInput::MappingContext& context = controlsMappingContext();
	const std::vector<IndicatorRow> rows = indicatorRows(context, input);
	const std::vector<std::string> legend = legendLines(context, input);
	const ControlsHudLayout layout = scaledControlsHudLayout(ControlsHudLayout{}, section.scale);
	const float backgroundAlpha = section.backgroundAlpha;
	const LinearColor backdropColor{ kControlsHudBackdropInk.r, kControlsHudBackdropInk.g, kControlsHudBackdropInk.b,
		backgroundAlpha };
	const auto inkColor = [](const ControlsHudInk& ink) { return LinearColor{ ink.r, ink.g, ink.b, 1.f }; };
	const auto paddedRightEdge = [&](const std::string& text, float x)
	{ return x + canvas.measure(text, layout.textScale).first + layout.padding; };

	float indicatorRight = layout.originX + indicatorPanelWidth(layout, input.legendOpen);
	for (const IndicatorRow& row : rows)
	{
		indicatorRight = std::max(indicatorRight, paddedRightEdge(row.keys, indicatorKeysX(layout)));
		if (!row.label.empty())
			indicatorRight = std::max(indicatorRight, paddedRightEdge(row.label, indicatorLabelX(layout)));
		if (!row.state.empty())
			indicatorRight = std::max(indicatorRight, paddedRightEdge(row.state, indicatorStateX(layout)));
	}
	if (backgroundAlpha > 0.f)
	{
		canvas.rect(backdropColor, layout.originX, layout.originY, indicatorRight - layout.originX,
			indicatorHeight(layout, rows.size()));
	}
	for (std::size_t index = 0u; index < rows.size(); ++index)
	{
		const LinearColor color = inkColor(controlsHudRowInk(rows[index].ink));
		const float topY = indicatorRowTopY(layout, index);
		canvas.text(rows[index].keys, color, indicatorKeysX(layout), topY, layout.textScale);
		if (!rows[index].label.empty())
			canvas.text(rows[index].label, color, indicatorLabelX(layout), topY, layout.textScale);
		if (!rows[index].state.empty())
			canvas.text(rows[index].state, color, indicatorStateX(layout), topY, layout.textScale);
	}
	if (legend.empty())
		return;

	float legendRight = layout.originX + layout.legendWidth;
	for (const std::string& line : legend)
	{
		if (!line.empty())
			legendRight = std::max(legendRight, paddedRightEdge(line, legendTextX(layout)));
	}
	if (backgroundAlpha > 0.f)
	{
		canvas.rect(backdropColor, layout.originX, legendTopY(layout, rows.size()), legendRight - layout.originX,
			legendHeight(layout, legend.size()));
	}
	const LinearColor legendColor = inkColor(kControlsHudNormalInk);
	for (std::size_t index = 0u; index < legend.size(); ++index)
	{
		if (legend[index].empty())
			continue;
		canvas.text(legend[index], legendColor, legendTextX(layout), legendLineTopY(layout, rows.size(), index),
			layout.textScale);
	}
}

void drawLocalPlayerLimitNotice(HudCanvas& canvas, const HudBegin& begin, const HudSection& section)
{
	using namespace brawlerJoinScreen;

	const float scale = section.scale * static_cast<float>(begin.canvasY) / kJoinScreenReferenceCanvasHeight;
	const auto [textWidth, textHeight] = canvas.measure(section.notice, scale);
	const float padding = 8.f * scale;
	const float x = (static_cast<float>(begin.canvasX) - textWidth) * 0.5f;
	const float y = static_cast<float>(begin.canvasY) * 0.12f;
	canvas.rect(LinearColor{ kJoinScreenBackdropInk.r, kJoinScreenBackdropInk.g, kJoinScreenBackdropInk.b,
					kJoinScreenBackdropAlpha },
		x - padding, y - padding, textWidth + 2.f * padding, textHeight + 2.f * padding);
	canvas.text(section.notice, LinearColor{ kJoinScreenFocusInk.r, kJoinScreenFocusInk.g, kJoinScreenFocusInk.b, 1.f }, x, y,
		scale);
}

void drawJoinScreen(HudCanvas& canvas, const HudBegin& begin, const HudSection& section)
{
	using namespace brawlerJoinScreen;

	const JoinScreenView& view = section.joinScreen;
	const auto inkColor = [](const JoinScreenInk& ink) { return LinearColor{ ink.r, ink.g, ink.b, 1.f }; };
	const JoinScreenLayout layout = placedJoinScreenLayout(view.rows.size(), section.scale,
		static_cast<float>(begin.canvasX), static_cast<float>(begin.canvasY));
	const auto drawLine = [&](const JoinScreenRect& rect, const std::string& text, const LinearColor& color, float textScale)
	{ canvas.text(text, color, rect.x + layout.textInsetX, rect.y + layout.textOffsetY, textScale); };

	canvas.rect(LinearColor{ kJoinScreenBackdropInk.r, kJoinScreenBackdropInk.g, kJoinScreenBackdropInk.b,
					kJoinScreenBackdropAlpha },
		layout.panel.x, layout.panel.y, layout.panel.width, layout.panel.height);

	drawLine(layout.title, std::string(kJoinScreenTitle), inkColor(kJoinScreenTextInk), layout.titleTextScale);
	drawLine(layout.buildLabel, buildLabelLine(view.buildLabel), inkColor(kJoinScreenDimTextInk), layout.scale);

	for (std::size_t row = 0u; row < layout.listRowCount && row < view.rows.size(); ++row)
	{
		const JoinScreenRow& entry = view.rows[row];
		const JoinScreenRect& rect = layout.listRows[row];
		const bool focused = view.focusArea == JoinFocusArea::List && view.focusListIndex == row;
		if (focused)
			canvas.rect(inkColor(kJoinScreenFocusInk), rect.x, rect.y, layout.textInsetX * 0.5f, rect.height);
		const std::string label = entry.isThisPc ? entry.label + "   " + entry.address : entry.label;
		drawLine(rect, label, inkColor(focused ? kJoinScreenFocusInk : kJoinScreenTextInk), layout.scale);
	}

	const bool fieldFocused = view.focusArea == JoinFocusArea::Field;
	canvas.rect(inkColor(kJoinScreenFieldInk), layout.field.x, layout.field.y, layout.field.width, layout.field.height);
	drawLine(layout.field, view.fieldText, inkColor(kJoinScreenTextInk), layout.scale);

	if (fieldFocused && view.acceptsInput)
	{
		const float caretOffset = canvas.measure(view.textBeforeCursor, layout.scale).first;
		const float caretWidth = layout.scale * 2.f;
		canvas.rect(inkColor(kJoinScreenFocusInk), layout.field.x + layout.textInsetX + caretOffset,
			layout.field.y + layout.textOffsetY, (caretWidth < 1.f) ? 1.f : caretWidth,
			layout.field.height - 2.f * layout.textOffsetY);
	}

	const bool buttonFocused = view.focusArea == JoinFocusArea::JoinButton;
	canvas.rect(inkColor(buttonFocused ? kJoinScreenFocusInk : kJoinScreenFieldInk), layout.joinButton.x, layout.joinButton.y,
		layout.joinButton.width, layout.joinButton.height);
	const std::string buttonText(kJoinButtonLabel);
	const float buttonTextWidth = canvas.measure(buttonText, layout.scale).first;
	canvas.text(buttonText, inkColor(buttonFocused ? kJoinScreenBackdropInk : kJoinScreenTextInk),
		layout.joinButton.x + (layout.joinButton.width - buttonTextWidth) * 0.5f, layout.joinButton.y + layout.textOffsetY,
		layout.scale);

	const LinearColor statusColor = inkColor(joinStatusInk(view.statusTone));
	drawLine(layout.statusHeadline, view.statusHeadline, statusColor, layout.scale);
	drawLine(layout.statusDetail, view.statusDetail, statusColor, layout.scale);

	drawLine(layout.hint, localCoopHintText(), inkColor(kJoinScreenDimTextInk), layout.scale);
}

class Replay
{
public:
	explicit Replay(Report& report)
		: m_report(report)
	{
	}

	void run(const std::vector<Entry>& entries)
	{
		for (const Entry& entry : entries)
		{
			m_line = entry.line;
			std::visit([this](const auto& record) { on(record); }, entry.record);
		}
		closeFrame();
	}

private:
	struct SoloOwner
	{
		std::optional<dAttackCameraBehaviour::OrbitCameraState> state;
		std::optional<dAttackCameraBehaviour::OrbitCameraSettings> settings;
		std::optional<float> targetPitchDeg;
		std::optional<float> fov;
	};

	struct SharedFollow
	{
		std::optional<glm::dvec3> location;
		std::optional<bool> tracking;
		std::optional<float> fov;
		std::optional<glm::dvec3> quatXyz;
		std::optional<double> quatW;
	};

	struct VizGroup
	{
		std::size_t line = 0u;
		std::uint32_t owner = 0u;
		std::vector<VizCall> calls;
	};

	struct HudSectionRun
	{
		std::size_t line = 0u;
		HudSection section;
		std::vector<Record> calls;
	};

	std::string at(std::string_view field) const
	{
		return linePrefix(m_line) + "frame " + std::to_string(m_frame) + " " + std::string(field);
	}

	template <typename T>
	void same(std::string_view field, const T& recorded, const T& replayed)
	{
		++m_report.comparisons;
		const std::string recordedBits = bitsOf(recorded);
		const std::string replayedBits = bitsOf(replayed);
		if (recordedBits != replayedBits)
			m_report.fail(at(field) + ": recorded" + recordedBits.substr(0u, 160u) + " replayed" + replayedBits.substr(0u, 160u));
	}

	void fail(std::string_view message)
	{
		m_report.fail(at(message));
	}

	void sameFrameDelta(std::string_view field, float deltaSeconds)
	{
		if (m_frameDelta.has_value())
			same(field, deltaSeconds, *m_frameDelta);
	}

	void on(const Header&) {}

	void on(const FrameStart& start)
	{
		closeFrame();
		m_frame = start.frame;
		m_frameDelta = start.worldDeltaSeconds;
	}

	void closeFrame()
	{
		closeHudSection();
		m_hudBegin.reset();
		if (m_viz.has_value())
		{
			m_line = m_viz->line;
			fail("VB: the visualization call has no VE in its frame");
			m_viz.reset();
		}
	}

	void on(const SoloCameraSeed& seed)
	{
		same("CS.state", seed.state,
			dAttackCameraBehaviour::seedFromUERotation(static_cast<float>(seed.isoPitchDeg), static_cast<float>(seed.isoYawDeg),
				seed.settings));
		SoloOwner& owner = m_solo[seed.owner];
		owner.state = seed.state;
		owner.settings = seed.settings;
		owner.targetPitchDeg = dAttackCameraBehaviour::pitchDegFromUEPitchDegrees(static_cast<float>(seed.isoPitchDeg), seed.settings);
		owner.fov.reset();
	}

	void on(const SoloCameraIntegrate& step)
	{
		SoloOwner& owner = m_solo[step.owner];
		sameFrameDelta("CI.deltaSeconds", step.deltaSeconds);
		if (owner.state.has_value())
			same("CI.before", step.before, *owner.state);

		if (!step.groundKnown)
			same("CI.groundUpUe", step.groundUpUe, dAttackCameraBehaviour::kCameraUp);
		const std::optional<brawlerCameraDirector::SoloGround> ground = step.groundKnown
			? std::optional<brawlerCameraDirector::SoloGround>(
				brawlerCameraDirector::SoloGround{ step.groundUpUe, step.groundSupportedRaw })
			: std::nullopt;
		const dAttackCameraBehaviour::OrbitCameraInput input = brawlerCameraDirector::soloCameraInput(
			brawlerCameraDirector::SoloLookControls{ step.blockLook, step.lookUnits, step.aimStick }, ground,
			static_cast<float>(step.isoPitchDeg), static_cast<float>(step.isoYawDeg), step.invertMouseX, step.settings);
		const float targetPitchDeg = input.targetPitchDeg;
		same("CI.input", step.input, input);
		same("CI.after", step.after, dAttackCameraBehaviour::integrate(step.deltaSeconds, input, step.settings, step.before));

		owner.state = step.after;
		owner.settings = step.settings;
		owner.targetPitchDeg = targetPitchDeg;
	}

	void on(const SoloCameraBoom& boom)
	{
		SoloOwner& owner = m_solo[boom.owner];
		if (owner.state.has_value())
			same("CB.state", boom.state, *owner.state);
		if (owner.settings.has_value())
			same("CB.settings", boom.settings, *owner.settings);
		if (owner.targetPitchDeg.has_value())
			same("CB.targetPitchDeg", boom.targetPitchDeg, *owner.targetPitchDeg);
		if (owner.fov.has_value())
			same("CB.fovBefore", boom.fovBefore, *owner.fov);

		const brawlerCameraDirector::SoloBoom solo =
			brawlerCameraDirector::soloBoom(boom.state, boom.targetPitchDeg, boom.settings, boom.aspect);
		const FRotator boomRotation(-solo.view.pitchDeg, solo.view.yawDeg, 0.f);
		same("CB.rotation", boom.rotation, glm::dvec3(boomRotation.Pitch, boomRotation.Yaw, boomRotation.Roll));
		same("CB.armLength", boom.armLength, solo.armLength);
		const float renderedFovDeg = solo.renderedFovDeg;
		same("CB.fovRendered", boom.fovRendered, renderedFovDeg);
		same("CB.fovAfter", boom.fovAfter,
			FMath::IsNearlyEqual(boom.fovBefore, renderedFovDeg) ? boom.fovBefore : renderedFovDeg);
		owner.fov = boom.fovAfter;
	}

	void on(const SharedCamera& camera)
	{
		sameFrameDelta("SC.deltaSeconds", camera.deltaSeconds);
		if (m_shared.location.has_value())
			same("SC.locationBefore", camera.locationBefore, *m_shared.location);
		if (m_shared.tracking.has_value())
			same("SC.trackingBefore", camera.trackingBefore, *m_shared.tracking);
		if (camera.hasCamera && m_shared.fov.has_value())
			same("SC.fovBefore", camera.fovBefore, *m_shared.fov);

		const brawlerCameraDirector::SharedLens lens =
			brawlerCameraDirector::sharedLens(camera.matchSolo, camera.isoOwn, camera.solo, camera.aspect);
		const dAttackCameraBehaviour::IsoFramingSettings framing = lens.framing;
		same("SC.framing", camera.framing, framing);
		const float renderedFov = lens.renderedFovDegrees;
		same("SC.renderedFov", camera.renderedFov, renderedFov);
		const float fovAfter = !camera.hasCamera ? 0.f
			: (FMath::IsNearlyEqual(camera.fovBefore, renderedFov) ? camera.fovBefore : renderedFov);
		same("SC.fovAfter", camera.fovAfter, fovAfter);
		if (camera.hasCamera)
			m_shared.fov = camera.fovAfter;

		const FRotator rotationBefore(camera.rotationBefore.x, camera.rotationBefore.y, camera.rotationBefore.z);
		const FRotator targetRotation(camera.targetRotation.x, camera.targetRotation.y, camera.targetRotation.z);
		same("SC.rotationSet", camera.rotationSet, !rotationBefore.Equals(targetRotation, 0.01f));

		if (camera.positions.empty())
		{
			m_shared.location = camera.locationBefore;
			m_shared.tracking = camera.trackingBefore;
			if (camera.rotationSet)
			{
				m_shared.quatXyz.reset();
				m_shared.quatW.reset();
			}
			return;
		}

		TArray<FVector> positions;
		for (const glm::dvec3& position : camera.positions)
			positions.Add(FVector(position.x, position.y, position.z));

		const FQuat cameraRot(camera.quatXyz.x, camera.quatXyz.y, camera.quatXyz.z, camera.quatW);
		if (camera.rotationSet)
		{
			const FQuat targetQuat = targetRotation.Quaternion();
			same("SC.quatXyz", camera.quatXyz, glm::dvec3(targetQuat.X, targetQuat.Y, targetQuat.Z));
			same("SC.quatW", camera.quatW, targetQuat.W);
		}
		else if (m_shared.quatXyz.has_value() && m_shared.quatW.has_value())
		{
			same("SC.quatXyz", camera.quatXyz, *m_shared.quatXyz);
			same("SC.quatW", camera.quatW, *m_shared.quatW);
		}
		m_shared.quatXyz = camera.quatXyz;
		m_shared.quatW = camera.quatW;

		const FVector forward = cameraRot.GetForwardVector();
		same("SC.forward", camera.forward, glm::dvec3(forward.X, forward.Y, forward.Z));
		const brawlerCameraDirector::GroupFraming<cameraMathUImpl::UnrealCameraMath> group =
			brawlerCameraDirector::frameGroup<cameraMathUImpl::UnrealCameraMath>(positions, cameraRot, forward,
				FVector(camera.locationBefore.x, camera.locationBefore.y, camera.locationBefore.z), camera.trackingBefore,
				camera.deltaSeconds, framing, camera.aspect,
				brawlerCameraDirector::SharedFollow{ camera.deadzone, camera.stopCm, camera.posLerp });
		same("SC.halfScreenH", camera.halfScreenH, group.halfScreenH);
		same("SC.halfScreenV", camera.halfScreenV, group.halfScreenV);
		same("SC.targetDistance", camera.targetDistance, group.targetDistance);
		const FVector targetLocation = group.targetLocation;
		same("SC.targetLocation", camera.targetLocation, glm::dvec3(targetLocation.X, targetLocation.Y, targetLocation.Z));

		const dAttackCameraBehaviour::FollowStep step = group.step;
		same("SC.trackingAfter", camera.trackingAfter, step.tracking);
		same("SC.locationSet", camera.locationSet, step.tracking);
		same("SC.locationAfter", camera.locationAfter, step.position);
		m_shared.location = step.tracking ? step.position : camera.locationBefore;
		m_shared.tracking = step.tracking;
	}

	void on(const VizBegin& begin)
	{
		sameFrameDelta("VB.deltaSeconds", begin.deltaSeconds);
		if (m_viz.has_value())
			fail("VB: a visualization call opens inside another");
		m_viz = VizGroup{ m_line, begin.owner, {} };
	}

	void on(const VizCall& call)
	{
		if (!m_viz.has_value() || m_viz->owner != call.owner)
		{
			fail("VC: a seam call outside its visualization call");
			return;
		}
		m_viz->calls.push_back(call);
	}

	void on(const VizEnd& end)
	{
		if (!m_viz.has_value() || m_viz->owner != end.owner)
		{
			fail("VE: closes no visualization call");
			m_viz.reset();
			return;
		}
		if (!end.drew && !m_viz->calls.empty())
			fail("VE: drew nothing, yet seam calls were recorded");

		vizDrawList::VizDrawList list;
		const vizDrawList::DrawListRenderer renderer(list, m_viz->owner);
		for (const VizCall& call : m_viz->calls)
		{
			if (!feedDrawList(renderer, call))
				fail("VC: a seam call of the wrong shape");
		}
		std::vector<VizCall> replayed;
		vizDrawList::replay(list, CapturingRenderer{ &replayed });
		same("VC.count", static_cast<std::uint64_t>(m_viz->calls.size()), static_cast<std::uint64_t>(replayed.size()));
		const std::size_t common = std::min(m_viz->calls.size(), replayed.size());
		for (std::size_t index = 0u; index < common; ++index)
		{
			VizCall expected = replayed[index];
			expected.where = m_viz->calls[index].where;
			expected.owner = m_viz->calls[index].owner;
			++m_report.comparisons;
			if (encode(m_viz->calls[index]) != encode(expected))
			{
				fail("VC." + std::to_string(index) + ": recorded " + encode(m_viz->calls[index]).substr(0u, 160u) + " replayed "
					+ encode(expected).substr(0u, 160u));
			}
		}
		m_viz.reset();
	}

	void on(const HudBegin& begin)
	{
		closeHudSection();
		m_hudBegin = begin;
	}

	void on(const HudSection& section)
	{
		closeHudSection();
		if (!m_hudBegin.has_value())
		{
			fail("HS: a HUD section outside a HUD draw");
			return;
		}
		m_hudSection = HudSectionRun{ m_line, section, {} };
	}

	void onHudCall(const Record& call)
	{
		if (!m_hudSection.has_value())
		{
			fail(std::string(kindOf(call)) + ": a HUD call outside a replayed HUD section");
			return;
		}
		m_hudSection->calls.push_back(call);
	}

	void on(const HudMeasure& call) { onHudCall(call); }
	void on(const HudText& call) { onHudCall(call); }
	void on(const HudRect& call) { onHudCall(call); }
	void on(const HudLine& call) { onHudCall(call); }

	void closeHudSection()
	{
		if (!m_hudSection.has_value())
			return;
		const std::size_t line = m_line;
		m_line = m_hudSection->line;
		const HudSection& section = m_hudSection->section;
		const HudBegin& begin = *m_hudBegin;
		HudCanvas canvas(begin, m_hudSection->calls);
		bool replayable = true;
		switch (section.section)
		{
		case HudSectionKind::Scoreboard:
			drawScoreboard(canvas, begin, section);
			break;
		case HudSectionKind::ControlsHud:
			drawControlsHud(canvas, section);
			break;
		case HudSectionKind::LocalPlayerLimitNotice:
			drawLocalPlayerLimitNotice(canvas, begin, section);
			break;
		case HudSectionKind::JoinScreen:
			drawJoinScreen(canvas, begin, section);
			break;
		default:
			replayable = false;
			fail("HS: HUD section " + std::to_string(static_cast<int>(section.section)) + " is recorded but this replay does not draw it");
			break;
		}
		if (replayable)
		{
			same("HS.firstLocalPlayer", begin.firstLocalPlayer, true);
			const std::vector<Record>& produced = canvas.produced();
			same("HS.calls", static_cast<std::uint64_t>(m_hudSection->calls.size()), static_cast<std::uint64_t>(produced.size()));
			const std::size_t common = std::min(m_hudSection->calls.size(), produced.size());
			for (std::size_t index = 0u; index < common; ++index)
			{
				++m_report.comparisons;
				const std::string recorded = encodeUnplaced(m_hudSection->calls[index]);
				const std::string replayed = encodeUnplaced(produced[index]);
				if (recorded != replayed)
					fail("HS." + std::to_string(index) + ": recorded " + recorded.substr(0u, 160u) + " replayed " + replayed.substr(0u, 160u));
			}
		}
		m_hudSection.reset();
		m_line = line;
	}

	Report& m_report;
	std::size_t m_line = 0u;
	std::uint64_t m_frame = 0u;
	std::optional<float> m_frameDelta;
	std::map<std::uint32_t, SoloOwner> m_solo;
	SharedFollow m_shared;
	std::optional<VizGroup> m_viz;
	std::optional<HudBegin> m_hudBegin;
	std::optional<HudSectionRun> m_hudSection;
};

Report replayLines(const std::vector<std::string>& lines)
{
	Report report;
	const std::vector<Entry> entries = parseLines(lines, report);
	checkOrder(entries, report);
	Replay(report).run(entries);
	return report;
}

struct RecordingLines
{
	std::vector<std::string> lines;
	std::size_t droppedTailLines = 0u;
};

RecordingLines readRecording(const std::filesystem::path& path)
{
	std::ifstream in(path, std::ios::binary);
	const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	RecordingLines result;
	std::size_t begin = 0u;
	while (begin < text.size())
	{
		const std::size_t end = text.find('\n', begin);
		if (end == std::string::npos)
		{
			result.lines.push_back(text.substr(begin));
			break;
		}
		result.lines.push_back(text.substr(begin, end - begin));
		begin = end + 1u;
	}
	if (!text.empty() && text.back() != '\n')
	{
		std::size_t lastFrame = result.lines.size();
		while (lastFrame > 0u && result.lines[lastFrame - 1u].rfind("F ", 0u) != 0u)
			--lastFrame;
		const std::size_t keep = (lastFrame > 0u) ? lastFrame - 1u : 0u;
		result.droppedTailLines = result.lines.size() - keep;
		result.lines.resize(keep);
	}
	return result;
}

constexpr std::string_view kSoloExcerpt[] = {
	"H 1 3 5468697264506572736f6e4d6170",
	"F 53 3e56d634 3fcadac688000000",
	"CS 53 0 0 1 c04e000000000000 0000000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a0"
		"0000 00000000 0 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 000"
		"00000 42700000 00000000 00000000 00000000 3f800000 00000000 00000000 00000000",
	"CB 53 1 0 1 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 "
		"0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 0"
		"0000000 00000000 00000000 3f800000 00000000 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42b40000 42839ef1 "
		"42839ef1",
	"CI 53 2 0 1 3e56d634 00000000 00000000 0 00000000 00000000 0 0 00000000 00000000 00000000 0 00000000 00000000 3f800000 c04e000000000000 0000"
		"000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f8000"
		"00 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 0 00000000 00000000 00000000 8000000"
		"0 42700000 00000000 00000000 3f800000 00000000 00000000 3f800000 0 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 00000000 0"
		"0000000 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 00000000 00000000 00000000",
	"CB 53 3 0 1 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 "
		"0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 0"
		"0000000 00000000 00000000 3f800000 00000000 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42839ef1 42839ef1 "
		"42839ef1",
	"VB 53 4 2 1 3e56d634",
	"VE 53 5 2 1 0",
	"HB 53 6 255 0 1 1280 720 44656661756c74526567756c6172466f6e74",
	"HS 53 7 255 1 3f800000 00000000 1 1 0 0 0 3f666666 3e4ccccd 3e4ccccd 1 0 0 0 0 ~",
	"HR 53 8 255 3f666666 3e4ccccd 3e4ccccd 3f800000 44904000 43b10000 41f00000 41400000",
	"HM 53 9 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 53 10 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43b08000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HS 53 11 255 2 3f800000 3ecccccd 0 1 0 0 0 0 ~",
	"HM 53 12 255 35202f205061642059 44656661756c74526567756c6172466f6e74 3f800000 424c0000 41700000",
	"HM 53 13 255 37 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 53 14 255 38 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 53 15 255 39 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 53 16 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 53 17 255 48202f2056696577 44656661756c74526567756c6172466f6e74 3f800000 42400000 41700000",
	"HR 53 18 255 00000000 00000000 00000000 3ecccccd 41400000 41400000 42a00000 42d00000",
	"HT 53 19 255 35202f205061642059 3f666666 3f666666 3f666666 3f800000 41900000 41800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 53 20 255 37 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42000000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 53 21 255 38 3f800000 3f59999a 3e4ccccd 3f800000 41900000 42400000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 53 22 255 39 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 53 23 255 30 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42a00000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 53 24 255 48202f2056696577 3f666666 3f666666 3f666666 3f800000 41900000 42c00000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"F 54 3cbdf168 3f97be2d00000000",
	"CI 54 0 0 1 3cbdf168 00000000 00000000 0 00000000 00000000 0 0 00000000 00000000 00000000 0 00000000 00000000 3f800000 c04e000000000000 0000"
		"000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f8000"
		"00 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 0 00000000 00000000 00000000 8000000"
		"0 42700000 00000000 00000000 3f800000 00000000 00000000 3f800000 0 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 00000000 0"
		"0000000 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 00000000 00000000 00000000",
	"CB 54 1 0 1 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 "
		"0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 0"
		"0000000 00000000 00000000 3f800000 00000000 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42839ef1 42839ef1 "
		"42839ef1",
	"VB 54 2 2 1 3cbdf168",
	"VE 54 3 2 1 0",
	"HB 54 4 255 0 1 1280 720 44656661756c74526567756c6172466f6e74",
	"HS 54 5 255 1 3f800000 00000000 1 1 0 0 0 3f666666 3e4ccccd 3e4ccccd 1 0 0 0 0 ~",
	"HR 54 6 255 3f666666 3e4ccccd 3e4ccccd 3f800000 44904000 43b10000 41f00000 41400000",
	"HM 54 7 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 54 8 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43b08000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HS 54 9 255 2 3f800000 3ecccccd 0 1 0 0 0 0 ~",
	"HM 54 10 255 35202f205061642059 44656661756c74526567756c6172466f6e74 3f800000 424c0000 41700000",
	"HM 54 11 255 37 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 54 12 255 38 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 54 13 255 39 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 54 14 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 54 15 255 48202f2056696577 44656661756c74526567756c6172466f6e74 3f800000 42400000 41700000",
	"HR 54 16 255 00000000 00000000 00000000 3ecccccd 41400000 41400000 42a00000 42d00000",
	"HT 54 17 255 35202f205061642059 3f666666 3f666666 3f666666 3f800000 41900000 41800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 54 18 255 37 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42000000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 54 19 255 38 3f800000 3f59999a 3e4ccccd 3f800000 41900000 42400000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 54 20 255 39 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 54 21 255 30 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42a00000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 54 22 255 48202f2056696577 3f666666 3f666666 3f666666 3f800000 41900000 42c00000 44656661756c74526567756c6172466f6e74 3f800000 0",
};

constexpr std::string_view kSharedExcerpt[] = {
	"H 1 3 5468697264506572736f6e4d6170",
	"F 812 3c23d774 3f847aee80000000",
	"SC 812 0 0 3c23d774 42c80000 41200000 40c00000 3fe38e39 1 413547ae 1 43c80000 43960000 44fa0000 46c35000 40200000 3e19999a 3fc00000 43340000"
		" 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b4000"
		"0 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 1 42839ef1 c04e000000000000 0000000000000000 0000000000000000 c04dfffffffffffc 00000"
		"00000000000 0000000000000000 2 409a2f6dee000000 4094648859000000 407b8c6de0000000 408ff70000000000 4098b18000000000 406c880000000000 0000000"
		"000000000 0000000000000000 0000000000000000 0 42200000 1 44ca34a6 44637b3a 00000000 46c35000 42839ef1 42839ef1 0 8000000000000000 3fdfffffff"
		"fffffe 0000000000000000 3febb67ae8584caa 3fe0000000000002 0000000000000000 bfebb67ae8584ca8 43099ef5 43a7f0d0 4555ed38 c076a0c02400000c 4096"
		"8b042c800000 40a9c5892105745a 1 1 c035b91865b1f284 4055a43aefbf257f 4068bdb2558d0371",
	"CS 812 1 0 0 c04e000000000000 0000000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a"
		"00000 00000000 0 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00"
		"000000 42700000 00000000 00000000 00000000 3f800000 00000000 00000000 00000000",
	"CB 812 2 0 0 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0"
		" 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 "
		"00000000 00000000 00000000 3f800000 00000000 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42b40000 42839ef1"
		" 42839ef1",
	"CI 812 3 0 0 3c23d774 00000000 00000000 0 00000000 00000000 0 0 00000000 00000000 00000000 0 00000000 00000000 3f800000 c04e000000000000 000"
		"0000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f800"
		"000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 0 00000000 00000000 00000000 800000"
		"00 42700000 00000000 00000000 3f800000 00000000 00000000 3f800000 0 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 00000000 "
		"00000000 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 00000000 00000000 00000000",
	"CB 812 4 0 0 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0"
		" 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 "
		"00000000 00000000 00000000 3f800000 00000000 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42839ef1 42839ef1"
		" 42839ef1",
	"CI 812 5 0 1 3c23d774 00000000 00000000 0 00000000 00000000 0 1 b7a66000 3f5db444 3efffe89 1 befffe89 b7a66000 3f5db444 c04e000000000000 000"
		"0000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f800"
		"000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 0 00000000 00000000 00000000 800000"
		"00 42700000 befffe89 b7a66000 3f5db444 befffe89 b7a66000 3f5db444 1 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 40f855e3 "
		"00000000 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 40f8a7cf 00000000 00000000",
	"CB 812 6 0 1 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0"
		" 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 "
		"00000000 00000000 00000000 3f800000 40f8a7cf 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42839ef1 42839ef1"
		" 42839ef1",
	"VB 812 7 2 1 3c23d774",
	"VC 812 8 2 1 1 2 41545b85 4099e2ba c187795d 412d759d 406c5caf c1700714 1 3c23d70a 1 1",
	"VC 812 9 2 1 1 2 412a72c1 40739b3d c1732a2d 412b0594 40721c5c c1728460 1 3c23d70a 1 1",
	"VC 812 10 2 1 1 2 412b0594 40721c5c c1728460 412b9c24 4070a353 c171e11a 1 3c23d70a 1 1",
	"VC 812 11 2 1 1 2 412b9c24 4070a353 c171e11a 412c3660 406f3045 c171406b 1 3c23d70a 1 1",
	"VC 812 12 2 1 1 2 412c3660 406f3045 c171406b 412cd438 406dc358 c170a264 1 3c23d70a 1 1",
	"VC 812 13 2 1 1 2 412cd438 406dc358 c170a264 412d759d 406c5caf c1700714 1 3c23d70a 1 1",
	"VC 812 14 2 1 1 2 412d759d 406c5caf c1700714 412e1a82 406afc6e c16f6e89 1 3c23d70a 1 1",
	"VC 812 15 2 1 1 2 412e1a82 406afc6e c16f6e89 412ec2d2 4069a2ba c16ed8d4 1 3c23d70a 1 1",
	"VC 812 16 2 1 1 2 412ec2d2 4069a2ba c16ed8d4 412f6e7e 40684fb2 c16e4603 1 3c23d70a 1 1",
	"VC 812 17 2 1 1 2 412f6e7e 40684fb2 c16e4603 41301d76 40670379 c16db625 1 3c23d70a 1 1",
	"VC 812 18 2 1 1 2 41301d76 40670379 c16db625 4130cfaa 4065be2e c16d2948 1 3c23d70a 1 1",
	"VC 812 19 2 1 1 2 4148310a 40a22abb c18b0f70 41464bbd 40a07768 c18a52f1 1 3c23d70a 1 1",
	"VC 812 20 2 1 1 2 41464bbd 40a07768 c18a52f1 4144bab4 409e7569 c1897460 1 3c23d70a 1 1",
	"VC 812 21 2 1 1 2 4144bab4 409e7569 c1897460 41438a7d 409c34cf c1887ab3 1 3c23d70a 1 1",
	"VC 812 22 2 1 1 2 41438a7d 409c34cf c1887ab3 4142c499 4099c7a5 c1876db9 1 3c23d70a 1 1",
	"VC 812 23 2 1 1 2 4142c499 4099c7a5 c1876db9 41426f3a 40974156 c18655db 1 3c23d70a 1 1",
	"VC 812 24 2 1 1 2 41426f3a 40974156 c18655db 41428d0c 4094b61a c1853bdb 1 3c23d70a 1 1",
	"VC 812 25 2 1 1 2 41428d0c 4094b61a c1853bdb 41431d1f 40923a4d c1842889 1 3c23d70a 1 1",
	"VC 812 26 2 1 1 2 41431d1f 40923a4d c1842889 41441af0 408fe1d5 c1832483 1 3c23d70a 1 1",
	"VC 812 27 2 1 1 2 41441af0 408fe1d5 c1832483 41457e93 408dbf78 c18237ea 1 3c23d70a 1 1",
	"VC 812 28 2 1 1 2 41457e93 408dbf78 c18237ea 41473ce5 408be44b c1816a24 1 3c23d70a 1 1",
	"VC 812 29 2 1 1 2 4150d241 4096a3c8 c186118f 4146007c 40a26d2b c18b2c38 1 3c23d70a 1 1",
	"VC 812 30 2 1 1 2 4150d22e 40af94dc c18277fb 4141971b 4096dbb6 c17bee64 1 3d23d70a 1 0",
	"VC 812 31 2 1 3 3 41415612 40989dab c17b2794 4141d825 409519c1 c17cb534 412f2e1c 406d9bb0 c171abe7 0 1 0",
	"VC 812 32 2 1 3 3 41415612 40989dab c17b2794 412f2e1c 406d9bb0 c171abe7 412eac09 4074a384 c1701e46 0 1 0",
	"VC 812 33 2 1 3 3 412eac09 4074a384 c1701e46 412f2e1c 406d9bb0 c171abe7 412d759d 406c5caf c1700714 0 1 0",
	"VC 812 34 2 1 1 2 4141971b 4096dbb6 c17bee64 412d759d 406c5caf c1700714 1 3ca3d70a 1 0",
	"VC 812 35 2 1 4 10 4150d241 4096a3c8 c186118f 414cf538 40909069 c1837010 4150d241 4096a3c8 c186118f 414bd3ee 409173e3 c183d292 4150d241 4096"
		"a3c8 c186118f 414b845c 4091c55d c183f5db 4150d241 4096a3c8 c186118f 414aa7ce 4092ebf7 c184756e 4150d241 4096a3c8 c186118f 414a7009 40934f44 "
		"c184a06e 0 26 14 55 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VC 812 36 2 1 4 10 414cf538 40909069 c1837010 4149182f 408a7d08 c180ce90 414bd3ee 409173e3 c183d292 4146d59b 408c43fd c1819395 414b845c 4091"
		"c55d c183f5db 41463676 408ce6f3 c181da27 414aa7ce 4092ebf7 c184756e 41447d5b 408f3429 c182d94e 414a7009 40934f44 c184a06e 41440dd1 408ffac1 "
		"c1832f4d 0 26 14 90 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VC 812 37 2 1 4 10 4149182f 408a7d08 c180ce90 414616ef 4085c34b c17d8576 4146d59b 408c43fd c1819395 4142f359 40883b2f c17fa8be 41463676 408c"
		"e6f3 c181da27 41421653 40891d84 c1803662 41447d5b 408f3429 c182d94e 413fb1ad 408c4fdb c18198c2 41440dd1 408ffac1 c1832f4d 413f16c2 408d63af "
		"c1821034 0 26 14 40 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VE 812 38 2 1 1",
	"VB 812 39 2 0 3c23d774",
	"VE 812 40 2 0 0",
	"HB 812 41 255 0 1 1280 720 44656661756c74526567756c6172466f6e74",
	"HS 812 42 255 1 3f800000 00000000 2 0 0 0 0 3f800000 3f800000 3f800000 1 0 0 0 3f666666 3e4ccccd 3e4ccccd 1 0 0 0 0 ~",
	"HR 812 43 255 3f800000 3f800000 3f800000 3f800000 44904000 43ac8000 41f00000 41400000",
	"HM 812 44 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 812 45 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43ac0000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HR 812 46 255 3f666666 3e4ccccd 3e4ccccd 3f800000 44904000 43b58000 41f00000 41400000",
	"HM 812 47 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 812 48 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43b50000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HS 812 49 255 2 3f800000 3ecccccd 0 1 1 0 0 0 ~",
	"HM 812 50 255 37 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 812 51 255 38 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 812 52 255 39 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 812 53 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 812 54 255 48202f2056696577 44656661756c74526567756c6172466f6e74 3f800000 42400000 41700000",
	"HR 812 55 255 00000000 00000000 00000000 3ecccccd 41400000 41400000 42a00000 42b00000",
	"HT 812 56 255 37 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 41800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 812 57 255 38 3f800000 3f59999a 3e4ccccd 3f800000 41900000 42000000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 812 58 255 39 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42400000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 812 59 255 30 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 812 60 255 48202f2056696577 3f666666 3f666666 3f666666 3f800000 41900000 42a00000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"F 813 3c23d774 3f847aee80000000",
	"SC 813 0 0 3c23d774 42c80000 41200000 40c00000 3fe38e39 1 413547ae 1 43c80000 43960000 44fa0000 46c35000 40200000 3e19999a 3fc00000 43340000"
		" 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b4000"
		"0 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 1 42839ef1 c04e000000000000 0000000000000000 0000000000000000 c04dfffffffffffc 00000"
		"00000000000 0000000000000000 2 409a2f6dee000000 4094648859000000 407b8c8550000000 408ff70000000000 4098b18000000000 406c880000000000 c035b91"
		"865b1f284 4055a43aefbf257f 4068bdb2558d0371 1 42200000 1 44ca34a6 44637b3a 00000000 46c35000 42839ef1 42839ef1 0 8000000000000000 3fdfffffff"
		"fffffe 0000000000000000 3febb67ae8584caa 3fe0000000000002 0000000000000000 bfebb67ae8584ca8 43099ef5 43a7f0ff 4555ed49 c076a0c8a400000c 4096"
		"8b042c800000 40a9c58c6f239dc8 1 1 c0451246d83e1cd4 4064fe058ca05c5a 4077ffb0a6ca9575",
	"CI 813 1 0 2 3c23d774 00000000 00000000 0 00000000 00000000 0 0 00000000 00000000 00000000 0 00000000 00000000 3f800000 c04e000000000000 000"
		"0000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f800"
		"000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 0 00000000 00000000 00000000 800000"
		"00 42700000 00000000 00000000 3f800000 00000000 00000000 3f800000 0 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 00000000 "
		"00000000 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 00000000 00000000 00000000",
	"CB 813 2 0 2 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0"
		" 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 "
		"00000000 00000000 00000000 3f800000 00000000 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42839ef1 42839ef1"
		" 42839ef1",
	"CI 813 3 0 1 3c23d774 00000000 00000000 0 00000000 00000000 0 1 b7a66000 3f5db444 3efffe88 1 befffe88 b7a66000 3f5db444 c04e000000000000 000"
		"0000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f800"
		"000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 0 00000000 00000000 00000000 800000"
		"00 42700000 befffe88 b7a66000 3f5db444 befffe88 b7a66000 3f5db444 1 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 40f8a7cf "
		"00000000 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 40f8f9bb 00000000 00000000",
	"CB 813 4 0 1 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0"
		" 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 "
		"00000000 00000000 00000000 3f800000 40f8f9bb 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42839ef1 42839ef1"
		" 42839ef1",
	"VB 813 5 2 1 3c23d774",
	"VC 813 6 2 1 1 2 415451eb 4099ee8c c1877dd6 412dd59e 406b90e0 c16fad88 1 3c23d70a 1 1",
	"VC 813 7 2 1 1 2 412ac828 4072bd9c c172c8eb 412b5d2e 40714222 c1722496 1 3c23d70a 1 1",
	"VC 813 8 2 1 1 2 412b5d2e 40714222 c1722496 412bf5e5 406fcc92 c17182d2 1 3c23d70a 1 1",
	"VC 813 9 2 1 1 2 412bf5e5 406fcc92 c17182d2 412c923f 406e5d16 c170e3af 1 3c23d70a 1 1",
	"VC 813 10 2 1 1 2 412c923f 406e5d16 c170e3af 412d322c 406cf3ce c170473b 1 3c23d70a 1 1",
	"VC 813 11 2 1 1 2 412d322c 406cf3ce c170473b 412dd59e 406b90e0 c16fad88 1 3c23d70a 1 1",
	"VC 813 12 2 1 1 2 412dd59e 406b90e0 c16fad88 412e7c85 406a3470 c16f16a5 1 3c23d70a 1 1",
	"VC 813 13 2 1 1 2 412e7c85 406a3470 c16f16a5 412f26ce 4068de9e c16e829e 1 3c23d70a 1 1",
	"VC 813 14 2 1 1 2 412f26ce 4068de9e c16e829e 412fd46a 40678f8d c16df185 1 3c23d70a 1 1",
	"VC 813 15 2 1 1 2 412fd46a 40678f8d c16df185 41308548 4066475c c16d6366 1 3c23d70a 1 1",
	"VC 813 16 2 1 1 2 41308548 4066475c c16d6366 41313957 40650630 c16cd851 1 3c23d70a 1 1",
	"VC 813 17 2 1 1 2 41480f4d 40a212a6 c18b045f 41462f08 40a059ca c18a457a 1 3c23d70a 1 1",
	"VC 813 18 2 1 1 2 41462f08 40a059ca c18a457a 4144a3ec 409e5337 c18964ed 1 3c23d70a 1 1",
	"VC 813 19 2 1 1 2 4144a3ec 409e5337 c18964ed 41437a59 409c0f29 c18869c1 1 3c23d70a 1 1",
	"VC 813 20 2 1 1 2 41437a59 409c0f29 c18869c1 4142bb9b 40999fc5 c1875bd0 1 3c23d70a 1 1",
	"VC 813 21 2 1 1 2 4142bb9b 40999fc5 c1875bd0 41426da9 40971886 c186438b 1 3c23d70a 1 1",
	"VC 813 22 2 1 1 2 41426da9 40971886 c186438b 414292f4 40948dac c18529b5 1 3c23d70a 1 1",
	"VC 813 23 2 1 1 2 414292f4 40948dac c18529b5 41432a51 40921391 c184171e 1 3c23d70a 1 1",
	"VC 813 24 2 1 1 2 41432a51 40921391 c184171e 41442f04 408fbe0d c1831460 1 3c23d70a 1 1",
	"VC 813 25 2 1 1 2 41442f04 408fbe0d c1831460 414598e6 408d9fce c182298f 1 3c23d70a 1 1",
	"VC 813 26 2 1 1 2 414598e6 408d9fce c182298f 41475ca6 408bc9c9 c1815e05 1 3c23d70a 1 1",
	"VC 813 27 2 1 1 2 4150d241 4096a544 c186118f 4145de05 40a24ea6 c18b1e5d 1 3c23d70a 1 1",
	"VC 813 28 2 1 1 2 4150d22e 40af9659 c18277fb 4141c074 4096b0aa c17bc7d2 1 3d23d70a 1 0",
	"VC 813 29 2 1 3 3 4141801b 409871e1 c17b005e 414200ce 4094ef73 c17c8f47 412f8972 406cd9f0 c17156b6 0 1 0",
	"VC 813 30 2 1 3 3 4141801b 409871e1 c17b005e 412f8972 406cd9f0 c17156b6 412f08bf 4073decc c16fc7cd 0 1 0",
	"VC 813 31 2 1 3 3 412f08bf 4073decc c16fc7cd 412f8972 406cd9f0 c17156b6 412dd59e 406b90e0 c16fad88 0 1 0",
	"VC 813 32 2 1 1 2 4141c074 4096b0aa c17bc7d2 412dd59e 406b90e0 c16fad88 1 3ca3d70a 1 0",
	"VC 813 33 2 1 4 10 4150d241 4096a544 c186118f 414d0724 409086a3 c1836b30 4150d241 4096a544 c186118f 414be342 409166c9 c183cc41 4150d241 4096"
		"a544 c186118f 414b92c3 4091b758 c183ef24 4150d241 4096a544 c186118f 414ab2d6 4092db64 c1846d9c 4150d241 4096a544 c186118f 414a79ee 40933e0a "
		"c1849854 0 26 14 55 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VC 813 34 2 1 4 10 414d0724 409086a3 c1836b30 41493c08 408a6802 c180c4d1 414be342 409166c9 c183cc41 4146f444 408c284c c18186f3 414b92c3 4091"
		"b758 c183ef24 41465343 408cc96b c181ccb9 414ab2d6 4092db64 c1846d9c 4144936c 408f1185 c182c9a9 414a79ee 40933e0a c1849854 4144219c 408fd6d3 "
		"c1831f1a 0 26 14 90 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VC 813 35 2 1 4 10 41493c08 408a6802 c180c4d1 414648b9 4085a586 c17d6a64 4146f444 408c284c c18186f3 41431def 40881424 c17f85a4 41465343 408c"
		"c96b c181ccb9 41423e53 4088f3ec c18023bb 4144936c 408f1185 c182c9a9 413fd052 408c1f2d c1818309 4144219c 408fd6d3 c1831f1a 413f323f 408d3134 "
		"c181f9b3 0 26 14 40 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VE 813 36 2 1 1",
	"VB 813 37 2 2 3c23d774",
	"VE 813 38 2 2 0",
	"HB 813 39 255 0 1 1280 720 44656661756c74526567756c6172466f6e74",
	"HS 813 40 255 1 3f800000 00000000 2 1 0 0 0 3f666666 3e4ccccd 3e4ccccd 2 0 0 0 3e4ccccd 3ee66666 3f733333 1 0 0 0 0 ~",
	"HR 813 41 255 3f666666 3e4ccccd 3e4ccccd 3f800000 44904000 43ac8000 41f00000 41400000",
	"HM 813 42 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 813 43 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43ac0000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HR 813 44 255 3e4ccccd 3ee66666 3f733333 3f800000 44904000 43b58000 41f00000 41400000",
	"HM 813 45 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 813 46 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43b50000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HS 813 47 255 2 3f800000 3ecccccd 0 1 1 0 0 0 ~",
	"HM 813 48 255 37 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 813 49 255 38 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 813 50 255 39 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 813 51 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 813 52 255 48202f2056696577 44656661756c74526567756c6172466f6e74 3f800000 42400000 41700000",
	"HR 813 53 255 00000000 00000000 00000000 3ecccccd 41400000 41400000 42a00000 42b00000",
	"HT 813 54 255 37 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 41800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 813 55 255 38 3f800000 3f59999a 3e4ccccd 3f800000 41900000 42000000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 813 56 255 39 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42400000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 813 57 255 30 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 813 58 255 48202f2056696577 3f666666 3f666666 3f666666 3f800000 41900000 42a00000 44656661756c74526567756c6172466f6e74 3f800000 0",
};

constexpr std::string_view kFrontEndExcerpt[] = {
	"H 1 0 5468697264506572736f6e4d6170",
	"F 0 00000000 3fa1111111111111",
	"HB 0 0 255 0 1 1280 720 44656661756c74526567756c6172466f6e74",
	"HS 0 1 255 4 3f800000 00000000 0 1 0 0 0 0 ~ 646576 6 54686973205043 3132372e302e302e313a37373737 1 3132372e302e302e313a37383737 3132372"
		"e302e302e313a37383737 0 3132372e302e302e313a37383935 3132372e302e302e313a37383935 0 3132372e302e302e313a37383635 3132372e302e302e313a373"
		"83635 0 3132372e302e302e313a37383637 3132372e302e302e313a37383637 0 3132372e302e302e313a37383636 3132372e302e302e313a37383636 0 1 0 3132"
		"372e302e302e313a37383737 3132372e302e302e313a37383737 1 0 5479706520616e20616464726573732c206f72207069636b206f6e652061626f76652c20746865"
		"6e207072657373204a6f696e2e ~",
	"HR 0 2 255 00000000 00000000 00000000 3f4ccccd 43b40000 43430000 440c0000 43a50000",
	"HT 0 3 255 4f47427261776c6572202d206a6f696e206120736572766572 3f800000 3f800000 3f800000 3f800000 43bf0000 43560000 44656661756c74526567"
		"756c6172466f6e74 3fb33333 0",
	"HT 0 4 255 4275696c643a20646576 3f1eb852 3f1eb852 3f28f5c3 3f800000 43bf0000 43700000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 0 5 255 546869732050432020203132372e302e302e313a37373737 3f800000 3f800000 3f800000 3f800000 43bf0000 43850000 44656661756c7452656775"
		"6c6172466f6e74 3f800000 0",
	"HT 0 6 255 3132372e302e302e313a37383737 3f800000 3f800000 3f800000 3f800000 43bf0000 438f0000 44656661756c74526567756c6172466f6e74 3f800"
		"000 0",
	"HT 0 7 255 3132372e302e302e313a37383935 3f800000 3f800000 3f800000 3f800000 43bf0000 43990000 44656661756c74526567756c6172466f6e74 3f800"
		"000 0",
	"HT 0 8 255 3132372e302e302e313a37383635 3f800000 3f800000 3f800000 3f800000 43bf0000 43a30000 44656661756c74526567756c6172466f6e74 3f800"
		"000 0",
	"HT 0 9 255 3132372e302e302e313a37383637 3f800000 3f800000 3f800000 3f800000 43bf0000 43ad0000 44656661756c74526567756c6172466f6e74 3f800"
		"000 0",
	"HT 0 10 255 3132372e302e302e313a37383636 3f800000 3f800000 3f800000 3f800000 43bf0000 43b70000 44656661756c74526567756c6172466f6e74 3f80"
		"0000 0",
	"HR 0 11 255 3df5c28f 3df5c28f 3e19999a 3f800000 43bc0000 43c38000 44040000 41c00000",
	"HT 0 12 255 3132372e302e302e313a37383737 3f800000 3f800000 3f800000 3f800000 43bf0000 43c50000 44656661756c74526567756c6172466f6e74 3f80"
		"0000 0",
	"HM 0 13 255 3132372e302e302e313a37383737 44656661756c74526567756c6172466f6e74 3f800000 42a40000 41700000",
	"HR 0 14 255 3f7ae148 3f47ae14 3e800000 3f800000 43e80000 43c50000 40000000 41900000",
	"HR 0 15 255 3df5c28f 3df5c28f 3e19999a 3f800000 43bc0000 43d38000 42c00000 41c00000",
	"HM 0 16 255 4a6f696e 44656661756c74526567756c6172466f6e74 3f800000 41c00000 41700000",
	"HT 0 17 255 4a6f696e 3f800000 3f800000 3f800000 3f800000 43ce0000 43d50000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 0 18 255 5479706520616e20616464726573732c206f72207069636b206f6e652061626f76652c207468656e207072657373204a6f696e2e 3f1eb852 3f1eb852 3"
		"f28f5c3 3f800000 43bf0000 43e50000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 0 19 255 ~ 3f1eb852 3f1eb852 3f28f5c3 3f800000 43bf0000 43ee0000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 0 20 255 4166746572206a6f696e696e673a2054616220616464732061206c6f63616c20706c617965722c20456e642072656d6f766573206f6e65 3f1eb852 3f1e"
		"b852 3f28f5c3 3f800000 43bf0000 43f70000 44656661756c74526567756c6172466f6e74 3f800000 0",
};

constexpr std::string_view kAttackExcerpt[] = {
	"H 1 3 5468697264506572736f6e4d6170",
	"F 447 3c23d708 3f847ae100000000",
	"CI 447 0 0 2 3c23d708 00000000 00000000 0 00000000 00000000 0 1 b7a66000 3f5db444 3efffe89 1 befffe89 b7a66000 3f5db444 c04e000000000000 000"
		"0000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f800"
		"000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 0 00000000 00000000 00000000 800000"
		"00 42700000 befffe89 b7a66000 3f5db444 befffe89 b7a66000 3f5db444 1 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 40838a00 "
		"00000000 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 4083dbec 00000000 00000000",
	"CB 447 1 0 2 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0"
		" 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 "
		"00000000 00000000 00000000 3f800000 4083dbec 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42839ef1 42839ef1"
		" 42839ef1",
	"VB 447 2 2 2 3c23d708",
	"VC 447 3 2 2 4 14 41470538 40841c73 c1838cfe 413026ce 4031b25f c17b59ff 414668bf 4088517f c1829e9f 412e1d39 404dbeb4 c17524df 41463689 408d1"
		"8d7 c181d374 412d75dc 406d9a50 c16fda69 41466aa2 4091f7b9 c1813b1a 412e2384 4087096f c16be2bc 414708f9 40974c64 c180ca0d 41303352 4098ce55 c"
		"168f114 41480b31 409c9a77 c1808ee2 4133900c 40aa7d40 c167669f 414951d9 40a16739 c1808aa6 4137d0e7 40ba7d1a c1674a61 0 38 0 150 0 1 2 2 1 3 2"
		" 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9 8 9 10 10 9 11 10 11 12 12 11 13",
	"VC 447 4 2 2 1 2 4150d241 4096a6fd c186118f 41486eb3 409e3857 c18087e2 1 3d23d70a 1 0",
	"VC 447 5 2 2 3 3 4148f93b 40a05c41 c1808238 4147e42b 409c146d c1808d8c 4135872d 40aca548 c168dc84 0 1 0",
	"VC 447 6 2 2 3 3 4148f93b 40a05c41 c1808238 4135872d 40aca548 c168dc84 41369c3d 40b0ed1c c168c5da 0 1 0",
	"VC 447 7 2 2 3 3 41369c3d 40b0ed1c c168c5da 4135872d 40aca548 c168dc84 4134dbbc 40afe0d4 c16737f0 0 1 0",
	"VC 447 8 2 2 1 2 41486eb3 409e3857 c18087e2 4134dbbc 40afe0d4 c16737f0 1 3ca3d70a 1 0",
	"VC 447 9 2 2 1 2 41545b85 4099e5ef c187795d 412d759d 406c631a c1700714 1 3c23d70a 1 1",
	"VC 447 10 2 2 1 2 412a72c1 4073a1a7 c1732a2d 412b0594 407222c6 c1728460 1 3c23d70a 1 1",
	"VC 447 11 2 2 1 2 412b0594 407222c6 c1728460 412b9c24 4070a9bd c171e11a 1 3c23d70a 1 1",
	"VC 447 12 2 2 1 2 412b9c24 4070a9bd c171e11a 412c3660 406f36ae c171406c 1 3c23d70a 1 1",
	"VC 447 13 2 2 1 2 412c3660 406f36ae c171406c 412cd438 406dc9c2 c170a264 1 3c23d70a 1 1",
	"VC 447 14 2 2 1 2 412cd438 406dc9c2 c170a264 412d759d 406c631a c1700714 1 3c23d70a 1 1",
	"VC 447 15 2 2 1 2 412d759d 406c631a c1700714 412e1a82 406b02d8 c16f6e89 1 3c23d70a 1 1",
	"VC 447 16 2 2 1 2 412e1a82 406b02d8 c16f6e89 412ec2d2 4069a924 c16ed8d4 1 3c23d70a 1 1",
	"VC 447 17 2 2 1 2 412ec2d2 4069a924 c16ed8d4 412f6e7e 4068561c c16e4603 1 3c23d70a 1 1",
	"VC 447 18 2 2 1 2 412f6e7e 4068561c c16e4603 41301d76 406709e2 c16db625 1 3c23d70a 1 1",
	"VC 447 19 2 2 1 2 41301d76 406709e2 c16db625 4130cfaa 4065c498 c16d2948 1 3c23d70a 1 1",
	"VC 447 20 2 2 1 2 4148310a 40a22df0 c18b0f70 41464bbd 40a07a9d c18a52f1 1 3c23d70a 1 1",
	"VC 447 21 2 2 1 2 41464bbd 40a07a9d c18a52f1 4144bab4 409e789e c1897460 1 3c23d70a 1 1",
	"VC 447 22 2 2 1 2 4144bab4 409e789e c1897460 41438a7d 409c3804 c1887ab3 1 3c23d70a 1 1",
	"VC 447 23 2 2 1 2 41438a7d 409c3804 c1887ab3 4142c499 4099cada c1876db9 1 3c23d70a 1 1",
	"VC 447 24 2 2 1 2 4142c499 4099cada c1876db9 41426f3a 4097448b c18655db 1 3c23d70a 1 1",
	"VC 447 25 2 2 1 2 41426f3a 4097448b c18655db 41428d0c 4094b94f c1853bdb 1 3c23d70a 1 1",
	"VC 447 26 2 2 1 2 41428d0c 4094b94f c1853bdb 41431d1f 40923d82 c1842889 1 3c23d70a 1 1",
	"VC 447 27 2 2 1 2 41431d1f 40923d82 c1842889 41441af0 408fe50a c1832483 1 3c23d70a 1 1",
	"VC 447 28 2 2 1 2 41441af0 408fe50a c1832483 41457e93 408dc2ad c18237ea 1 3c23d70a 1 1",
	"VC 447 29 2 2 1 2 41457e93 408dc2ad c18237ea 41473ce5 408be780 c1816a24 1 3c23d70a 1 1",
	"VC 447 30 2 2 1 2 4150d241 4096a6fd c186118f 4146007c 40a27060 c18b2c38 1 3c23d70a 1 1",
	"VE 447 31 2 2 1",
	"VB 447 32 2 1 3c23d708",
	"VC 447 33 2 1 1 2 41b01c64 3faba475 c116b211 41b01cca 3fae3e01 c14b7e9c 1 3c23d70a 1 1",
	"VC 447 34 2 1 1 2 41b276fb 3faddf48 c14b4372 41b1fed1 3fadf2a6 c14b58bc 1 3c23d70a 1 1",
	"VC 447 35 2 1 1 2 41b1fed1 3fadf2a6 c14b58bc 41b1867a 3fae05d0 c14b694d 1 3c23d70a 1 1",
	"VC 447 36 2 1 1 2 41b1867a 3fae05d0 c14b694d 41b10dfd 3fae18c4 c14b7523 1 3c23d70a 1 1",
	"VC 447 37 2 1 1 2 41b10dfd 3fae18c4 c14b7523 41b0956a 3fae2b7f c14b7c3e 1 3c23d70a 1 1",
	"VC 447 38 2 1 1 2 41b0956a 3fae2b7f c14b7c3e 41b01cca 3fae3e01 c14b7e9c 1 3c23d70a 1 1",
	"VC 447 39 2 1 1 2 41b01cca 3fae3e01 c14b7e9c 41afa42b 3fae5047 c14b7c3e 1 3c23d70a 1 1",
	"VC 447 40 2 1 1 2 41afa42b 3fae5047 c14b7c3e 41af2b97 3fae6250 c14b7523 1 3c23d70a 1 1",
	"VC 447 41 2 1 1 2 41af2b97 3fae6250 c14b7523 41aeb31a 3fae741a c14b694d 1 3c23d70a 1 1",
	"VC 447 42 2 1 1 2 41aeb31a 3fae741a c14b694d 41ae3ac2 3fae85a2 c14b58bb 1 3c23d70a 1 1",
	"VC 447 43 2 1 1 2 41ae3ac2 3fae85a2 c14b58bb 41adc299 3fae96e7 c14b4372 1 3c23d70a 1 1",
	"VC 447 44 2 1 1 2 41b74653 3faab73d c11a0ed3 41b74a15 3faad6c4 c11c9ab4 1 3c23d70a 1 1",
	"VC 447 45 2 1 1 2 41b74a15 3faad6c4 c11c9ab4 41b7145d 3faafe9f c11f1db4 1 3c23d70a 1 1",
	"VC 447 46 2 1 1 2 41b7145d 3faafe9f c11f1db4 41b6a6da 3fab2d8d c12183b8 1 3c23d70a 1 1",
	"VC 447 47 2 1 1 2 41b6a6da 3fab2d8d c12183b8 41b604f8 3fab6219 c123b98a 1 3c23d70a 1 1",
	"VC 447 48 2 1 1 2 41b604f8 3fab6219 c123b98a 41b533ca 3fab9a9c c125ad79 1 3c23d70a 1 1",
	"VC 447 49 2 1 1 2 41b533ca 3fab9a9c c125ad79 41b439d6 3fabd552 c1274fe2 1 3c23d70a 1 1",
	"VC 447 50 2 1 1 2 41b439d6 3fabd552 c1274fe2 41b31ef2 3fac1065 c12893af 1 3c23d70a 1 1",
	"VC 447 51 2 1 1 2 41b31ef2 3fac1065 c12893af 41b1ebf4 3fac49fd c1296ec0 1 3c23d70a 1 1",
	"VC 447 52 2 1 1 2 41b1ebf4 3fac49fd c1296ec0 41b0aa76 3fac804c c129da3a 1 3c23d70a 1 1",
	"VC 447 53 2 1 1 2 41b0aa76 3fac804c c129da3a 41af6488 3facb19f c129d2c1 1 3c23d70a 1 1",
	"VC 447 54 2 1 1 2 41b01c6e 3fabe0f6 c11b7ed8 41b81c56 3faaa8bb c11b7ed8 1 3c23d70a 1 1",
	"VC 447 55 2 1 1 2 41b02dfe 400f8921 c11b6827 41b02695 3fee7962 c1301e74 1 3d23d70a 1 0",
	"VC 447 56 2 1 3 3 41b027fd 3ff7af87 c13074e9 41b0252e 3fe5433c c12fc7fe 41b01c19 3fa9b5d5 c1492993 0 1 0",
	"VC 447 57 2 1 3 3 41b027fd 3ff7af87 c13074e9 41b01c19 3fa9b5d5 c1492993 41b01ee8 3fbc2221 c149d67f 0 1 0",
	"VC 447 58 2 1 3 3 41b01ee8 3fbc2221 c149d67f 41b01c19 3fa9b5d5 c1492993 41b01cca 3fae3e01 c14b7e9c 0 1 0",
	"VC 447 59 2 1 1 2 41b02695 3fee7962 c1301e74 41b01cca 3fae3e01 c14b7e9c 1 3ca3d70a 1 0",
	"VC 447 60 2 1 4 10 41b01c6e 3fabe0f6 c11b7ed8 41af2df7 3fac5cfd c1227335 41b01c6e 3fabe0f6 c11b7ed8 41afe392 3fac4439 c122ae7d 41b01c6e 3fab"
		"e0f6 c11b7ed8 41b01c7c 3fac3bb8 c122b202 41b01c6e 3fabe0f6 c11b7ed8 41b0d392 3fac1dff c1228d45 41b01c6e 3fabe0f6 c11b7ed8 41b10b00 3fac1443 "
		"c1227334 0 26 14 55 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VC 447 61 2 1 4 10 41af2df7 3fac5cfd c1227335 41ae3f80 3facd905 c1296791 41afe392 3fac4439 c122ae7d 41afaab5 3faca77c c129de23 41b01c7c 3fac"
		"3bb8 c122b202 41b01c8a 3fac9679 c129e52c 41b0d392 3fac1dff c1228d45 41b18ab5 3fac5b07 c1299bb1 41b10b00 3fac1443 c1227334 41b1f992 3fac478f "
		"c1296791 0 26 14 90 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VC 447 62 2 1 4 10 41ae3f80 3facd905 c1296791 41ad8607 3fad397c c12ed04a 41afaab5 3faca77c c129de23 41af7e7b 3facf4b0 c12f74f9 41b01c8a 3fac"
		"9679 c129e52c 41b01c94 3facdd10 c12f7ebf 41b18ab5 3fac5b07 c1299bb1 41b21926 3fac8a80 c12f18b0 41b1f992 3fac478f c1296791 41b2b31f 3fac6f75 "
		"c12ed04a 0 26 14 40 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VE 447 63 2 1 1",
	"HB 447 64 255 0 1 1280 720 44656661756c74526567756c6172466f6e74",
	"HS 447 65 255 1 3f800000 00000000 2 1 0 0 0 3f666666 3e4ccccd 3e4ccccd 2 0 0 0 3e4ccccd 3ee66666 3f733333 1 0 0 0 0 ~",
	"HR 447 66 255 3f666666 3e4ccccd 3e4ccccd 3f800000 44904000 43ac8000 41f00000 41400000",
	"HM 447 67 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 447 68 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43ac0000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HR 447 69 255 3e4ccccd 3ee66666 3f733333 3f800000 44904000 43b58000 41f00000 41400000",
	"HM 447 70 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 447 71 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43b50000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HS 447 72 255 2 3f800000 3ecccccd 0 1 0 0 0 0 ~",
	"HM 447 73 255 35202f205061642059 44656661756c74526567756c6172466f6e74 3f800000 424c0000 41700000",
	"HM 447 74 255 37 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 447 75 255 38 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 447 76 255 39 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 447 77 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 447 78 255 48202f2056696577 44656661756c74526567756c6172466f6e74 3f800000 42400000 41700000",
	"HR 447 79 255 00000000 00000000 00000000 3ecccccd 41400000 41400000 42a00000 42d00000",
	"HT 447 80 255 35202f205061642059 3f666666 3f666666 3f666666 3f800000 41900000 41800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 447 81 255 37 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42000000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 447 82 255 38 3f800000 3f59999a 3e4ccccd 3f800000 41900000 42400000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 447 83 255 39 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 447 84 255 30 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42a00000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 447 85 255 48202f2056696577 3f666666 3f666666 3f666666 3f800000 41900000 42c00000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"F 448 3c23d778 3f847aef00000000",
	"CI 448 0 0 2 3c23d778 00000000 00000000 0 00000000 00000000 0 1 b7a66000 3f5db444 3efffe87 1 befffe87 b7a66000 3f5db444 c04e000000000000 000"
		"0000000000000 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0 0 3f800000 3f800"
		"000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 0 00000000 00000000 00000000 800000"
		"00 42700000 befffe87 b7a66000 3f5db444 befffe87 b7a66000 3f5db444 1 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 4083dbec "
		"00000000 00000000 00000000 42700000 00000000 00000000 00000000 3f800000 40842dd8 00000000 00000000",
	"CB 448 1 0 2 42700000 3fe38e39 40200000 3e19999a 3fc00000 43340000 42dc0000 41200000 42a00000 41a00000 43700000 00000000 41a00000 00000000 0"
		" 0 3f800000 3f800000 451c4000 44098000 42200000 1 42680000 42b40000 420c0000 42960000 42b40000 3e4ccccd 3e99999a 43b40000 00000000 42700000 "
		"00000000 00000000 00000000 3f800000 40842dd8 00000000 00000000 c04e000000000000 0000000000000000 0000000000000000 451c4000 42839ef1 42839ef1"
		" 42839ef1",
	"VB 448 2 2 2 3c23d778",
	"VC 448 3 2 2 4 14 41470538 40841c80 c1838cfe 413026ce 4031b279 c17b59ff 414668bf 4088518c c1829e9f 412e1d39 404dbece c17524df 41463689 408d1"
		"8e4 c181d374 412d75dc 406d9a6a c16fda69 41466aa2 4091f7c6 c1813b1a 412e2384 4087097c c16be2bc 414708f9 40974c71 c180ca0d 41303352 4098ce62 c"
		"168f114 41480b31 409c9a84 c1808ee2 4133900c 40aa7d4c c167669f 414951d9 40a16746 c1808aa6 4137d0e7 40ba7d27 c1674a61 0 38 0 150 0 1 2 2 1 3 2"
		" 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9 8 9 10 10 9 11 10 11 12 12 11 13",
	"VC 448 4 2 2 1 2 4150d241 4096a70a c186118f 414795bd 409a719e c180a071 1 3d23d70a 1 0",
	"VC 448 5 2 2 3 3 41480510 409ca711 c18089d3 4147266a 40983c2b c180b70f 4132ee81 40a088c1 c1699b0e 0 1 0",
	"VC 448 6 2 2 3 3 41480510 409ca711 c18089d3 4132ee81 40a088c1 c1699b0e 4133cd27 40a4f3a7 c1694098 0 1 0",
	"VC 448 7 2 2 3 3 4133cd27 40a4f3a7 c1694098 4132ee81 40a088c1 c1699b0e 4132088a 40a34a4b c167dbaa 0 1 0",
	"VC 448 8 2 2 1 2 414795bd 409a719e c180a071 4132088a 40a34a4b c167dbaa 1 3ca3d70a 1 0",
	"VC 448 9 2 2 1 2 41545b85 4099e5fc c187795d 412d759d 406c6334 c1700714 1 3c23d70a 1 1",
	"VC 448 10 2 2 1 2 412a72c1 4073a1c1 c1732a2d 412b0594 407222e0 c1728460 1 3c23d70a 1 1",
	"VC 448 11 2 2 1 2 412b0594 407222e0 c1728460 412b9c24 4070a9d7 c171e11a 1 3c23d70a 1 1",
	"VC 448 12 2 2 1 2 412b9c24 4070a9d7 c171e11a 412c3660 406f36c8 c171406c 1 3c23d70a 1 1",
	"VC 448 13 2 2 1 2 412c3660 406f36c8 c171406c 412cd438 406dc9dc c170a264 1 3c23d70a 1 1",
	"VC 448 14 2 2 1 2 412cd438 406dc9dc c170a264 412d759d 406c6334 c1700714 1 3c23d70a 1 1",
	"VC 448 15 2 2 1 2 412d759d 406c6334 c1700714 412e1a82 406b02f2 c16f6e89 1 3c23d70a 1 1",
	"VC 448 16 2 2 1 2 412e1a82 406b02f2 c16f6e89 412ec2d2 4069a93e c16ed8d4 1 3c23d70a 1 1",
	"VC 448 17 2 2 1 2 412ec2d2 4069a93e c16ed8d4 412f6e7e 40685636 c16e4603 1 3c23d70a 1 1",
	"VC 448 18 2 2 1 2 412f6e7e 40685636 c16e4603 41301d76 406709fc c16db625 1 3c23d70a 1 1",
	"VC 448 19 2 2 1 2 41301d76 406709fc c16db625 4130cfaa 4065c4b2 c16d2948 1 3c23d70a 1 1",
	"VC 448 20 2 2 1 2 4148310a 40a22dfd c18b0f70 41464bbd 40a07aaa c18a52f1 1 3c23d70a 1 1",
	"VC 448 21 2 2 1 2 41464bbd 40a07aaa c18a52f1 4144bab4 409e78ab c1897460 1 3c23d70a 1 1",
	"VC 448 22 2 2 1 2 4144bab4 409e78ab c1897460 41438a7d 409c3811 c1887ab3 1 3c23d70a 1 1",
	"VC 448 23 2 2 1 2 41438a7d 409c3811 c1887ab3 4142c499 4099cae7 c1876db9 1 3c23d70a 1 1",
	"VC 448 24 2 2 1 2 4142c499 4099cae7 c1876db9 41426f3a 40974498 c18655db 1 3c23d70a 1 1",
	"VC 448 25 2 2 1 2 41426f3a 40974498 c18655db 41428d0c 4094b95c c1853bdb 1 3c23d70a 1 1",
	"VC 448 26 2 2 1 2 41428d0c 4094b95c c1853bdb 41431d1f 40923d8f c1842889 1 3c23d70a 1 1",
	"VC 448 27 2 2 1 2 41431d1f 40923d8f c1842889 41441af0 408fe517 c1832483 1 3c23d70a 1 1",
	"VC 448 28 2 2 1 2 41441af0 408fe517 c1832483 41457e93 408dc2ba c18237ea 1 3c23d70a 1 1",
	"VC 448 29 2 2 1 2 41457e93 408dc2ba c18237ea 41473ce5 408be78d c1816a24 1 3c23d70a 1 1",
	"VC 448 30 2 2 1 2 4150d241 4096a70a c186118f 4146007c 40a2706d c18b2c38 1 3c23d70a 1 1",
	"VE 448 31 2 2 1",
	"VB 448 32 2 1 3c23d778",
	"VC 448 33 2 1 1 2 41b01c64 3fabbeec c116b211 41b01cca 3fae5878 c14b7e9c 1 3c23d70a 1 1",
	"VC 448 34 2 1 1 2 41b276fb 3fadf9bf c14b4372 41b1fed1 3fae0d1d c14b58bc 1 3c23d70a 1 1",
	"VC 448 35 2 1 1 2 41b1fed1 3fae0d1d c14b58bc 41b1867a 3fae2047 c14b694d 1 3c23d70a 1 1",
	"VC 448 36 2 1 1 2 41b1867a 3fae2047 c14b694d 41b10dfd 3fae333b c14b7523 1 3c23d70a 1 1",
	"VC 448 37 2 1 1 2 41b10dfd 3fae333b c14b7523 41b0956a 3fae45f6 c14b7c3e 1 3c23d70a 1 1",
	"VC 448 38 2 1 1 2 41b0956a 3fae45f6 c14b7c3e 41b01cca 3fae5878 c14b7e9c 1 3c23d70a 1 1",
	"VC 448 39 2 1 1 2 41b01cca 3fae5878 c14b7e9c 41afa42b 3fae6abe c14b7c3e 1 3c23d70a 1 1",
	"VC 448 40 2 1 1 2 41afa42b 3fae6abe c14b7c3e 41af2b97 3fae7cc7 c14b7523 1 3c23d70a 1 1",
	"VC 448 41 2 1 1 2 41af2b97 3fae7cc7 c14b7523 41aeb31a 3fae8e91 c14b694d 1 3c23d70a 1 1",
	"VC 448 42 2 1 1 2 41aeb31a 3fae8e91 c14b694d 41ae3ac2 3faea019 c14b58bb 1 3c23d70a 1 1",
	"VC 448 43 2 1 1 2 41ae3ac2 3faea019 c14b58bb 41adc299 3faeb15e c14b4372 1 3c23d70a 1 1",
	"VC 448 44 2 1 1 2 41b74653 3faad1b4 c11a0ed3 41b74a15 3faaf13b c11c9ab4 1 3c23d70a 1 1",
	"VC 448 45 2 1 1 2 41b74a15 3faaf13b c11c9ab4 41b7145d 3fab1916 c11f1db4 1 3c23d70a 1 1",
	"VC 448 46 2 1 1 2 41b7145d 3fab1916 c11f1db4 41b6a6da 3fab4804 c12183b8 1 3c23d70a 1 1",
	"VC 448 47 2 1 1 2 41b6a6da 3fab4804 c12183b8 41b604f8 3fab7c90 c123b98a 1 3c23d70a 1 1",
	"VC 448 48 2 1 1 2 41b604f8 3fab7c90 c123b98a 41b533ca 3fabb513 c125ad79 1 3c23d70a 1 1",
	"VC 448 49 2 1 1 2 41b533ca 3fabb513 c125ad79 41b439d6 3fabefc9 c1274fe2 1 3c23d70a 1 1",
	"VC 448 50 2 1 1 2 41b439d6 3fabefc9 c1274fe2 41b31ef2 3fac2adc c12893af 1 3c23d70a 1 1",
	"VC 448 51 2 1 1 2 41b31ef2 3fac2adc c12893af 41b1ebf4 3fac6474 c1296ec0 1 3c23d70a 1 1",
	"VC 448 52 2 1 1 2 41b1ebf4 3fac6474 c1296ec0 41b0aa76 3fac9ac3 c129da3a 1 3c23d70a 1 1",
	"VC 448 53 2 1 1 2 41b0aa76 3fac9ac3 c129da3a 41af6488 3faccc16 c129d2c1 1 3c23d70a 1 1",
	"VC 448 54 2 1 1 2 41b01c6e 3fabfb6d c11b7ed8 41b81c56 3faac332 c11b7ed8 1 3c23d70a 1 1",
	"VC 448 55 2 1 1 2 41b02dfe 400f965d c11b6827 41b02695 3fee93da c1301e74 1 3d23d70a 1 0",
	"VC 448 56 2 1 3 3 41b027fd 3ff7c9ff c13074e9 41b0252e 3fe55db4 c12fc7fe 41b01c19 3fa9d04c c1492993 0 1 0",
	"VC 448 57 2 1 3 3 41b027fd 3ff7c9ff c13074e9 41b01c19 3fa9d04c c1492993 41b01ee8 3fbc3c98 c149d67f 0 1 0",
	"VC 448 58 2 1 3 3 41b01ee8 3fbc3c98 c149d67f 41b01c19 3fa9d04c c1492993 41b01cca 3fae5878 c14b7e9c 0 1 0",
	"VC 448 59 2 1 1 2 41b02695 3fee93da c1301e74 41b01cca 3fae5878 c14b7e9c 1 3ca3d70a 1 0",
	"VC 448 60 2 1 4 10 41b01c6e 3fabfb6d c11b7ed8 41af2df7 3fac7774 c1227335 41b01c6e 3fabfb6d c11b7ed8 41afe392 3fac5eb0 c122ae7d 41b01c6e 3fab"
		"fb6d c11b7ed8 41b01c7c 3fac562f c122b202 41b01c6e 3fabfb6d c11b7ed8 41b0d392 3fac3876 c1228d45 41b01c6e 3fabfb6d c11b7ed8 41b10b00 3fac2eba "
		"c1227334 0 26 14 55 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VC 448 61 2 1 4 10 41af2df7 3fac7774 c1227335 41ae3f80 3facf37c c1296791 41afe392 3fac5eb0 c122ae7d 41afaab5 3facc1f3 c129de23 41b01c7c 3fac"
		"562f c122b202 41b01c8a 3facb0f0 c129e52c 41b0d392 3fac3876 c1228d45 41b18ab5 3fac757e c1299bb1 41b10b00 3fac2eba c1227334 41b1f992 3fac6206 "
		"c1296791 0 26 14 90 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VC 448 62 2 1 4 10 41ae3f80 3facf37c c1296791 41ad8607 3fad53f4 c12ed04a 41afaab5 3facc1f3 c129de23 41af7e7b 3fad0f27 c12f74f9 41b01c8a 3fac"
		"b0f0 c129e52c 41b01c94 3facf787 c12f7ebf 41b18ab5 3fac757e c1299bb1 41b21926 3faca4f7 c12f18b0 41b1f992 3fac6206 c1296791 41b2b31f 3fac89ec "
		"c12ed04a 0 26 14 40 0 1 2 2 1 3 2 3 4 4 3 5 4 5 6 6 5 7 6 7 8 8 7 9",
	"VE 448 63 2 1 1",
	"HB 448 64 255 0 1 1280 720 44656661756c74526567756c6172466f6e74",
	"HS 448 65 255 1 3f800000 00000000 2 1 0 0 0 3f666666 3e4ccccd 3e4ccccd 2 0 0 0 3e4ccccd 3ee66666 3f733333 1 0 0 0 0 ~",
	"HR 448 66 255 3f666666 3e4ccccd 3e4ccccd 3f800000 44904000 43ac8000 41f00000 41400000",
	"HM 448 67 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 448 68 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43ac0000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HR 448 69 255 3e4ccccd 3ee66666 3f733333 3f800000 44904000 43b58000 41f00000 41400000",
	"HM 448 70 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HT 448 71 255 30 3f800000 3f800000 3f800000 3f800000 44986000 43b50000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HS 448 72 255 2 3f800000 3ecccccd 0 1 0 0 0 0 ~",
	"HM 448 73 255 35202f205061642059 44656661756c74526567756c6172466f6e74 3f800000 424c0000 41700000",
	"HM 448 74 255 37 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 448 75 255 38 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 448 76 255 39 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 448 77 255 30 44656661756c74526567756c6172466f6e74 3f800000 40e00000 41700000",
	"HM 448 78 255 48202f2056696577 44656661756c74526567756c6172466f6e74 3f800000 42400000 41700000",
	"HR 448 79 255 00000000 00000000 00000000 3ecccccd 41400000 41400000 42a00000 42d00000",
	"HT 448 80 255 35202f205061642059 3f666666 3f666666 3f666666 3f800000 41900000 41800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 448 81 255 37 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42000000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 448 82 255 38 3f800000 3f59999a 3e4ccccd 3f800000 41900000 42400000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 448 83 255 39 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42800000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 448 84 255 30 3f0ccccd 3f0ccccd 3f0ccccd 3f800000 41900000 42a00000 44656661756c74526567756c6172466f6e74 3f800000 0",
	"HT 448 85 255 48202f2056696577 3f666666 3f666666 3f666666 3f800000 41900000 42c00000 44656661756c74526567756c6172466f6e74 3f800000 0",
};

template <std::size_t N>
std::vector<std::string> linesOf(const std::string_view (&excerpt)[N])
{
	return std::vector<std::string>(std::begin(excerpt), std::end(excerpt));
}

std::vector<std::string> edited(const std::vector<std::string>& lines, const std::function<void(Record&)>& edit)
{
	std::vector<std::string> result;
	for (const std::string& line : lines)
	{
		std::optional<Record> record = decode(line);
		if (!record.has_value())
		{
			result.push_back(line);
			continue;
		}
		edit(*record);
		result.push_back(encodeRecord(*record));
	}
	return result;
}

float oneStepUp(float value)
{
	return std::nextafter(value, std::numeric_limits<float>::infinity());
}

std::vector<std::string> withTheLastCameraCallAfterTheVisualization(const std::vector<std::string>& lines)
{
	std::vector<Record> records;
	for (const std::string& line : lines)
		records.push_back(*decode(line));
	const auto isFrame = [&](std::size_t index) { return std::holds_alternative<FrameStart>(records[index]); };
	const auto seamAt = [&](std::size_t index) { return seamOf(records[index]); };

	std::size_t frameStart = 0u;
	while (frameStart < records.size() && !isFrame(frameStart))
		++frameStart;
	std::size_t frameEnd = frameStart + 1u;
	while (frameEnd < records.size() && !isFrame(frameEnd))
		++frameEnd;
	std::optional<std::size_t> camera;
	std::optional<std::size_t> lastVisualization;
	for (std::size_t index = frameStart + 1u; index < frameEnd; ++index)
	{
		if (seamAt(index) == Seam::Camera)
			camera = index;
		if (seamAt(index) == Seam::Visualization)
			lastVisualization = index;
	}
	if (!camera.has_value() || !lastVisualization.has_value() || *camera > *lastVisualization)
		return lines;

	const Record moved = records[*camera];
	records.erase(records.begin() + static_cast<std::ptrdiff_t>(*camera));
	records.insert(records.begin() + static_cast<std::ptrdiff_t>(*lastVisualization), moved);
	std::uint32_t seq = 0u;
	for (std::size_t index = frameStart + 1u; index < frameEnd; ++index)
	{
		Placement where = *placementOf(records[index]);
		where.seq = seq++;
		setPlacement(records[index], where);
	}
	std::vector<std::string> result;
	for (const Record& record : records)
		result.push_back(encodeRecord(record));
	return result;
}

std::vector<std::string> withTheFirstFrameRepeatedAtTheEnd(const std::vector<std::string>& lines)
{
	std::vector<Record> records;
	for (const std::string& line : lines)
		records.push_back(*decode(line));
	const auto isFrame = [&](std::size_t index) { return std::holds_alternative<FrameStart>(records[index]); };

	std::size_t frameStart = 0u;
	while (frameStart < records.size() && !isFrame(frameStart))
		++frameStart;
	std::size_t frameEnd = frameStart + 1u;
	while (frameEnd < records.size() && !isFrame(frameEnd))
		++frameEnd;
	std::uint64_t lastFrame = 0u;
	for (const Record& record : records)
	{
		if (const FrameStart* start = std::get_if<FrameStart>(&record))
			lastFrame = std::max(lastFrame, start->frame);
	}
	if (frameStart >= records.size())
		return lines;

	std::vector<std::string> result = lines;
	for (std::size_t index = frameStart; index < frameEnd; ++index)
	{
		Record copy = records[index];
		if (FrameStart* start = std::get_if<FrameStart>(&copy))
			start->frame = lastFrame + 1u;
		else if (std::optional<Placement> where = placementOf(copy))
		{
			where->frame = lastFrame + 1u;
			setPlacement(copy, *where);
		}
		result.push_back(encodeRecord(copy));
	}
	return result;
}

std::vector<const SoloCameraBoom*> boomsOf(const std::vector<Record>& records)
{
	std::vector<const SoloCameraBoom*> booms;
	for (const Record& record : records)
	{
		if (const SoloCameraBoom* boom = std::get_if<SoloCameraBoom>(&record))
			booms.push_back(boom);
	}
	return booms;
}

std::size_t countIf(const std::vector<std::string>& lines, const std::function<bool(const Record&)>& predicate)
{
	std::size_t n = 0u;
	for (const std::string& line : lines)
	{
		const std::optional<Record> record = decode(line);
		if (record.has_value() && predicate(*record))
			++n;
	}
	return n;
}

} // namespace presentationReplayTest

TEST_CASE("PresentationReplay.TheSoloExcerptReplaysAtZeroUlp", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const Report report = replayLines(linesOf(kSoloExcerpt));
	INFO(report.summary());
	CHECK(report.failureCount == 0u);
	CHECK(report.frames == 2u);
	CHECK(report.count("CS") == 1u);
	CHECK(report.count("CI") == 2u);
	CHECK(report.count("CB") == 3u);
	CHECK(report.count("HB") == 2u);
	CHECK(report.count("HS") >= 2u);
	CHECK(report.comparisons > 0u);
}

TEST_CASE("PresentationReplay.TheSharedExcerptReplaysAtZeroUlp", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = linesOf(kSharedExcerpt);
	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.failureCount == 0u);
	CHECK(report.frames == 2u);
	CHECK(report.count("SC") == 2u);
	CHECK(report.count("CI") == 4u);
	CHECK(countIf(lines, [](const Record& record)
		{
			const SharedCamera* camera = std::get_if<SharedCamera>(&record);
			return camera != nullptr && camera->positions.size() == 2u && camera->trackingAfter;
		}) >= 1u);
}

TEST_CASE("PresentationReplay.TheAttackExcerptReplaysAtZeroUlp", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = linesOf(kAttackExcerpt);
	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.failureCount == 0u);
	CHECK(report.frames == 2u);
	CHECK(report.count("VC") > 0u);
	CHECK(countIf(lines, [](const Record& record)
		{
			const VizCall* call = std::get_if<VizCall>(&record);
			return call != nullptr && call->op == vizDrawList::VizOp::Mesh && !call->words.empty() && call->words[0] == 0u;
		}) >= 1u);
}

TEST_CASE("PresentationReplay.TheFrontEndExcerptReplaysAtZeroUlp", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = linesOf(kFrontEndExcerpt);
	const std::vector<Record> records = [&]
	{
		std::vector<Record> decoded;
		for (const std::string& line : lines)
			decoded.push_back(*decode(line));
		return decoded;
	}();
	const auto joinScreen = std::find_if(records.begin(), records.end(), [](const Record& record)
		{
			const HudSection* section = std::get_if<HudSection>(&record);
			return section != nullptr && section->section == HudSectionKind::JoinScreen;
		});
	REQUIRE(joinScreen != records.end());
	const JoinScreenView& view = std::get<HudSection>(*joinScreen).joinScreen;
	CHECK(view.focusArea == brawlerJoinScreen::JoinFocusArea::Field);
	CHECK(view.acceptsInput);
	CHECK(std::count_if(view.rows.begin(), view.rows.end(), [](const JoinScreenRow& row) { return !row.isThisPc; }) >= 1);

	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.failureCount == 0u);
	CHECK(report.frames == 1u);
	CHECK(report.count("HS") == 1u);
	CHECK(report.count("HM") == 2u);
}

TEST_CASE("PresentationReplay.AJoinScreenCaretOneByteLeftFailsTheReplay", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = edited(linesOf(kFrontEndExcerpt),
		[](Record& record)
		{
			HudSection* section = std::get_if<HudSection>(&record);
			if (section != nullptr && section->section == HudSectionKind::JoinScreen && !section->joinScreen.textBeforeCursor.empty())
				section->joinScreen.textBeforeCursor.pop_back();
		});
	REQUIRE(lines != linesOf(kFrontEndExcerpt));
	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.mentions("HS."));
}

TEST_CASE("PresentationReplay.EveryExcerptLineRoundTripsThroughTheFormat", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	for (const std::vector<std::string>& lines : { linesOf(kSoloExcerpt), linesOf(kSharedExcerpt), linesOf(kAttackExcerpt),
			 linesOf(kFrontEndExcerpt) })
	{
		for (const std::string& line : lines)
		{
			const std::optional<Record> record = decode(line);
			REQUIRE(record.has_value());
			CHECK(encodeRecord(*record) == line);
		}
	}
	std::string truncated(kSoloExcerpt[2]);
	truncated.resize(truncated.rfind(' '));
	CHECK_FALSE(decode(truncated).has_value());
	CHECK(replayLines({ std::string(kSoloExcerpt[0]), std::string(kSoloExcerpt[1]), truncated }).mentions("does not decode"));
}

TEST_CASE("PresentationReplay.ASoloSettingOneStepOffFailsTheReplay", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = edited(linesOf(kSoloExcerpt),
		[](Record& record)
		{
			if (SoloCameraSeed* seed = std::get_if<SoloCameraSeed>(&record))
				seed->settings.boomLengthAtTargetPitch = oneStepUp(seed->settings.boomLengthAtTargetPitch);
			if (SoloCameraIntegrate* step = std::get_if<SoloCameraIntegrate>(&record))
				step->settings.boomLengthAtTargetPitch = oneStepUp(step->settings.boomLengthAtTargetPitch);
			if (SoloCameraBoom* boom = std::get_if<SoloCameraBoom>(&record))
				boom->settings.boomLengthAtTargetPitch = oneStepUp(boom->settings.boomLengthAtTargetPitch);
		});
	REQUIRE(lines != linesOf(kSoloExcerpt));
	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.mentions("CB.armLength"));
}

TEST_CASE("PresentationReplay.ASharedSettingOneStepOffFailsTheReplay", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = edited(linesOf(kSharedExcerpt),
		[](Record& record)
		{
			if (SharedCamera* camera = std::get_if<SharedCamera>(&record))
				camera->posLerp = oneStepUp(camera->posLerp);
		});
	REQUIRE(lines != linesOf(kSharedExcerpt));
	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.mentions("SC.locationAfter"));
}

TEST_CASE("PresentationReplay.AHudSettingOneStepOffFailsTheReplay", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = edited(linesOf(kSoloExcerpt),
		[](Record& record)
		{
			HudSection* section = std::get_if<HudSection>(&record);
			if (section != nullptr && section->section == HudSectionKind::Scoreboard)
				section->scale = oneStepUp(section->scale);
		});
	REQUIRE(lines != linesOf(kSoloExcerpt));
	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.mentions("HS."));
}

TEST_CASE("PresentationReplay.ACameraCallAfterTheVisualizationFailsTheOrderCheck", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = withTheLastCameraCallAfterTheVisualization(linesOf(kSoloExcerpt));
	REQUIRE(lines != linesOf(kSoloExcerpt));
	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.mentions("(camera) comes after the visualization seam"));
	CHECK(std::all_of(report.failures.begin(), report.failures.end(),
		[](const std::string& failure) { return failure.find("order:") != std::string::npos; }));
}

TEST_CASE("PresentationReplay.AnUnreplayedHudSectionFailsTheReplay", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = edited(linesOf(kSoloExcerpt),
		[](Record& record)
		{
			HudSection* section = std::get_if<HudSection>(&record);
			if (section != nullptr && section->section == HudSectionKind::ControlsHud)
				section->section = HudSectionKind::InputHistoryPanel;
		});
	REQUIRE(lines != linesOf(kSoloExcerpt));
	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.mentions("does not draw it"));
}

TEST_CASE("PresentationReplay.ACameraSeedStartsItsOwnersFovAfresh", "[CharacterViz][PresentationReplay]")
{
	using namespace presentationReplayTest;

	const std::vector<std::string> lines = withTheFirstFrameRepeatedAtTheEnd(linesOf(kSoloExcerpt));
	REQUIRE(lines.size() > linesOf(kSoloExcerpt).size());
	std::vector<Record> records;
	for (const std::string& line : lines)
		records.push_back(*decode(line));
	const std::vector<const SoloCameraBoom*> booms = boomsOf(records);
	REQUIRE(booms.size() == 5u);
	REQUIRE(booms[2]->owner == booms[3]->owner);
	REQUIRE(bitsOf(booms[3]->fovBefore) != bitsOf(booms[2]->fovAfter));

	const Report report = replayLines(lines);
	INFO(report.summary());
	CHECK(report.failureCount == 0u);
	CHECK(report.frames == 3u);
	CHECK(report.count("CS") == 2u);
	CHECK(report.count("CB") == 5u);
}

TEST_CASE("PresentationReplay.TheRecordingsInTheReplayDirReplayAtZeroUlp", "[.][PresentationReplayFiles]")
{
	using namespace presentationReplayTest;

	const std::optional<std::string> dir = environmentValue(kReplayDirVariable);
	REQUIRE(dir.has_value());
	std::vector<std::filesystem::path> files;
	for (const std::filesystem::directory_entry& entry : std::filesystem::directory_iterator(*dir))
	{
		if (entry.is_regular_file() && entry.path().extension() == ".ogrec")
			files.push_back(entry.path());
	}
	std::sort(files.begin(), files.end());
	REQUIRE_FALSE(files.empty());
	for (const std::filesystem::path& file : files)
	{
		const RecordingLines recording = readRecording(file);
		const Report report = replayLines(recording.lines);
		WARN(file.filename().string() << ": dropped cut tail lines " << recording.droppedTailLines << ", " << report.summary());
		CHECK(report.failureCount == 0u);
		CHECK(report.frames > 0u);
		CHECK(report.comparisons > 0u);
	}
}

#endif
#endif
