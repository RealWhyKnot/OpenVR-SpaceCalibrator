#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/IconGlyphs.h"
#include "ui/Presentation.h"
#include "ui/Sidebar.h"
#include "ui/Style.h"
#include "ui/Widgets.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>
#include <iterator>

namespace {

	enum class LearnArticle
	{
		Standard,
		Continuous,
		HeadLock,
		Smoothing,
		BaseStations,
	};

	struct TopicEntry
	{
		LearnArticle article;
		const char* label;
		const char* shortLabel;
	};

	constexpr TopicEntry kAlignTopics[] = {
	    {LearnArticle::Standard, ICON_MI_MY_LOCATION "  One-Shot", "One-Shot"},
	    {LearnArticle::Continuous, ICON_MI_SYNC "  Continuous", "Continuous"},
	    {LearnArticle::HeadLock, ICON_MI_VISIBILITY "  Head-Lock", "Head-Lock"},
	};

	constexpr TopicEntry kTuneTopics[] = {
	    {LearnArticle::Smoothing, ICON_MI_WAVES "  Smoothing", "Smoothing"},
	    {LearnArticle::BaseStations, ICON_MI_SENSORS "  Base stations", "Base stations"},
	};

	LearnArticle currentArticle = LearnArticle::Standard;

	void Bullet(const char* text)
	{
		ImGui::Bullet();
		ImGui::SameLine();
		ui::TextWrapped("%s", text);
	}

	void GroupLabel(const char* label)
	{
		ImGui::PushFont(ui::fontSmall);
		ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
		ImGui::TextUnformatted(label);
		ImGui::PopStyleColor();
		ImGui::PopFont();
	}

	void SummaryLine(const char* text)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
		ui::TextWrapped("%s", text);
		ImGui::PopStyleColor();
		ImGui::Spacing();
	}

	void DrawTopicSidebar(float itemHeight)
	{
		const float itemWidth = ImGui::GetContentRegionAvail().x;
		ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f, 0.0f));
		ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8.0f, 4.0f));

		GroupLabel("Align tracking");
		for (const TopicEntry& entry : kAlignTopics) {
			if (ui::NavButton(entry.label, currentArticle == entry.article, ImVec2(itemWidth, itemHeight))) {
				currentArticle = entry.article;
			}
		}

		ui::Hairline();

		GroupLabel("Tune your setup");
		for (const TopicEntry& entry : kTuneTopics) {
			if (ui::NavButton(entry.label, currentArticle == entry.article, ImVec2(itemWidth, itemHeight))) {
				currentArticle = entry.article;
			}
		}

		ImGui::PopStyleVar(2);
	}

	void DrawTopicBar()
	{
		const ImGuiStyle& style = ImGui::GetStyle();
		const float avail = ImGui::GetContentRegionAvail().x;
		float used = 0.0f;
		auto drawRow = [&](const TopicEntry* entries, size_t count) {
			for (size_t i = 0; i < count; ++i) {
				const float width = ImGui::CalcTextSize(entries[i].shortLabel).x + style.FramePadding.x * 2.0f;
				if (used > 0.0f && used + style.ItemSpacing.x + width <= avail) {
					ImGui::SameLine();
					used += style.ItemSpacing.x + width;
				}
				else {
					used = width;
				}
				const bool active = currentArticle == entries[i].article;
				if (ui::ActionButton(entries[i].shortLabel, active ? ui::ActionKind::Primary : ui::ActionKind::Secondary)) {
					currentArticle = entries[i].article;
				}
			}
		};
		drawRow(kAlignTopics, std::size(kAlignTopics));
		drawRow(kTuneTopics, std::size(kTuneTopics));
	}

	void DrawStandard()
	{
		ui::SectionHeading("One-Shot calibration");
		SummaryLine("Aligns two tracking spaces once.");
		Bullet("Pick One-Shot on Calibration.");
		Bullet("Hold tracker against headset or controller.");
		Bullet("Start, then turn and tilt slowly.");
		Bullet("Saves automatically once alignment settles.");
		ui::Hairline();
		if (ui::ActionButton("Open Calibration")) ui::SetPage(ui::Page::Calibration);
	}

	void DrawContinuous()
	{
		ui::SectionHeading("Continuous calibration");
		SummaryLine("Keeps tracking spaces aligned while playing.");
		Bullet("Mount a tracker firmly on your headset.");
		Bullet("Pick Continuous and press Start calibration.");
		Bullet("Turn and tilt until alignment settles.");
		Bullet("Hide the tracker in Settings if needed.");
		ui::Hairline();
		if (ui::ActionButton("Open Calibration")) ui::SetPage(ui::Page::Calibration);
	}

	void DrawHeadLock()
	{
		ui::SectionHeading("Head-Lock calibration");
		SummaryLine("Locks headset pose to a mounted tracker.");
		Bullet("Attach a tracker firmly to your headset.");
		Bullet("Pick Head-Lock, start, then turn and tilt.");
		Bullet("Use Relearn mount if the tracker shifts.");
		ui::Hairline();
		if (ui::ActionButton("Open Calibration")) ui::SetPage(ui::Page::Calibration);
	}

	void DrawSmoothing()
	{
		ui::SectionHeading("Tracker smoothing");
		SummaryLine("Calms tracker jitter while keeping motion responsive.");
		Bullet("Raise Tracker smoothing until idle jitter settles.");
		Bullet("Controllers stay unsmoothed by default.");
		Bullet("Finger smoothing and stick ramps save automatically.");
		ui::Hairline();
		if (ui::ActionButton("Open Smoothing")) ui::SetPage(ui::Page::Smoothing);
	}

	void DrawBaseStations()
	{
		ui::SectionHeading("Base stations");
		SummaryLine("Controls base station power and 2.0 channels.");
		Bullet("1.0 stations wake and sleep without status.");
		Bullet("2.0 stations report status, channel, and standby.");
		Bullet("Use Fix channels to resolve shared channels.");
		Bullet("Turn off automation if SteamVR manages power.");
		ui::Hairline();
		if (ui::ActionButton("Open Base stations")) ui::SetPage(ui::Page::BaseStations);
	}

	void DrawSelectedArticle()
	{
		switch (currentArticle) {
			case LearnArticle::Standard: DrawStandard(); break;
			case LearnArticle::Continuous: DrawContinuous(); break;
			case LearnArticle::HeadLock: DrawHeadLock(); break;
			case LearnArticle::Smoothing: DrawSmoothing(); break;
			case LearnArticle::BaseStations: DrawBaseStations(); break;
		}
	}

	void DrawQuickReferenceCard()
	{
		ui::BeginPanel("Quick reference");
		const bool twoCol = ImGui::GetContentRegionAvail().x >= 460.0f;
		if (twoCol) {
			ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.75f, 0.0f));
			if (ImGui::BeginTable("QuickRefTable", 2,
			                      ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX | ImGuiTableFlags_BordersInnerV)) {
				ui::NextSectionColumn();
				ui::SectionHeading("Choosing a mode");
				Bullet("One-Shot: align without a headset tracker.");
				Bullet("Continuous: correct drift during play.");
				Bullet("Head-Lock: lock to a mounted tracker.");

				ui::NextSectionColumn();
				ui::SectionHeading("Quick checks");
				Bullet("Check tracking on Calibration.");
				Bullet("Fix driver conflicts in Settings.");
				Bullet("Reset offsets and smoothing in Settings.");
				ImGui::EndTable();
			}
			ImGui::PopStyleVar();
		}
		else {
			ui::SectionHeading("Choosing a mode");
			Bullet("One-Shot: align without a headset tracker.");
			Bullet("Continuous: correct drift during play.");
			Bullet("Head-Lock: lock to a mounted tracker.");
			ui::Hairline();
			ui::SectionHeading("Quick checks");
			Bullet("Check tracking on Calibration.");
			Bullet("Fix driver conflicts in Settings.");
			Bullet("Reset offsets and smoothing in Settings.");
		}
		ui::EndPanel();
	}

}

void DrawLearnPage()
{
	ui::TextHeading("Learn");

	const float avail = ImGui::GetContentRegionAvail().x;
	const bool split = avail >= 560.0f;
	const float topicWidth = (ui::fontBody && ui::fontBody->FontSize > 17.0f) ? 216.0f : 196.0f;

	static bool lastSplit = false;
	static float topicsIntrinsic = 0.0f;
	static float articleIntrinsic = 0.0f;
	if (lastSplit != split) {
		lastSplit = split;
		topicsIntrinsic = 0.0f;
		articleIntrinsic = 0.0f;
	}

	if (split) {
		const float matchedHeight = std::max(topicsIntrinsic, articleIntrinsic);

		ui::BeginPanel("Learn topics", topicWidth, matchedHeight);
		DrawTopicSidebar(ImGui::GetFrameHeight());
		topicsIntrinsic = std::max(0.0f, ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y + ui::kPanelPaddingY);
		ui::EndPanel();

		ImGui::SameLine(0.0f, ui::kSectionGap);

		ui::BeginPanel("Learn article", avail - topicWidth - ui::kSectionGap, matchedHeight);
		DrawSelectedArticle();
		articleIntrinsic = std::max(0.0f, ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y + ui::kPanelPaddingY);
		ui::EndPanel();
	}
	else {
		ui::BeginPanel("Learn topics");
		DrawTopicBar();
		ui::EndPanel();

		ui::CardGap();

		ui::BeginPanel("Learn article");
		DrawSelectedArticle();
		ui::EndPanel();
	}

	ui::CardGap();
	DrawQuickReferenceCard();
}
