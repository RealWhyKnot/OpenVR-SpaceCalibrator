#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Presentation.h"
#include "ui/IconGlyphs.h"
#include "ui/Widgets.h"

#include <imgui/imgui.h>

namespace {

	enum class LearnArticle
	{
		Home,
		Standard,
		Continuous,
		HeadLock,
		Smoothing,
		BaseStations,
	};

	LearnArticle currentArticle = LearnArticle::Home;

	void Bullet(const char* text)
	{
		ImGui::Bullet();
		ImGui::SameLine();
		ui::TextWrapped("%s", text);
	}

	void OpenArticle(LearnArticle article)
	{
		currentArticle = article;
		ImGui::SetScrollY(0.0f);
	}

	void DrawHome()
	{
		const ImVec2 guideWidth(268.0f, 0.0f);
		ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.5f, 0.0f));
		ImGui::PushStyleVar(ImGuiStyleVar_ButtonTextAlign, ImVec2(0.0f, 0.5f));
		if (ImGui::BeginTable("Guides", 2, ImGuiTableFlags_NoPadOuterX | ImGuiTableFlags_SizingFixedFit)) {
			ImGui::TableSetupColumn("Tracking", ImGuiTableColumnFlags_WidthFixed, guideWidth.x);
			ImGui::TableSetupColumn("Other guides", ImGuiTableColumnFlags_WidthFixed, guideWidth.x);
			ui::NextSectionColumn();
			ui::SectionHeading("Align tracking");
			if (ui::ActionButton(ICON_MI_MY_LOCATION "  One-Shot calibration", ui::ActionKind::Secondary, guideWidth))
				OpenArticle(LearnArticle::Standard);
			if (ui::ActionButton(ICON_MI_SYNC "  Continuous calibration", ui::ActionKind::Secondary, guideWidth))
				OpenArticle(LearnArticle::Continuous);
			if (ui::ActionButton(ICON_MI_VISIBILITY "  Head-Lock calibration", ui::ActionKind::Secondary, guideWidth))
				OpenArticle(LearnArticle::HeadLock);
			ui::NextSectionColumn();
			ui::SectionHeading("Tune your setup");
			if (ui::ActionButton(ICON_MI_WAVES "  Tracker smoothing", ui::ActionKind::Secondary, guideWidth))
				OpenArticle(LearnArticle::Smoothing);
			if (ui::ActionButton(ICON_MI_SENSORS "  Base stations", ui::ActionKind::Secondary, guideWidth))
				OpenArticle(LearnArticle::BaseStations);
			ImGui::EndTable();
		}
		ImGui::PopStyleVar(2);
	}

	void DrawStandard()
	{
		ui::SectionHeading("One-Shot calibration");
		ui::TextWrapped("Aligns two tracking systems once.");
		ImGui::Spacing();
		Bullet("Select One-Shot and check the devices under Calibration.");
		Bullet("Hold the tracker against the headset or chosen controller, then start.");
		Bullet("Turn and tilt until calibration is saved.");
	}

	void DrawContinuous()
	{
		ui::SectionHeading("Continuous calibration");
		ui::TextWrapped("Keeps tracking spaces aligned while you play.");
		ImGui::Spacing();
		Bullet("Mount a tracker firmly to your headset.");
		Bullet("Select Continuous and press Start calibration.");
		Bullet("Turn and tilt your head.");
		Bullet("To hide the tracker from games, use Hide tracker during calibration in Settings.");
	}

	void DrawHeadLock()
	{
		ui::SectionHeading("Head-Lock calibration");
		ui::TextWrapped("Uses a tracker mounted to the headset to hold alignment.");
		Bullet("Attach the tracker firmly to your headset.");
		Bullet("Select Head-Lock and start calibration. Turn and tilt your head.");
		Bullet("If you move the mount, open Head-Lock options and choose Relearn mount.");
	}

	void DrawBaseStations()
	{
		ui::SectionHeading("Base stations");
		ui::TextWrapped("Finds base stations over Bluetooth LE to wake, sleep, rename and change 2.0 channels. Needs a Bluetooth "
		                "LE adapter.");
		ImGui::Spacing();
		Bullet("1.0 stations accept wake and sleep. Their state can't be read back, so they always show as unknown.");
		Bullet("2.0 stations also report their state, channel, and faults, and support standby on current firmware.");
		Bullet("Two 2.0 stations on the same channel can't track. Use Fix channels to review and assign free channels.");
		ImGui::Spacing();
		ui::TextWrapped("Power automation wakes stations when your session starts and powers them down when it ends. Leave it "
		                "off if other PCs share the stations or SteamVR manages their power.");
	}

	void DrawSmoothing()
	{
		ui::SectionHeading("Tracker smoothing");
		ui::TextWrapped("Steadies trackers in the calibrated space without extra devices. Fast movement stays responsive, so "
		                "higher settings calm jitter without adding lag.");
		ImGui::Spacing();
		Bullet("One slider, 0 to 100%. 0 is off. Raise it until the tracker is steady.");
		Bullet("Controllers are left alone by default since their input is latency sensitive; opt them in if you want.");
		Bullet("Changes apply immediately and are saved with your profile.");
	}

}

void DrawLearnPage()
{
	ImGui::BeginGroup();
	ui::TextHeading("Learn");
	ImGui::EndGroup();
	if (currentArticle != LearnArticle::Home) {
		constexpr char back[] = ICON_MI_ARROW_BACK "  All guides";
		const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
		ui::SameLineAt(right - ImGui::CalcTextSize(back).x - ImGui::GetStyle().FramePadding.x * 2.0f);
		if (ui::ActionButton(back)) OpenArticle(LearnArticle::Home);
	}

	switch (currentArticle) {
		case LearnArticle::Home: DrawHome(); break;
		case LearnArticle::Standard: DrawStandard(); break;
		case LearnArticle::Continuous: DrawContinuous(); break;
		case LearnArticle::HeadLock: DrawHeadLock(); break;
		case LearnArticle::Smoothing: DrawSmoothing(); break;
		case LearnArticle::BaseStations: DrawBaseStations(); break;
	}
}
