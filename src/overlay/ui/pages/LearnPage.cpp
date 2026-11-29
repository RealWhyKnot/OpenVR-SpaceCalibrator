#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/IconGlyphs.h"
#include "ui/Widgets.h"

#include <imgui/imgui.h>

namespace {

	enum class LearnArticle
	{
		Home,
		Standard,
		Continuous,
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

	void DrawHome()
	{
		ui::TextHeading("Learn");
		ui::TextWrapped("Short guides for getting the most out of Space Calibrator.");
		ImGui::Spacing();

		const ImVec2 card(360.0f, 0.0f);
		if (ui::IconButton(ICON_MI_MY_LOCATION, "One-Shot calibration", card)) {
			currentArticle = LearnArticle::Standard;
		}
		if (ui::IconButton(ICON_MI_SYNC, "Continuous calibration", card)) {
			currentArticle = LearnArticle::Continuous;
		}
		if (ui::IconButton(ICON_MI_WAVES, "Tracker smoothing", card)) {
			currentArticle = LearnArticle::Smoothing;
		}
		if (ui::IconButton(ICON_MI_SENSORS, "Base stations", card)) {
			currentArticle = LearnArticle::BaseStations;
		}
	}

	void DrawStandard()
	{
		ui::TextHeading("One-Shot calibration");
		ui::TextWrapped("Aligns two tracking systems once.");
		ImGui::Spacing();
		Bullet("Select One-Shot and choose a controller and tracker.");
		Bullet("Hold them firmly together and press Start calibration.");
		Bullet("Turn and tilt until calibration is saved.");
	}

	void DrawContinuous()
	{
		ui::TextHeading("Continuous calibration");
		ui::TextWrapped("Keeps tracking spaces aligned while you play.");
		ImGui::Spacing();
		Bullet("Mount a tracker firmly to your headset.");
		Bullet("Select Continuous and press Start calibration.");
		Bullet("Turn and tilt your head.");
		Bullet("Use Hide tracker in Settings to keep it out of games.");
	}

	void DrawBaseStations()
	{
		ui::TextHeading("Base stations");
		ui::TextWrapped("Finds base stations over Bluetooth LE to wake, sleep, rename and change 2.0 channels. Needs a Bluetooth "
		                "LE adapter.");
		ImGui::Spacing();
		Bullet("1.0 stations accept wake and sleep. Their state can't be read back, so they always show as unknown.");
		Bullet("2.0 stations also report their state, channel, and faults, and support standby on current firmware.");
		Bullet("Two 2.0 stations on the same channel can't track. The page flags conflicts and can fix them in one click.");
		ImGui::Spacing();
		ui::TextWrapped("Power automation wakes stations when your session starts and powers them down when it ends. Leave it "
		                "off if other PCs share the stations or SteamVR manages their power.");
	}

	void DrawSmoothing()
	{
		ui::TextHeading("Tracker smoothing");
		ui::TextWrapped("Steadies trackers in the calibrated space without extra devices. Fast movement stays responsive, so "
		                "higher settings calm jitter without adding lag.");
		ImGui::Spacing();
		Bullet("One slider, 0 to 100%. 0 is off. 50% suits most setups.");
		Bullet("Controllers are left alone by default since their input is latency sensitive; opt them in if you want.");
		Bullet("Changes apply immediately and are saved with your profile.");
	}

}

void DrawLearnPage()
{
	if (currentArticle != LearnArticle::Home) {
		if (ui::IconButton(ICON_MI_ARROW_BACK, "Back")) {
			currentArticle = LearnArticle::Home;
		}
		ImGui::Spacing();
	}

	switch (currentArticle) {
		case LearnArticle::Home: DrawHome(); break;
		case LearnArticle::Standard: DrawStandard(); break;
		case LearnArticle::Continuous: DrawContinuous(); break;
		case LearnArticle::Smoothing: DrawSmoothing(); break;
		case LearnArticle::BaseStations: DrawBaseStations(); break;
	}
}
