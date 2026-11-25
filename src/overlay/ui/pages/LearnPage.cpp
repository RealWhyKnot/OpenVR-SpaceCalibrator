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
		if (ui::IconButton(ICON_MI_MY_LOCATION, "Standard calibration", card)) {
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
		ui::TextHeading("Standard calibration");
		ui::TextWrapped("Lines up two tracking systems once, like lighthouse trackers with a standalone headset. The target "
		                "(usually a tracker) is aligned to the reference (usually a controller).");
		ImGui::Spacing();
		Bullet("Hold the reference and target devices together in one hand, as firmly as you can so they never move apart.");
		Bullet("Pick both devices on the Calibration page, then press Start calibration.");
		Bullet("Walk around your space while drawing a figure eight with your hand until the progress bar fills.");
		ImGui::Spacing();
		ui::TextWrapped("When the bar fills, the devices line up. If they're off, run it again on Slow or Very slow for a more "
		                "accurate result.");
		ImGui::Spacing();
		ui::TextWrapped("Tracking drifts over time. If you keep having to recalibrate, switch to continuous calibration.");
	}

	void DrawContinuous()
	{
		ui::TextHeading("Continuous calibration");
		ui::TextWrapped("Keeps the two tracking systems aligned all session. It needs a tracker fixed to your headset to measure "
		                "and correct drift.");
		ImGui::Spacing();
		Bullet("Attach the tracker to your headset. A fixed mount works far better than tape.");
		Bullet("Select the headset as reference and the mounted tracker as target, then press Continuous calibration.");
		Bullet("Leave it running. The calibration refines itself as you play, and it restarts with SteamVR.");
		ImGui::Spacing();
		ui::TextWrapped("Hide tracker keeps the headset tracker out of games. To change how often it corrects, adjust "
		                "Recalibration threshold in Settings.");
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
