#pragma once

#include "VRState.h"

#include <imgui/imgui.h>
#include <string>

struct DeviceSelection;

inline constexpr ImGuiWindowFlags bareWindowFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                                    ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                                                    ImGuiWindowFlags_NoCollapse;

inline void TextWithWidth(const char* label, const char* text, float width)
{
	ImGui::BeginChild(label, ImVec2(width, ImGui::GetTextLineHeightWithSpacing()));
	ImGui::TextUnformatted(text);
	ImGui::EndChild();
}

void DrawUpdatePrompt();
void DrawUpdatesPanel(ImVec2 panel_size);
void DrawRawPoseTable();
void DrawSmoothingPage();
void DrawCalibrationPage();
void DrawLegacyCleanupPopup();
void DrawDriverConflictPanel();
void DrawLearnPage();
void DrawAboutPage();
void DrawBaseStationsPage();
void CCal_DrawSettings();
void BuildProfileEditor();
const VRState& LoadVRState();
void InvalidateVRStateCache();
void BuildSystemSelection(const VRState& state);
void BuildDeviceSelections(const VRState& state);
DeviceSelection CalibrationDeviceSelection(const VRState& state, bool oneShot, bool running);
void BeginChooseDevices(const DeviceSelection& selection);
void UseChosenDevices();
void ResetChosenDevices();
void CommitDeviceSelection();
void TickIdentifyPulses();
