#pragma once

#include "VRState.h"

#include <imgui/imgui.h>
#include <string>

struct DeviceSelection;

inline constexpr ImGuiWindowFlags bareWindowFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                                    ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                                                    ImGuiWindowFlags_NoCollapse;

void DrawUpdatePrompt();
void DrawUpdatesPanel();
void DrawRawPoseTable();
void DrawSmoothingPage();
void DrawCalibrationPage();
void DrawLegacyCleanupPopup();
void DrawDriverConflictPanel();
void DrawLearnPage();
void DrawAboutPage();
void DrawBaseStationsPage();
void CCal_DrawSettings();
void OpenSavedCalibrationEditor();
void BuildProfileEditor();
const VRState& LoadVRState();
void InvalidateVRStateCache();
void BuildSystemSelection(const VRState& state);
void BuildDeviceSelections(const VRState& state);
void DrawIdentifyDevicesButton();
DeviceSelection CalibrationDeviceSelection(const VRState& state, bool oneShot, bool running);
void BeginChooseDevices(const DeviceSelection& selection);
void UseChosenDevices();
void ResetChosenDevices();
void TickIdentifyPulses();
