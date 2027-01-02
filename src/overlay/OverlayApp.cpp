#include "stdafx.h"
#include "OverlayApp.h"
#include "AppWindow.h"
#include "AutoDetectController.h"
#include "Calibration.h"
#include "CalibrationMetrics.h"
#include "DashboardPointer.h"
#include "KeyboardText.h"
#include "LoopPacing.h"
#include "Updater.h"
#include "UserInterface.h"
#include "VRSession.h"
#include "basestations/BaseStationsController.h"
#include "ui/Presentation.h"

#include <imgui/imgui.h>
#include <imgui/imgui_internal.h>
#include <imgui/backends/imgui_impl_glfw.h>
#include <imgui/backends/imgui_impl_opengl3.h>
#include <GL/gl3w.h>
#include <GLFW/glfw3.h>
#include <openvr.h>

#include <algorithm>
#include <iostream>

static char textBuf[0x400] = {};
static DashboardPointer dashboardPointer;

static bool HandleDashboardMouseEvent(const vr::VREvent_t& event, bool dashboardVisible, ImGuiIO& input)
{
	switch (event.eventType) {
		case vr::VREvent_MouseMove:
			if (dashboardVisible) dashboardPointer.Move(input, event.data.mouse.x, event.data.mouse.y);
			return true;
		case vr::VREvent_MouseButtonDown:
		case vr::VREvent_MouseButtonUp:
			if (dashboardVisible)
				input.AddMouseButtonEvent((event.data.mouse.button & vr::VRMouseButton_Left) == vr::VRMouseButton_Left ? 0 : 1,
				                          event.eventType == vr::VREvent_MouseButtonDown);
			return true;
		case vr::VREvent_ScrollDiscrete:
			if (dashboardVisible) {
				const float scrollX = event.data.scroll.xdelta * 360.0f * 8.0f;
				const float scrollY = event.data.scroll.ydelta * 360.0f * 8.0f;
				input.AddMouseWheelEvent(scrollX, scrollY);
			}
			return true;
		default: return false;
	}
}

static void SetDashboardPresentation(bool visible)
{
	if (visible == AppWindow.dashboardActive) return;
	AppWindow.dashboardActive = visible;
	dashboardPointer = {};

	auto& events = ImGui::GetCurrentContext()->InputEventsQueue;
	if (!events.empty()) {
		const auto end = std::remove_if(events.begin(), events.end(),
		                                [](const ImGuiInputEvent& event) { return event.Source == ImGuiInputSource_Mouse; });
		if (end != events.end()) events.erase(end, events.end());
	}
	ImGui::GetIO().ClearInputMouse();
}

static void MirrorDashboard(int width, int height)
{
	const float scale = std::min(static_cast<float>(width) / ui::kDashboardWidth, static_cast<float>(height) / ui::kDashboardHeight);
	const int mirrorWidth = static_cast<int>(ui::kDashboardWidth * scale);
	const int mirrorHeight = static_cast<int>(ui::kDashboardHeight * scale);
	const int left = (width - mirrorWidth) / 2;
	const int bottom = (height - mirrorHeight) / 2;
	glClear(GL_COLOR_BUFFER_BIT);
	glBindFramebuffer(GL_READ_FRAMEBUFFER, AppWindow.fbo);
	glBlitFramebuffer(0, 0, ui::kDashboardWidth, ui::kDashboardHeight, left, bottom, left + mirrorWidth, bottom + mirrorHeight,
	                  GL_COLOR_BUFFER_BIT, GL_LINEAR);
	glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
}

static void DrawMainFrame(bool dashboardVisible, int width, int height)
{
	const bool windowVisible = width > 0 && height > 0;
	auto& io = ImGui::GetIO();

	ImGui_ImplOpenGL3_NewFrame();
	ImGui_ImplGlfw_NewFrame();

	static bool desktopFocusedInDashboard = false;
	const bool focusedNow = dashboardVisible && glfwGetWindowAttrib(AppWindow.window, GLFW_FOCUSED) != 0;
	if (focusedNow != desktopFocusedInDashboard) {
		desktopFocusedInDashboard = focusedNow;
		Metrics::WriteLogAnnotation(focusedNow ? "dashboard pointer: desktop window focused while dashboard open"
		                                       : "dashboard pointer: desktop focus conflict cleared");
	}
	if (dashboardVisible) {
		if (dashboardPointer.valid)
			dashboardPointer.Reassert(io);
		else
			io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
		io.DisplaySize = ImVec2(static_cast<float>(ui::kDashboardWidth), static_cast<float>(ui::kDashboardHeight));
		io.DisplayFramebufferScale = ImVec2(1.0f, 1.0f);
	}

	io.ConfigFlags = io.ConfigFlags & ~ImGuiConfigFlags_NoMouseCursorChange;
	if (dashboardVisible) {
		io.ConfigFlags = io.ConfigFlags | ImGuiConfigFlags_NoMouseCursorChange;
	}

	ImGui::NewFrame();

	BuildMainWindow(dashboardVisible);

	ImGui::Render();

	glBindFramebuffer(GL_FRAMEBUFFER, dashboardVisible ? AppWindow.fbo : 0);
	glViewport(0, 0, dashboardVisible ? ui::kDashboardWidth : width, dashboardVisible ? ui::kDashboardHeight : height);
	glClearColor(0, 0, 0, 1);
	glClear(GL_COLOR_BUFFER_BIT);

	ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

	glBindFramebuffer(GL_FRAMEBUFFER, 0);

	if (windowVisible) {
		if (dashboardVisible) MirrorDashboard(width, height);
		glfwSwapBuffers(AppWindow.window);
	}
}

static void RedrawResizedWindow(GLFWwindow* window, int width, int height)
{
	if (width <= 0 || height <= 0) return;
	if (AppWindow.dashboardActive) {
		MirrorDashboard(width, height);
		glfwSwapBuffers(window);
	}
	else {
		DrawMainFrame(false, width, height);
	}
}

void RunLoop()
{
	glfwSetFramebufferSizeCallback(AppWindow.window, RedrawResizedWindow);
	while (!glfwWindowShouldClose(AppWindow.window)) {
		double time = glfwGetTime();
		VRSessionTick(time);
		if (VRSess.quitRequested) return;
		CalibrationTick(time);
		UpdaterCtx.Poll();
		AutoDetectController::Get().Tick(time);
		spacecal::basestations::BaseStationsController::Get().Tick(VRSess.state == VRConnectionState::Connected);

		int width, height;
		glfwGetFramebufferSize(AppWindow.window, &width, &height);
		const bool windowVisible = (width > 0 && height > 0);
		const bool hasOverlay = VRSess.overlayMainHandle && vr::VROverlay();
		const bool dashboardVisible = hasOverlay && vr::VROverlay()->IsActiveDashboardOverlay(VRSess.overlayMainHandle);
		SetDashboardPresentation(dashboardVisible);

		if (hasOverlay) {
			auto& io = ImGui::GetIO();

			static bool keyboardOpen = false, keyboardJustClosed = false;

			// After closing the keyboard, this code waits one frame for ImGui to pick up the new text from SetActiveText
			// before clearing the active widget. Then it waits another frame before allowing the keyboard to open again,
			// otherwise it will do so instantly since WantTextInput is still true on the second frame.
			if (keyboardJustClosed && keyboardOpen) {
				ImGui::ClearActiveID();
				keyboardOpen = false;
			}
			else if (keyboardJustClosed) {
				keyboardJustClosed = false;
			}
			else if (!io.WantTextInput) {
				// User might close the keyboard without hitting Done, so we unset the flag to allow it to open again.
				keyboardOpen = false;
			}
			else if (io.WantTextInput && !keyboardOpen && !keyboardJustClosed) {
				int id = ImGui::GetActiveID();
				auto textInfo = ImGui::GetInputTextState(id);

				if (textInfo != nullptr) {
					spacecal::keyboard::CopyPrefill(textInfo->TextA.Data, textInfo->CurLenA, textBuf, sizeof textBuf);
					const uint32_t maxChars = static_cast<uint32_t>(std::clamp(textInfo->BufCapacityA - 1, 1, (int)sizeof textBuf - 1));

					uint32_t unFlags = 0;

					vr::VROverlay()->ShowKeyboardForOverlay(VRSess.overlayMainHandle, vr::k_EGamepadTextInputModeNormal,
					                                        vr::k_EGamepadTextInputLineModeSingleLine, unFlags, "Space Calibrator Overlay",
					                                        maxChars, textBuf, 0);
					keyboardOpen = true;
				}
			}

			bool vrQuit = false;
			vr::VREvent_t vrEvent;
			while (!vrQuit && vr::VROverlay()->PollNextOverlayEvent(VRSess.overlayMainHandle, &vrEvent, sizeof(vrEvent))) {
				if (HandleDashboardMouseEvent(vrEvent, dashboardVisible, io)) continue;
				switch (vrEvent.eventType) {
					case vr::VREvent_KeyboardDone: {
						textBuf[0] = 0;
						vr::VROverlay()->GetKeyboardText(textBuf, sizeof textBuf);
						textBuf[sizeof textBuf - 1] = 0;

						int id = ImGui::GetActiveID();
						spacecal::keyboard::ApplyDone(ImGui::GetInputTextState(id), textBuf);

						keyboardJustClosed = true;
						break;
					}
					case vr::VREvent_Quit: vrQuit = true; break;
				}
			}

			if (vrQuit) {
				std::cerr << "vr quit event received\n";
				if (vr::VRSystem()) vr::VRSystem()->AcknowledgeQuit_Exiting();
				VRSessionHandleLost(time);
				return;
			}
		}

		if (windowVisible || dashboardVisible) {
			DrawMainFrame(dashboardVisible, width, height);

			if (dashboardVisible) {
				vr::Texture_t vrTex = {
				    .handle = (void*)
#if defined _WIN64 || defined _LP64
					              (uint64_t)
#endif
					                  AppWindow.fboTexture,
				    .eType = vr::TextureType_OpenGL,
				    .eColorSpace = vr::ColorSpace_Auto,
				};

				vr::HmdVector2_t mouseScale = {ui::kDashboardWidth, ui::kDashboardHeight};

				vr::VROverlay()->SetOverlayTexture(VRSess.overlayMainHandle, &vrTex);
				static vr::VROverlayHandle_t scaledHandle = vr::k_ulOverlayHandleInvalid;
				static float scaledWidth = 0.0f;
				static float scaledHeight = 0.0f;
				if (scaledHandle != VRSess.overlayMainHandle || scaledWidth != mouseScale.v[0] || scaledHeight != mouseScale.v[1]) {
					vr::VROverlay()->SetOverlayMouseScale(VRSess.overlayMainHandle, &mouseScale);
					scaledHandle = VRSess.overlayMainHandle;
					scaledWidth = mouseScale.v[0];
					scaledHeight = mouseScale.v[1];
				}
			}
		}

		const bool immediateRedraw = ConsumeImmediateRedraw();
		glfwWaitEventsTimeout(spacecal::pacing::WaitSeconds(glfwGetTime(), time, CalCtx.timeLastTick, CalCtx.wantedUpdateInterval,
		                                                    dashboardVisible, immediateRedraw));
	}
}
