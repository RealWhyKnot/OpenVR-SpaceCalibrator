#include "OverlayApp.cpp"
#include "ui/Style.h"

#include <array>
#include <stdexcept>

namespace {

	int sessionTick = 0;
	constexpr int kWideDesktopWidth = 1000;
	constexpr int kLargeDesktopHeight = 600;

	void Require(bool condition, const char* check)
	{
		if (!condition) throw std::runtime_error(check);
		std::printf("PASS %s\n", check);
	}

	void CheckSize(int width, int height)
	{
		const ImDrawData* draw = ImGui::GetDrawData();
		if (draw) std::printf("INFO presentation %.0fx%.0f, expected %dx%d\n", draw->DisplaySize.x, draw->DisplaySize.y, width, height);
		Require(draw && draw->Valid && draw->DisplaySize.x == width && draw->DisplaySize.y == height && draw->TotalVtxCount > 0,
		        "rendered presentation matches framebuffer size");
	}

	void CheckResize(int width, int height)
	{
		const int previousFrame = ImGui::GetFrameCount();
		glfwSetWindowSize(AppWindow.window, width, height);
		glfwPollEvents();
		Require(ImGui::GetFrameCount() > previousFrame, "resize redraws before the next session tick");
		CheckSize(width, height);
	}

	bool HasQueuedSource(ImGuiInputSource source)
	{
		const auto& events = ImGui::GetCurrentContext()->InputEventsQueue;
		return std::any_of(events.begin(), events.end(), [source](const ImGuiInputEvent& event) { return event.Source == source; });
	}

	void CheckDashboardEvents()
	{
		auto& input = ImGui::GetIO();
		auto& queue = ImGui::GetCurrentContext()->InputEventsQueue;
		input.ClearEventsQueue();
		input.ClearInputMouse();
		dashboardPointer = {};
		vr::VREvent_t event{};
		for (uint32_t eventType :
		     {vr::VREvent_MouseMove, vr::VREvent_MouseButtonDown, vr::VREvent_MouseButtonUp, vr::VREvent_ScrollDiscrete}) {
			event.eventType = eventType;
			event.data.mouse = {73.0f, 41.0f, vr::VRMouseButton_Left};
			if (eventType == vr::VREvent_ScrollDiscrete) {
				event.data.scroll.xdelta = 0.25f;
				event.data.scroll.ydelta = -0.5f;
			}
			const bool wasPressed = eventType == vr::VREvent_MouseButtonUp;
			input.MouseDown[ImGuiMouseButton_Left] = wasPressed;
			Require(HandleDashboardMouseEvent(event, false, input), "hidden dashboard consumes each VR mouse event");
			Require(queue.empty() && !dashboardPointer.valid && input.MouseDown[ImGuiMouseButton_Left] == wasPressed,
			        "hidden dashboard drops VR mouse input without changing pointer or held buttons");
		}

		event.eventType = vr::VREvent_MouseMove;
		event.data.mouse = {73.0f, 41.0f, vr::VRMouseButton_Left};
		Require(HandleDashboardMouseEvent(event, true, input) && dashboardPointer.valid && queue.Size == 1 &&
		            queue.back().Type == ImGuiInputEventType_MousePos && queue.back().MousePos.PosX == 73.0f &&
		            queue.back().MousePos.PosY == 41.0f,
		        "visible dashboard applies VR pointer coordinates");
		for (uint32_t button : {vr::VRMouseButton_Left, vr::VRMouseButton_Right}) {
			event.data.mouse.button = button;
			for (bool pressed : {true, false}) {
				event.eventType = pressed ? vr::VREvent_MouseButtonDown : vr::VREvent_MouseButtonUp;
				const int previousCount = queue.Size;
				Require(HandleDashboardMouseEvent(event, true, input) && queue.Size == previousCount + 1 &&
				            queue.back().Type == ImGuiInputEventType_MouseButton &&
				            queue.back().MouseButton.Button == (button == vr::VRMouseButton_Left ? 0 : 1) &&
				            queue.back().MouseButton.Down == pressed,
				        "visible dashboard maps VR left and right button presses and releases");
			}
		}
		event.eventType = vr::VREvent_ScrollDiscrete;
		event.data.scroll.xdelta = 0.25f;
		event.data.scroll.ydelta = -0.5f;
		const int previousCount = queue.Size;
		Require(HandleDashboardMouseEvent(event, true, input) && queue.Size == previousCount + 1 &&
		            queue.back().Type == ImGuiInputEventType_MouseWheel && queue.back().MouseWheel.WheelX == 720.0f &&
		            queue.back().MouseWheel.WheelY == -1440.0f,
		        "visible dashboard maps scaled horizontal and vertical VR scroll");
		event.eventType = vr::VREvent_KeyboardDone;
		Require(!HandleDashboardMouseEvent(event, false, input) && !HandleDashboardMouseEvent(event, true, input) &&
		            queue.Size == previousCount + 1,
		        "keyboard events remain available to the overlay event loop");
		input.ClearEventsQueue();
		input.ClearInputMouse();
		dashboardPointer = {};
	}

	void CheckTransition(bool dashboardVisible)
	{
		auto& input = ImGui::GetIO();
		input.MouseDown[ImGuiMouseButton_Left] = true;
		input.AddMouseButtonEvent(ImGuiMouseButton_Right, true);
		input.AddMouseWheelEvent(0.0f, 1.0f);
		input.AddKeyEvent(dashboardVisible ? ImGuiKey_A : ImGuiKey_B, true);
		Require(HasQueuedSource(ImGuiInputSource_Mouse), "transition fixture has queued mouse input");
		SetDashboardPresentation(dashboardVisible);
		Require(!input.MouseDown[ImGuiMouseButton_Left] && !HasQueuedSource(ImGuiInputSource_Mouse),
		        "presentation transition clears held and queued mouse input");
		Require(HasQueuedSource(ImGuiInputSource_Keyboard), "presentation transition preserves keyboard input");
	}

	std::array<unsigned char, 4> ReadPixel(int column, int row)
	{
		std::array<unsigned char, 4> pixel{};
		glReadPixels(column, row, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, pixel.data());
		return pixel;
	}

	void CheckMirror(int width, int height)
	{
		glfwSetWindowSize(AppWindow.window, width, height);
		glfwPollEvents();
		glBindFramebuffer(GL_FRAMEBUFFER, AppWindow.fbo);
		glClearColor(0.0f, 1.0f, 0.0f, 1.0f);
		glClear(GL_COLOR_BUFFER_BIT);
		glBindFramebuffer(GL_FRAMEBUFFER, 0);
		glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
		MirrorDashboard(width, height);
		glReadBuffer(GL_BACK);
		const float scale = std::min(static_cast<float>(width) / ui::kDashboardWidth, static_cast<float>(height) / ui::kDashboardHeight);
		const int mirrorWidth = static_cast<int>(ui::kDashboardWidth * scale);
		const int mirrorHeight = static_cast<int>(ui::kDashboardHeight * scale);
		const int left = (width - mirrorWidth) / 2;
		const int bottom = (height - mirrorHeight) / 2;
		const std::array<unsigned char, 4> green{0, 255, 0, 255};
		const std::array<unsigned char, 4> black{0, 0, 0, 255};
		Require(ReadPixel(left, bottom) == green && ReadPixel(left + mirrorWidth - 1, bottom + mirrorHeight - 1) == green,
		        "dashboard mirror fills the centered aspect-preserving rectangle");
		if (bottom > 0)
			Require(ReadPixel(width / 2, bottom - 1) == black && ReadPixel(width / 2, bottom + mirrorHeight) == black,
			        "taller desktop keeps black bars above and below dashboard");
		if (left > 0)
			Require(ReadPixel(left - 1, height / 2) == black && ReadPixel(left + mirrorWidth, height / 2) == black,
			        "wider desktop keeps black bars beside dashboard");
		Require(glGetError() == GL_NO_ERROR, "dashboard mirror has no OpenGL errors");
	}

	void CheckInputAndMirror()
	{
		const auto buttonCallback = glfwSetMouseButtonCallback(AppWindow.window, nullptr);
		const auto scrollCallback = glfwSetScrollCallback(AppWindow.window, nullptr);
		Require(buttonCallback && scrollCallback, "production desktop input callbacks are installed");
		glfwSetMouseButtonCallback(AppWindow.window, buttonCallback);
		glfwSetScrollCallback(AppWindow.window, scrollCallback);
		CheckTransition(true);
		buttonCallback(AppWindow.window, GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS, 0);
		scrollCallback(AppWindow.window, 0.0, 1.0);
		Require(!HasQueuedSource(ImGuiInputSource_Mouse), "dashboard ignores desktop mouse buttons and scrolling");
		auto& input = ImGui::GetIO();
		dashboardPointer.Move(input, 52.0f, 27.0f);
		DrawMainFrame(true, ui::kDesktopWidth, ui::kDesktopHeight);
		DrawMainFrame(true, ui::kDesktopWidth, ui::kDesktopHeight);
		CheckSize(ui::kDashboardWidth, ui::kDashboardHeight);
		Require(input.MousePos.x == 52.0f && input.MousePos.y == 27.0f && !input.MouseDown[0] && input.MouseWheel == 0.0f,
		        "synthetic VR pointer remains authoritative in dashboard");
		CheckMirror(ui::kDesktopMinWidth, ui::kDesktopMinHeight);
		CheckMirror(kWideDesktopWidth, ui::kDesktopMinHeight);
		CheckTransition(false);
		buttonCallback(AppWindow.window, GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS, 0);
		scrollCallback(AppWindow.window, 0.0, 1.0);
		Require(HasQueuedSource(ImGuiInputSource_Mouse), "desktop input resumes after dashboard closes");
		DrawMainFrame(false, kWideDesktopWidth, ui::kDesktopMinHeight);
		CheckSize(kWideDesktopWidth, ui::kDesktopMinHeight);
	}
}

CalibrationContext CalCtx;
VRSessionState VRSess;
Updater UpdaterCtx;
Updater::~Updater() = default;
void Updater::Poll() {}

const char* AppCwd()
{
	return SPACECAL_TEST_ASSET_DIR;
}
void CalibrationTick(double) {}
void VRSessionHandleLost(double) {}

void VRSessionTick(double)
{
	switch (sessionTick++) {
		case 0: break;
		case 1:
			CheckSize(ui::kDesktopWidth, ui::kDesktopHeight);
			CheckResize(ui::kDesktopMinWidth, ui::kDesktopMinHeight);
			break;
		case 2: CheckResize(kWideDesktopWidth, kLargeDesktopHeight); break;
		case 3: CheckResize(ui::kDesktopWidth, ui::kDesktopHeight); break;
		default: VRSess.quitRequested = true; break;
	}
}

AutoDetectController& AutoDetectController::Get()
{
	static AutoDetectController controller;
	return controller;
}
void AutoDetectController::Tick(double) {}

namespace spacecal::basestations {
	BaseStationsController::BaseStationsController() = default;
	BaseStationsController& BaseStationsController::Get()
	{
		static BaseStationsController controller;
		return controller;
	}
	void BaseStationsController::Tick(bool) {}
}

namespace Metrics {
	void WriteLogAnnotation(const char*) {}
}

namespace ui {
	void LoadFonts()
	{
		ImGui::GetIO().Fonts->AddFontDefault();
	}
	void ApplyStyle()
	{
		ImGui::StyleColorsDark();
	}
}

void BuildMainWindow(bool)
{
	ImGui::GetBackgroundDrawList()->AddRectFilled(ImVec2(0, 0), ImGui::GetIO().DisplaySize, IM_COL32(40, 80, 120, 255));
}

namespace vr {
	void* VR_CALLTYPE VR_GetGenericInterface(const char*, EVRInitError* error)
	{
		if (error) *error = VRInitError_Init_NotInitialized;
		return nullptr;
	}
	uint32_t VR_CALLTYPE VR_GetInitToken()
	{
		return 1;
	}
}

int main()
{
	try {
		Require(ui::kDesktopWidth == 960 && ui::kDesktopHeight == 620, "desktop window default matches 960x620 geometry");
		Require(ui::kDesktopMinWidth == 760 && ui::kDesktopMinHeight == 520, "desktop window floor matches 760x520 geometry");
		Require(ui::kDashboardWidth == 1000 && ui::kDashboardHeight == 640, "dashboard texture matches 1000x640 geometry");
		Require(InitGlfw(), "GLFW initializes for hidden presentation test");
		glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
		glfwWindowHint(GLFW_FOCUSED, GLFW_FALSE);
		glfwWindowHint(GLFW_FOCUS_ON_SHOW, GLFW_FALSE);
		CreateGLFWWindow(false);
		glfwSwapInterval(0);
		const GLubyte* rendererName = glGetString(GL_RENDERER);
		Require(rendererName != nullptr, "OpenGL context reports its renderer");
		const std::string renderer = reinterpret_cast<const char*>(rendererName);
		std::printf("INFO OpenGL renderer: %s\n", renderer.c_str());
		std::array<char, 64> expectedRenderer{};
		SetLastError(ERROR_SUCCESS);
		const DWORD expectedLength =
		    GetEnvironmentVariableA("SPACECAL_EXPECT_RENDERER", expectedRenderer.data(), static_cast<DWORD>(expectedRenderer.size()));
		if (expectedLength == 0)
			Require(GetLastError() == ERROR_ENVVAR_NOT_FOUND, "SPACECAL_EXPECT_RENDERER is readable and not empty");
		else {
			Require(expectedLength < expectedRenderer.size(), "SPACECAL_EXPECT_RENDERER fits the renderer name buffer");
			Require(renderer.find(expectedRenderer.data()) != std::string::npos, "OpenGL context uses the expected renderer");
		}
		Require(glfwGetWindowAttrib(AppWindow.window, GLFW_VISIBLE) == GLFW_FALSE, "production window remains hidden");
		Require(glfwGetWindowAttrib(AppWindow.window, GLFW_RESIZABLE) == GLFW_TRUE, "desktop window is resizable");
		RunLoop();
		CheckDashboardEvents();
		CheckInputAndMirror();
		DestroyGLFWResources();
		glfwDestroyWindow(AppWindow.window);
		glfwTerminate();
		return 0;
	}
	catch (const std::exception& error) {
		std::fprintf(stderr, "FAIL %s\n", error.what());
		glfwTerminate();
		return 1;
	}
}
