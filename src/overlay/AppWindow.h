#pragma once

struct GLFWwindow;

struct AppWindowState
{
	GLFWwindow* window = nullptr;
	unsigned int fbo = 0;
	unsigned int fboTexture = 0;
	bool dashboardActive = false;
};

extern AppWindowState AppWindow;

bool InitGlfw();
void CreateGLFWWindow(bool startMinimized);
void DestroyGLFWResources();
void RequestImmediateRedraw();
bool ConsumeImmediateRedraw();
