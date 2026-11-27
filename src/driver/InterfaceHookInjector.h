#pragma once

#include <openvr_driver.h>

class ServerTrackedDeviceProvider;

bool InstallHooks(vr::IVRDriverContext* context);
void OpenHooks(ServerTrackedDeviceProvider* driver);
bool CloseAndDrainHooks();
