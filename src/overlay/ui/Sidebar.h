#pragma once

namespace ui {

	enum class Page
	{
		Calibration,
		BaseStations,
		Smoothing,
		Settings,
		Learn,
		About,
	};

	Page CurrentPage();
	void SetPage(Page page);
	void DrawNavigationBar(float width);
	float ConnectionStatusWidth();
	void DrawConnectionStatus();

}
