#include "stdafx.h"
#include "Style.h"
#include "IconGlyphs.h"
#include "EmbeddedFonts.h"

#include <imgui/imgui.h>

namespace ui {

	ImFont* fontSmall = nullptr;
	ImFont* fontBody = nullptr;
	ImFont* fontSection = nullptr;
	ImFont* fontHeading = nullptr;

	FontSet desktopFonts;
	FontSet overlayFonts;

	namespace {

		const Palette kPalette = {
		    ImVec4(0.063f, 0.075f, 0.094f, 1.00f), ImVec4(0.082f, 0.098f, 0.125f, 1.00f), ImVec4(0.106f, 0.125f, 0.161f, 1.00f),
		    ImVec4(0.133f, 0.157f, 0.200f, 1.00f), ImVec4(0.071f, 0.086f, 0.110f, 1.00f), ImVec4(0.145f, 0.173f, 0.220f, 1.00f),
		    ImVec4(0.180f, 0.212f, 0.271f, 1.00f), ImVec4(0.212f, 0.251f, 0.322f, 1.00f), ImVec4(0.094f, 0.114f, 0.145f, 1.00f),

		    ImVec4(0.165f, 0.192f, 0.243f, 1.00f), ImVec4(0.380f, 0.431f, 0.518f, 1.00f),

		    ImVec4(0.929f, 0.945f, 0.969f, 1.00f), ImVec4(0.722f, 0.757f, 0.820f, 1.00f), ImVec4(0.604f, 0.647f, 0.722f, 1.00f),
		    ImVec4(0.533f, 0.576f, 0.651f, 1.00f), ImVec4(0.973f, 0.980f, 0.988f, 1.00f),

		    ImVec4(0.145f, 0.388f, 0.784f, 1.00f), ImVec4(0.180f, 0.439f, 0.859f, 1.00f), ImVec4(0.114f, 0.318f, 0.659f, 1.00f),
		    ImVec4(0.345f, 0.596f, 1.000f, 1.00f),

		    ImVec4(0.290f, 0.871f, 0.502f, 1.00f), ImVec4(0.106f, 0.420f, 0.227f, 1.00f), ImVec4(0.965f, 0.741f, 0.322f, 1.00f),
		    ImVec4(0.973f, 0.486f, 0.486f, 1.00f), ImVec4(0.420f, 0.651f, 1.000f, 1.00f),

		    ImVec4(0.620f, 0.165f, 0.196f, 1.00f), ImVec4(0.710f, 0.200f, 0.235f, 1.00f), ImVec4(0.529f, 0.133f, 0.161f, 1.00f),
		};

		FontSet LoadFontSet(ImFontAtlas* atlas, float smallPx, float bodyPx, float iconOffsetY, float sectionPx, float headingPx)
		{
			FontSet set;
			set.body = atlas->AddFontFromMemoryCompressedTTF(InterFont_compressed_data, InterFont_compressed_size, bodyPx);

			ImFontConfig iconConfig;
			iconConfig.MergeMode = true;
			iconConfig.GlyphMinAdvanceX = bodyPx;
			iconConfig.GlyphOffset = ImVec2(0.0f, iconOffsetY);
			atlas->AddFontFromMemoryCompressedTTF(IconFont_compressed_data, IconFont_compressed_size, bodyPx, &iconConfig,
			                                      kIconGlyphRanges);

			set.small = atlas->AddFontFromMemoryCompressedTTF(InterFont_compressed_data, InterFont_compressed_size, smallPx);
			set.section = atlas->AddFontFromMemoryCompressedTTF(InterFont_compressed_data, InterFont_compressed_size, sectionPx);
			set.heading = atlas->AddFontFromMemoryCompressedTTF(InterFont_compressed_data, InterFont_compressed_size, headingPx);
			return set;
		}

	}

	const Palette& Colors()
	{
		return kPalette;
	}

	void LoadFonts()
	{
		ImGuiIO& io = ImGui::GetIO();
		desktopFonts = LoadFontSet(io.Fonts, 13.0f, 16.0f, 2.0f, 19.0f, 24.0f);
		overlayFonts = LoadFontSet(io.Fonts, 15.0f, 18.0f, 2.5f, 21.0f, 26.0f);

		fontSmall = desktopFonts.small;
		fontBody = desktopFonts.body;
		fontSection = desktopFonts.section;
		fontHeading = desktopFonts.heading;
		io.FontDefault = fontBody;
	}

	void SelectDensity(bool runningInOverlay)
	{
		const FontSet& active = runningInOverlay ? overlayFonts : desktopFonts;
		if (active.body) {
			fontSmall = active.small;
			fontBody = active.body;
			fontSection = active.section;
			fontHeading = active.heading;
			ImGui::GetIO().FontDefault = fontBody;
		}

		ImGuiStyle& style = ImGui::GetStyle();
		style.FramePadding = runningInOverlay ? ImVec2(14.0f, 9.0f) : ImVec2(12.0f, 8.0f);
		style.ScrollbarSize = runningInOverlay ? 16.0f : 12.0f;
	}

	void ApplyStyle()
	{
		ImGui::StyleColorsDark();
		ImGuiStyle& style = ImGui::GetStyle();

		style.WindowBorderSize = 0.0f;
		style.ChildBorderSize = 1.0f;
		style.PopupBorderSize = 1.0f;
		style.FrameBorderSize = 1.0f;

		style.WindowRounding = 0.0f;
		style.ChildRounding = 8.0f;
		style.FrameRounding = 6.0f;
		style.PopupRounding = 8.0f;
		style.TabRounding = 6.0f;
		style.GrabRounding = 4.0f;
		style.ScrollbarRounding = 6.0f;
		style.ScrollbarSize = 12.0f;

		style.FramePadding = ImVec2(12.0f, 8.0f);
		style.ItemSpacing = ImVec2(8.0f, 8.0f);
		style.ItemInnerSpacing = ImVec2(6.0f, 6.0f);
		style.WindowPadding = ImVec2(16.0f, 16.0f);

		const Palette& p = kPalette;
		ImVec4* colors = style.Colors;
		colors[ImGuiCol_Text] = p.textPrimary;
		colors[ImGuiCol_TextDisabled] = p.textMuted;
		colors[ImGuiCol_WindowBg] = p.bgCanvas;
		colors[ImGuiCol_ChildBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
		colors[ImGuiCol_PopupBg] = p.bgSurfaceRaised;
		colors[ImGuiCol_Border] = p.borderControl;
		colors[ImGuiCol_BorderShadow] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
		colors[ImGuiCol_FrameBg] = p.bgControl;
		colors[ImGuiCol_FrameBgHovered] = p.bgControlHover;
		colors[ImGuiCol_FrameBgActive] = p.bgControlActive;
		colors[ImGuiCol_TitleBg] = p.bgSurface;
		colors[ImGuiCol_TitleBgActive] = p.bgSurfaceRaised;
		colors[ImGuiCol_TitleBgCollapsed] = p.bgSurface;
		colors[ImGuiCol_MenuBarBg] = p.bgRail;
		colors[ImGuiCol_ScrollbarBg] = p.bgSunken;
		colors[ImGuiCol_ScrollbarGrab] = p.bgControlHover;
		colors[ImGuiCol_ScrollbarGrabHovered] = p.bgControlActive;
		colors[ImGuiCol_ScrollbarGrabActive] = p.borderControl;
		colors[ImGuiCol_CheckMark] = p.accentBright;
		colors[ImGuiCol_SliderGrab] = p.accentBright;
		colors[ImGuiCol_SliderGrabActive] = p.textOnAccent;
		colors[ImGuiCol_Button] = p.accent;
		colors[ImGuiCol_ButtonHovered] = p.accentHover;
		colors[ImGuiCol_ButtonActive] = p.accentActive;
		colors[ImGuiCol_Header] = p.bgSurfaceRaised;
		colors[ImGuiCol_HeaderHovered] = p.bgControlHover;
		colors[ImGuiCol_HeaderActive] = p.bgControlActive;
		colors[ImGuiCol_Separator] = p.borderSubtle;
		colors[ImGuiCol_SeparatorHovered] = p.borderControl;
		colors[ImGuiCol_SeparatorActive] = p.accentBright;
		colors[ImGuiCol_Tab] = p.bgSurface;
		colors[ImGuiCol_TabHovered] = p.bgControlHover;
		colors[ImGuiCol_TabActive] = p.bgSurfaceRaised;
		colors[ImGuiCol_PlotHistogram] = p.accentBright;
		colors[ImGuiCol_TableHeaderBg] = p.bgSurfaceRaised;
		colors[ImGuiCol_TableBorderStrong] = p.borderSubtle;
		colors[ImGuiCol_TableBorderLight] = p.borderSubtle;
		colors[ImGuiCol_TableRowBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
		colors[ImGuiCol_TableRowBgAlt] = ImVec4(1.0f, 1.0f, 1.0f, 0.02f);
		colors[ImGuiCol_NavHighlight] = p.accentBright;
		colors[ImGuiCol_ModalWindowDimBg] = ImVec4(0.03f, 0.04f, 0.06f, 0.65f);
	}

}
