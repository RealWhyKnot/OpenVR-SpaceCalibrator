#include "stdafx.h"
#include "Widgets.h"
#include "Presentation.h"
#include "Style.h"

#include <imgui/imgui_internal.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <string>

namespace ui {

	namespace {
		constexpr ImVec2 kNotePadding(kSectionGap, 6.0f);
		constexpr float kProseEms = 34.0f;
		constexpr std::string_view kEllipsis = "...";
		std::string fitStorage;
		std::string fitLabel;
	}

	const char* const kCalibrationSpeedTips[3] = {
	    "Collects 100 samples, which takes at least 5 seconds. Continuous calibration works from the latest 100.",
	    "Collects 250 samples, which takes at least 12.5 seconds. Continuous calibration works from the latest 250.",
	    "Collects 500 samples, which takes at least 25 seconds. Continuous calibration works from the latest 500.",
	};

	bool BeginPanel(const char* id, float width)
	{
		ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(kSectionGap, kPanelPaddingY));
		const bool open = ImGui::BeginChild(id, ImVec2(width, 0.0f),
		                                    ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysAutoResize,
		                                    ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
		ImGui::PopStyleVar();
		return open;
	}

	void EndPanel()
	{
		ImGui::EndChild();
	}

	void TextHeading(const char* text)
	{
		ImGui::PushFont(fontHeading);
		ImGui::TextUnformatted(text);
		ImGui::PopFont();
		ImGui::Spacing();
	}

	void SectionHeading(const char* text)
	{
		ImGui::PushFont(fontSection);
		ImGui::TextUnformatted(text);
		ImGui::PopFont();
	}

	void NextSectionColumn()
	{
		ImGui::TableNextColumn();
		ImGui::GetCurrentWindow()->DC.CurrLineTextBaseOffset = 0.0f;
	}

	bool ActionButton(const char* label, ActionKind kind, const ImVec2& size)
	{
		if (kind == ActionKind::Primary || (GImGui->CurrentItemFlags & ImGuiItemFlags_Disabled) != 0) return ImGui::Button(label, size);
		const auto& colors = ImGui::GetStyle().Colors;
		const bool destructive = kind == ActionKind::Destructive;
		ImGui::PushStyleColor(ImGuiCol_Button, destructive ? ImVec4(0.43f, 0.20f, 0.22f, 1.0f) : colors[ImGuiCol_FrameBg]);
		ImGui::PushStyleColor(ImGuiCol_ButtonHovered, destructive ? ImVec4(0.51f, 0.24f, 0.26f, 1.0f) : colors[ImGuiCol_FrameBgHovered]);
		ImGui::PushStyleColor(ImGuiCol_ButtonActive, destructive ? ImVec4(0.56f, 0.27f, 0.29f, 1.0f) : colors[ImGuiCol_FrameBgActive]);
		const bool pressed = ImGui::Button(label, size);
		ImGui::PopStyleColor(3);
		return pressed;
	}

	float CheckboxLabelIndent()
	{
		return ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x;
	}

	bool CheckboxWithDescription(const char* label, const char* description, bool* value)
	{
		bool changed = ImGui::Checkbox(label, value);
		if (description && description[0]) {
			const float indent = CheckboxLabelIndent();
			ImGui::Indent(indent);
			ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
			TextWrapped("%s", description);
			ImGui::PopStyleColor();
			ImGui::Unindent(indent);
		}
		return changed;
	}

	bool ConfirmPopup(const char* title, const char* text, const char* action, ActionKind kind)
	{
		const ImGuiIO& io = ImGui::GetIO();
		const float width = std::min(448.0f, io.DisplaySize.x - 80.0f);
		ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
		ImGui::SetNextWindowSize(ImVec2(width, 0.0f), ImGuiCond_Always);
		const ImGuiWindowFlags flags =
		    ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings;
		bool confirmed = false;
		if (ImGui::BeginPopupModal(title, nullptr, flags)) {
			ImGui::Spacing();
			ImGui::TextWrapped("%s", text);
			ImGui::Spacing();
			if (ActionButton(action, kind)) {
				confirmed = true;
				ImGui::CloseCurrentPopup();
			}
			ImGui::SameLine();
			if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
			if (ActionButton("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
				ImGui::CloseCurrentPopup();
			}
			ImGui::EndPopup();
		}
		return confirmed;
	}

	void Tooltip(const char* text, ImGuiHoveredFlags flags)
	{
		if (!ImGui::IsItemHovered(flags)) return;
		if (ImGui::BeginTooltip()) {
			ImGui::PushFont(nullptr);
			ImGui::PushTextWrapPos(ImGui::GetFontSize() * 20.0f);
			ImGui::TextUnformatted(text);
			ImGui::PopTextWrapPos();
			ImGui::PopFont();
			ImGui::EndTooltip();
		}
	}

	float ProseWidth(float availWidth)
	{
		const float measure = ImGui::GetFontSize() * kProseEms;
		if (!(availWidth < measure)) return measure;
		return std::max(availWidth, 1.0f);
	}

	void TextWrapped(const char* fmt, ...)
	{
		va_list args;
		va_start(args, fmt);
		ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + ProseWidth(ImGui::GetContentRegionAvail().x));
		ImGui::TextV(fmt, args);
		ImGui::PopTextWrapPos();
		va_end(args);
	}

	ImVec4 StatusColor(NoteTone tone)
	{
		switch (tone) {
			case NoteTone::Ok: return ImVec4(0.44f, 0.86f, 0.53f, 1.0f);
			case NoteTone::Pending: return ImVec4(1.0f, 0.76f, 0.40f, 1.0f);
			case NoteTone::Error: return ImVec4(1.0f, 0.62f, 0.62f, 1.0f);
		}
		return ImGui::GetStyleColorVec4(ImGuiCol_Text);
	}

	ImVec4 NoteTint(NoteTone tone)
	{
		ImVec4 tint = StatusColor(tone);
		tint.w = 0.16f;
		return tint;
	}

	bool BeginNote(const char* id, NoteTone tone, float minTextHeight)
	{
		ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, kNotePadding);
		if (!ImGui::BeginTable(id, 1, ImGuiTableFlags_PadOuterX)) {
			ImGui::PopStyleVar();
			return false;
		}
		const float minRowHeight = minTextHeight > 0.0f ? minTextHeight + ImGui::GetStyle().CellPadding.y * 2.0f : 0.0f;
		ImGui::TableNextRow(ImGuiTableRowFlags_None, minRowHeight);
		ImGui::TableSetColumnIndex(0);
		ImGui::TableSetBgColor(ImGuiTableBgTarget_CellBg, ImGui::GetColorU32(NoteTint(tone)));
		return true;
	}

	void EndNote()
	{
		ImGui::EndTable();
		ImGui::PopStyleVar();
	}

	void Note(const char* id, NoteTone tone, const char* text, std::span<const std::string> reserveFor)
	{
		const float wrapWidth = ProseWidth(ImGui::GetContentRegionAvail().x - kNotePadding.x * 2.0f);
		const float textHeight = ImGui::CalcTextSize(text, nullptr, false, wrapWidth).y;
		const float reserved = std::max(textHeight, TallestWrapped(reserveFor, wrapWidth));
		if (BeginNote(id, tone, reserveFor.empty() ? 0.0f : reserved)) {
			if (reserved > textHeight) ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::floor((reserved - textHeight) * 0.5f));
			ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + wrapWidth);
			ImGui::TextUnformatted(text);
			ImGui::PopTextWrapPos();
			EndNote();
		}
	}

	static ImVector<bool> disabledLookStack;

	void BeginDisabledLook(bool disabled)
	{
		const bool push = disabled && (GImGui->CurrentItemFlags & ImGuiItemFlags_Disabled) == 0;
		disabledLookStack.push_back(push);
		if (push) {
			const ImVec4 fill(0.16f, 0.18f, 0.21f, 1.0f);
			const ImVec4 label(0.62f, 0.64f, 0.67f, 1.0f);
			const ImVec4 border(0.45f, 0.47f, 0.50f, 1.0f);
			ImGui::PushStyleVar(ImGuiStyleVar_DisabledAlpha, 1.0f);
			ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
			ImGui::PushStyleColor(ImGuiCol_Button, fill);
			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, fill);
			ImGui::PushStyleColor(ImGuiCol_ButtonActive, fill);
			ImGui::PushStyleColor(ImGuiCol_FrameBg, fill);
			ImGui::PushStyleColor(ImGuiCol_Text, label);
			ImGui::PushStyleColor(ImGuiCol_Border, border);
			ImGui::PushStyleColor(ImGuiCol_CheckMark, label);
			ImGui::PushStyleColor(ImGuiCol_SliderGrab, label);
		}
		ImGui::BeginDisabled(disabled);
	}

	void EndDisabledLook()
	{
		ImGui::EndDisabled();
		if (disabledLookStack.back()) {
			ImGui::PopStyleColor(8);
			ImGui::PopStyleVar(2);
		}
		disabledLookStack.pop_back();
	}

	std::string_view FitText(std::string_view text, float maxWidth, std::string& storage)
	{
		if (text.empty() || std::isnan(maxWidth)) return text;
		ImFont* font = ImGui::GetFont();
		const float scale = ImGui::GetFontSize() / font->FontSize;
		const float room = maxWidth - ImGui::CalcTextSize(kEllipsis.data(), kEllipsis.data() + kEllipsis.size()).x;
		const char* const begin = text.data();
		const char* const end = begin + text.size();
		const char* fit = begin;
		float width = 0.0f;
		bool cut = false;
		for (const char* p = begin; p < end;) {
			unsigned int c = 0;
			const int length = std::max(1, ImTextCharFromUtf8(&c, p, end));
			if (c == '\n' || c == 0) {
				cut = true;
				break;
			}
			if (c != '\r') width += font->GetCharAdvance((ImWchar)c) * scale;
			if (width > maxWidth) {
				cut = true;
				break;
			}
			p += length;
			if (width <= room) fit = p;
		}
		if (!cut) return text;
		while (fit > begin && fit[-1] == ' ')
			--fit;
		storage.assign(begin, fit);
		storage += kEllipsis;
		return storage;
	}

	float TallestWrapped(std::span<const std::string> texts, float wrapWidth)
	{
		const float wrap = std::isfinite(wrapWidth) && wrapWidth > 0.0f ? wrapWidth : -1.0f;
		float tallest = 0.0f;
		for (const std::string& text : texts) {
			tallest = std::max(tallest, ImGui::CalcTextSize(text.data(), text.data() + text.size(), false, wrap).y);
		}
		return tallest;
	}

	int FittingColumns(int count, float cellWidth, float availWidth)
	{
		const float spacing = ImGui::GetStyle().ItemSpacing.x;
		for (int columns = count; columns > 1; --columns) {
			if (count % columns != 0) continue;
			const float cell = (availWidth - (float)(columns - 1) * spacing) / (float)columns;
			if (cell >= cellWidth) return columns;
		}
		return 1;
	}

	int FittingColumns(std::initializer_list<const char*> labels, float availWidth)
	{
		float widest = 0.0f;
		for (const char* label : labels) {
			if (label) widest = std::max(widest, ImGui::CalcTextSize(label, nullptr, true).x);
		}
		return FittingColumns((int)labels.size(), widest + ImGui::GetStyle().FramePadding.x * 2.0f, availWidth);
	}

	void TextFit(const char* text, float maxWidth)
	{
		const std::string_view shown = FitText(text, maxWidth, fitStorage);
		ImGui::TextUnformatted(shown.data(), shown.data() + shown.size());
		if (shown.data() != text) Tooltip(text, ImGuiHoveredFlags_AllowWhenDisabled);
	}

	bool SelectableFit(const char* label, bool selected, ImGuiSelectableFlags flags)
	{
		const std::string_view shown = FitText(label, ImGui::GetContentRegionAvail().x, fitStorage);
		fitLabel.assign(shown);
		fitLabel += "###fit";
		ImGui::PushID(label);
		const bool pressed = ImGui::Selectable(fitLabel.c_str(), selected, flags);
		ImGui::PopID();
		if (shown.data() != label) Tooltip(label, ImGuiHoveredFlags_AllowWhenDisabled);
		return pressed;
	}

	bool BeginComboFit(const char* id, const char* preview, ImGuiComboFlags flags)
	{
		const float arrow = (flags & ImGuiComboFlags_NoArrowButton) ? 0.0f : ImGui::GetFrameHeight();
		const float room = ImGui::CalcItemWidth() - arrow - ImGui::GetStyle().FramePadding.x * 2.0f;
		const std::string_view shown = FitText(preview, room, fitStorage);
		const bool open = ImGui::BeginCombo(id, shown.data(), flags);
		if (!open && shown.data() != preview) Tooltip(preview);
		return open;
	}

	bool ComboFit(const char* id, int* current, std::span<const char* const> items)
	{
		const bool valid = *current >= 0 && *current < (int)items.size();
		if (!BeginComboFit(id, valid ? items[*current] : "")) return false;
		bool changed = false;
		for (int i = 0; i < (int)items.size(); ++i) {
			ImGui::PushID(i);
			const bool selected = i == *current;
			if (SelectableFit(items[i], selected) && !selected) {
				*current = i;
				changed = true;
			}
			if (selected) ImGui::SetItemDefaultFocus();
			ImGui::PopID();
		}
		ImGui::EndCombo();
		return changed;
	}

	void SameLineAt(float screenX)
	{
		ImGui::SameLine();
		ImGui::SetCursorScreenPos(ImVec2(screenX, ImGui::GetCursorScreenPos().y));
	}

	void GroupGap()
	{
		ImGui::Dummy(ImVec2(0.0f, ImGui::GetStyle().ItemSpacing.y));
	}

	bool TreeNode(const char* label, ImGuiTreeNodeFlags flags)
	{
		const ImGuiStyle& style = ImGui::GetStyle();
		ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
		                    ImVec2(style.FramePadding.y + style.ItemInnerSpacing.x * 0.5f, style.FramePadding.y));
		const bool open = ImGui::TreeNodeEx(label, flags);
		ImGui::PopStyleVar();
		return open;
	}
}
