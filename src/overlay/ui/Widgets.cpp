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
		constexpr ImVec2 kNotePadding(kSectionGap, 8.0f);
		constexpr float kNoteAccentBarWidth = 3.0f;
		constexpr float kProseEms = 34.0f;
		constexpr std::string_view kEllipsis = "...";
		std::string fitStorage;
		std::string fitLabel;
		ImVector<NoteTone> noteToneStack;
		ImVector<bool> disabledLookStack;
	}

	bool BeginPanel(const char* id, float width, float minHeight)
	{
		if (minHeight > 0.0f) {
			ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, minHeight), ImVec2(FLT_MAX, FLT_MAX));
		}
		ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(kPanelPaddingX, kPanelPaddingY));
		ImGui::PushStyleColor(ImGuiCol_ChildBg, Colors().bgSurface);
		const bool open = ImGui::BeginChild(id, ImVec2(width, 0.0f),
		                                    ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysAutoResize,
		                                    ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
		ImGui::PopStyleColor();
		ImGui::PopStyleVar();
		return open;
	}

	void EndPanel()
	{
		ImGui::PushStyleColor(ImGuiCol_Border, Colors().borderSubtle);
		ImGui::EndChild();
		ImGui::PopStyleColor();
	}

	void TextHeading(const char* text, float rightActionHeight)
	{
		const float headingHeight = fontHeading ? fontHeading->FontSize : ImGui::GetFontSize();
		if (rightActionHeight > headingHeight) {
			const float offset = std::floor((rightActionHeight - headingHeight) * 0.5f);
			ImGui::SetCursorPosY(ImGui::GetCursorPosY() + offset);
		}
		ImGui::PushFont(fontHeading);
		ImGui::TextUnformatted(text);
		ImGui::PopFont();
		if (rightActionHeight <= 0.0f) {
			ImGui::Dummy(ImVec2(0.0f, 8.0f));
		}
	}

	void SectionHeading(const char* text)
	{
		ImGui::PushFont(fontSection);
		ImGui::TextUnformatted(text);
		ImGui::PopFont();
	}

	void Hairline()
	{
		ImGui::Dummy(ImVec2(0.0f, 4.0f));
		ImGui::Separator();
		ImGui::Dummy(ImVec2(0.0f, 4.0f));
	}

	void NextSectionColumn()
	{
		ImGui::TableNextColumn();
		ImGui::GetCurrentWindow()->DC.CurrLineTextBaseOffset = 0.0f;
	}

	bool ActionButton(const char* label, ActionKind kind, const ImVec2& size)
	{
		if ((GImGui->CurrentItemFlags & ImGuiItemFlags_Disabled) != 0) return ImGui::Button(label, size);
		const Palette& p = Colors();
		if (kind == ActionKind::Primary) {
			ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
			ImGui::PushStyleColor(ImGuiCol_Button, p.accent);
			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, p.accentHover);
			ImGui::PushStyleColor(ImGuiCol_ButtonActive, p.accentActive);
			ImGui::PushStyleColor(ImGuiCol_Text, p.textOnAccent);
			const bool pressed = ImGui::Button(label, size);
			ImGui::PopStyleColor(4);
			ImGui::PopStyleVar();
			return pressed;
		}
		if (kind == ActionKind::Destructive) {
			ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
			ImGui::PushStyleColor(ImGuiCol_Button, p.danger);
			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, p.dangerHover);
			ImGui::PushStyleColor(ImGuiCol_ButtonActive, p.dangerActive);
			ImGui::PushStyleColor(ImGuiCol_Text, p.textOnAccent);
			const bool pressed = ImGui::Button(label, size);
			ImGui::PopStyleColor(4);
			ImGui::PopStyleVar();
			return pressed;
		}
		ImGui::PushStyleColor(ImGuiCol_Button, p.bgControl);
		ImGui::PushStyleColor(ImGuiCol_ButtonHovered, p.bgControlHover);
		ImGui::PushStyleColor(ImGuiCol_ButtonActive, p.bgControlActive);
		const bool pressed = ImGui::Button(label, size);
		ImGui::PopStyleColor(3);
		return pressed;
	}

	bool NavButton(const char* label, bool active, const ImVec2& size)
	{
		const Palette& p = Colors();
		ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
		ImGui::PushStyleVar(ImGuiStyleVar_ButtonTextAlign, ImVec2(0.0f, 0.5f));
		ImGui::PushStyleColor(ImGuiCol_Button, active ? p.bgSurfaceRaised : ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
		ImGui::PushStyleColor(ImGuiCol_ButtonHovered, active ? p.bgControlHover : p.bgSurface);
		ImGui::PushStyleColor(ImGuiCol_ButtonActive, active ? p.bgControlActive : p.bgSurfaceRaised);
		ImGui::PushStyleColor(ImGuiCol_Text, active ? p.textPrimary : p.textNavInactive);
		const bool pressed = ImGui::Button(label, size);
		const ImVec2 rectMin = ImGui::GetItemRectMin();
		const ImVec2 rectMax = ImGui::GetItemRectMax();
		ImGui::PopStyleColor(4);
		ImGui::PopStyleVar(2);
		if (active) {
			const float centerY = (rectMin.y + rectMax.y) * 0.5f;
			ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(rectMin.x + 2.0f, centerY - 10.0f), ImVec2(rectMin.x + 5.0f, centerY + 10.0f),
			                                          ImGui::GetColorU32(p.accentBright), 1.5f);
		}
		return pressed;
	}

	float CheckboxLabelIndent()
	{
		return ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x;
	}

	static ImGuiContext* popupStateContext = nullptr;
	static int prevPopupFrame = -1;
	static int prevOpenPopupDepth = 0;

	void RecordPopupState()
	{
		popupStateContext = GImGui;
		prevPopupFrame = GImGui ? GImGui->FrameCount : -1;
		prevOpenPopupDepth = GImGui ? GImGui->OpenPopupStack.Size : 0;
	}

	static int PrevOpenPopupDepth()
	{
		if (!GImGui || popupStateContext != GImGui || prevPopupFrame + 1 != GImGui->FrameCount) return 0;
		return prevOpenPopupDepth;
	}

	bool AnyPopupOpenOrClosing()
	{
		return (GImGui && GImGui->OpenPopupStack.Size > 0) || PrevOpenPopupDepth() > 0;
	}

	bool PopupHasActiveChild()
	{
		return ImGui::IsAnyItemActive() || GImGui->OpenPopupStack.Size > GImGui->BeginPopupStack.Size ||
		       PrevOpenPopupDepth() > GImGui->BeginPopupStack.Size;
	}

	bool PopupEscapePressed(bool hadActiveChild)
	{
		if (hadActiveChild) return false;
		if (ImGui::IsAnyItemActive()) return false;
		if (GImGui->OpenPopupStack.Size > GImGui->BeginPopupStack.Size) return false;
		if (PrevOpenPopupDepth() > GImGui->BeginPopupStack.Size) return false;
		if (!ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows)) return false;
		return ImGui::IsKeyPressed(ImGuiKey_Escape, false);
	}

	bool ConfirmPopup(const char* title, const char* text, const char* action, ActionKind kind)
	{
		const ImGuiIO& io = ImGui::GetIO();
		const float width = std::max(1.0f, std::min(448.0f, io.DisplaySize.x - 80.0f));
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
			if (ActionButton("Cancel") || PopupEscapePressed()) {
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
			ImGui::PushFont(fontBody);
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
		const Palette& p = Colors();
		switch (tone) {
			case NoteTone::Ok: return p.statusOk;
			case NoteTone::Pending: return p.statusPending;
			case NoteTone::Error: return p.statusError;
			case NoteTone::Info: return p.statusInfo;
		}
		return p.textPrimary;
	}

	ImVec4 NoteTint(NoteTone tone)
	{
		ImVec4 tint = StatusColor(tone);
		tint.w = 0.12f;
		return tint;
	}

	bool BeginNote(const char* id, NoteTone tone, float minTextHeight)
	{
		ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, kNotePadding);
		if (!ImGui::BeginTable(id, 1, ImGuiTableFlags_PadOuterX)) {
			ImGui::PopStyleVar();
			return false;
		}
		noteToneStack.push_back(tone);
		const float minRowHeight = minTextHeight > 0.0f ? minTextHeight + ImGui::GetStyle().CellPadding.y * 2.0f : 0.0f;
		ImGui::TableNextRow(ImGuiTableRowFlags_None, minRowHeight);
		ImGui::TableSetColumnIndex(0);
		ImGui::TableSetBgColor(ImGuiTableBgTarget_CellBg, ImGui::GetColorU32(NoteTint(tone)));
		return true;
	}

	void EndNote()
	{
		const NoteTone tone = noteToneStack.empty() ? NoteTone::Info : noteToneStack.back();
		if (!noteToneStack.empty()) noteToneStack.pop_back();
		ImGui::EndTable();
		ImGui::PopStyleVar();
		const ImVec2 rectMin = ImGui::GetItemRectMin();
		const ImVec2 rectMax = ImGui::GetItemRectMax();
		ImGui::GetWindowDrawList()->AddRectFilled(rectMin, ImVec2(rectMin.x + kNoteAccentBarWidth, rectMax.y),
		                                          ImGui::GetColorU32(StatusColor(tone)));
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

	void BeginDisabledLook(bool disabled)
	{
		const bool push = disabled && (GImGui->CurrentItemFlags & ImGuiItemFlags_Disabled) == 0;
		disabledLookStack.push_back(push);
		if (push) {
			const Palette& p = Colors();
			ImGui::PushStyleVar(ImGuiStyleVar_DisabledAlpha, 1.0f);
			ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
			ImGui::PushStyleColor(ImGuiCol_Button, p.bgDisabled);
			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, p.bgDisabled);
			ImGui::PushStyleColor(ImGuiCol_ButtonActive, p.bgDisabled);
			ImGui::PushStyleColor(ImGuiCol_FrameBg, p.bgDisabled);
			ImGui::PushStyleColor(ImGuiCol_Text, p.textDisabled);
			ImGui::PushStyleColor(ImGuiCol_Border, p.borderSubtle);
			ImGui::PushStyleColor(ImGuiCol_CheckMark, p.textDisabled);
			ImGui::PushStyleColor(ImGuiCol_SliderGrab, p.textDisabled);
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

	void CardGap()
	{
		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + (kSectionGap - ImGui::GetStyle().ItemSpacing.y));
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
