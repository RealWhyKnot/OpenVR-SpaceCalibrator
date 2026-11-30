#pragma once

#include <imgui/imgui.h>

#include <initializer_list>
#include <span>
#include <string>
#include <string_view>

namespace ui {

	bool BeginPanel(const char* id, float width = 0.0f);
	void EndPanel();
	void TextHeading(const char* text);
	void SectionHeading(const char* text);
	void NextSectionColumn();

	enum class ActionKind
	{
		Primary,
		Secondary,
		Destructive,
	};

	bool ActionButton(const char* label, ActionKind kind = ActionKind::Secondary, const ImVec2& size = {});
	float CheckboxLabelIndent();
	bool CheckboxWithDescription(const char* label, const char* description, bool* value);
	bool ConfirmPopup(const char* title, const char* text, const char* action, ActionKind kind = ActionKind::Primary);
	void Tooltip(const char* text, ImGuiHoveredFlags flags = 0);
	float ProseWidth(float availWidth);
	void TextWrapped(const char* fmt, ...) IM_FMTARGS(1);
	extern const char* const kCalibrationSpeedTips[3];

	enum class NoteTone
	{
		Ok,
		Pending,
		Error,
	};

	ImVec4 StatusColor(NoteTone tone);
	ImVec4 NoteTint(NoteTone tone);
	bool BeginNote(const char* id, NoteTone tone, float minTextHeight = 0.0f);
	void EndNote();
	void Note(const char* id, NoteTone tone, const char* text, std::span<const std::string> reserveFor = {});
	void BeginDisabledLook(bool disabled);
	void EndDisabledLook();

	std::string_view FitText(std::string_view text, float maxWidth, std::string& storage);
	float TallestWrapped(std::span<const std::string> texts, float wrapWidth);
	int FittingColumns(int count, float cellWidth, float availWidth);
	int FittingColumns(std::initializer_list<const char*> labels, float availWidth);
	void TextFit(const char* text, float maxWidth);
	bool SelectableFit(const char* label, bool selected, ImGuiSelectableFlags flags = 0);
	bool BeginComboFit(const char* id, const char* preview, ImGuiComboFlags flags = 0);
	bool ComboFit(const char* id, int* current, std::span<const char* const> items);
	void SameLineAt(float screenX);
	void GroupGap();
	bool TreeNode(const char* label, ImGuiTreeNodeFlags flags = 0);

}
