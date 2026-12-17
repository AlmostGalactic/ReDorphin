#include "Theme.h"

namespace rd::theme {

void apply(float scale)
{
    ImGuiStyle &s = ImGui::GetStyle();
    s = ImGuiStyle();
    s.WindowRounding = 0;
    s.ChildRounding = 0;
    s.FrameRounding = 0;
    s.PopupRounding = 0;
    s.GrabRounding = 0;
    s.TabRounding = 0;
    s.ScrollbarRounding = 0;
    s.WindowBorderSize = 1;
    s.ChildBorderSize = 1;
    s.FrameBorderSize = 1;
    s.PopupBorderSize = 1;
    s.TabBorderSize = 1;
    s.WindowPadding = ImVec2(6, 6);
    s.FramePadding = ImVec2(5, 3);
    s.ItemSpacing = ImVec2(6, 4);
    s.ItemInnerSpacing = ImVec2(4, 4);
    s.IndentSpacing = 16;
    s.ScrollbarSize = 16;
    s.GrabMinSize = 10;
    s.DockingSeparatorSize = 4;
    s.WindowMenuButtonPosition = ImGuiDir_None;
    s.SeparatorTextBorderSize = 1;

    const ImVec4 face(0.886f, 0.886f, 0.886f, 1);
    const ImVec4 light(0.95f, 0.95f, 0.95f, 1);
    const ImVec4 white(1, 1, 1, 1);
    const ImVec4 shadow(0.63f, 0.63f, 0.63f, 1);
    const ImVec4 dark(0.41f, 0.41f, 0.41f, 1);
    const ImVec4 select(0.19f, 0.42f, 0.77f, 1);
    const ImVec4 selectLight(0.80f, 0.86f, 0.95f, 1);
    const ImVec4 hover(0.90f, 0.93f, 0.98f, 1);

    ImVec4 *c = s.Colors;
    c[ImGuiCol_Text] = ImVec4(0, 0, 0, 1);
    c[ImGuiCol_TextDisabled] = ImVec4(0.45f, 0.45f, 0.45f, 1);
    c[ImGuiCol_WindowBg] = face;
    c[ImGuiCol_ChildBg] = ImVec4(0, 0, 0, 0);
    c[ImGuiCol_PopupBg] = light;
    c[ImGuiCol_Border] = shadow;
    c[ImGuiCol_BorderShadow] = ImVec4(0, 0, 0, 0);
    c[ImGuiCol_FrameBg] = white;
    c[ImGuiCol_FrameBgHovered] = white;
    c[ImGuiCol_FrameBgActive] = white;
    c[ImGuiCol_TitleBg] = face;
    c[ImGuiCol_TitleBgActive] = face;
    c[ImGuiCol_TitleBgCollapsed] = face;
    c[ImGuiCol_MenuBarBg] = light;
    c[ImGuiCol_ScrollbarBg] = ImVec4(0.94f, 0.94f, 0.94f, 1);
    c[ImGuiCol_ScrollbarGrab] = ImVec4(0.80f, 0.80f, 0.80f, 1);
    c[ImGuiCol_ScrollbarGrabHovered] = ImVec4(0.70f, 0.70f, 0.70f, 1);
    c[ImGuiCol_ScrollbarGrabActive] = ImVec4(0.60f, 0.60f, 0.60f, 1);
    c[ImGuiCol_CheckMark] = ImVec4(0, 0, 0, 1);
    c[ImGuiCol_SliderGrab] = ImVec4(0.78f, 0.78f, 0.78f, 1);
    c[ImGuiCol_SliderGrabActive] = ImVec4(0.65f, 0.65f, 0.65f, 1);
    c[ImGuiCol_Button] = ImVec4(0.93f, 0.93f, 0.93f, 1);
    c[ImGuiCol_ButtonHovered] = hover;
    c[ImGuiCol_ButtonActive] = selectLight;
    c[ImGuiCol_Header] = selectLight;
    c[ImGuiCol_HeaderHovered] = hover;
    c[ImGuiCol_HeaderActive] = selectLight;
    c[ImGuiCol_Separator] = shadow;
    c[ImGuiCol_SeparatorHovered] = dark;
    c[ImGuiCol_SeparatorActive] = select;
    c[ImGuiCol_ResizeGrip] = ImVec4(0, 0, 0, 0);
    c[ImGuiCol_ResizeGripHovered] = shadow;
    c[ImGuiCol_ResizeGripActive] = dark;
    c[ImGuiCol_InputTextCursor] = ImVec4(0, 0, 0, 1);
    c[ImGuiCol_Tab] = ImVec4(0.84f, 0.84f, 0.84f, 1);
    c[ImGuiCol_TabHovered] = light;
    c[ImGuiCol_TabSelected] = face;
    c[ImGuiCol_TabSelectedOverline] = ImVec4(0, 0, 0, 0);
    c[ImGuiCol_TabDimmed] = ImVec4(0.84f, 0.84f, 0.84f, 1);
    c[ImGuiCol_TabDimmedSelected] = face;
    c[ImGuiCol_TabDimmedSelectedOverline] = ImVec4(0, 0, 0, 0);
    c[ImGuiCol_DockingPreview] = ImVec4(select.x, select.y, select.z, 0.4f);
    c[ImGuiCol_DockingEmptyBg] = face;
    c[ImGuiCol_PlotHistogram] = select;
    c[ImGuiCol_TableHeaderBg] = face;
    c[ImGuiCol_TableBorderStrong] = shadow;
    c[ImGuiCol_TableBorderLight] = ImVec4(0.8f, 0.8f, 0.8f, 1);
    c[ImGuiCol_TableRowBg] = white;
    c[ImGuiCol_TableRowBgAlt] = ImVec4(0.96f, 0.96f, 0.96f, 1);
    c[ImGuiCol_TextSelectedBg] = ImVec4(select.x, select.y, select.z, 0.35f);
    c[ImGuiCol_DragDropTarget] = select;
    c[ImGuiCol_NavCursor] = select;
    c[ImGuiCol_ModalWindowDimBg] = ImVec4(0, 0, 0, 0.2f);

    s.ScaleAllSizes(scale);
}

} // namespace rd::theme
