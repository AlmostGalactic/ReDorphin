#include "panels/Panels.h"

#include "behaviours/BehaviourLibrary.h"

#include <imgui.h>

#include <algorithm>
#include <cctype>

namespace rd {

namespace {

bool matches(const std::string &text, const char *filter)
{
    if (!filter[0])
        return true;
    auto lower = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::tolower(c)); });
        return s;
    };
    return lower(text).find(lower(filter)) != std::string::npos;
}

void addAtPlayhead(Editor &ed, EventKind kind, const std::string &behaviour)
{
    int c = ed.activeCharacter();
    if (c < 0)
        return;
    ed.addEvent(newEvent(ed, kind, behaviour, c, ed.frame));
}

} // namespace

void drawLibrary(Editor &ed)
{
    if (!ImGui::Begin("Library")) {
        ImGui::End();
        return;
    }
    static char filter[64] = {};
    ImGui::SetNextItemWidth(-1);
    ImGui::InputTextWithHint("##filter", "Search behaviours", filter, sizeof(filter));

    if (ImGui::BeginChild("items")) {
        BehaviourCategory last = BehaviourCategory(-1);
        bool open = false;
        for (const BehaviourInfo &b : behaviourLibrary()) {
            if (b.category != last) {
                last = b.category;
                ImGui::SetNextItemOpen(true, ImGuiCond_Once);
                open = ImGui::CollapsingHeader(categoryName(b.category));
            }
            if (!open || !(matches(b.name, filter) || matches(b.summary, filter)))
                continue;
            ImGui::PushID(b.name.c_str());
            ImGui::Selectable(b.name.c_str(), false, ImGuiSelectableFlags_AllowDoubleClick);
            if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                addAtPlayhead(ed, EventKind::Behaviour, b.name);
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayNormal) && !b.summary.empty())
                ImGui::SetTooltip("%s", b.summary.c_str());
            if (ImGui::BeginDragDropSource()) {
                ImGui::SetDragDropPayload(kDragBehaviour, b.name.c_str(), b.name.size() + 1);
                ImGui::TextUnformatted(b.name.c_str());
                ImGui::EndDragDropSource();
            }
            ImGui::PopID();
        }

        ImGui::SetNextItemOpen(true, ImGuiCond_Once);
        if (ImGui::CollapsingHeader("Events")) {
            const std::pair<EventKind, const char *> kinds[] = {
                {EventKind::Force, "Force"},           {EventKind::ActivePose, "Active pose"},
                {EventKind::Constraint, "Constraint"}, {EventKind::Sever, "Sever"},
                {EventKind::Simulation, "Simulation mode"}, {EventKind::Animation, "Animation"}};
            for (auto [kind, label] : kinds) {
                if (!matches(label, filter))
                    continue;
                ImGui::PushID(int(kind));
                ImGui::Selectable(label, false, ImGuiSelectableFlags_AllowDoubleClick);
                if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                    addAtPlayhead(ed, kind, {});
                if (ImGui::BeginDragDropSource()) {
                    ImGui::SetDragDropPayload(kDragEventKind, &kind, sizeof(kind));
                    ImGui::TextUnformatted(label);
                    ImGui::EndDragDropSource();
                }
                ImGui::PopID();
            }
        }
    }
    ImGui::EndChild();
    ImGui::End();
}

} // namespace rd
