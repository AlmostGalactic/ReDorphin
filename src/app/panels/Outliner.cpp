#include "panels/Panels.h"

#include <imgui.h>

namespace rd {

void drawOutliner(Editor &ed)
{
    if (!ImGui::Begin("Scene")) {
        ImGui::End();
        return;
    }
    Scene &scene = ed.scene;
    if (ImGui::Selectable("Scene settings", ed.selection.kind == Selection::Kind::None))
        ed.selection = {};

    ImGui::SeparatorText("Characters");
    for (int c = 0; c < int(scene.characters.size()); ++c) {
        ImGui::PushID(c);
        int events = 0;
        for (const EventDef &e : scene.events)
            events += e.character == c;
        char label[160];
        std::snprintf(label, sizeof(label), "%s", scene.characters[c].name.c_str());
        if (ImGui::Selectable(label, ed.selection.is(Selection::Kind::Character, c)))
            ed.selection = {Selection::Kind::Character, c};
        ImGui::SameLine(ImGui::GetContentRegionAvail().x - ImGui::GetFontSize() * 4.0f);
        ImGui::TextDisabled("%d events", events);
        ImGui::PopID();
    }
    if (ImGui::Button("Add character"))
        ed.addCharacter();

    ImGui::SeparatorText("Props");
    for (int i = 0; i < int(scene.props.size()); ++i) {
        ImGui::PushID(1000 + i);
        if (ImGui::Selectable(scene.props[i].name.c_str(), ed.selection.is(Selection::Kind::Prop, i)))
            ed.selection = {Selection::Kind::Prop, i};
        ImGui::PopID();
    }
    if (ImGui::Button("Add box"))
        ed.addProp(ShapeType::Box);
    ImGui::SameLine();
    if (ImGui::Button("Add ball"))
        ed.addProp(ShapeType::Sphere);
    ImGui::SameLine();
    if (ImGui::Button("Add pole"))
        ed.addProp(ShapeType::Capsule);
    ImGui::End();
}

} // namespace rd
