#include "panels/Panels.h"

#include "behaviours/BehaviourLibrary.h"
#include "character/Rig.h"

#include <imgui.h>

#include <cmath>
#include <cstring>

namespace rd {

namespace {

// Hooks a just-drawn widget into undo: live re-simulation while dragging, one undo step when done.
void track(Editor &ed)
{
    if (ImGui::IsItemDeactivatedAfterEdit())
        ed.commit();
    else if (ImGui::IsItemEdited())
        ed.changed();
}

void help(const std::string &text)
{
    if (!text.empty() && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
        ImGui::SetTooltip("%s", text.c_str());
}

bool inputString(const char *label, std::string &s)
{
    char buf[256];
    std::snprintf(buf, sizeof(buf), "%s", s.c_str());
    if (ImGui::InputText(label, buf, sizeof(buf))) {
        s = buf;
        return true;
    }
    return false;
}

void dragVec3(Editor &ed, const char *label, Vec3 &v, float speed, const char *fmt = "%.3f")
{
    float f[3] = {v.GetX(), v.GetY(), v.GetZ()};
    if (ImGui::DragFloat3(label, f, speed, 0, 0, fmt))
        v = Vec3(f[0], f[1], f[2]);
    track(ed);
}

void colourEdit(Editor &ed, const char *label, uint32_t &abgr)
{
    Vec4 c = colourFromAbgr(abgr);
    float f[3] = {c.GetX(), c.GetY(), c.GetZ()};
    if (ImGui::ColorEdit3(label, f, ImGuiColorEditFlags_NoInputs)) {
        auto b = [](float x) { return uint32_t(std::lround(std::clamp(x, 0.0f, 1.0f) * 255.0f)); };
        abgr = 0xff000000u | (b(f[2]) << 16) | (b(f[1]) << 8) | b(f[0]);
    }
    track(ed);
}

void materialCombo(Editor &ed, const char *label, Material &m)
{
    if (ImGui::BeginCombo(label, materialName(m))) {
        for (int i = 0; i < int(Material::Count); ++i) {
            if (ImGui::Selectable(materialName(Material(i)), int(m) == i)) {
                m = Material(i);
                ed.commit();
            }
        }
        ImGui::EndCombo();
    }
}

// Every object an event can point at: whole characters, their mass objects, and props.
bool objectPicker(const Scene &scene, const char *label, ObjectRef &out)
{
    bool picked = false;
    if (ImGui::BeginCombo(label, "Add object...", ImGuiComboFlags_HeightLarge)) {
        for (int c = 0; c < int(scene.characters.size()); ++c) {
            ImGui::PushID(c);
            if (ImGui::TreeNodeEx(scene.characters[c].name.c_str(), ImGuiTreeNodeFlags_SpanAvailWidth)) {
                if (ImGui::Selectable("Whole character")) {
                    out = ObjectRef{ObjectRef::Kind::Character, c, -1};
                    picked = true;
                }
                for (int p = 0; p < kNumParts; ++p) {
                    if (ImGui::Selectable(partName(Part(p)))) {
                        out = ObjectRef{ObjectRef::Kind::Character, c, p};
                        picked = true;
                    }
                }
                ImGui::TreePop();
            }
            ImGui::PopID();
        }
        for (int i = 0; i < int(scene.props.size()); ++i) {
            ImGui::PushID(1000 + i);
            if (ImGui::Selectable(scene.props[i].name.c_str())) {
                out = ObjectRef{ObjectRef::Kind::Prop, i, -1};
                picked = true;
            }
            ImGui::PopID();
        }
        ImGui::EndCombo();
    }
    return picked;
}

void objectList(Editor &ed, const char *label, ObjectList &list, const std::string &tip)
{
    ImGui::PushID(label);
    ImGui::TextUnformatted(label);
    help(tip);
    int remove = -1;
    for (int i = 0; i < int(list.size()); ++i) {
        ImGui::PushID(i);
        if (ImGui::SmallButton("x"))
            remove = i;
        ImGui::SameLine();
        ImGui::TextUnformatted(ed.scene.objectName(list[i]).c_str());
        ImGui::PopID();
    }
    if (list.empty())
        ImGui::TextDisabled("  (none)");
    ObjectRef add;
    ImGui::SetNextItemWidth(-1);
    if (objectPicker(ed.scene, "##add", add)) {
        if (std::find(list.begin(), list.end(), add) == list.end())
            list.push_back(add);
        ed.commit();
    }
    if (remove >= 0) {
        list.erase(list.begin() + remove);
        ed.commit();
    }
    ImGui::PopID();
}

void paramWidget(Editor &ed, const ParamDef &def, ParamValues &values)
{
    const char *name = def.name.c_str();
    if (def.type == ParamType::Objects) {
        objectList(ed, name, values.objects[def.name], def.help);
        return;
    }
    float &v = values.numbers.try_emplace(def.name, def.def).first->second;
    switch (def.type) {
    case ParamType::Float:
        ImGui::SliderFloat(name, &v, def.min, def.max, std::fabs(def.max - def.min) > 50 ? "%.1f" : "%.3f");
        track(ed);
        break;
    case ParamType::Int: {
        int i = int(std::lround(v));
        if (ImGui::SliderInt(name, &i, int(def.min), int(def.max)))
            v = float(i);
        track(ed);
        break;
    }
    case ParamType::Bool: {
        bool b = v > 0.5f;
        if (ImGui::Checkbox(name, &b)) {
            v = b ? 1.0f : 0.0f;
            ed.commit();
        }
        break;
    }
    case ParamType::Choice: {
        int i = int(std::lround(v));
        const char *preview = i >= 0 && i < int(def.choices.size()) ? def.choices[i].c_str() : "";
        if (ImGui::BeginCombo(name, preview)) {
            for (int k = 0; k < int(def.choices.size()); ++k) {
                if (ImGui::Selectable(def.choices[k].c_str(), k == i)) {
                    v = float(k);
                    ed.commit();
                }
            }
            ImGui::EndCombo();
        }
        break;
    }
    case ParamType::Objects:
        break;
    }
    help(def.help);
}

void eventProperties(Editor &ed, int index)
{
    EventDef &e = ed.scene.events[index];
    const BehaviourInfo *info = e.kind == EventKind::Behaviour ? findBehaviour(e.behaviour) : nullptr;
    ImGui::SeparatorText(info ? info->name.c_str() : eventKindName(e.kind));
    if (info && !info->summary.empty())
        ImGui::TextWrapped("%s", info->summary.c_str());
    ImGui::Separator();

    inputString("Name", e.name);
    track(ed);
    if (ImGui::Checkbox("Enabled", &e.enabled))
        ed.commit();
    if (ImGui::BeginCombo("Character", ed.scene.characters.empty()
                                           ? "-"
                                           : ed.scene.characters[std::clamp(e.character, 0,
                                                                            int(ed.scene.characters.size()) - 1)]
                                                 .name.c_str())) {
        for (int c = 0; c < int(ed.scene.characters.size()); ++c) {
            if (ImGui::Selectable(ed.scene.characters[c].name.c_str(), c == e.character)) {
                e.character = c;
                ed.commit();
            }
        }
        ImGui::EndCombo();
    }
    if (isSingleFrame(e.kind)) {
        if (ImGui::DragInt("Frame", &e.start, 0.25f, 0, ed.scene.frames))
            e.end = e.start;
        track(ed);
    } else {
        int range[2] = {e.start, e.end};
        if (ImGui::DragInt2("Frames", range, 0.25f, 0, ed.scene.frames)) {
            e.start = std::max(range[0], 0);
            e.end = std::max(range[1], e.start);
        }
        track(ed);
    }
    int trackNo = e.track + 1;
    if (ImGui::SliderInt("Track", &trackNo, 1, 12))
        e.track = trackNo - 1;
    track(ed);

    if (e.kind == EventKind::Animation) {
        ImGui::SeparatorText("Clip");
        inputString("File", e.clip);
        track(ed);
        help("A BVH file. Its skeleton is matched to the character by joint names.");
    }

    ImGui::SeparatorText("Parameters");
    const std::vector<ParamDef> &defs = info ? info->params : eventSchema(e.kind);
    for (const ParamDef &d : defs)
        paramWidget(ed, d, e.params);

    if (e.kind != EventKind::Simulation && e.kind != EventKind::Animation) {
        ImGui::SeparatorText("Targets");
        const char *tip = e.kind == EventKind::Behaviour
                              ? "Limit the behaviour to these parts. Empty means the whole character."
                              : "Mass objects this event acts on.";
        objectList(ed, "Objects", e.targets, tip);
    }

    if (e.kind == EventKind::ActivePose) {
        ImGui::SeparatorText("Pose");
        ImGui::TextDisabled(e.pose ? "Pose stored in the event." : "Uses the pose at the event's first frame.");
        if (ImGui::Button("Capture pose at playhead")) {
            if (const FrameState *f = ed.frameState(ed.frame); f && e.character < int(f->characters.size())) {
                WorldPose w;
                for (int p = 0; p < kNumParts; ++p) {
                    w.pos[p] = f->characters[e.character][p].pos;
                    w.rot[p] = f->characters[e.character][p].rot;
                }
                e.pose = localPose(*characterDefFor(ed.scene.characters[e.character].rig), w);
                ed.commit();
            }
        }
        if (e.pose) {
            ImGui::SameLine();
            if (ImGui::Button("Clear")) {
                e.pose.reset();
                ed.commit();
            }
        }
    }
}

void characterProperties(Editor &ed, int index)
{
    CharacterInstance &c = ed.scene.characters[index];
    inputString("Name", c.name);
    track(ed);
    colourEdit(ed, "Colour", c.colour);
    colourEdit(ed, "Trim colour", c.trimColour);
    dragVec3(ed, "Position", c.position, 0.01f);
    float yawDeg = c.yaw / kDeg;
    if (ImGui::SliderFloat("Facing", &yawDeg, -180.0f, 180.0f, "%.0f deg"))
        c.yaw = yawDeg * kDeg;
    track(ed);
    dragVec3(ed, "Initial velocity", c.velocity, 0.02f);
    ImGui::SliderFloat("Muscle tone", &c.muscleTone, 0.0f, 0.6f, "%.2f");
    track(ed);
    help("How firmly joints hold the standing pose when no behaviour is driving them.");
    ImGui::SliderFloat("Muscle damping", &c.muscleDamping, 0.0f, 1.0f, "%.2f");
    track(ed);
    help("How quickly limbs settle. Low lets them swing past and back; high stops them dead.");
    ImGui::SliderFloat("Startle", &c.startle, 0.0f, 1.0f, "%.2f");
    track(ed);
    help("How hard a sudden jolt makes the character flinch. It fades when jolted again and again.");
    materialCombo(ed, "Material", c.material);

    ImGui::SeparatorText("Body");
    if (c.rig.empty())
        ImGui::TextUnformatted("Standard character");
    else
        ImGui::TextUnformatted(characterDefFor(c.rig)->name.c_str());
    help(c.rig);
    if (ImGui::Button("Choose...")) {
        ed.rigCharacter = index;
        ed.rigRequest = Editor::RigRequest::Choose;
    }
    ImGui::SameLine();
    if (ImGui::Button("New...")) {
        ed.rigCharacter = index;
        ed.rigRequest = Editor::RigRequest::New;
    }
    if (!c.rig.empty()) {
        ImGui::SameLine();
        if (ImGui::Button("Edit...")) {
            ed.rigCharacter = index;
            ed.rigRequest = Editor::RigRequest::Edit;
        }
        ImGui::SameLine();
        if (ImGui::Button("Standard")) {
            c.rig.clear();
            ed.commit();
        }
    }
    ImGui::SeparatorText("Starting pose");
    if (ImGui::Button("Capture at playhead")) {
        if (const FrameState *f = ed.frameState(ed.frame); f && index < int(f->characters.size())) {
            WorldPose w;
            for (int p = 0; p < kNumParts; ++p) {
                w.pos[p] = f->characters[index][p].pos;
                w.rot[p] = f->characters[index][p].rot;
            }
            Pose pose = localPose(*characterDefFor(c.rig), w);
            Quat unyaw = Quat::sRotation(Vec3::sAxisY(), -c.yaw);
            pose.local[idx(Part::Pelvis)] = unyaw * pose.local[idx(Part::Pelvis)];
            c.pose = pose;
            ed.commit();
        }
    }
    help("Use the character's pose at the current frame as its starting pose.");
    ImGui::SameLine();
    if (ImGui::Button("Reset to standing")) {
        c.pose = relaxedStandingPose();
        ed.commit();
    }
}

void propProperties(Editor &ed, int index)
{
    PropInstance &p = ed.scene.props[index];
    inputString("Name", p.name);
    track(ed);
    colourEdit(ed, "Colour", p.colour);
    const char *shapes[] = {"Capsule", "Box", "Sphere"};
    int shape = int(p.shape);
    if (ImGui::Combo("Shape", &shape, shapes, IM_ARRAYSIZE(shapes))) {
        p.shape = ShapeType(shape);
        ed.commit();
    }
    if (p.shape == ShapeType::Box) {
        dragVec3(ed, "Half size", p.size, 0.005f);
    } else {
        float r = p.size.GetX();
        if (ImGui::DragFloat("Radius", &r, 0.002f, 0.01f, 5.0f))
            p.size.SetX(std::max(r, 0.01f));
        track(ed);
        if (p.shape == ShapeType::Capsule) {
            float h = p.size.GetY();
            if (ImGui::DragFloat("Half length", &h, 0.005f, 0.0f, 20.0f))
                p.size.SetY(std::max(h, 0.0f));
            track(ed);
        }
    }
    dragVec3(ed, "Position", p.position, 0.01f);
    Vec3 euler = p.rotation.GetEulerAngles() / kDeg;
    float e[3] = {euler.GetX(), euler.GetY(), euler.GetZ()};
    if (ImGui::DragFloat3("Rotation", e, 0.5f, -180.0f, 180.0f, "%.1f"))
        p.rotation = Quat::sEulerAngles(Vec3(e[0], e[1], e[2]) * kDeg).Normalized();
    track(ed);
    if (ImGui::Checkbox("Dynamic", &p.dynamic))
        ed.commit();
    help("Dynamic props are moved by the simulation; static ones stay where they are.");
    if (p.dynamic) {
        ImGui::DragFloat("Mass", &p.mass, 0.1f, 0.01f, 1000.0f, "%.2f kg");
        track(ed);
        dragVec3(ed, "Initial velocity", p.velocity, 0.02f);
    }
    materialCombo(ed, "Material", p.material);
}

void sceneProperties(Editor &ed)
{
    SceneSettings &s = ed.scene.settings;
    ImGui::SeparatorText("Scene");
    ImGui::Separator();
    const int rates[] = {24, 25, 30, 50, 60, 120};
    if (ImGui::BeginCombo("Frame rate", std::to_string(s.frameRate).c_str())) {
        for (int r : rates) {
            if (ImGui::Selectable(std::to_string(r).c_str(), r == s.frameRate)) {
                s.frameRate = r;
                s.simulationRate = std::max(s.simulationRate / r, 1) * r;
                ed.commit();
            }
        }
        ImGui::EndCombo();
    }
    int sub = std::max(1, s.simulationRate / s.frameRate);
    if (ImGui::SliderInt("Physics steps per frame", &sub, 1, 8))
        s.simulationRate = sub * s.frameRate;
    track(ed);
    help("More steps make stiff, fast motion more stable at the cost of speed.");
    ImGui::SliderInt("Solver iterations", &s.solverIterations, 4, 64);
    track(ed);
    dragVec3(ed, "Gravity", s.gravity, 0.05f, "%.2f");
    ImGui::SliderFloat("Muscle strength", &s.strengthScale, 0.1f, 3.0f, "%.2fx");
    track(ed);
    help("Scales every behaviour's strength. Below 1 the characters are weaker, above 1 stronger.");
    if (ImGui::Checkbox("Ground plane", &s.groundPlane))
        ed.commit();
    materialCombo(ed, "Ground material", s.groundMaterial);
    ImGui::SeparatorText("Notes");
    std::string notes = ed.scene.notes;
    char buf[2048];
    std::snprintf(buf, sizeof(buf), "%s", notes.c_str());
    if (ImGui::InputTextMultiline("##notes", buf, sizeof(buf), ImVec2(-1, ImGui::GetFontSize() * 6)))
        ed.scene.notes = buf;
    track(ed);
}

} // namespace

void drawProperties(Editor &ed)
{
    if (!ImGui::Begin("Properties")) {
        ImGui::End();
        return;
    }
    ImGui::PushItemWidth(-ImGui::GetFontSize() * 9.0f);
    const Selection &s = ed.selection;
    if (s.kind == Selection::Kind::Event && s.index >= 0 && s.index < int(ed.scene.events.size()))
        eventProperties(ed, s.index);
    else if (s.kind == Selection::Kind::Character && s.index >= 0 && s.index < int(ed.scene.characters.size()))
        characterProperties(ed, s.index);
    else if (s.kind == Selection::Kind::Prop && s.index >= 0 && s.index < int(ed.scene.props.size()))
        propProperties(ed, s.index);
    else
        sceneProperties(ed);
    ImGui::PopItemWidth();
    ImGui::End();
}

} // namespace rd
