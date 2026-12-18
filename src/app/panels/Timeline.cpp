#include "panels/Panels.h"

#include "Theme.h"
#include "behaviours/BehaviourLibrary.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>

namespace rd {

namespace {

constexpr float kHeaderWidth = 150.0f;
constexpr float kRulerHeight = 22.0f;
constexpr float kCharacterRow = 24.0f;
constexpr float kTrackRow = 22.0f;

ImU32 kindColour(EventKind k)
{
    switch (k) {
    case EventKind::Behaviour:
        return theme::kBehaviour;
    case EventKind::Force:
        return theme::kForce;
    case EventKind::ActivePose:
        return theme::kPose;
    case EventKind::Constraint:
        return theme::kConstraint;
    case EventKind::Sever:
        return theme::kSever;
    default:
        return theme::kSimulation;
    }
}

ImU32 scale(ImU32 c, float k)
{
    auto ch = [&](int shift) { return ImU32(std::clamp(float((c >> shift) & 0xff) * k, 0.0f, 255.0f)) << shift; };
    return ch(IM_COL32_R_SHIFT) | ch(IM_COL32_G_SHIFT) | ch(IM_COL32_B_SHIFT) | (c & IM_COL32_A_MASK);
}

int trackCount(const Scene &scene, int character)
{
    int n = 0;
    for (const EventDef &e : scene.events)
        if (e.character == character)
            n = std::max(n, e.track + 1);
    return std::max(n + 1, 2);
}

void addEventMenu(Editor &ed, int character, int frame, int track)
{
    if (ImGui::BeginMenu("Behaviour")) {
        BehaviourCategory last = BehaviourCategory(-1);
        bool open = false;
        for (const BehaviourInfo &b : behaviourLibrary()) {
            if (b.category != last) {
                if (open)
                    ImGui::EndMenu();
                last = b.category;
                open = ImGui::BeginMenu(categoryName(b.category));
            }
            if (open && ImGui::MenuItem(b.name.c_str()))
                ed.addEvent(newEvent(ed, EventKind::Behaviour, b.name, character, frame, track));
        }
        if (open)
            ImGui::EndMenu();
        ImGui::EndMenu();
    }
    const std::pair<EventKind, const char *> others[] = {{EventKind::Force, "Force"},
                                                         {EventKind::ActivePose, "Active pose"},
                                                         {EventKind::Constraint, "Constraint"},
                                                         {EventKind::Sever, "Sever"},
                                                         {EventKind::Simulation, "Simulation mode"},
                                                         {EventKind::Animation, "Animation"}};
    for (auto [kind, label] : others)
        if (ImGui::MenuItem(label))
            ed.addEvent(newEvent(ed, kind, {}, character, frame, track));
}

} // namespace

EventDef newEvent(const Editor &ed, EventKind kind, const std::string &behaviour, int character, int frame,
                  int track)
{
    EventDef e = makeEvent(kind, character, std::max(frame, 0), behaviour);
    e.start = std::max(frame, 0);
    e.end = isSingleFrame(kind) ? e.start : std::min(e.start + 119, std::max(ed.scene.frames - 1, e.start));
    if (track >= 0) {
        e.track = track;
        return e;
    }
    for (int t = 0;; ++t) {
        bool clash = false;
        for (const EventDef &o : ed.scene.events)
            if (o.character == character && o.track == t && o.start <= e.end && e.start <= o.end)
                clash = true;
        if (!clash) {
            e.track = t;
            return e;
        }
    }
}

void TimelinePanel::draw(Editor &ed)
{
    if (!ImGui::Begin("Timeline")) {
        ImGui::End();
        return;
    }
    Scene &scene = ed.scene;
    ImGuiIO &io = ImGui::GetIO();

    if (ImGui::Button("|<"))
        ed.frame = 0;
    ImGui::SameLine();
    if (ImGui::Button("<"))
        ed.frame = std::max(0, ed.frame - 1);
    ImGui::SameLine();
    if (ImGui::Button(ed.playing ? "Pause" : "Play", ImVec2(ImGui::GetFontSize() * 4.0f, 0)))
        ed.playing = !ed.playing;
    ImGui::SameLine();
    if (ImGui::Button(">"))
        ed.frame = std::min(scene.frames, ed.frame + 1);
    ImGui::SameLine();
    if (ImGui::Button(">|"))
        ed.frame = scene.frames;
    ImGui::SameLine();
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 5.0f);
    ImGui::DragInt("##frame", &ed.frame, 0.5f, 0, scene.frames, "Frame %d");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6.0f);
    int length = scene.frames;
    if (ImGui::DragInt("##length", &length, 1.0f, 10, 60 * 60 * 10, "Length %d"))
        scene.frames = std::max(length, 10), ed.changed();
    if (ImGui::IsItemDeactivatedAfterEdit())
        ed.commit();
    ImGui::SameLine();
    ImGui::Checkbox("Loop", &ed.loop);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 5.0f);
    const float speeds[] = {0.1f, 0.25f, 0.5f, 1.0f, 2.0f};
    const char *speedNames[] = {"0.1x", "0.25x", "0.5x", "1x", "2x"};
    int speedIndex = int(std::find(std::begin(speeds), std::end(speeds), ed.playbackSpeed) - std::begin(speeds));
    if (ImGui::Combo("##speed", &speedIndex, speedNames, IM_ARRAYSIZE(speedNames)))
        ed.playbackSpeed = speeds[speedIndex];
    ImGui::SameLine();
    int simulated = ed.simulatedFrames() - 1;
    float secs = float(scene.frames) / float(scene.settings.frameRate);
    if (simulated < scene.frames)
        ImGui::TextDisabled("Simulating %d / %d", simulated, scene.frames);
    else
        ImGui::TextDisabled("%.2f s  |  %.0fx real time", secs,
                            ed.sim().lastStepMs() > 0 ? 1000.0 / scene.settings.frameRate / ed.sim().lastStepMs()
                                                      : 0.0);

    ImVec2 origin = ImGui::GetCursorScreenPos();
    ImVec2 avail = ImGui::GetContentRegionAvail();
    if (avail.x < 50 || avail.y < 30) {
        ImGui::End();
        return;
    }
    float sc = ImGui::GetFontSize() / 13.0f;
    float headerW = kHeaderWidth * sc, rulerH = kRulerHeight * sc, charH = kCharacterRow * sc, trackH = kTrackRow * sc;
    float x0 = origin.x + headerW;
    float width = avail.x - headerW;

    ImGui::InvisibleButton("##timeline", avail,
                           ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
    bool hovered = ImGui::IsItemHovered();
    bool active = ImGui::IsItemActive();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(origin, ImVec2(origin.x + avail.x, origin.y + avail.y), true);

    if (hovered && io.KeyCtrl && io.MouseWheel != 0) {
        float mouseFrame = mScrollFrames + (io.MousePos.x - x0) / mPxPerFrame;
        mPxPerFrame = std::clamp(mPxPerFrame * std::pow(1.2f, io.MouseWheel), 0.3f, 40.0f);
        mScrollFrames = mouseFrame - (io.MousePos.x - x0) / mPxPerFrame;
    } else if (hovered && (io.MouseWheelH != 0 || (io.KeyShift && io.MouseWheel != 0))) {
        float w = io.MouseWheelH != 0 ? io.MouseWheelH : io.MouseWheel;
        mScrollFrames -= w * 40.0f / mPxPerFrame;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Z, false) && hovered && !io.KeyCtrl) {
        mPxPerFrame = std::max(0.3f, (width - 20) / float(scene.frames + 1));
        mScrollFrames = 0;
    }
    float maxScroll = std::max(0.0f, float(scene.frames + 20) - width / mPxPerFrame);
    mScrollFrames = std::clamp(mScrollFrames, 0.0f, maxScroll);

    auto frameToX = [&](float f) { return x0 + (f - mScrollFrames) * mPxPerFrame; };
    auto xToFrame = [&](float x) { return int(std::floor(mScrollFrames + (x - x0) / mPxPerFrame + 0.5f)); };

    dl->AddRectFilled(origin, ImVec2(origin.x + avail.x, origin.y + avail.y), theme::kTrackBg);
    float endX = frameToX(float(scene.frames));
    dl->AddRectFilled(ImVec2(std::max(endX, x0), origin.y), ImVec2(origin.x + avail.x, origin.y + avail.y),
                      theme::kTrackOutside);

    // Ruler.
    dl->AddRectFilled(origin, ImVec2(origin.x + avail.x, origin.y + rulerH), theme::kRulerBg);
    dl->AddLine(ImVec2(origin.x, origin.y + rulerH), ImVec2(origin.x + avail.x, origin.y + rulerH), theme::kBorder);
    int step = 1;
    for (int s : {1, 2, 5, 10, 20, 30, 60, 120, 300, 600})
        if (s * mPxPerFrame >= 60.0f * sc) {
            step = s;
            break;
        }
    int first = std::max(0, int(mScrollFrames) / step * step);
    for (int f = first; frameToX(float(f)) < origin.x + avail.x; f += step) {
        float x = frameToX(float(f));
        if (x < x0)
            continue;
        dl->AddLine(ImVec2(x, origin.y + rulerH * 0.55f), ImVec2(x, origin.y + rulerH), theme::kRulerTick);
        dl->AddLine(ImVec2(x, origin.y + rulerH), ImVec2(x, origin.y + avail.y), theme::kGridLine);
        char label[16];
        std::snprintf(label, sizeof(label), "%d", f);
        dl->AddText(ImVec2(x + 3, origin.y + 2), theme::kRulerText, label);
    }
    float simX = frameToX(float(std::min(simulated, scene.frames)));
    dl->AddRectFilled(ImVec2(x0, origin.y + rulerH - 3 * sc), ImVec2(std::max(x0, simX), origin.y + rulerH),
                      theme::kCached);

    // Rows: one header per character followed by its tracks.
    struct Row {
        int character;
        int track; // -1 for the character header
        float y;
    };
    std::vector<Row> rows;
    float y = origin.y + rulerH;
    for (int c = 0; c < int(scene.characters.size()); ++c) {
        rows.push_back({c, -1, y});
        y += charH;
        for (int t = 0; t < trackCount(scene, c); ++t) {
            rows.push_back({c, t, y});
            y += trackH;
        }
    }
    auto rowAt = [&](float my) -> const Row * {
        for (const Row &r : rows)
            if (my >= r.y && my < r.y + (r.track < 0 ? charH : trackH))
                return &r;
        return nullptr;
    };
    auto rowY = [&](int character, int track) {
        for (const Row &r : rows)
            if (r.character == character && r.track == track)
                return r.y;
        return -1.0f;
    };

    for (const Row &r : rows) {
        bool header = r.track < 0;
        float h = header ? charH : trackH;
        ImU32 bg = header ? theme::kCharacterBg : ((r.track & 1) ? theme::kTrackAlt : 0);
        if (bg)
            dl->AddRectFilled(ImVec2(origin.x, r.y), ImVec2(std::min(endX, origin.x + avail.x), r.y + h), bg);
        dl->AddRectFilled(ImVec2(origin.x, r.y), ImVec2(x0, r.y + h),
                          header ? theme::kCharacterBg : theme::kHeaderBg);
        if (header) {
            bool sel = ed.selection.is(Selection::Kind::Character, r.character);
            dl->AddText(ImVec2(origin.x + 8, r.y + (h - ImGui::GetFontSize()) * 0.5f),
                        sel ? theme::kSelection : theme::kText,
                        scene.characters[r.character].name.c_str());
        } else {
            char label[24];
            std::snprintf(label, sizeof(label), "Track %d", r.track + 1);
            dl->AddText(ImVec2(origin.x + 22, r.y + (h - ImGui::GetFontSize()) * 0.5f), theme::kTextDim,
                        label);
        }
        dl->AddLine(ImVec2(origin.x, r.y + h), ImVec2(origin.x + avail.x, r.y + h), theme::kRowLine);
    }

    // Events.
    const float edge = 5.0f * sc;
    int hoveredEvent = -1;
    Drag hoveredPart = Drag::None;
    for (int i = 0; i < int(scene.events.size()); ++i) {
        const EventDef &e = scene.events[i];
        float ry = rowY(e.character, e.track);
        if (ry < 0)
            continue;
        bool single = isSingleFrame(e.kind);
        float xa = frameToX(float(e.start)), xb = frameToX(float(e.end + 1));
        if (single)
            xb = xa + std::max(mPxPerFrame, 10.0f * sc);
        ImVec2 a(std::max(xa, x0), ry + 2), b(xb, ry + trackH - 2);
        if (b.x < x0)
            continue;
        bool sel = ed.selection.is(Selection::Kind::Event, i);
        ImU32 col = kindColour(e.kind);
        if (!e.enabled)
            col = IM_COL32(200, 200, 200, 255);
        dl->AddRectFilled(a, b, sel ? scale(col, 0.8f) : col);
        dl->AddRect(a, b, sel ? IM_COL32(0, 0, 0, 255) : scale(col, 0.6f), 0.0f, 0, sel ? 2.0f : 1.0f);
        std::string label = e.kind == EventKind::Behaviour ? e.behaviour : e.name;
        if (e.name != label && !e.name.empty())
            label = e.name;
        dl->PushClipRect(a, ImVec2(b.x - 2, b.y), true);
        dl->AddText(ImVec2(a.x + 5, a.y + (trackH - 4 - ImGui::GetFontSize()) * 0.5f), theme::kText,
                    label.c_str());
        dl->PopClipRect();

        ImVec2 m = io.MousePos;
        if (hovered && m.x >= a.x && m.x <= b.x && m.y >= a.y && m.y <= b.y) {
            hoveredEvent = i;
            if (!single && m.x - xa < edge)
                hoveredPart = Drag::ResizeStart;
            else if (!single && xb - m.x < edge)
                hoveredPart = Drag::ResizeEnd;
            else
                hoveredPart = Drag::Move;
        }
    }

    if (hoveredEvent >= 0 && mDrag == Drag::None) {
        if (hoveredPart != Drag::Move)
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        const EventDef &e = scene.events[hoveredEvent];
        ImGui::SetTooltip("%s\nframes %d - %d", e.kind == EventKind::Behaviour ? e.behaviour.c_str() : e.name.c_str(),
                          e.start, e.end);
    }

    // Mouse interaction.
    if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        if (hoveredEvent >= 0) {
            ed.selection = {Selection::Kind::Event, hoveredEvent};
            mDrag = hoveredPart;
            mDragEvent = hoveredEvent;
            mDragFrameOffset = xToFrame(io.MousePos.x) - scene.events[hoveredEvent].start;
        } else if (io.MousePos.x < x0) {
            if (const Row *r = rowAt(io.MousePos.y))
                ed.selection = {Selection::Kind::Character, r->character};
        } else {
            mDrag = Drag::Scrub;
        }
    }
    if (mDrag != Drag::None && active && ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        int f = xToFrame(io.MousePos.x);
        if (mDrag == Drag::Scrub) {
            ed.frame = std::clamp(f, 0, scene.frames);
            ed.playing = false;
        } else if (mDragEvent >= 0 && mDragEvent < int(scene.events.size())) {
            EventDef &e = scene.events[mDragEvent];
            int before[3] = {e.start, e.end, e.track};
            if (mDrag == Drag::Move) {
                int len = e.end - e.start;
                e.start = std::clamp(f - mDragFrameOffset, 0, std::max(scene.frames - 1, 0));
                e.end = e.start + len;
                if (const Row *r = rowAt(io.MousePos.y); r && r->track >= 0 && r->character == e.character)
                    e.track = r->track;
            } else if (mDrag == Drag::ResizeStart) {
                e.start = std::clamp(f, 0, e.end);
            } else if (mDrag == Drag::ResizeEnd) {
                e.end = std::max(f - 1, e.start);
            }
            if (before[0] != e.start || before[1] != e.end || before[2] != e.track)
                ed.changed();
        }
    }
    if (mDrag != Drag::None && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        if (mDrag != Drag::Scrub)
            ed.commit();
        mDrag = Drag::None;
        mDragEvent = -1;
    }

    if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
        if (hoveredEvent >= 0) {
            ed.selection = {Selection::Kind::Event, hoveredEvent};
            ImGui::OpenPopup("event_menu");
        } else if (const Row *r = rowAt(io.MousePos.y)) {
            mContextCharacter = r->character;
            mContextTrack = std::max(r->track, 0);
            mContextFrame = std::clamp(xToFrame(io.MousePos.x), 0, scene.frames);
            ImGui::OpenPopup("track_menu");
        }
    }
    if (ImGui::BeginPopup("track_menu")) {
        ImGui::TextDisabled("Add at frame %d", mContextFrame);
        ImGui::Separator();
        addEventMenu(ed, mContextCharacter, mContextFrame, mContextTrack);
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopup("event_menu")) {
        int i = ed.selection.index;
        if (ed.selection.kind == Selection::Kind::Event && i >= 0 && i < int(scene.events.size())) {
            EventDef &e = scene.events[i];
            if (ImGui::MenuItem(e.enabled ? "Disable" : "Enable")) {
                e.enabled = !e.enabled;
                ed.commit();
            }
            if (ImGui::MenuItem("Duplicate", "Ctrl+D"))
                ed.duplicateSelection();
            if (ImGui::MenuItem("Move to playhead")) {
                int len = e.end - e.start;
                e.start = ed.frame;
                e.end = e.start + len;
                ed.commit();
            }
            if (ImGui::MenuItem("Delete", "Del"))
                ed.deleteSelection();
        }
        ImGui::EndPopup();
    }

    // Drop from the library.
    ImGui::SetCursorScreenPos(ImVec2(x0, origin.y + rulerH));
    ImGui::Dummy(ImVec2(std::max(width, 1.0f), std::max(avail.y - rulerH, 1.0f)));
    if (ImGui::BeginDragDropTarget()) {
        const Row *r = rowAt(io.MousePos.y);
        int f = std::clamp(xToFrame(io.MousePos.x), 0, scene.frames);
        if (r) {
            float ry = r->track < 0 ? r->y + charH : r->y;
            dl->AddRectFilled(ImVec2(frameToX(float(f)), ry), ImVec2(frameToX(float(f)) + 60 * sc, ry + trackH),
                              IM_COL32(49, 106, 197, 60));
        }
        if (const ImGuiPayload *p = ImGui::AcceptDragDropPayload(kDragBehaviour); p && r)
            ed.addEvent(newEvent(ed, EventKind::Behaviour, static_cast<const char *>(p->Data), r->character, f,
                                 std::max(r->track, 0)));
        if (const ImGuiPayload *p = ImGui::AcceptDragDropPayload(kDragEventKind); p && r)
            ed.addEvent(newEvent(ed, *static_cast<const EventKind *>(p->Data), {}, r->character, f,
                                 std::max(r->track, 0)));
        ImGui::EndDragDropTarget();
    }

    float px = frameToX(float(ed.frame));
    if (px >= x0) {
        dl->AddLine(ImVec2(px, origin.y), ImVec2(px, origin.y + avail.y), theme::kPlayhead, 1.0f);
        dl->AddTriangleFilled(ImVec2(px - 6 * sc, origin.y), ImVec2(px + 6 * sc, origin.y),
                              ImVec2(px, origin.y + 8 * sc), theme::kPlayhead);
    }
    dl->PopClipRect();
    ImGui::End();
}

} // namespace rd
