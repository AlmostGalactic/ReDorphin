#include "panels/Panels.h"

#include "Theme.h"
#include "character/Rig.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace rd {

namespace {

float raySegment(Vec3 o, Vec3 d, Vec3 a, Vec3 b, float r)
{
    Vec3 u = b - a;
    Vec3 w = o - a;
    float A = d.Dot(d), B = d.Dot(u), C = u.Dot(u), D = d.Dot(w), E = u.Dot(w);
    float den = A * C - B * B;
    float s = den > 1e-8f ? std::clamp((B * E - C * D) / den, 0.0f, 1e9f) : 0.0f;
    float t = C > 1e-8f ? std::clamp((B * s + E) / C, 0.0f, 1.0f) : 0.0f;
    s = std::max(0.0f, (t * B - D) / A);
    float dist = ((o + d * s) - (a + u * t)).Length();
    if (dist > r)
        return -1;
    return std::max(0.0f, s - std::sqrt(r * r - dist * dist));
}

float rayBox(Vec3 o, Vec3 d, Vec3 c, Vec3 h)
{
    float tmin = 0, tmax = std::numeric_limits<float>::max();
    for (int i = 0; i < 3; ++i) {
        float oi = o[i] - c[i], di = d[i], hi = h[i];
        if (std::fabs(di) < 1e-8f) {
            if (std::fabs(oi) > hi)
                return -1;
            continue;
        }
        float t1 = (-hi - oi) / di, t2 = (hi - oi) / di;
        if (t1 > t2)
            std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
        if (tmin > tmax)
            return -1;
    }
    return tmin;
}

// Object under a ray in a recorded frame (not the physics state), so picking works while
// scrubbing as well.
bool pickFrame(const Scene &scene, const FrameState &f, Vec3 origin, Vec3 dir, ObjectRef &out)
{
    float best = std::numeric_limits<float>::max();
    for (size_t c = 0; c < f.characters.size() && c < scene.characters.size(); ++c) {
        std::shared_ptr<const CharacterDef> body = characterDefFor(scene.characters[c].rig);
        const CharacterDef &def = *body;
        for (int p = 0; p < kNumParts; ++p) {
            Quat inv = f.characters[c][p].rot.Conjugated();
            Vec3 o = inv * (origin - f.characters[c][p].pos), d = inv * dir;
            for (const ShapeDef &s : def.parts[p].shapes) {
                float t = -1;
                if (s.type == ShapeType::Capsule)
                    t = raySegment(o, d, s.a, s.b, s.radius);
                else if (s.type == ShapeType::Sphere)
                    t = raySegment(o, d, s.a, s.a, s.radius);
                else
                    t = rayBox(o, d, s.a, s.halfExtent);
                if (t >= 0 && t < best) {
                    best = t;
                    out = ObjectRef{ObjectRef::Kind::Character, int(c), p};
                }
            }
        }
    }
    for (size_t i = 0; i < f.props.size() && i < scene.props.size(); ++i) {
        const PropInstance &p = scene.props[i];
        Quat inv = f.props[i].rot.Conjugated();
        Vec3 o = inv * (origin - f.props[i].pos), d = inv * dir;
        float t = -1;
        if (p.shape == ShapeType::Box)
            t = rayBox(o, d, Vec3::sZero(), p.size);
        else if (p.shape == ShapeType::Sphere)
            t = raySegment(o, d, Vec3::sZero(), Vec3::sZero(), p.size.GetX());
        else
            t = raySegment(o, d, Vec3(0, -p.size.GetY(), 0), Vec3(0, p.size.GetY(), 0), p.size.GetX());
        if (t >= 0 && t < best) {
            best = t;
            out = ObjectRef{ObjectRef::Kind::Prop, int(i), -1};
        }
    }
    return best < std::numeric_limits<float>::max();
}

Vec3 averagePelvis(const FrameState &f)
{
    if (f.characters.empty())
        return Vec3(0, 0.9f, 0);
    Vec3 sum = Vec3::sZero();
    for (const auto &c : f.characters)
        sum += c[idx(Part::Pelvis)].pos;
    return sum / float(f.characters.size());
}

} // namespace

void ViewportPanel::frameCharacter(const Editor &ed)
{
    const FrameState *f = ed.shownFrame();
    int c = ed.activeCharacter();
    if (!f || c < 0 || c >= int(f->characters.size()))
        return;
    camera.target = f->characters[c][idx(Part::Pelvis)].pos;
    camera.distance = 4.2f;
}

void ViewportPanel::buildRenderList(const Editor &ed, SceneDraw &sceneDraw, RenderList &out,
                                    RenderSettings &settings) const
{
    const FrameState *f = ed.shownFrame();
    if (!f)
        return;
    const Scene &scene = ed.shownScene();
    sceneDraw.beginFrame();
    SceneDrawOptions opt;
    opt.selectedCharacter = ed.selection.kind == Selection::Kind::Character ? ed.selection.index : -1;
    opt.selectedProp = ed.selection.kind == Selection::Kind::Prop ? ed.selection.index : -1;
    opt.hovered = mHovered;
    opt.showDebug = ed.showDebug;
    opt.showCollision = ed.showCollision;
    sceneDraw.addFrame(out, scene, *f, opt);

    if (!ed.live) {
        for (int k = 1; k <= ed.onionSkins; ++k) {
            const FrameState *g = ed.frameState(ed.frame - k * 6);
            if (!g || ed.frame - k * 6 < 0)
                break;
            SceneDrawOptions ghost;
            ghost.showDebug = false;
            ghost.showCollision = ed.showCollision;
            ghost.ghostAlpha = 0.28f / float(k);
            sceneDraw.addFrame(out, scene, *g, ghost);
        }
        sceneDraw.addForceMarkers(out, scene, *f, ed.frame);
    }

    if (ed.live && ed.liveSim.grab().active) {
        const Grab &g = ed.liveSim.grab();
        if (g.object.kind == ObjectRef::Kind::Character && g.object.index < int(f->characters.size())) {
            const BodyXform &x = f->characters[g.object.index][std::max(g.object.part, 0)];
            out.overlay.add(x.pos + x.rot * g.localPoint, g.target, 0xff40d0ff);
            out.overlay.circle(g.target, camera.eye() - g.target, 0.03f, 0xff40d0ff, 12);
        } else if (g.object.kind == ObjectRef::Kind::Prop && g.object.index < int(f->props.size())) {
            const BodyXform &x = f->props[g.object.index];
            out.overlay.add(x.pos + x.rot * g.localPoint, g.target, 0xff40d0ff);
        }
    }

    settings.shadows = ed.shadows;
    settings.shadowFocus = averagePelvis(*f) * Vec3(1, 0, 1);
    settings.shadowRadius = 4.0f;
    for (const auto &c : f->characters)
        settings.shadowRadius =
            std::max(settings.shadowRadius, (c[idx(Part::Pelvis)].pos - settings.shadowFocus).Length() + 2.5f);
    settings.shadowRadius = std::min(settings.shadowRadius, 30.0f);
}

void ViewportPanel::handleInput(Editor &ed, float width, float height, float mx, float my)
{
    ImGuiIO &io = ImGui::GetIO();
    float aspect = width / std::max(height, 1.0f);
    float ndcX = mx / width * 2.0f - 1.0f;
    float ndcY = 1.0f - my / height * 2.0f;
    Vec3 origin, dir;
    camera.ray(ndcX, ndcY, aspect, origin, dir);

    bool hovered = ImGui::IsItemHovered();
    if (hovered) {
        if (io.MouseWheel != 0)
            camera.zoom(io.MouseWheel);
        if (ImGui::IsKeyPressed(ImGuiKey_F))
            frameCharacter(ed);
    }
    bool orbiting = ImGui::IsItemActive() && (ImGui::IsMouseDragging(ImGuiMouseButton_Right) ||
                                              (io.KeyAlt && ImGui::IsMouseDragging(ImGuiMouseButton_Left)));
    if (orbiting)
        camera.orbit(io.MouseDelta.x, io.MouseDelta.y);
    if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
        camera.pan(io.MouseDelta.x, io.MouseDelta.y, height);

    mHovered = {};
    const FrameState *f = ed.shownFrame();
    if (hovered && f && !orbiting && !mGrabbing)
        pickFrame(ed.shownScene(), *f, origin, dir, mHovered);
    if (mGrabbing && ed.live)
        mHovered = ed.liveSim.grab().object;

    if (!ed.live) {
        if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !io.KeyAlt) {
            if (mHovered.kind == ObjectRef::Kind::Character && mHovered.valid())
                ed.selection = {Selection::Kind::Character, mHovered.index};
            else if (mHovered.kind == ObjectRef::Kind::Prop && mHovered.valid())
                ed.selection = {Selection::Kind::Prop, mHovered.index};
        }
        return;
    }

    if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !io.KeyAlt) {
        ObjectRef ref;
        Vec3 hit, local;
        if (ed.liveSim.pick(origin, dir, ref, hit, local)) {
            if (io.KeyCtrl) {
                ed.liveSim.poke(ref, dir * mPokeStrength, hit);
            } else {
                Grab g;
                g.active = true;
                g.object = ref;
                g.localPoint = local;
                g.target = hit;
                g.strength = 1.0f;
                ed.liveSim.setGrab(g);
                mGrabbing = true;
                mGrabDistance = (hit - origin).Length();
            }
        }
    }
    if (mGrabbing) {
        if (ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            Grab g = ed.liveSim.grab();
            mGrabDistance = std::max(0.3f, mGrabDistance * std::pow(1.1f, -io.MouseWheel));
            g.target = origin + dir * mGrabDistance;
            ed.liveSim.setGrab(g);
        } else {
            ed.liveSim.setGrab(Grab{});
            mGrabbing = false;
        }
    }
}

void ViewportPanel::toolbar(Editor &ed)
{
    ImVec2 start = ImGui::GetCursorPos();
    ImGui::SetCursorPos(ImVec2(start.x + ImGui::GetStyle().ItemSpacing.x, start.y + ImGui::GetStyle().ItemSpacing.y));
    bool live = ed.live;
    if (ImGui::Checkbox("Live", &live))
        ed.setLive(live);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
        ImGui::SetTooltip("Run the scene in real time. Drag bodies with the mouse; Ctrl+click pokes.");
    ImGui::SameLine();
    if (!ed.live)
        ImGui::BeginDisabled();
    if (ImGui::Button("Restart"))
        ed.setLive(true);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 7.0f);
    ImGui::SliderFloat("Poke", &mPokeStrength, 5.0f, 300.0f, "%.0f N s");
    if (!ed.live)
        ImGui::EndDisabled();
    ImGui::SameLine(0, ImGui::GetFontSize() * 1.5f);
    ImGui::Checkbox("Follow", &ed.followCharacter);
    ImGui::SameLine();
    bool onion = ed.onionSkins > 0;
    if (ImGui::Checkbox("Onion skin", &onion))
        ed.onionSkins = onion ? 3 : 0;
    ImGui::SameLine();
    ImGui::Checkbox("Shadows", &ed.shadows);
    ImGui::SameLine();
    ImGui::Checkbox("Debug", &ed.showDebug);
    ImGui::SetCursorPosY(ImGui::GetCursorPosY() + ImGui::GetStyle().ItemSpacing.y);
}

void ViewportPanel::draw(Editor &ed, Renderer &renderer, SceneDraw &sceneDraw)
{
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    bool open = ImGui::Begin("Viewport", nullptr, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    if (!open) {
        ImGui::End();
        return;
    }
    toolbar(ed);

    double now = ImGui::GetTime();
    float dt = mLastTime > 0 ? float(now - mLastTime) : 0.0f;
    mLastTime = now;

    ImVec2 size = ImGui::GetContentRegionAvail();
    size.x = std::max(size.x, 16.0f);
    size.y = std::max(size.y, 16.0f);
    ImVec2 pos = ImGui::GetCursorScreenPos();

    if (ed.followCharacter) {
        const FrameState *f = ed.shownFrame();
        int c = ed.activeCharacter();
        if (f && c >= 0 && c < int(f->characters.size())) {
            Vec3 p = f->characters[c][idx(Part::Pelvis)].pos;
            camera.follow(Vec3(p.GetX(), std::max(p.GetY(), 0.5f), p.GetZ()), dt);
        }
    }

    RenderList list;
    RenderSettings settings;
    buildRenderList(ed, sceneDraw, list, settings);
    RenderView view;
    view.width = int(size.x);
    view.height = int(size.y);
    view.eye = camera.eye();
    view.view = camera.view();
    view.proj = camera.projection(size.x / size.y);
    renderer.render(view, list, settings);

    ImGui::Image(ImTextureID(renderer.texture()), size, ImVec2(0, 1), ImVec2(1, 0));
    ImGui::SetCursorScreenPos(pos);
    ImGui::InvisibleButton("##viewport", size,
                           ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight |
                               ImGuiButtonFlags_MouseButtonMiddle);
    ImVec2 mouse = ImGui::GetIO().MousePos;
    handleInput(ed, size.x, size.y, mouse.x - pos.x, mouse.y - pos.y);

    ImDrawList *dl = ImGui::GetWindowDrawList();
    const ImU32 text = IM_COL32(235, 235, 235, 255);
    char buf[64];
    if (ed.live)
        std::snprintf(buf, sizeof(buf), "Live  %.2f s", ed.liveSim.simulatedSeconds());
    else
        std::snprintf(buf, sizeof(buf), "%d", ed.frame);
    dl->AddText(ImVec2(pos.x + 6, pos.y + size.y - ImGui::GetFontSize() - 6), text, buf);
    if (mHovered.valid()) {
        std::string name = ed.shownScene().objectName(mHovered);
        dl->AddText(ImVec2(mouse.x + 14, mouse.y + 4), text, name.c_str());
    }

    ImGui::End();
}

} // namespace rd
