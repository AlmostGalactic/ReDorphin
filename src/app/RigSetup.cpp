#include "RigSetup.h"

#include "character/StandardCharacter.h"
#include "render/CharacterMesh.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace fs = std::filesystem;

namespace rd {

namespace {

constexpr float kHalfPi = 1.5707963f;

const char *kJointNames[kNumParts] = {
    "Pelvis",          "Lower back",     "Middle back",    "Upper back",  "Base of neck",
    "Base of skull",   "Left collarbone", "Left shoulder", "Left elbow",  "Left wrist",
    "Right collarbone", "Right shoulder", "Right elbow",   "Right wrist", "Left hip",
    "Left knee",       "Left ankle",     "Right hip",      "Right knee",  "Right ankle",
};

const char *kPartNames[kNumParts] = {
    "Pelvis",         "Lower back",      "Middle back",    "Chest",          "Neck",
    "Head",           "Left collarbone", "Left upper arm", "Left forearm",   "Left hand",
    "Right collarbone", "Right upper arm", "Right forearm", "Right hand",    "Left thigh",
    "Left shin",      "Left foot",       "Right thigh",    "Right shin",     "Right foot",
};

const char *kStepNames[] = {"1  Model", "2  Joints", "3  Colliders", "4  Body", "5  Test"};

Vec3 mirrorX(Vec3 v) { return Vec3(-v.GetX(), v.GetY(), v.GetZ()); }

void bounds(const MeshData &m, Vec3 &lo, Vec3 &hi)
{
    lo = Vec3::sReplicate(1e30f);
    hi = Vec3::sReplicate(-1e30f);
    for (const Vertex &v : m.vertices) {
        Vec3 p(v.pos[0], v.pos[1], v.pos[2]);
        lo = Vec3::sMin(lo, p);
        hi = Vec3::sMax(hi, p);
    }
    if (m.vertices.empty())
        lo = hi = Vec3::sZero();
}

MeshData shapeMesh(const ShapeDef &s)
{
    switch (s.type) {
    case ShapeType::Capsule:
        return capsuleMesh(s.a, s.b, s.radius);
    case ShapeType::Sphere:
        return sphereMesh(s.a, s.radius);
    case ShapeType::Box:
        break;
    }
    return boxMesh(s.a, s.halfExtent);
}

ShapeDef mirrorShape(ShapeDef s)
{
    s.a = mirrorX(s.a);
    s.b = mirrorX(s.b);
    return s;
}

void hint(const char *text)
{
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("%s", text);
    ImGui::PopTextWrapPos();
}

} // namespace

void RigSetup::start(Editor &ed, const std::string &path)
{
    mRig = Rig{};
    mModel = Model{};
    mPlaced = MeshData{};
    mPath = path;
    mError.clear();
    mStep = Step::Model;
    mTestKind = -1;
    mHeight = 1.8f;
    if (!path.empty()) {
        if (!loadRig(mRig, path, &mError)) {
            mPath.clear();
        } else {
            std::string err;
            if (!mRig.model.empty() && readModelFile(mRig.model, mModel, err)) {
                mLook.upload(mModel);
                placeModel();
            }
            else if (!mRig.model.empty())
                mError = "The model is missing: " + err;
            mHeight = bodyScale(buildCharacterDef(mRig)) * standardCharacter().height;
            mStep = Step::Joints;
        }
    }
    mRestDirty = true;
    mOpen = true;
    setView(View::Front);
    (void)ed;
}

void RigSetup::loadModel(const std::string &path)
{
    Model raw;
    std::string err;
    if (!readModelFile(path, raw, err)) {
        mError = err;
        return;
    }
    mError.clear();
    mModel = std::move(raw);
    mLook.upload(mModel);
    mRig.model = path;
    mRig.modelYaw = 0.0f;
    mRig.modelZUp = false;
    // Many exporters write Z up; a model much deeper than it is tall is probably one of them.
    Vec3 lo, hi;
    bounds(mModel.mesh, lo, hi);
    Vec3 size = hi - lo;
    mRig.modelZUp = size.GetZ() > 1.5f * size.GetY();
    mRig.joints = {};
    mRig.shapes = {};
    fitModel();
    setView(View::Front);
}

void RigSetup::fitModel()
{
    // Scale to the height asked for, feet on the ground, centred over the origin.
    Rig r = mRig;
    r.modelScale = 1.0f;
    r.modelOffset = Vec3::sZero();
    Vec3 lo, hi;
    bounds(rd::placeModel(mModel.mesh, r), lo, hi);
    float tall = std::max(hi.GetY() - lo.GetY(), 1e-6f);
    mRig.modelScale = mHeight / tall;
    Vec3 c = (lo + hi) * 0.5f * mRig.modelScale;
    mRig.modelOffset = Vec3(-c.GetX(), -lo.GetY() * mRig.modelScale, -c.GetZ());
    placeModel();
}

void RigSetup::placeModel()
{
    mPlaced = rd::placeModel(mModel.mesh, mRig);
    if (!mPlaced.indices.empty())
        mModelMesh.upload(mPlaced);
    mRestDirty = true;
}

void RigSetup::setView(View v)
{
    mView = v;
    mCamera.target = Vec3(0, mHeight * 0.5f, 0);
    mCamera.distance = mHeight * 1.7f;
    mCamera.pitch = 0.0f;
    mCamera.yaw = v == View::Side ? kHalfPi : v == View::Front ? 0.0f : 0.6f;
    if (v == View::Free)
        mCamera.pitch = 0.2f;
}

void RigSetup::setJoint(int part, Vec3 p)
{
    Part m = mirrorPart(Part(part));
    if (mSymmetric && idx(m) == part)
        p.SetX(0.0f);
    mRig.joints[part] = p;
    if (mSymmetric && idx(m) != part)
        mRig.joints[idx(m)] = mirrorX(p);
    mRestDirty = true;
}

void RigSetup::rebuildRest()
{
    mRestDirty = false;
    CharacterDef def = buildCharacterDef(mRig);
    for (int i = 0; i < kNumParts; ++i) {
        mShapeMeshes[i].clear();
        for (const ShapeDef &s : def.parts[i].shapes)
            mShapeMeshes[i].emplace_back(shapeMesh(s));
    }
    if (mPlaced.indices.empty())
        return;
    SkinnedModel bound = bindModel(mRig, mPlaced);
    std::array<BodyXform, kNumParts> rest;
    for (int i = 0; i < kNumParts; ++i)
        rest[i] = {def.parts[i].pivot, Quat::sIdentity()};
    MeshData d;
    skinModel(bound, rest, d.vertices);
    d.indices = bound.indices;
    mRestMesh.upload(d);
}

void RigSetup::stepModel()
{
    if (ImGui::Button("Load model..."))
    {
        mDialog.open(FileDialog::Mode::Open, "Load a model", ".gltf;.glb",
                     mRig.model.empty() ? fs::path() : fs::path(mRig.model).parent_path());
        mDialogUse = DialogUse::Model;
    }
    ImGui::SameLine();
    ImGui::TextDisabled("%s", mRig.model.empty() ? "glTF or GLB" : fs::path(mRig.model).filename().string().c_str());
    if (mModel.mesh.indices.empty()) {
        hint("Any humanoid model, standing, in a T-pose or with its arms down. It does not need bones or "
             "weights; the joints are placed by hand in the next step.");
        return;
    }
    ImGui::Spacing();
    if (ImGui::DragFloat("Height", &mHeight, 0.01f, 0.3f, 4.0f, "%.2f m"))
        fitModel();
    if (ImGui::Button("Turn left"))
        mRig.modelYaw -= kHalfPi, fitModel();
    ImGui::SameLine();
    if (ImGui::Button("Turn right"))
        mRig.modelYaw += kHalfPi, fitModel();
    ImGui::SameLine();
    if (ImGui::Checkbox("Z is up", &mRig.modelZUp))
        fitModel();
    ImGui::Spacing();
    hint("Turn the model until it faces you in the front view, standing upright. Its height sets the "
         "size of the body; its weight comes later.");
    ImGui::Text("%zu triangles", mPlaced.indices.size() / 3);
}

void RigSetup::stepJoints()
{
    bool unset = true;
    for (Vec3 j : mRig.joints)
        unset = unset && j.IsNearZero();
    if (unset || ImGui::Button("Guess from the model")) {
        Vec3 lo, hi;
        bounds(mPlaced, lo, hi);
        float tall = mPlaced.vertices.empty() ? mHeight : hi.GetY() - lo.GetY();
        mRig.joints = guessJoints(tall, lo.GetY(), false);
        // Each arm runs from the shoulder towards the furthest point out to that side above the
        // hips, the fingertips, whether the model holds its arms out, down or anywhere between.
        for (Side side : {Side::Left, Side::Right}) {
            float dir = side == Side::Left ? 1.0f : -1.0f;
            Vec3 tip = Vec3::sZero();
            float best = -1e30f;
            for (const Vertex &v : mPlaced.vertices) {
                if (v.pos[1] < lo.GetY() + 0.4f * tall)
                    continue;
                if (v.pos[0] * dir > best) {
                    best = v.pos[0] * dir;
                    tip = Vec3(v.pos[0], v.pos[1], v.pos[2]);
                }
            }
            if (best <= 0.0f)
                continue;
            Limb arm = armOf(side);
            Vec3 shoulder = mRig.joints[idx(arm.upper)];
            Vec3 reach = tip - shoulder;
            mRig.joints[idx(arm.lower)] = shoulder + reach * 0.4f;
            mRig.joints[idx(arm.end)] = shoulder + reach * 0.77f;
        }
        mRestDirty = true;
    }
    ImGui::Checkbox("Mirror left and right", &mSymmetric);
    hint("Drag the dots onto the joints, in the front view and then the side view. Joints sit in the "
         "middle of the limb, not on its surface.");
    ImGui::Spacing();
    if (ImGui::BeginChild("joints", ImVec2(0, ImGui::GetTextLineHeightWithSpacing() * 11), ImGuiChildFlags_Borders)) {
        for (int i = 0; i < kNumParts; ++i)
            if (ImGui::Selectable(kJointNames[i], mSelected == i))
                mSelected = i;
    }
    ImGui::EndChild();
    Vec3 p = mRig.joints[mSelected];
    float v[3] = {p.GetX(), p.GetY(), p.GetZ()};
    if (ImGui::DragFloat3("Position", v, 0.002f, -10.0f, 10.0f, "%.3f"))
        setJoint(mSelected, Vec3(v[0], v[1], v[2]));
}

void RigSetup::stepColliders()
{
    bool unset = true;
    for (const auto &s : mRig.shapes)
        unset = unset && s.empty();
    if (unset || ImGui::Button("Fit to the model")) {
        mRig.shapes = mPlaced.indices.empty() ? defaultShapes(mRig) : fitShapes(mRig, mPlaced);
        mRestDirty = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Standard shapes")) {
        mRig.shapes = defaultShapes(mRig);
        mRestDirty = true;
    }
    hint("The body is shown in its rest pose. Colliders are what the body hits things with; they "
         "should sit just inside the skin.");
    ImGui::Checkbox("Mirror left and right", &mSymmetric);
    if (ImGui::BeginChild("parts", ImVec2(0, ImGui::GetTextLineHeightWithSpacing() * 11), ImGuiChildFlags_Borders)) {
        for (int i = 0; i < kNumParts; ++i)
            if (ImGui::Selectable(kPartNames[i], mSelected == i))
                mSelected = i;
    }
    ImGui::EndChild();
    if (mRig.shapes[mSelected].empty())
        return;
    ShapeDef &s = mRig.shapes[mSelected].front();
    bool changed = false;
    auto drag3 = [&](const char *label, Vec3 &v, float lo) {
        float f[3] = {v.GetX(), v.GetY(), v.GetZ()};
        if (ImGui::DragFloat3(label, f, 0.002f, lo, 2.0f, "%.3f")) {
            v = Vec3(f[0], f[1], f[2]);
            changed = true;
        }
    };
    if (s.type == ShapeType::Box) {
        Vec3 size = s.halfExtent * 2.0f;
        drag3("Size", size, 0.01f);
        s.halfExtent = size * 0.5f;
        drag3("Centre", s.a, -2.0f);
    } else {
        changed |= ImGui::DragFloat("Radius", &s.radius, 0.001f, 0.005f, 1.0f, "%.3f");
        if (s.type == ShapeType::Capsule) {
            Vec3 mid = (s.a + s.b) * 0.5f, half = (s.b - s.a) * 0.5f;
            float length = 2.0f * half.Length();
            if (ImGui::DragFloat("Length", &length, 0.002f, 0.0f, 2.0f, "%.3f")) {
                half = half.NormalizedOr(Vec3::sAxisY()) * (0.5f * length);
                changed = true;
            }
            drag3("Centre", mid, -2.0f);
            s.a = mid - half;
            s.b = mid + half;
        } else {
            drag3("Centre", s.a, -2.0f);
        }
    }
    Part m = mirrorPart(Part(mSelected));
    if (changed && mSymmetric && idx(m) != mSelected)
        mRig.shapes[idx(m)] = {mirrorShape(s)};
    if (changed)
        mRestDirty = true;
}

void RigSetup::stepBody()
{
    char name[128];
    std::snprintf(name, sizeof(name), "%s", mRig.name.c_str());
    if (ImGui::InputText("Name", name, sizeof(name)))
        mRig.name = name;
    ImGui::DragFloat("Weight", &mRig.mass, 0.5f, 5.0f, 400.0f, "%.1f kg");
    ImGui::SliderFloat("Strength", &mRig.strength, 0.2f, 2.5f, "%.2f");
    hint("Strength 1 is as strong for its size and weight as the standard character. The weight is "
         "spread over the parts by how big each one is.");
    CharacterDef def = buildCharacterDef(mRig);
    ImGui::Spacing();
    ImGui::Text("Height %.2f m", def.height);
    if (ImGui::BeginTable("masses", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY,
                          ImVec2(0, ImGui::GetTextLineHeightWithSpacing() * 12))) {
        for (int i = 0; i < kNumParts; ++i) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(kPartNames[i]);
            ImGui::TableNextColumn();
            ImGui::Text("%.2f kg", def.parts[i].mass);
        }
        ImGui::EndTable();
    }
}

void RigSetup::runTest(int kind)
{
    mTestPath = (fs::temp_directory_path() / "redorphin-rig-test.rdrig").string();
    if (!saveRig(mRig, mTestPath, &mError))
        return;
    mTestScene = Scene::makeDefault();
    mTestScene.frames = 240;
    mTestScene.characters[0].rig = mTestPath;
    if (kind == 2) {
        mTestScene.events.clear();
    } else {
        mTestScene.events[0].end = mTestScene.frames - 1;
        if (kind == 1) {
            EventDef push = makeEvent(EventKind::Force, 0, 60);
            push.end = 60;
            push.params.numbers["Strength"] = 6.0f;
            push.params.numbers["Rotation"] = 90.0f;
            push.targets.push_back(ObjectRef{ObjectRef::Kind::Character, 0, idx(Part::UpperSpine)});
            mTestScene.events.push_back(push);
        }
    }
    mSim.reset(mTestScene);
    while (!mSim.atEnd())
        mSim.stepFrame();
    mTestKind = kind;
    mTestTime = 0.0f;
    setView(View::Free);
    mCamera.distance = mHeight * 2.4f;
}

void RigSetup::stepTest()
{
    hint("Try the body out. Everything is real physics with the standard behaviours driving it.");
    if (ImGui::Button("Stand"))
        runTest(0);
    ImGui::SameLine();
    if (ImGui::Button("Push"))
        runTest(1);
    ImGui::SameLine();
    if (ImGui::Button("Go limp"))
        runTest(2);
}

void RigSetup::buildList(RenderList &list)
{
    const Vec4 skin(0.82f, 0.80f, 0.77f, 1.0f);
    if (mStep == Step::Test && mTestKind >= 0 && !mSim.frames().empty()) {
        int n = int(mSim.frames().size());
        int f = std::min(int(mTestTime * float(mTestScene.settings.frameRate)), n - 1);
        mDraw.beginFrame();
        SceneDrawOptions opt;
        opt.showDebug = false;
        mDraw.addFrame(list, mTestScene, mSim.frames()[f], opt);
        return;
    }
    if (mStep == Step::Colliders || mStep == Step::Body || mStep == Step::Test) {
        if (mRestDirty)
            rebuildRest();
        CharacterDef def = buildCharacterDef(mRig);
        if (mRestMesh.valid())
            mLook.push(list, mRestMesh, Mat44::sIdentity(), skin, Vec4::sZero(), 0.35f);
        for (int i = 0; i < kNumParts; ++i) {
            bool picked = mStep == Step::Colliders && i == mSelected;
            Vec4 c = picked ? Vec4(1.0f, 0.62f, 0.25f, 1.0f) : Vec4(0.45f, 0.62f, 0.85f, 1.0f);
            for (const Mesh &m : mShapeMeshes[i])
                list.opaque.push_back({&m, Mat44::sTranslation(def.parts[i].pivot), c});
        }
        return;
    }
    if (mModelMesh.valid() && !mPlaced.indices.empty())
        mLook.push(list, mModelMesh, Mat44::sIdentity(), skin, Vec4::sZero(), 1.0f);
}

void RigSetup::preview(Editor &ed)
{
    ImVec2 size = ImGui::GetContentRegionAvail();
    size.x = std::max(size.x, 16.0f);
    size.y = std::max(size.y, 16.0f);
    ImVec2 pos = ImGui::GetCursorScreenPos();
    float dt = ImGui::GetIO().DeltaTime;

    if (mStep == Step::Test && mTestKind >= 0 && !mSim.frames().empty()) {
        mTestTime += dt;
        float length = float(mSim.frames().size()) / float(mTestScene.settings.frameRate);
        if (mTestTime > length + 1.0f)
            mTestTime = 0.0f;
        int f = std::min(int(mTestTime * float(mTestScene.settings.frameRate)), int(mSim.frames().size()) - 1);
        Vec3 p = mSim.frames()[f].characters[0][0].pos;
        mCamera.follow(Vec3(p.GetX(), std::max(p.GetY(), 0.4f * mHeight), p.GetZ()), dt);
    }

    RenderList list;
    RenderSettings settings;
    settings.shadowRadius = 3.0f;
    buildList(list);
    RenderView view;
    view.width = int(size.x);
    view.height = int(size.y);
    view.eye = mCamera.eye();
    view.view = mCamera.view();
    view.proj = mCamera.projection(size.x / size.y);
    mRenderer.render(view, list, settings);
    ImGui::Image(ImTextureID(mRenderer.texture()), size, ImVec2(0, 1), ImVec2(1, 0));
    ImGui::SetCursorScreenPos(pos);
    ImGui::InvisibleButton("##rigview", size,
                           ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight |
                               ImGuiButtonFlags_MouseButtonMiddle);
    bool hovered = ImGui::IsItemHovered();
    ImGuiIO &io = ImGui::GetIO();
    ImVec2 mouse(io.MousePos.x - pos.x, io.MousePos.y - pos.y);

    // View buttons over the picture.
    ImGui::SetCursorScreenPos(ImVec2(pos.x + 8, pos.y + 8));
    const char *views[] = {"Front", "Side", "Free"};
    for (int v = 0; v < 3; ++v) {
        if (v > 0)
            ImGui::SameLine();
        bool on = int(mView) == v;
        if (on)
            ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        if (ImGui::SmallButton(views[v]))
            setView(View(v));
        if (on)
            ImGui::PopStyleColor();
    }

    if (hovered && io.MouseWheel != 0.0f)
        mCamera.zoom(io.MouseWheel);
    if (ImGui::IsItemActive() || hovered) {
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Right) && mView == View::Free)
            mCamera.orbit(io.MouseDelta.x, io.MouseDelta.y);
        else if (ImGui::IsMouseDragging(ImGuiMouseButton_Right) || ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
            mCamera.pan(io.MouseDelta.x, io.MouseDelta.y, size.y);
    }

    if (mStep != Step::Joints) {
        mDragging = -1;
        return;
    }

    Mat44 vp = view.proj * view.view;
    auto project = [&](Vec3 p, ImVec2 &out) {
        Vec4 c = vp * Vec4(p, 1.0f);
        if (c.GetW() <= 1e-5f)
            return false;
        out = ImVec2(pos.x + (c.GetX() / c.GetW() * 0.5f + 0.5f) * size.x,
                     pos.y + (0.5f - c.GetY() / c.GetW() * 0.5f) * size.y);
        return true;
    };

    // Pick and drag joints in the plane facing the camera.
    const float pickRadius = 9.0f * ImGui::GetFontSize() / 13.0f;
    if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        float best = pickRadius;
        for (int i = 0; i < kNumParts; ++i) {
            ImVec2 s;
            if (!project(mRig.joints[i], s))
                continue;
            float d = std::hypot(s.x - io.MousePos.x, s.y - io.MousePos.y);
            // Prefer the side facing the camera where mirrored joints overlap in the side view.
            if (d < best || (d <= best + 0.5f && mDragging >= 0 &&
                             (mRig.joints[i] - mCamera.eye()).Length() < (mRig.joints[mDragging] - mCamera.eye()).Length())) {
                best = d;
                mDragging = i;
            }
        }
        if (mDragging >= 0)
            mSelected = mDragging;
    }
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left))
        mDragging = -1;
    if (mDragging >= 0 && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.0f)) {
        Vec3 origin, dir;
        mCamera.ray(mouse.x / size.x * 2.0f - 1.0f, 1.0f - mouse.y / size.y * 2.0f, size.x / size.y, origin, dir);
        Vec3 normal = (mCamera.target - mCamera.eye()).Normalized();
        Vec3 on = mRig.joints[mDragging];
        float denom = dir.Dot(normal);
        if (std::fabs(denom) > 1e-5f)
            setJoint(mDragging, origin + dir * ((on - origin).Dot(normal) / denom));
    }

    ImDrawList *dl = ImGui::GetWindowDrawList();
    const CharacterDef &s = standardCharacter();
    for (int i = 1; i < kNumParts; ++i) {
        ImVec2 a, b;
        if (project(mRig.joints[s.parts[i].parent], a) && project(mRig.joints[i], b))
            dl->AddLine(a, b, IM_COL32(40, 40, 40, 200), 2.0f);
    }
    for (int i = 0; i < kNumParts; ++i) {
        ImVec2 p;
        if (!project(mRig.joints[i], p))
            continue;
        bool left = (isArm(Part(i)) || isLeg(Part(i))) && sideOf(Part(i)) == Side::Left;
        bool right = (isArm(Part(i)) || isLeg(Part(i))) && sideOf(Part(i)) == Side::Right;
        ImU32 fill = i == mSelected ? IM_COL32(255, 170, 60, 255)
                     : left         ? IM_COL32(90, 170, 255, 255)
                     : right        ? IM_COL32(255, 110, 110, 255)
                                    : IM_COL32(240, 240, 240, 255);
        dl->AddCircleFilled(p, pickRadius * 0.6f, fill);
        dl->AddCircle(p, pickRadius * 0.6f, IM_COL32(20, 20, 20, 255), 0, 1.5f);
        if (hovered && std::hypot(p.x - io.MousePos.x, p.y - io.MousePos.y) < pickRadius)
            dl->AddText(ImVec2(p.x + 10, p.y - 8), IM_COL32(20, 20, 20, 255), kJointNames[i]);
    }
    (void)ed;
}

void RigSetup::finish(Editor &ed, const std::string &path)
{
    if (!saveRig(mRig, path, &mError))
        return;
    mPath = path;
    mError.clear();
    bool used = false;
    for (const CharacterInstance &c : ed.scene.characters)
        used = used || c.rig == path;
    if (mCharacter >= 0 && mCharacter < int(ed.scene.characters.size()) && ed.scene.characters[mCharacter].rig != path) {
        ed.scene.characters[mCharacter].rig = path;
        used = true;
    }
    if (used)
        ed.commit();
    ed.status = "Saved " + path;
}

void RigSetup::draw(Editor &ed)
{
    if (ed.rigRequest != Editor::RigRequest::None) {
        Editor::RigRequest req = ed.rigRequest;
        ed.rigRequest = Editor::RigRequest::None;
        mCharacter = ed.rigCharacter;
        bool valid = mCharacter >= 0 && mCharacter < int(ed.scene.characters.size());
        if (req == Editor::RigRequest::Choose) {
            mDialog.open(FileDialog::Mode::Open, "Choose a custom character", ".rdrig",
                         mPath.empty() ? fs::path() : fs::path(mPath).parent_path());
            mDialogUse = DialogUse::Choose;
        } else {
            start(ed, req == Editor::RigRequest::Edit && valid ? ed.scene.characters[mCharacter].rig : std::string());
        }
    }

    if (mDialog.draw()) {
        std::string path = mDialog.result().string();
        if (mDialogUse == DialogUse::Model) {
            loadModel(path);
        } else if (mDialogUse == DialogUse::Save) {
            finish(ed, path);
        } else if (mDialogUse == DialogUse::Choose && mCharacter >= 0 && mCharacter < int(ed.scene.characters.size())) {
            Rig check;
            std::string err;
            if (loadRig(check, path, &err)) {
                ed.scene.characters[mCharacter].rig = path;
                ed.commit();
            } else {
                ed.status = err;
            }
        }
        mDialogUse = DialogUse::None;
    }

    if (!mOpen)
        return;
    if (!mInit) {
        std::string err;
        if (!mRenderer.init(err))
            mError = err;
        mInit = true;
    }

    ImGui::SetNextWindowSize(ImVec2(1100, 700), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Custom character", &mOpen, ImGuiWindowFlags_NoDocking)) {
        ImGui::End();
        return;
    }

    bool haveModel = !mModel.mesh.indices.empty() || !mPath.empty();
    for (int i = 0; i < int(Step::Count); ++i) {
        if (i > 0)
            ImGui::SameLine();
        bool on = int(mStep) == i;
        ImGui::BeginDisabled(i > 0 && !haveModel);
        if (on)
            ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        if (ImGui::Button(kStepNames[i]))
            mStep = Step(i);
        if (on)
            ImGui::PopStyleColor();
        ImGui::EndDisabled();
    }
    ImGui::Separator();

    float panel = 340.0f * ImGui::GetFontSize() / 13.0f;
    if (ImGui::BeginChild("controls", ImVec2(panel, 0))) {
        switch (mStep) {
        case Step::Model:
            stepModel();
            break;
        case Step::Joints:
            stepJoints();
            break;
        case Step::Colliders:
            stepColliders();
            break;
        case Step::Body:
            stepBody();
            break;
        case Step::Test:
            stepTest();
            break;
        case Step::Count:
            break;
        }

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::BeginDisabled(mStep == Step::Model);
        if (ImGui::Button("Back"))
            mStep = Step(int(mStep) - 1);
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(mStep == Step::Test || !haveModel);
        if (ImGui::Button("Next"))
            mStep = Step(int(mStep) + 1);
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!haveModel);
        if (ImGui::Button(mPath.empty() ? "Save..." : "Save")) {
            if (mPath.empty()) {
                mDialog.open(FileDialog::Mode::Save, "Save custom character", ".rdrig",
                             mRig.model.empty() ? fs::path() : fs::path(mRig.model).parent_path());
                mDialogUse = DialogUse::Save;
            } else {
                finish(ed, mPath);
            }
        }
        ImGui::EndDisabled();
        if (!mPath.empty()) {
            ImGui::SameLine();
            if (ImGui::Button("Save as...")) {
                mDialog.open(FileDialog::Mode::Save, "Save custom character", ".rdrig", fs::path(mPath).parent_path());
                mDialogUse = DialogUse::Save;
            }
        }
        if (mCharacter >= 0 && mCharacter < int(ed.scene.characters.size()))
            ImGui::TextDisabled("Saving gives it to %s.", ed.scene.characters[mCharacter].name.c_str());
        if (!mError.empty()) {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored(ImVec4(0.9f, 0.3f, 0.25f, 1.0f), "%s", mError.c_str());
            ImGui::PopTextWrapPos();
        }
    }
    ImGui::EndChild();
    ImGui::SameLine();
    if (ImGui::BeginChild("preview", ImVec2(0, 0), ImGuiChildFlags_None, ImGuiWindowFlags_NoMove))
        preview(ed);
    ImGui::EndChild();
    ImGui::End();
}

} // namespace rd
