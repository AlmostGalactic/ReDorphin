#include "Editor.h"

#include "io/SceneIO.h"

#include <algorithm>
#include <chrono>

namespace rd {

namespace {

constexpr size_t kMaxUndo = 200;
constexpr int kMaxLiveFrames = 60 * 60 * 10;

const uint32_t kCharacterColours[] = {0xff8fb4d8, 0xff7fc79a, 0xffd8a07a, 0xffb48fd8, 0xff7ad0d8, 0xffd87a9e};

// Drops references to a removed object and renumbers the ones after it.
void removeRefs(EventDef &e, ObjectRef::Kind kind, int index)
{
    auto fix = [&](ObjectList &list) {
        std::erase_if(list, [&](const ObjectRef &r) { return r.kind == kind && r.index == index; });
        for (ObjectRef &r : list)
            if (r.kind == kind && r.index > index)
                --r.index;
    };
    fix(e.targets);
    for (auto &entry : e.params.objects)
        fix(entry.second);
}

} // namespace

Editor::Editor() { newScene(); }

void Editor::changed() { mSimDirty = true; }

void Editor::commit()
{
    mUndo.push_back(mCommitted);
    if (mUndo.size() > kMaxUndo)
        mUndo.pop_front();
    mRedo.clear();
    mCommitted = scene;
    mDirty = true;
    mSimDirty = true;
}

void Editor::restore(const Scene &s)
{
    scene = s;
    mCommitted = s;
    mDirty = true;
    mSimDirty = true;
    if (selection.kind == Selection::Kind::Event && selection.index >= int(scene.events.size()))
        selection = {};
    if (selection.kind == Selection::Kind::Character && selection.index >= int(scene.characters.size()))
        selection = {};
    if (selection.kind == Selection::Kind::Prop && selection.index >= int(scene.props.size()))
        selection = {};
}

void Editor::undo()
{
    if (mUndo.empty())
        return;
    mRedo.push_back(mCommitted);
    Scene s = std::move(mUndo.back());
    mUndo.pop_back();
    restore(s);
}

void Editor::redo()
{
    if (mRedo.empty())
        return;
    mUndo.push_back(mCommitted);
    Scene s = std::move(mRedo.back());
    mRedo.pop_back();
    restore(s);
}

void Editor::newScene()
{
    scene = Scene::makeDefault();
    mCommitted = scene;
    mUndo.clear();
    mRedo.clear();
    path.clear();
    selection = {Selection::Kind::Character, 0};
    frame = 0;
    playing = false;
    mDirty = false;
    mSimDirty = true;
    setLive(false);
}

bool Editor::open(const std::string &file)
{
    Scene s;
    std::string err;
    if (!loadScene(s, file, &err)) {
        status = "Could not open " + file + ": " + err;
        return false;
    }
    scene = std::move(s);
    mCommitted = scene;
    mUndo.clear();
    mRedo.clear();
    path = file;
    selection = scene.characters.empty() ? Selection{} : Selection{Selection::Kind::Character, 0};
    frame = 0;
    playing = false;
    mDirty = false;
    mSimDirty = true;
    setLive(false);
    status = "Opened " + file;
    return true;
}

bool Editor::save(const std::string &file)
{
    std::string err;
    if (!saveScene(scene, file, &err)) {
        status = "Could not save " + file + ": " + err;
        return false;
    }
    path = file;
    mDirty = false;
    status = "Saved " + file;
    return true;
}

void Editor::update(float dt, double budgetMs)
{
    if (live) {
        mLiveAccum += dt;
        const float step = 1.0f / float(liveSim.scene().settings.frameRate);
        int n = 0;
        while (mLiveAccum >= step && n < 4) {
            liveSim.stepFrame();
            mLiveAccum -= step;
            ++n;
        }
        if (n == 4)
            mLiveAccum = 0;
        if (liveSim.frame() > kMaxLiveFrames)
            setLive(true);
        return;
    }

    if (mSimDirty) {
        mSim.reset(scene);
        mSimDirty = false;
    }
    auto t0 = std::chrono::steady_clock::now();
    while (mSim.frame() < scene.frames) {
        mSim.stepFrame();
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (ms > budgetMs)
            break;
    }

    if (playing) {
        mPlayAccum += dt * playbackSpeed;
        const float step = 1.0f / float(scene.settings.frameRate);
        while (mPlayAccum >= step) {
            mPlayAccum -= step;
            if (frame + 1 >= simulatedFrames()) {
                if (simulatedFrames() > scene.frames && loop)
                    frame = 0;
                else if (simulatedFrames() > scene.frames)
                    playing = false;
                mPlayAccum = 0;
                break;
            }
            ++frame;
        }
    } else {
        mPlayAccum = 0;
    }
    frame = std::clamp(frame, 0, scene.frames);
}

const FrameState *Editor::frameState(int f) const
{
    const auto &frames = mSim.frames();
    if (frames.empty())
        return nullptr;
    return &frames[size_t(std::clamp(f, 0, int(frames.size()) - 1))];
}

const FrameState *Editor::shownFrame() const
{
    if (live)
        return liveSim.frames().empty() ? nullptr : &liveSim.frames().back();
    return frameState(frame);
}

void Editor::setLive(bool on)
{
    live = on;
    mLiveAccum = 0;
    if (on) {
        liveSim.reset(scene);
        playing = false;
    }
}

int Editor::addEvent(EventDef e)
{
    scene.events.push_back(std::move(e));
    int index = int(scene.events.size()) - 1;
    selection = {Selection::Kind::Event, index};
    commit();
    return index;
}

void Editor::deleteSelection()
{
    switch (selection.kind) {
    case Selection::Kind::Event:
        if (selection.index >= 0 && selection.index < int(scene.events.size()))
            scene.events.erase(scene.events.begin() + selection.index);
        break;
    case Selection::Kind::Character: {
        int c = selection.index;
        if (c < 0 || c >= int(scene.characters.size()))
            return;
        scene.characters.erase(scene.characters.begin() + c);
        std::erase_if(scene.events, [c](const EventDef &e) { return e.character == c; });
        for (EventDef &e : scene.events) {
            if (e.character > c)
                --e.character;
            removeRefs(e, ObjectRef::Kind::Character, c);
        }
        break;
    }
    case Selection::Kind::Prop: {
        int p = selection.index;
        if (p < 0 || p >= int(scene.props.size()))
            return;
        scene.props.erase(scene.props.begin() + p);
        for (EventDef &e : scene.events)
            removeRefs(e, ObjectRef::Kind::Prop, p);
        break;
    }
    case Selection::Kind::None:
        return;
    }
    selection = {};
    commit();
}

void Editor::duplicateSelection()
{
    if (selection.kind == Selection::Kind::Event && selection.index >= 0 &&
        selection.index < int(scene.events.size())) {
        EventDef e = scene.events[selection.index];
        int length = e.end - e.start + 1;
        e.start = e.end + 1;
        e.end = e.start + length - 1;
        addEvent(e);
    } else if (selection.kind == Selection::Kind::Prop && selection.index >= 0 &&
               selection.index < int(scene.props.size())) {
        PropInstance p = scene.props[selection.index];
        p.position += Vec3(0.5f, 0, 0);
        scene.props.push_back(p);
        selection = {Selection::Kind::Prop, int(scene.props.size()) - 1};
        commit();
    }
}

int Editor::addCharacter()
{
    CharacterInstance c;
    int n = int(scene.characters.size());
    c.name = "Character " + std::to_string(n + 1);
    c.position = Vec3(1.2f * float(n), 0, 0);
    c.colour = kCharacterColours[n % std::size(kCharacterColours)];
    scene.characters.push_back(c);
    selection = {Selection::Kind::Character, n};
    commit();
    return n;
}

int Editor::addProp(ShapeType shape)
{
    PropInstance p;
    p.shape = shape;
    switch (shape) {
    case ShapeType::Box:
        p.name = "Box";
        break;
    case ShapeType::Sphere:
        p.name = "Ball";
        p.size = Vec3(0.15f, 0, 0);
        p.position = Vec3(0, 0.15f, 1.0f);
        p.dynamic = true;
        p.mass = 4.0f;
        break;
    case ShapeType::Capsule:
        p.name = "Pole";
        p.size = Vec3(0.06f, 0.6f, 0);
        p.position = Vec3(0, 0.66f, 1.0f);
        break;
    }
    p.name += " " + std::to_string(scene.props.size() + 1);
    scene.props.push_back(p);
    selection = {Selection::Kind::Prop, int(scene.props.size()) - 1};
    commit();
    return int(scene.props.size()) - 1;
}

int Editor::activeCharacter() const
{
    if (selection.kind == Selection::Kind::Character)
        return selection.index;
    if (selection.kind == Selection::Kind::Event && selection.index >= 0 &&
        selection.index < int(scene.events.size()))
        return scene.events[selection.index].character;
    return scene.characters.empty() ? -1 : 0;
}

} // namespace rd
