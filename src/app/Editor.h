#pragma once

#include "sim/Simulator.h"

#include <deque>
#include <string>

namespace rd {

struct Selection {
    enum class Kind { None, Character, Prop, Event } kind = Kind::None;
    int index = -1;

    bool is(Kind k, int i) const { return kind == k && index == i; }
};

// Everything the panels share: the scene being edited, its simulation, playback, selection and
// undo history.
class Editor {
public:
    Editor();

    Scene scene;
    std::string path;
    Selection selection;

    int frame = 0;
    bool playing = false;
    bool loop = true;
    float playbackSpeed = 1.0f;

    bool live = false;
    Simulator liveSim;

    bool showDebug = true;
    bool showCollision = false;
    bool followCharacter = false;
    bool shadows = true;
    int onionSkins = 0;

    std::string status;

    // Asked for in the properties panel and handled by the custom character window.
    enum class RigRequest { None, New, Edit, Choose };
    RigRequest rigRequest = RigRequest::None;
    int rigCharacter = -1;

    // Call while a value is being dragged: re-simulates but does not create an undo step.
    void changed();
    // Call once an edit is finished: records an undo step and re-simulates.
    void commit();
    bool dirty() const { return mDirty; }
    bool canUndo() const { return !mUndo.empty(); }
    bool canRedo() const { return !mRedo.empty(); }
    void undo();
    void redo();

    void newScene();
    bool open(const std::string &file);
    bool save(const std::string &file);

    // Advances simulation and playback; spends at most `budgetMs` simulating.
    void update(float dt, double budgetMs);
    const Simulator &sim() const { return mSim; }
    int simulatedFrames() const { return int(mSim.frames().size()); }
    const FrameState *frameState(int f) const;
    // The state shown in the viewport: the live simulation's latest frame in live mode.
    const FrameState *shownFrame() const;
    const Scene &shownScene() const { return live ? liveSim.scene() : scene; }

    void setLive(bool on);

    int addEvent(EventDef e);
    void deleteSelection();
    void duplicateSelection();
    int addCharacter();
    int addProp(ShapeType shape);

    // Character the viewport and the "add event" commands act on.
    int activeCharacter() const;

private:
    void restore(const Scene &s);

    Simulator mSim;
    bool mSimDirty = true;
    float mPlayAccum = 0.0f;
    float mLiveAccum = 0.0f;
    Scene mCommitted;
    std::deque<Scene> mUndo, mRedo;
    bool mDirty = false;
};

} // namespace rd
