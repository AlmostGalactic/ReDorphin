#pragma once

#include "Camera.h"
#include "Editor.h"
#include "render/SceneDraw.h"

namespace rd {

// Drag-and-drop payload types shared by the library and the timeline.
inline constexpr const char *kDragBehaviour = "RD_BEHAVIOUR"; // null-terminated behaviour name
inline constexpr const char *kDragEventKind = "RD_EVENTKIND"; // int EventKind

// Creates an event of the given kind at a frame, on the first track that has room for it.
EventDef newEvent(const Editor &ed, EventKind kind, const std::string &behaviour, int character, int frame,
                  int track = -1);

class ViewportPanel {
public:
    Camera camera;

    void draw(Editor &ed, Renderer &renderer, SceneDraw &sceneDraw);
    void frameCharacter(const Editor &ed);
    void buildRenderList(const Editor &ed, SceneDraw &sceneDraw, RenderList &out, RenderSettings &settings) const;

private:
    void toolbar(Editor &ed);
    void handleInput(Editor &ed, float width, float height, float mouseX, float mouseY);

    ObjectRef mHovered;
    bool mGrabbing = false;
    float mGrabDistance = 0.0f;
    float mPokeStrength = 60.0f;
    double mLastTime = 0.0;
};

class TimelinePanel {
public:
    void draw(Editor &ed);

private:
    enum class Drag { None, Scrub, Move, ResizeStart, ResizeEnd };

    float mPxPerFrame = 4.0f;
    float mScrollFrames = 0.0f;
    Drag mDrag = Drag::None;
    int mDragEvent = -1;
    int mDragFrameOffset = 0;
    int mContextCharacter = 0;
    int mContextTrack = 0;
    int mContextFrame = 0;
};

void drawProperties(Editor &ed);
void drawOutliner(Editor &ed);
void drawLibrary(Editor &ed);

} // namespace rd
