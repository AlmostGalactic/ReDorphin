#pragma once

#include "Editor.h"
#include "FileDialog.h"
#include "RigSetup.h"
#include "panels/Panels.h"
#include "render/Renderer.h"
#include "render/SceneDraw.h"

#include <string>

struct GLFWwindow;

namespace rd {

struct AppOptions {
    std::string scene;          // scene file to open at start
    std::string screenshot;     // save a screenshot of the whole window and quit
    int screenshotFrame = -1;   // playhead frame for the screenshot
    bool screenshotLive = false;
    std::string renderDir;      // render the viewport for a range of frames and quit
    int renderFirst = 0, renderLast = -1, renderStep = 1;
    int width = 1600, height = 960;
    float cameraYaw = 0.6f, cameraPitch = 0.18f, cameraDistance = 4.2f;
    bool follow = true;
};

class App {
public:
    explicit App(AppOptions options) : mOptions(std::move(options)) {}
    int run();

private:
    bool init();
    void shutdown();
    void frame();
    void menuBar();
    void shortcuts();
    void dockLayout(unsigned dockId);
    void dialogs();
    void requestQuit();
    bool exportImages(const std::string &dir, int first, int last, int step, int width, int height);
    bool screenshot(const std::string &path);
    void updateTitle();

    AppOptions mOptions;
    GLFWwindow *mWindow = nullptr;
    Editor mEditor;
    Renderer mRenderer;
    SceneDraw mSceneDraw;
    ViewportPanel mViewport;
    TimelinePanel mTimeline;
    FileDialog mDialog;
    RigSetup mRigSetup;
    enum class DialogUse { None, Open, SaveAs, ExportBvh, ExportImages } mDialogUse = DialogUse::None;
    bool mLayoutBuilt = false;
    bool mResetLayout = false;
    bool mQuit = false;
    bool mConfirmDiscard = false;
    enum class Pending { None, New, Open, Quit } mPending = Pending::None;
    float mScale = 1.0f;
    std::string mTitle;
};

} // namespace rd
