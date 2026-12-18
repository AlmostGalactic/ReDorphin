#include "App.h"

#include "Theme.h"
#include "character/Rig.h"
#include "io/BvhExport.h"
#include "render/GL.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#endif

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <imgui_internal.h>

#ifdef _MSC_VER
#pragma warning(push, 0)
#endif
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>
#ifdef _MSC_VER
#pragma warning(pop)
#endif

#include <algorithm>
#include <cstdio>
#include <filesystem>

namespace fs = std::filesystem;

namespace rd {

namespace {

constexpr const char *kSceneExt = ".rdscene";

void loadFonts(float scale)
{
    ImGuiIO &io = ImGui::GetIO();
    const char *candidates[] = {"C:/Windows/Fonts/segoeui.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                                "/System/Library/Fonts/SFNS.ttf"};
    for (const char *path : candidates) {
        std::error_code ec;
        if (fs::exists(path, ec) && io.Fonts->AddFontFromFileTTF(path, 15.0f * scale))
            return;
    }
    ImFontConfig cfg;
    cfg.SizePixels = 13.0f * scale;
    io.Fonts->AddFontDefault(&cfg);
}

fs::path executableDir()
{
    std::error_code ec;
#ifdef _WIN32
    wchar_t path[1024];
    DWORD length = GetModuleFileNameW(nullptr, path, DWORD(std::size(path)));
    if (length > 0 && length < std::size(path))
        return fs::path(path).parent_path();
#else
    fs::path self = fs::read_symlink("/proc/self/exe", ec);
    if (!ec)
        return self.parent_path();
#endif
    return fs::current_path(ec);
}

// The build copies assets next to the executable; running from elsewhere falls back to the
// source checkout.
fs::path assetPath(const char *relative)
{
    std::error_code ec;
    fs::path beside = executableDir() / "assets" / relative;
    if (fs::exists(beside, ec))
        return beside;
    return fs::path(REDORPHIN_ASSET_DIR) / relative;
}

} // namespace

int App::run()
{
    if (!init())
        return 1;
    while (!mQuit) {
        glfwPollEvents();
        if (glfwWindowShouldClose(mWindow)) {
            glfwSetWindowShouldClose(mWindow, GLFW_FALSE);
            requestQuit();
        }
        frame();
    }
    shutdown();
    return 0;
}

bool App::init()
{
    if (!glfwInit()) {
        std::fprintf(stderr, "Could not initialise GLFW\n");
        return false;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    bool batch = !mOptions.renderDir.empty();
    if (batch)
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    mWindow = glfwCreateWindow(mOptions.width, mOptions.height, "ReDorphin", nullptr, nullptr);
    if (!mWindow) {
        std::fprintf(stderr, "Could not create an OpenGL 3.3 window\n");
        return false;
    }
    glfwMakeContextCurrent(mWindow);
    glfwSwapInterval(1);
    if (const char *missing = gl::load()) {
        std::fprintf(stderr, "OpenGL function %s is not available\n", missing);
        return false;
    }

    float xs = 1.0f, ys = 1.0f;
    glfwGetWindowContentScale(mWindow, &xs, &ys);
    mScale = std::max(1.0f, xs);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable | ImGuiConfigFlags_NavEnableKeyboard;
    io.IniFilename = "redorphin-layout.ini";
    theme::apply(mScale);
    loadFonts(mScale);
    ImGui_ImplGlfw_InitForOpenGL(mWindow, true);
    ImGui_ImplOpenGL3_Init("#version 330 core");

    std::string error;
    if (!mRenderer.init(error)) {
        std::fprintf(stderr, "Renderer: %s\n", error.c_str());
        return false;
    }
    if (!mSceneDraw.init(assetPath("characters/mannequin.gltf").string(), error)) {
        std::fprintf(stderr, "Character model: %s\n", error.c_str());
        mEditor.status = "Character model not found; showing collision shapes";
    }
    mViewport.camera.yaw = mOptions.cameraYaw;
    mViewport.camera.pitch = mOptions.cameraPitch;
    mViewport.camera.distance = mOptions.cameraDistance;

    if (!mOptions.scene.empty())
        mEditor.open(mOptions.scene);

    if (batch) {
        mEditor.followCharacter = mOptions.follow;
        int last = mOptions.renderLast < 0 ? mEditor.scene.frames : mOptions.renderLast;
        bool ok = exportImages(mOptions.renderDir, mOptions.renderFirst, last, mOptions.renderStep, mOptions.width,
                               mOptions.height);
        mQuit = true;
        return ok;
    }
    updateTitle();
    return true;
}

void App::shutdown()
{
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(mWindow);
    glfwTerminate();
}

void App::updateTitle()
{
    std::string name = mEditor.path.empty() ? "Untitled" : fs::path(mEditor.path).filename().string();
    std::string title = name + (mEditor.dirty() ? " *" : "") + " - ReDorphin";
    if (title != mTitle) {
        glfwSetWindowTitle(mWindow, title.c_str());
        mTitle = title;
    }
}

void App::requestQuit()
{
    if (mEditor.dirty()) {
        mPending = Pending::Quit;
        mConfirmDiscard = true;
    } else {
        mQuit = true;
    }
}

void App::dockLayout(unsigned dockId)
{
    ImGuiID id = dockId;
    ImGui::DockBuilderRemoveNode(id);
    ImGui::DockBuilderAddNode(id, ImGuiDockNodeFlags_DockSpace);
    ImGui::DockBuilderSetNodeSize(id, ImGui::GetMainViewport()->WorkSize);
    ImGuiID bottom = ImGui::DockBuilderSplitNode(id, ImGuiDir_Down, 0.30f, nullptr, &id);
    ImGuiID right = ImGui::DockBuilderSplitNode(id, ImGuiDir_Right, 0.24f, nullptr, &id);
    ImGuiID left = ImGui::DockBuilderSplitNode(id, ImGuiDir_Left, 0.17f, nullptr, &id);
    ImGuiID leftBottom = ImGui::DockBuilderSplitNode(left, ImGuiDir_Down, 0.62f, nullptr, &left);
    ImGui::DockBuilderDockWindow("Viewport", id);
    ImGui::DockBuilderDockWindow("Timeline", bottom);
    ImGui::DockBuilderDockWindow("Properties", right);
    ImGui::DockBuilderDockWindow("Scene", left);
    ImGui::DockBuilderDockWindow("Library", leftBottom);
    ImGui::DockBuilderFinish(dockId);
}

void App::menuBar()
{
    if (!ImGui::BeginMainMenuBar())
        return;
    if (ImGui::BeginMenu("File")) {
        if (ImGui::MenuItem("New", "Ctrl+N")) {
            mPending = Pending::New;
            mConfirmDiscard = mEditor.dirty();
        }
        if (ImGui::MenuItem("Open...", "Ctrl+O")) {
            mPending = Pending::Open;
            mConfirmDiscard = mEditor.dirty();
        }
        if (ImGui::MenuItem("Save", "Ctrl+S")) {
            if (mEditor.path.empty()) {
                mDialog.open(FileDialog::Mode::Save, "Save scene", kSceneExt);
                mDialogUse = DialogUse::SaveAs;
            } else {
                mEditor.save(mEditor.path);
            }
        }
        if (ImGui::MenuItem("Save as...", "Ctrl+Shift+S")) {
            mDialog.open(FileDialog::Mode::Save, "Save scene", kSceneExt, mEditor.path);
            mDialogUse = DialogUse::SaveAs;
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Export BVH...")) {
            mDialog.open(FileDialog::Mode::Save, "Export BVH", ".bvh");
            mDialogUse = DialogUse::ExportBvh;
        }
        if (ImGui::MenuItem("Export image sequence...")) {
            mDialog.open(FileDialog::Mode::Folder, "Export images to folder", "");
            mDialogUse = DialogUse::ExportImages;
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Quit"))
            requestQuit();
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Edit")) {
        if (ImGui::MenuItem("Undo", "Ctrl+Z", false, mEditor.canUndo()))
            mEditor.undo();
        if (ImGui::MenuItem("Redo", "Ctrl+Y", false, mEditor.canRedo()))
            mEditor.redo();
        ImGui::Separator();
        if (ImGui::MenuItem("Duplicate", "Ctrl+D"))
            mEditor.duplicateSelection();
        if (ImGui::MenuItem("Delete", "Del"))
            mEditor.deleteSelection();
        ImGui::Separator();
        if (ImGui::MenuItem("New custom character...")) {
            mEditor.rigCharacter = mEditor.activeCharacter();
            mEditor.rigRequest = Editor::RigRequest::New;
        }
        if (ImGui::MenuItem("Add character"))
            mEditor.addCharacter();
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Simulation")) {
        if (ImGui::MenuItem("Play / pause", "Space"))
            mEditor.playing = !mEditor.playing;
        if (ImGui::MenuItem("Live mode", "L", mEditor.live))
            mEditor.setLive(!mEditor.live);
        if (ImGui::MenuItem("Re-simulate"))
            mEditor.changed();
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("View")) {
        ImGui::MenuItem("Behaviour debug drawing", nullptr, &mEditor.showDebug);
        ImGui::MenuItem("Collision shapes", nullptr, &mEditor.showCollision);
        ImGui::MenuItem("Shadows", nullptr, &mEditor.shadows);
        ImGui::MenuItem("Follow character", nullptr, &mEditor.followCharacter);
        bool onion = mEditor.onionSkins > 0;
        if (ImGui::MenuItem("Onion skin", nullptr, &onion))
            mEditor.onionSkins = onion ? 3 : 0;
        if (ImGui::MenuItem("Frame character", "F"))
            mViewport.frameCharacter(mEditor);
        ImGui::Separator();
        if (ImGui::MenuItem("Reset layout"))
            mLayoutBuilt = false, mResetLayout = true;
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Help")) {
        ImGui::TextDisabled("Camera: right drag or Alt+left drag to orbit,");
        ImGui::TextDisabled("middle drag to pan, wheel to zoom, F to frame.");
        ImGui::TextDisabled("Timeline: right-click a track to add events,");
        ImGui::TextDisabled("Ctrl+wheel to zoom, Z to fit.");
        ImGui::TextDisabled("Live mode: drag bodies, Ctrl+click to poke.");
        ImGui::Separator();
        ImGui::TextDisabled("ReDorphin %s", "0.1.0");
        ImGui::EndMenu();
    }
    if (!mEditor.status.empty()) {
        float w = ImGui::CalcTextSize(mEditor.status.c_str()).x;
        ImGui::SameLine(ImGui::GetWindowWidth() - w - 20.0f);
        ImGui::TextDisabled("%s", mEditor.status.c_str());
    }
    ImGui::EndMainMenuBar();
}

void App::shortcuts()
{
    ImGuiIO &io = ImGui::GetIO();
    if (io.WantTextInput)
        return;
    bool ctrl = io.KeyCtrl;
    if (ctrl && ImGui::IsKeyPressed(ImGuiKey_Z, false))
        io.KeyShift ? mEditor.redo() : mEditor.undo();
    if (ctrl && ImGui::IsKeyPressed(ImGuiKey_Y, false))
        mEditor.redo();
    if (ctrl && ImGui::IsKeyPressed(ImGuiKey_D, false))
        mEditor.duplicateSelection();
    if (ctrl && ImGui::IsKeyPressed(ImGuiKey_N, false)) {
        mPending = Pending::New;
        mConfirmDiscard = mEditor.dirty();
    }
    if (ctrl && ImGui::IsKeyPressed(ImGuiKey_O, false)) {
        mPending = Pending::Open;
        mConfirmDiscard = mEditor.dirty();
    }
    if (ctrl && ImGui::IsKeyPressed(ImGuiKey_S, false)) {
        if (mEditor.path.empty() || io.KeyShift) {
            mDialog.open(FileDialog::Mode::Save, "Save scene", kSceneExt, mEditor.path);
            mDialogUse = DialogUse::SaveAs;
        } else {
            mEditor.save(mEditor.path);
        }
    }
    if (ctrl)
        return;
    if (ImGui::IsKeyPressed(ImGuiKey_Space, false))
        mEditor.playing = !mEditor.playing;
    if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow))
        mEditor.frame = std::max(0, mEditor.frame - 1), mEditor.playing = false;
    if (ImGui::IsKeyPressed(ImGuiKey_RightArrow))
        mEditor.frame = std::min(mEditor.scene.frames, mEditor.frame + 1), mEditor.playing = false;
    if (ImGui::IsKeyPressed(ImGuiKey_Home, false))
        mEditor.frame = 0;
    if (ImGui::IsKeyPressed(ImGuiKey_End, false))
        mEditor.frame = mEditor.scene.frames;
    if (ImGui::IsKeyPressed(ImGuiKey_Delete, false))
        mEditor.deleteSelection();
    if (ImGui::IsKeyPressed(ImGuiKey_L, false))
        mEditor.setLive(!mEditor.live);
}

void App::dialogs()
{
    if (mPending != Pending::None && !mConfirmDiscard) {
        Pending p = mPending;
        mPending = Pending::None;
        if (p == Pending::New) {
            mEditor.newScene();
        } else if (p == Pending::Open) {
            mDialog.open(FileDialog::Mode::Open, "Open scene", kSceneExt, mEditor.path);
            mDialogUse = DialogUse::Open;
        } else if (p == Pending::Quit) {
            mQuit = true;
        }
    }
    if (mConfirmDiscard) {
        ImGui::OpenPopup("Unsaved changes");
        mConfirmDiscard = false;
    }
    if (ImGui::BeginPopupModal("Unsaved changes", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextUnformatted("The scene has changes that are not saved. Discard them?");
        if (ImGui::Button("Discard")) {
            ImGui::CloseCurrentPopup();
            Pending p = mPending;
            mPending = Pending::None;
            if (p == Pending::New)
                mEditor.newScene();
            else if (p == Pending::Open) {
                mDialog.open(FileDialog::Mode::Open, "Open scene", kSceneExt, mEditor.path);
                mDialogUse = DialogUse::Open;
            } else if (p == Pending::Quit)
                mQuit = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) {
            mPending = Pending::None;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    if (mDialog.draw()) {
        std::string path = mDialog.result().string();
        switch (mDialogUse) {
        case DialogUse::Open:
            mEditor.open(path);
            mViewport.frameCharacter(mEditor);
            break;
        case DialogUse::SaveAs:
            mEditor.save(path);
            break;
        case DialogUse::ExportBvh: {
            int c = std::max(mEditor.activeCharacter(), 0);
            std::string err;
            if (mEditor.simulatedFrames() <= mEditor.scene.frames)
                mEditor.status = "Wait for the simulation to finish before exporting";
            else if (exportBvh(*characterDefFor(mEditor.scene.characters[c].rig), mEditor.sim().frames(), c, mEditor.scene.settings.frameRate, 0,
                               mEditor.scene.frames, path, &err))
                mEditor.status = "Exported " + path;
            else
                mEditor.status = "BVH export failed: " + err;
            break;
        }
        case DialogUse::ExportImages: {
            int w = 1280, h = 720;
            if (exportImages(path, 0, mEditor.scene.frames, 1, w, h))
                mEditor.status = "Exported images to " + path;
            break;
        }
        case DialogUse::None:
            break;
        }
        mDialogUse = DialogUse::None;
    }
}

void App::frame()
{
    float dt = ImGui::GetIO().DeltaTime;
    mEditor.update(dt > 0 ? dt : 1.0f / 60.0f, 12.0);

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    ImGuiID dock = ImGui::DockSpaceOverViewport(0, ImGui::GetMainViewport());
    if (!mLayoutBuilt) {
        // Keep a layout restored from the settings file; build the default one otherwise.
        ImGuiDockNode *node = ImGui::DockBuilderGetNode(dock);
        if (mResetLayout || !node || !node->IsSplitNode())
            dockLayout(dock);
        mLayoutBuilt = true;
        mResetLayout = false;
    }

    menuBar();
    shortcuts();
    mViewport.draw(mEditor, mRenderer, mSceneDraw);
    mTimeline.draw(mEditor);
    drawProperties(mEditor);
    drawOutliner(mEditor);
    drawLibrary(mEditor);
    dialogs();
    mRigSetup.draw(mEditor);

    ImGui::Render();
    int w, h;
    glfwGetFramebufferSize(mWindow, &w, &h);
    glViewport(0, 0, w, h);
    glClearColor(0.886f, 0.886f, 0.886f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    if (!mOptions.screenshot.empty()) {
        static int warmup = 0;
        bool ready = mEditor.simulatedFrames() > mEditor.scene.frames;
        if (ready && mOptions.screenshotFrame >= 0)
            mEditor.frame = mOptions.screenshotFrame;
        if (ready && mOptions.screenshotLive && !mEditor.live)
            mEditor.setLive(true);
        if (ready && ++warmup > (mOptions.screenshotLive ? 150 : 10)) {
            screenshot(mOptions.screenshot);
            mQuit = true;
        }
    }
    glfwSwapBuffers(mWindow);
    updateTitle();
}

bool App::screenshot(const std::string &path)
{
    int w, h;
    glfwGetFramebufferSize(mWindow, &w, &h);
    std::vector<uint8_t> raw(size_t(w) * size_t(h) * 3);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, raw.data());
    stbi_flip_vertically_on_write(1);
    bool ok = stbi_write_png(path.c_str(), w, h, 3, raw.data(), w * 3) != 0;
    stbi_flip_vertically_on_write(0);
    return ok;
}

bool App::exportImages(const std::string &dir, int first, int last, int step, int width, int height)
{
    std::error_code ec;
    fs::create_directories(dir, ec);
    while (mEditor.simulatedFrames() <= mEditor.scene.frames)
        mEditor.update(0.0f, 1000.0);
    last = std::min(last, mEditor.scene.frames);
    std::vector<uint8_t> pixels;
    int written = 0;
    Vec3 target = mViewport.camera.target;
    for (int f = std::max(first, 0); f <= last; f += std::max(step, 1)) {
        mEditor.frame = f;
        if (mEditor.followCharacter) {
            const FrameState *s = mEditor.frameState(f);
            int c = std::max(mEditor.activeCharacter(), 0);
            if (s && c < int(s->characters.size())) {
                Vec3 p = s->characters[c][idx(Part::Pelvis)].pos;
                target += (Vec3(p.GetX(), std::max(p.GetY(), 0.5f), p.GetZ()) - target) * (f == first ? 1.0f : 0.2f);
                mViewport.camera.target = target;
            }
        }
        RenderList list;
        RenderSettings settings;
        mViewport.buildRenderList(mEditor, mSceneDraw, list, settings);
        RenderView view;
        view.width = width;
        view.height = height;
        view.eye = mViewport.camera.eye();
        view.view = mViewport.camera.view();
        view.proj = mViewport.camera.projection(float(width) / float(height));
        mRenderer.render(view, list, settings);
        int w = 0, h = 0;
        mRenderer.readPixels(pixels, w, h);
        char name[64];
        std::snprintf(name, sizeof(name), "frame_%05d.png", f);
        std::string file = (fs::path(dir) / name).string();
        if (!stbi_write_png(file.c_str(), w, h, 3, pixels.data(), w * 3)) {
            mEditor.status = "Could not write " + file;
            return false;
        }
        ++written;
    }
    std::printf("wrote %d images to %s\n", written, dir.c_str());
    return true;
}

} // namespace rd
