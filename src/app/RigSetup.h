#pragma once

#include "Camera.h"
#include "Editor.h"
#include "FileDialog.h"
#include "character/Rig.h"
#include "render/Renderer.h"
#include "render/RigModel.h"
#include "render/SceneDraw.h"

#include <memory>
#include <string>

namespace rd {

// The custom character window: load a model, place the joints on it, fit the colliders, set
// its weight and strength, try it out and save it as a rig file a scene character can use.
class RigSetup {
public:
    void draw(Editor &ed);

private:
    enum class Step { Model, Joints, Colliders, Body, Test, Count };
    enum class View { Front, Side, Free };

    void start(Editor &ed, const std::string &path);
    void loadModel(const std::string &path);
    void placeModel();
    void fitModel();
    void stepModel();
    void stepJoints();
    void stepColliders();
    void stepBody();
    void stepTest();
    void preview(Editor &ed);
    void buildList(RenderList &list);
    void runTest(int kind);
    void setJoint(int part, Vec3 p);
    void rebuildRest();
    void finish(Editor &ed, const std::string &path);
    void setView(View v);

    bool mOpen = false;
    bool mInit = false;
    Step mStep = Step::Model;
    View mView = View::Front;
    Rig mRig;
    std::string mPath;        // where the rig was loaded from or saved to
    std::string mError;
    int mCharacter = -1;      // scene character to give the rig to
    Model mModel;             // as read
    ModelLook mLook;
    MeshData mPlaced;         // scaled, turned and moved
    float mHeight = 1.8f;
    bool mRestDirty = true;
    bool mSymmetric = true;
    int mSelected = 0;
    int mDragging = -1;

    Renderer mRenderer;
    Camera mCamera;
    Mesh mModelMesh;
    Mesh mRestMesh;
    std::array<std::vector<Mesh>, kNumParts> mShapeMeshes;
    FileDialog mDialog;
    enum class DialogUse { None, Model, Save, Choose } mDialogUse = DialogUse::None;

    // Test runs.
    Simulator mSim;
    Scene mTestScene;
    SceneDraw mDraw;
    std::string mTestPath;
    int mTestKind = -1;
    float mTestTime = 0.0f;
};

} // namespace rd
