// Headless runner: simulates scenes, prints diagnostics and exports animation. Also holds the
// scenarios used to tune and regression-test the behaviours.

#include "anim/Clip.h"
#include "behaviours/BehaviourLibrary.h"
#include "behaviours/Motor.h"
#include "character/Rig.h"
#include "character/StandardCharacter.h"
#include "io/BvhExport.h"
#include "io/SceneIO.h"
#include "sim/Simulator.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <string>

using namespace rd;

namespace {

struct Track {
    float minPelvis = 1e9f;
    float maxTilt = 0;
    float uprightSeconds = 0;
    float finalPelvis = 0;
    float finalTilt = 0;
    Vec3 finalPos = Vec3::sZero();
    // Shake: spin of the parts beyond what a tenth of a second of smoothing keeps, rad/s RMS.
    std::array<Vec3, kNumParts> smoothSpin{};
    double shakeSum = 0;
    int shakeSamples = 0;
};

float tiltOf(const std::array<BodyXform, kNumParts> &parts)
{
    Vec3 axis = (parts[idx(Part::Neck)].pos - parts[idx(Part::Pelvis)].pos).NormalizedOr(Vec3::sAxisY());
    return std::acos(std::clamp(axis.GetY(), -1.0f, 1.0f)) / kDeg;
}

int run(const Scene &scene, bool verbose, const char *bvhPath, Track *result)
{
    Simulator sim;
    sim.reset(scene);
    auto t0 = std::chrono::steady_clock::now();
    std::vector<Track> tracks(scene.characters.size());
    const float dt = 1.0f / float(scene.settings.frameRate);
    while (!sim.atEnd()) {
        sim.stepFrame();
        const FrameState &fs = sim.frames().back();
        for (size_t c = 0; c < fs.characters.size(); ++c) {
            const auto &parts = fs.characters[c];
            Track &t = tracks[c];
            float py = parts[0].pos.GetY();
            float tilt = tiltOf(parts);
            t.minPelvis = std::min(t.minPelvis, py);
            t.maxTilt = std::max(t.maxTilt, tilt);
            if (py > 0.8f * bodyScale(sim.character(int(c))->def()) && tilt < 30.0f)
                t.uprightSeconds += dt;
            t.finalPelvis = py;
            t.finalTilt = tilt;
            t.finalPos = parts[0].pos;
            SimCharacter *sc = sim.character(int(c));
            for (int i = 0; i < kNumParts; ++i) {
                Vec3 w = sc->angularVelocity(Part(i));
                t.smoothSpin[i] += (w - t.smoothSpin[i]) * (1.0f - std::exp(-dt / 0.1f));
                t.shakeSum += (w - t.smoothSpin[i]).LengthSq();
                ++t.shakeSamples;
            }
            if (verbose && sim.frame() % (scene.settings.frameRate / 4) == 0) {
                SimCharacter *ch = sim.character(int(c));
                std::printf("  t=%5.2f c%zu pelvis=(%6.2f %5.2f %6.2f) tilt=%5.1f feet=%d%d hands=%d%d\n",
                            sim.simulatedSeconds(), c, parts[0].pos.GetX(), py, parts[0].pos.GetZ(), tilt,
                            ch->footOnGround(Side::Left), ch->footOnGround(Side::Right),
                            ch->contact(Part::LeftHand).touchingEnvironment,
                            ch->contact(Part::RightHand).touchingEnvironment);
            }
        }
    }
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    for (size_t c = 0; c < tracks.size(); ++c) {
        const Track &t = tracks[c];
        std::printf("  character %zu: upright %.2fs of %.2fs, min pelvis %.2f, max tilt %.0f, final pelvis %.2f "
                    "tilt %.0f at (%.2f, %.2f), shake %.2f\n",
                    c, t.uprightSeconds, scene.frames * dt, t.minPelvis, t.maxTilt, t.finalPelvis, t.finalTilt,
                    t.finalPos.GetX(), t.finalPos.GetZ(), std::sqrt(t.shakeSum / std::max(1, t.shakeSamples)));
    }
    std::printf("  simulated %d frames in %.0f ms (%.1fx real time)\n", scene.frames, ms,
                scene.frames * dt * 1000.0 / ms);
    if (bvhPath) {
        std::string err;
        if (!exportBvh(*characterDefFor(scene.characters[0].rig), sim.frames(), 0, scene.settings.frameRate, 0, scene.frames, bvhPath, &err))
            std::printf("  bvh export failed: %s\n", err.c_str());
        else
            std::printf("  wrote %s\n", bvhPath);
    }
    if (result && !tracks.empty())
        *result = tracks[0];
    return 0;
}

EventDef behaviour(const std::string &name, int start, int end, int track = 0)
{
    EventDef e = makeEvent(EventKind::Behaviour, 0, start, name);
    e.end = end;
    e.track = track;
    return e;
}

EventDef force(int frame, float strength, float rotationDeg, Part part = Part::UpperSpine, float elevation = 90.0f)
{
    EventDef e = makeEvent(EventKind::Force, 0, frame);
    e.params.numbers["Strength"] = strength;
    e.params.numbers["Rotation"] = rotationDeg;
    e.params.numbers["Elevation"] = elevation;
    e.targets = {ObjectRef{ObjectRef::Kind::Character, 0, idx(part)}};
    return e;
}

Scene base(int frames)
{
    Scene s;
    s.frames = frames;
    s.characters.push_back(CharacterInstance{});
    return s;
}

std::map<std::string, std::function<Scene()>> scenarios()
{
    std::map<std::string, std::function<Scene()>> m;
    m["limp"] = [] { return base(180); };
    m["stiff"] = [] {
        Scene s = base(240);
        EventDef e = behaviour("Whole Body Stiffness", 0, 239);
        e.params.numbers["Stiffness"] = 1.0f;
        s.events.push_back(e);
        return s;
    };
    m["stand"] = [] {
        Scene s = base(600);
        s.events.push_back(behaviour("Balance", 0, 599));
        return s;
    };
    m["push-back"] = [] {
        Scene s = base(420);
        s.events.push_back(behaviour("Balance", 0, 419));
        s.events.push_back(force(90, 6.0f, -90.0f));
        return s;
    };
    m["push-front"] = [] {
        Scene s = base(420);
        s.events.push_back(behaviour("Balance", 0, 419));
        s.events.push_back(force(90, 6.0f, 90.0f));
        return s;
    };
    m["push-side"] = [] {
        Scene s = base(420);
        s.events.push_back(behaviour("Balance", 0, 419));
        s.events.push_back(force(90, 6.0f, 0.0f));
        return s;
    };
    m["shove"] = [] {
        Scene s = base(480);
        s.events.push_back(behaviour("Balance", 0, 479, 1));
        s.events.push_back(behaviour("Catch Fall", 0, 479, 0));
        s.events.push_back(force(90, 14.0f, 90.0f));
        return s;
    };
    m["foetal"] = [] {
        Scene s = base(240);
        s.events.push_back(behaviour("Body Foetal", 30, 239));
        return s;
    };
    m["writhe"] = [] {
        Scene s = base(300);
        s.events.push_back(behaviour("Writhe", 1, 299));
        return s;
    };
    m["catchfall"] = [] {
        Scene s = base(240);
        s.events.push_back(behaviour("Catch Fall", 0, 239));
        s.events.push_back(force(30, 10.0f, 90.0f));
        return s;
    };
    m["windmill"] = [] {
        Scene s = base(300);
        s.events.push_back(behaviour("Arms Windmill", 0, 299, 0));
        s.events.push_back(behaviour("Balance", 0, 299, 1));
        return s;
    };
    m["jump"] = [] {
        Scene s = base(300);
        s.events.push_back(behaviour("Balance", 0, 299, 0));
        s.events.push_back(behaviour("Jump", 30, 299, 1));
        return s;
    };
    m["fallback-twist"] = [] {
        Scene s = base(240);
        s.events.push_back(behaviour("Fall Back, Twist And Catch Fall", 0, 239));
        s.events.push_back(force(20, 10.0f, -90.0f));
        return s;
    };
    return m;
}

int selftest()
{
    const CharacterDef &def = standardCharacter();
    int failures = 0;
    std::printf("mass %.1f kg\n", def.totalMass());

    // IK: reach a set of points with each limb and check the forward kinematics land on them.
    for (Side s : {Side::Left, Side::Right}) {
        for (bool arm : {true, false}) {
            Limb l = arm ? armOf(s) : legOf(s);
            Pose pose;
            WorldPose w = forwardKinematics(def, pose);
            Vec3 root = w.pos[idx(l.upper)];
            float sign = s == Side::Left ? 1.0f : -1.0f;
            Vec3 targets[3] = {root + Vec3(0.1f * sign, -0.35f, 0.25f), root + Vec3(0.2f * sign, -0.2f, 0.3f),
                               root + Vec3(0.0f, -0.45f, 0.1f)};
            for (Vec3 t : targets) {
                TwoBoneResult r = solveTwoBone(def, l, w.rot[idx(l.shoulderOrHip)], root, t, Vec3(0, 0, arm ? -1.f : 1.f));
                pose.local[idx(l.upper)] = r.upperLocal;
                pose.local[idx(l.lower)] = r.lowerLocal;
                WorldPose w2 = forwardKinematics(def, pose);
                float err = (w2.pos[idx(l.end)] - t).Length();
                if (err > 0.01f) {
                    std::printf("IK %s %s miss %.3f m\n", s == Side::Left ? "left" : "right", arm ? "arm" : "leg", err);
                    ++failures;
                }
            }
        }
    }

    // Scene round trip.
    Scene s = scenarios()["shove"]();
    Scene back;
    std::string err;
    if (!sceneFromString(back, sceneToString(s), &err) || back.events.size() != s.events.size()) {
        std::printf("scene round trip failed: %s\n", err.c_str());
        ++failures;
    }
    std::printf("%s\n", failures ? "selftest FAILED" : "selftest ok");
    return failures ? 1 : 0;
}

void usage()
{
    std::printf("usage:\n"
                "  redorphin-cli run <scene.json> [--bvh out.bvh] [-v]\n"
                "  redorphin-cli scenario <name|all> [--bvh out.bvh] [--save scene.json] [-v]\n"
                "  redorphin-cli behaviours\n"
                "  redorphin-cli selftest\n");
}

} // namespace

int main(int argc, char **argv)
{
    if (argc < 2) {
        usage();
        return 1;
    }
    std::string cmd = argv[1];
    bool verbose = false;
    const char *bvh = nullptr;
    const char *save = nullptr;
    for (int i = 2; i < argc; ++i) {
        if (!std::strcmp(argv[i], "-v"))
            verbose = true;
        else if (!std::strcmp(argv[i], "--bvh") && i + 1 < argc)
            bvh = argv[++i];
        else if (!std::strcmp(argv[i], "--save") && i + 1 < argc)
            save = argv[++i];
    }

    if (cmd == "selftest")
        return selftest();
    if (cmd == "behaviours") {
        for (const BehaviourInfo &b : behaviourLibrary())
            std::printf("%-34s %-28s %zu variables\n", b.name.c_str(), categoryName(b.category), b.params.size());
        return 0;
    }
    if (cmd == "clip" && argc >= 3) {
        Clip clip;
        std::string err;
        if (!loadBvhClip(standardCharacter(), argv[2], clip, &err)) {
            std::printf("%s\n", err.c_str());
            return 1;
        }
        std::printf("%zu frames at %.1f fps, %.2f s\n", clip.frames.size(), 1.0f / clip.frameTime, clip.duration());
        const CharacterDef &def = standardCharacter();
        for (size_t f : {size_t(0), clip.frames.size() / 2, clip.frames.size() - 1}) {
            WorldPose w = forwardKinematics(def, clip.frames[f]);
            Vec3 r = w.pos[0], l = w.pos[idx(Part::LeftFoot)], rf = w.pos[idx(Part::RightFoot)];
            Vec3 h = w.pointOn(def, Part::Head, def.part(Part::Head).pivot + def.headTopOffset);
            std::printf("  frame %zu: pelvis (%.2f %.2f %.2f) ankles %.2f %.2f head top %.2f\n", f, r.GetX(), r.GetY(),
                        r.GetZ(), l.GetY(), rf.GetY(), h.GetY());
        }
        return 0;
    }
    if (cmd == "run" && argc >= 3) {
        Scene s;
        std::string err;
        if (!loadScene(s, argv[2], &err)) {
            std::printf("%s\n", err.c_str());
            return 1;
        }
        return run(s, verbose, bvh, nullptr);
    }
    if (cmd == "scenario" && argc >= 3) {
        auto all = scenarios();
        std::string name = argv[2];
        for (auto &[n, make] : all) {
            if (name != "all" && name != n)
                continue;
            std::printf("[%s]\n", n.c_str());
            Scene s = make();
            if (save)
                saveScene(s, save);
            run(s, verbose, bvh, nullptr);
        }
        return 0;
    }
    usage();
    return 1;
}
