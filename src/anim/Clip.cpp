#include "anim/Clip.h"

#include "core/MathUtil.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>

namespace rd {

Pose Clip::sample(float t, bool loop) const
{
    if (frames.empty())
        return Pose();
    float d = duration();
    if (loop && d > 0.0f)
        t = std::fmod(std::fmod(t, d) + d, d);
    float f = std::clamp(t / frameTime, 0.0f, float(frames.size() - 1));
    int i = std::min(int(f), int(frames.size()) - 2);
    if (i < 0)
        return frames.front();
    float u = f - float(i);
    const Pose &a = frames[i], &b = frames[i + 1];
    Pose p;
    for (int k = 0; k < kNumParts; ++k)
        p.local[k] = slerp(a.local[k], b.local[k], u);
    p.rootPos = a.rootPos + (b.rootPos - a.rootPos) * u;
    return p;
}

namespace {

enum Channel { Xpos, Ypos, Zpos, Xrot, Yrot, Zrot };

struct Joint {
    std::string name;
    int parent = -1;
    Vec3 offset = Vec3::sZero();
    std::vector<Channel> channels;
    int firstChannel = 0;
    bool hasEnd = false;
    Vec3 end = Vec3::sZero();
    std::vector<int> children;
};

class Parser {
public:
    explicit Parser(std::ifstream &in) : mIn(in) {}

    bool parse(std::vector<Joint> &joints, std::vector<std::vector<float>> &frames, float &frameTime, std::string &err)
    {
        if (word() != "HIERARCHY" || word() != "ROOT") {
            err = "not a BVH file";
            return false;
        }
        if (!joint(joints, -1, err))
            return false;
        if (word() != "MOTION" || word() != "Frames:") {
            err = "missing MOTION section";
            return false;
        }
        int count = std::stoi(word());
        if (word() != "Frame" || word() != "Time:") {
            err = "missing frame time";
            return false;
        }
        frameTime = std::stof(word());
        frames.assign(count, std::vector<float>(mChannels));
        for (auto &f : frames)
            for (float &v : f)
                if (!(mIn >> v)) {
                    err = "motion data ends early";
                    return false;
                }
        return true;
    }

private:
    std::string word()
    {
        std::string w;
        mIn >> w;
        return w;
    }

    Vec3 vec()
    {
        float x = 0, y = 0, z = 0;
        mIn >> x >> y >> z;
        return Vec3(x, y, z);
    }

    bool joint(std::vector<Joint> &joints, int parent, std::string &err)
    {
        int index = int(joints.size());
        joints.push_back({});
        joints[index].name = word();
        joints[index].parent = parent;
        if (parent >= 0)
            joints[parent].children.push_back(index);
        if (word() != "{") {
            err = "malformed joint " + joints[index].name;
            return false;
        }
        for (std::string w = word(); w != "}"; w = word()) {
            if (w == "OFFSET") {
                joints[index].offset = vec();
            } else if (w == "CHANNELS") {
                int n = std::stoi(word());
                joints[index].firstChannel = mChannels;
                for (int i = 0; i < n; ++i) {
                    std::string c = word();
                    char axis = char(std::toupper(c[0]));
                    bool pos = c.find("osition") != std::string::npos;
                    joints[index].channels.push_back(Channel((pos ? 0 : 3) + (axis - 'X')));
                }
                mChannels += n;
            } else if (w == "JOINT") {
                if (!joint(joints, index, err))
                    return false;
            } else if (w == "End") {
                word(); // Site
                word(); // {
                word(); // OFFSET
                joints[index].hasEnd = true;
                joints[index].end = vec();
                word(); // }
            } else if (w.empty()) {
                err = "file ends inside " + joints[index].name;
                return false;
            }
        }
        return true;
    }

    std::ifstream &mIn;
    int mChannels = 0;
};

std::string normalised(const std::string &name)
{
    std::string s = name.substr(name.find_last_of(':') == std::string::npos ? 0 : name.find_last_of(':') + 1);
    std::string out;
    for (char c : s)
        if (std::isalnum(uint8_t(c)))
            out += char(std::tolower(uint8_t(c)));
    return out;
}

int findJoint(const std::vector<Joint> &joints, const std::vector<std::string> &names)
{
    for (const std::string &n : names)
        for (int i = 0; i < int(joints.size()); ++i)
            if (normalised(joints[i].name) == n)
                return i;
    return -1;
}

std::vector<std::string> mirrored(const std::vector<std::string> &left)
{
    std::vector<std::string> out;
    for (const std::string &n : left)
        out.push_back(n.rfind("left", 0) == 0 ? "right" + n.substr(4) : "r" + n.substr(1));
    return out;
}

// Frame with y along `up` and x along `side`, made square.
Quat frameOf(Vec3 up, Vec3 side)
{
    Vec3 y = up.NormalizedOr(Vec3::sAxisY());
    Vec3 x = (side - y * side.Dot(y)).NormalizedOr(Vec3::sAxisX());
    Vec3 z = x.Cross(y);
    return Mat44(Vec4(x, 0), Vec4(y, 0), Vec4(z, 0), Vec4(0, 0, 0, 1)).GetQuaternion().Normalized();
}

Quat rotationOf(Channel c, float degrees)
{
    Vec3 axis = c == Xrot ? Vec3::sAxisX() : c == Yrot ? Vec3::sAxisY() : Vec3::sAxisZ();
    return Quat::sRotation(axis, degrees * kDeg);
}

} // namespace

bool loadBvhClip(const CharacterDef &def, const std::string &path, Clip &out, std::string *error)
{
    std::string err;
    auto fail = [&](const std::string &e) {
        if (error)
            *error = e;
        return false;
    };
    std::ifstream in(path);
    if (!in)
        return fail("cannot open " + path);
    std::vector<Joint> joints;
    std::vector<std::vector<float>> data;
    float frameTime = 1.0f / 30.0f;
    try {
        if (!Parser(in).parse(joints, data, frameTime, err))
            return fail(err);
    } catch (const std::exception &) {
        return fail("malformed BVH file");
    }
    if (data.empty() || frameTime <= 0.0f)
        return fail("no frames");
    if (joints.empty() || joints[0].channels.size() < 3)
        return fail("no skeleton to animate");

    // Which joint drives each part.
    std::array<int, kNumParts> map;
    map.fill(-1);
    auto set = [&](Part p, const std::vector<std::string> &names) { map[idx(p)] = findJoint(joints, names); };
    set(Part::Pelvis, {"hips", "hip", "pelvis", "root"});
    set(Part::Neck, {"neck", "lowerneckjoint", "neck1"});
    set(Part::Head, {"head", "upperneckjoint"});
    // Limbs by structure from the hands and ankles up, since the names in between disagree:
    // "LeftShoulder" is the collarbone in some skeletons and the upper arm in others.
    for (Side side : {Side::Left, Side::Right}) {
        auto names = [&](std::vector<std::string> left) { return side == Side::Left ? left : mirrored(left); };
        int hand = findJoint(joints, names({"lefthand", "leftwrist", "leftwristjoint", "lhand", "lwrist"}));
        int ankle = findJoint(joints, names({"leftankle", "leftanklejoint", "leftfoot", "lankle", "lfoot"}));
        Limb arm = armOf(side), leg = legOf(side);
        // Twist and roll helper bones are passed over.
        auto up = [&](int j) {
            j = j >= 0 ? joints[j].parent : -1;
            while (j >= 0 && (normalised(joints[j].name).find("twist") != std::string::npos ||
                              normalised(joints[j].name).find("roll") != std::string::npos))
                j = joints[j].parent;
            return j;
        };
        map[idx(arm.end)] = hand;
        map[idx(arm.lower)] = up(hand);
        map[idx(arm.upper)] = up(up(hand));
        map[idx(arm.shoulderOrHip)] = up(up(up(hand)));
        map[idx(leg.end)] = ankle;
        map[idx(leg.lower)] = up(ankle);
        map[idx(leg.upper)] = up(up(ankle));
    }
    int hips = map[idx(Part::Pelvis)] >= 0 ? map[idx(Part::Pelvis)] : 0;
    map[idx(Part::Pelvis)] = hips;
    // The spine is whatever lies between the hips and the neck.
    if (int neck = map[idx(Part::Neck)]; neck >= 0) {
        std::vector<int> chain;
        for (int j = joints[neck].parent; j >= 0 && j != hips; j = joints[j].parent)
            chain.insert(chain.begin(), j);
        int n = int(chain.size());
        if (n >= 1)
            map[idx(Part::LowerSpine)] = chain.front();
        if (n >= 2)
            map[idx(Part::UpperSpine)] = chain.back();
        if (n >= 3)
            map[idx(Part::MiddleSpine)] = chain[n / 2];
        // Arms straight off the spine have no collarbone.
        for (Part p : {Part::LeftShoulder, Part::RightShoulder})
            if (std::find(chain.begin(), chain.end(), map[idx(p)]) != chain.end() || map[idx(p)] == neck)
                map[idx(p)] = -1;
    }

    // Rest positions, with every rotation at zero.
    std::vector<Vec3> rest(joints.size());
    for (size_t j = 0; j < joints.size(); ++j)
        rest[j] = (joints[j].parent >= 0 ? rest[joints[j].parent] : Vec3::sZero()) + joints[j].offset;
    auto tip = [&](int j) {
        if (joints[j].hasEnd)
            return rest[j] + joints[j].end;
        if (!joints[j].children.empty())
            return rest[joints[j].children.front()];
        return rest[j] + Vec3(0, 1, 0);
    };

    // Turn the clip's skeleton to face the character's way, left along +X; scale by leg length.
    int lHip = map[idx(Part::LeftUpperLeg)], rHip = map[idx(Part::RightUpperLeg)];
    int lKnee = map[idx(Part::LeftLowerLeg)], lAnkle = map[idx(Part::LeftFoot)];
    int rAnkle = map[idx(Part::RightFoot)];
    Quat align = Quat::sIdentity();
    if (lHip >= 0 && rHip >= 0) {
        Vec3 side = horizontal(rest[lHip] - rest[rHip]);
        if (side.LengthSq() > 1e-8f)
            align = rotationBetween(side.Normalized(), Vec3::sAxisX());
    }
    const PartDef &pelvisDef = def.part(Part::Pelvis);
    float ourLeg = (def.part(Part::LeftLowerLeg).pivot - def.part(Part::LeftUpperLeg).pivot).Length() +
                   (def.part(Part::LeftFoot).pivot - def.part(Part::LeftLowerLeg).pivot).Length();
    float scale = 1.0f;
    if (lHip >= 0 && lKnee >= 0 && lAnkle >= 0) {
        float theirs = (rest[lKnee] - rest[lHip]).Length() + (rest[lAnkle] - rest[lKnee]).Length();
        if (theirs > 1e-6f)
            scale = ourLeg / theirs;
    }

    // Each part's rest direction in ours and in theirs, to the next part along the body that the
    // clip drives. The pelvis and chest are matched with a side-to-side line too, so they keep
    // their twist.
    auto next = [&](Part p) -> std::vector<Part> {
        switch (p) {
        case Part::LowerSpine: return {Part::MiddleSpine, Part::UpperSpine, Part::Neck};
        case Part::MiddleSpine: return {Part::UpperSpine, Part::Neck};
        case Part::UpperSpine: return {Part::Neck};
        case Part::Neck: return {Part::Head};
        case Part::Pelvis: return {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine, Part::Neck};
        case Part::LeftShoulder: return {Part::LeftUpperArm};
        case Part::LeftUpperArm: return {Part::LeftForearm};
        case Part::LeftForearm: return {Part::LeftHand};
        case Part::RightShoulder: return {Part::RightUpperArm};
        case Part::RightUpperArm: return {Part::RightForearm};
        case Part::RightForearm: return {Part::RightHand};
        case Part::LeftUpperLeg: return {Part::LeftLowerLeg};
        case Part::LeftLowerLeg: return {Part::LeftFoot};
        case Part::RightUpperLeg: return {Part::RightLowerLeg};
        case Part::RightLowerLeg: return {Part::RightFoot};
        default: return {};
        }
    };
    std::array<Quat, kNumParts> offset;
    offset.fill(Quat::sIdentity());
    for (int i = 0; i < kNumParts; ++i) {
        int j = map[i];
        if (j < 0)
            continue;
        Part p = Part(i);
        Vec3 ours = Vec3::sZero(), theirs = Vec3::sZero();
        bool found = false;
        for (Part n : next(p)) {
            if (map[idx(n)] >= 0) {
                ours = def.part(n).pivot - def.part(p).pivot;
                theirs = rest[map[idx(n)]] - rest[j];
                found = true;
                break;
            }
        }
        if (!found) {
            ours = (p == Part::Head ? def.headTopOffset : def.endEffectorRest(p) - def.part(p).pivot);
            theirs = tip(j) - rest[j];
        }
        theirs = align * theirs;
        if (ours.LengthSq() < 1e-8f || theirs.LengthSq() < 1e-8f)
            continue;
        if (p == Part::Pelvis && lHip >= 0 && rHip >= 0) {
            offset[i] = frameOf(theirs, align * (rest[lHip] - rest[rHip])) *
                        frameOf(ours, def.part(Part::LeftUpperLeg).pivot - def.part(Part::RightUpperLeg).pivot)
                            .Conjugated();
        } else if (p == Part::UpperSpine && map[idx(Part::LeftUpperArm)] >= 0 && map[idx(Part::RightUpperArm)] >= 0) {
            offset[i] = frameOf(theirs, align * (rest[map[idx(Part::LeftUpperArm)]] - rest[map[idx(Part::RightUpperArm)]])) *
                        frameOf(ours, def.part(Part::LeftUpperArm).pivot - def.part(Part::RightUpperArm).pivot)
                            .Conjugated();
        } else {
            offset[i] = rotationBetween(ours.Normalized(), theirs.Normalized());
        }
    }

    // Stand the clip on the ground: its lowest joint on the first frame is taken as floor level,
    // and the pelvis is placed by where the clip's hip joints are, since what sits between them
    // differs from one skeleton to the next.
    bool legs = lHip >= 0 && rHip >= 0 && lAnkle >= 0 && rAnkle >= 0;
    float hipToAnkle = lAnkle >= 0 ? rest[hips].GetY() - rest[lAnkle].GetY() : 0.0f;
    Vec3 ourHips = (def.part(Part::LeftUpperLeg).pivot + def.part(Part::RightUpperLeg).pivot) * 0.5f;
    float ourAnkle = def.part(Part::LeftFoot).pivot.GetY();
    std::vector<Quat> rot(joints.size());
    std::vector<Vec3> pos(joints.size());
    auto pose = [&](const std::vector<float> &v) {
        for (size_t j = 0; j < joints.size(); ++j) {
            const Joint &jt = joints[j];
            Quat local = Quat::sIdentity();
            Vec3 translate = jt.offset;
            bool moved = false;
            Vec3 moveBy = Vec3::sZero();
            for (size_t c = 0; c < jt.channels.size(); ++c) {
                float value = v[jt.firstChannel + c];
                Channel ch = jt.channels[c];
                if (ch <= Zpos) {
                    moved = true;
                    moveBy.SetComponent(int(ch), value);
                } else {
                    local = local * rotationOf(ch, value);
                }
            }
            if (moved)
                translate = moveBy;
            if (jt.parent < 0) {
                rot[j] = local.Normalized();
                pos[j] = translate;
            } else {
                rot[j] = (rot[jt.parent] * local).Normalized();
                pos[j] = pos[jt.parent] + rot[jt.parent] * translate;
            }
        }
    };
    // Many exporters put a reference pose on the first frame or two, somewhere else entirely;
    // leading frames that jump far further than the motion after them are dropped.
    for (int dropped = 0; dropped < 5 && data.size() > 3; ++dropped) {
        std::vector<Vec3> root;
        for (size_t f = 0; f < std::min<size_t>(data.size(), 12); ++f) {
            pose(data[f]);
            root.push_back(pos[hips]);
        }
        std::vector<float> steps;
        for (size_t f = 2; f < root.size(); ++f)
            steps.push_back((root[f] - root[f - 1]).Length() * scale);
        std::nth_element(steps.begin(), steps.begin() + steps.size() / 2, steps.end());
        float jump = (root[1] - root[0]).Length() * scale;
        if (jump < 0.1f || jump < 10.0f * steps[steps.size() / 2])
            break;
        data.erase(data.begin());
    }
    pose(data.front());
    float floor = 1e9f;
    for (int j : map)
        if (j >= 0)
            floor = std::min(floor, pos[j].GetY());
    if (floor > 1e8f)
        floor = pos[hips].GetY() - hipToAnkle;

    out.frameTime = frameTime;
    out.frames.clear();
    out.frames.reserve(data.size());
    Quat alignInv = align.Conjugated();
    for (const auto &v : data) {
        pose(v);
        WorldPose w;
        for (int i = 0; i < kNumParts; ++i) {
            int j = map[i];
            int parent = def.parts[i].parent;
            if (j >= 0)
                w.rot[i] = (align * rot[j] * alignInv * offset[i]).Normalized();
            else
                w.rot[i] = parent >= 0 ? w.rot[parent] : Quat::sIdentity();
        }
        if (legs) {
            Vec3 h = align * ((pos[lHip] + pos[rHip]) * 0.5f - Vec3(0, floor, 0)) * scale + Vec3(0, ourAnkle, 0);
            w.pos[0] = h + w.rot[0] * (pelvisDef.pivot - ourHips);
        } else {
            Vec3 h = align * pos[hips];
            w.pos[0] = Vec3(h.GetX() * scale, scale * (h.GetY() - floor - hipToAnkle) + pelvisDef.pivot.GetY(),
                            h.GetZ() * scale);
        }
        out.frames.push_back(localPose(def, w));
    }
    return true;
}

} // namespace rd
