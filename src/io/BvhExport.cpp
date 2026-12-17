#include "io/BvhExport.h"

#include <cmath>
#include <cstdio>
#include <fstream>

namespace rd {

namespace {

constexpr float kScale = 100.0f;

// Euler angles (degrees) for R = Rz * Rx * Ry, the order BVH applies "Zrotation Xrotation Yrotation".
Vec3 eulerZXY(Quat q)
{
    Mat44 m = Mat44::sRotation(q.Normalized());
    float x = std::asin(std::clamp(m(2, 1), -1.0f, 1.0f));
    float y, z;
    if (std::fabs(m(2, 1)) < 0.9999f) {
        y = std::atan2(-m(2, 0), m(2, 2));
        z = std::atan2(-m(0, 1), m(1, 1));
    } else {
        y = 0.0f;
        z = std::atan2(m(1, 0), m(0, 0));
    }
    return Vec3(z, x, y) / kDeg;
}

class Writer {
public:
    Writer(const CharacterDef &def, std::ofstream &out) : mDef(def), mOut(out)
    {
        for (int i = 0; i < kNumParts; ++i)
            if (def.parts[i].parent >= 0)
                mChildren[def.parts[i].parent].push_back(i);
    }

    void hierarchy()
    {
        mOut << "HIERARCHY\n";
        joint(0, 0);
    }

    const std::vector<int> &order() const { return mOrder; }

private:
    void indent(int depth)
    {
        for (int i = 0; i < depth; ++i)
            mOut << "  ";
    }

    void joint(int i, int depth)
    {
        const PartDef &p = mDef.parts[i];
        mOrder.push_back(i);
        indent(depth);
        mOut << (p.parent < 0 ? "ROOT " : "JOINT ") << p.jointName << "\n";
        indent(depth);
        mOut << "{\n";
        Vec3 off = p.parent < 0 ? Vec3::sZero() : (p.pivot - mDef.parts[p.parent].pivot) * kScale;
        indent(depth + 1);
        mOut << "OFFSET " << off.GetX() << " " << off.GetY() << " " << off.GetZ() << "\n";
        indent(depth + 1);
        if (p.parent < 0)
            mOut << "CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation\n";
        else
            mOut << "CHANNELS 3 Zrotation Xrotation Yrotation\n";
        if (mChildren[i].empty()) {
            Vec3 end = (mDef.endEffectorRest(Part(i)) - p.pivot) * kScale;
            if (Part(i) == Part::Head)
                end = mDef.headTopOffset * kScale;
            indent(depth + 1);
            mOut << "End Site\n";
            indent(depth + 1);
            mOut << "{\n";
            indent(depth + 2);
            mOut << "OFFSET " << end.GetX() << " " << end.GetY() << " " << end.GetZ() << "\n";
            indent(depth + 1);
            mOut << "}\n";
        }
        for (int c : mChildren[i])
            joint(c, depth + 1);
        indent(depth);
        mOut << "}\n";
    }

    const CharacterDef &mDef;
    std::ofstream &mOut;
    std::vector<int> mChildren[kNumParts];
    std::vector<int> mOrder;
};

} // namespace

bool exportBvh(const CharacterDef &def, const std::vector<FrameState> &frames, int character, int frameRate,
               int firstFrame, int lastFrame, const std::string &path, std::string *error)
{
    lastFrame = std::min(lastFrame, int(frames.size()) - 1);
    firstFrame = std::clamp(firstFrame, 0, std::max(lastFrame, 0));
    if (frames.empty() || character < 0 || character >= int(frames[0].characters.size())) {
        if (error)
            *error = "nothing to export";
        return false;
    }
    std::ofstream out(path);
    if (!out) {
        if (error)
            *error = "cannot write " + path;
        return false;
    }
    Writer w(def, out);
    w.hierarchy();

    out << "MOTION\nFrames: " << (lastFrame - firstFrame + 1) << "\n";
    char buf[64];
    std::snprintf(buf, sizeof buf, "Frame Time: %.7f\n", 1.0 / double(frameRate));
    out << buf;
    for (int f = firstFrame; f <= lastFrame; ++f) {
        const auto &parts = frames[f].characters[character];
        bool first = true;
        for (int i : w.order()) {
            const PartDef &p = def.parts[i];
            Quat local = p.parent < 0 ? parts[i].rot : parts[p.parent].rot.Conjugated() * parts[i].rot;
            Vec3 e = eulerZXY(local);
            if (p.parent < 0) {
                Vec3 pos = parts[i].pos * kScale;
                std::snprintf(buf, sizeof buf, "%.4f %.4f %.4f ", pos.GetX(), pos.GetY(), pos.GetZ());
                out << buf;
            }
            std::snprintf(buf, sizeof buf, "%s%.4f %.4f %.4f", first ? "" : " ", e.GetX(), e.GetY(), e.GetZ());
            out << buf;
            first = false;
        }
        out << "\n";
    }
    return bool(out);
}

} // namespace rd
