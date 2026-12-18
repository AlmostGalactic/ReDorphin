#include "sim/Events.h"

#include "behaviours/BehaviourLibrary.h"

namespace rd {

namespace {
const char *kKindNames[] = {"Behaviour", "Force", "ActivePose", "Constraint", "Sever", "Simulation", "Animation"};
}

const char *eventKindName(EventKind k)
{
    return kKindNames[int(k)];
}

bool eventKindFromName(const std::string &s, EventKind &out)
{
    for (int i = 0; i < int(EventKind::Count); ++i) {
        if (s == kKindNames[i]) {
            out = EventKind(i);
            return true;
        }
    }
    return false;
}

bool isSingleFrame(EventKind k)
{
    return k == EventKind::Force || k == EventKind::Sever || k == EventKind::Simulation;
}

ParamValues defaultValues(const std::vector<ParamDef> &defs, unsigned seed)
{
    ParamValues v;
    for (const ParamDef &d : defs) {
        if (d.type == ParamType::Objects)
            v.objects[d.name] = {};
        else
            v.numbers[d.name] = d.randomDefault ? float(1 + seed % 10000) : d.def;
    }
    return v;
}

const std::vector<ParamDef> &eventSchema(EventKind k)
{
    static const std::vector<ParamDef> none;
    static const std::vector<ParamDef> force = {
        pFloat("Strength", 0.01f, 50.0f, 12.0f, "Magnitude of the force (dimensionless)."),
        pFloat("Elevation", 0.0f, 180.0f, 90.0f, "Vertical angle in degrees: 0 up, 90 horizontal, 180 down."),
        pFloat("Rotation", -180.0f, 180.0f, -90.0f, "Horizontal angle in degrees: +90 is +Z, -90 is -Z."),
        pFloat("Relative acceleration", -1.0f, 1.0f, 0.2f,
               "0 uniform; positive builds up gradually, negative hits hard first."),
    };
    static const std::vector<ParamDef> activePose = {
        pFloat("Strength", 0.0f, 100.0f, 1.0f, "1-5 is a subtle influence, 50-100 dominates the motion."),
        pFloat("Blend period", 0.0f, 10.0f, 0.0f, "Seconds to reach full strength."),
    };
    static const std::vector<ParamDef> constraint = {
        pChoice("Type", {"Fixed", "Pin position", "Pin rotation", "Fixed to parent", "Attach bodies"}, 0),
        pBool("Preserve offset", true, "Keep the current offset between constrained objects."),
    };
    static const std::vector<ParamDef> sever = {
        pChoice("Type",
                {"Break joint", "Rejoin", "Break joint, go limp below", "Turn off", "Turn on", "Turn off below",
                 "Turn on below"},
                0),
    };
    static const std::vector<ParamDef> simulation = {
        pChoice("Simulation mode", {"Full physics", "Kinematic, then momentum", "Kinematic with collision", "Off"},
                0),
    };
    static const std::vector<ParamDef> animation = {
        pChoice("Physics", {"Off", "Muscles follow the clip"}, 0,
                "Off plays the clip exactly. With muscles following, the body is simulated and copes with "
                "whatever it meets; a hard knock breaks it away from the clip."),
        pFloat("Strength", 0.0f, 2.0f, 1.0f, "How firmly the muscles follow the clip."),
        pFloat("Hold to clip", 0.0f, 1.0f, 0.7f,
               "How strongly the body is kept on the clip's path, so it can walk or run without falling. "
               "Let go of as soon as it is knocked away."),
        pFloat("Clip start", 0.0f, 600.0f, 0.0f, "Seconds into the clip to start from."),
        pFloat("Speed", 0.05f, 4.0f, 1.0f, "Playback speed."),
        pBool("Loop", false, "Start the clip again when it runs out, instead of holding the last frame."),
        pBool("Match pose", false,
              "Start from the frame of the clip closest to how the character is lying or standing, for "
              "getting up after a fall. Searches from Clip start on."),
        pFloat("Blend in", 0.0f, 2.0f, 0.25f, "Seconds to ease from the character's pose into the clip."),
        pBool("Align to character", true,
              "Play the clip from where the character stands and the way it faces. Off plays it where it was "
              "recorded."),
        pChoice("When it ends", {"Hand over to physics", "Hold last frame"}, 0,
                "Hand over carries the clip's momentum into the simulation. Hold keeps physics off until a "
                "Simulation event turns it back on."),
    };
    switch (k) {
    case EventKind::Animation:
        return animation;
    case EventKind::Force:
        return force;
    case EventKind::ActivePose:
        return activePose;
    case EventKind::Constraint:
        return constraint;
    case EventKind::Sever:
        return sever;
    case EventKind::Simulation:
        return simulation;
    default:
        return none;
    }
}

EventDef makeEvent(EventKind kind, int character, int frame, const std::string &behaviour)
{
    static unsigned counter = 1;
    EventDef e;
    e.kind = kind;
    e.character = character;
    e.start = frame;
    e.end = isSingleFrame(kind) ? frame : frame + 120;
    unsigned seed = (counter++ * 2654435761u) >> 8;
    if (kind == EventKind::Behaviour) {
        e.behaviour = behaviour;
        e.name = behaviour;
        if (const BehaviourInfo *info = findBehaviour(behaviour))
            e.params = defaultValues(info->params, seed);
    } else {
        e.name = eventKindName(kind);
        e.params = defaultValues(eventSchema(kind), seed);
    }
    if (kind == EventKind::Force || kind == EventKind::Constraint)
        e.targets = {ObjectRef{ObjectRef::Kind::Character, character, idx(Part::UpperSpine)}};
    if (kind == EventKind::Sever)
        e.targets = {ObjectRef{ObjectRef::Kind::Character, character, idx(Part::LowerSpine)}};
    return e;
}

} // namespace rd
