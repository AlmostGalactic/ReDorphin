#pragma once

#include "character/Pose.h"
#include "sim/Params.h"

#include <optional>

namespace rd {

enum class EventKind { Behaviour, Force, ActivePose, Constraint, Sever, Simulation, Animation, Count };

const char *eventKindName(EventKind k);
bool eventKindFromName(const std::string &s, EventKind &out);
bool isSingleFrame(EventKind k);

enum class SimMode { Full, CollisionWithMomentum, CollisionOnly, None };

// One marker on a character's timeline. All event kinds share this shape; what the values mean
// is described by the schema for the kind (or, for behaviours, by the behaviour library).
struct EventDef {
    EventKind kind = EventKind::Behaviour;
    std::string behaviour; // behaviour library name when kind == Behaviour
    std::string name;
    bool enabled = true;
    int character = 0;
    int track = 0;         // 0 = top track = highest priority
    int start = 1;
    int end = 60;          // inclusive; equal to start for single-frame kinds
    ParamValues params;
    ObjectList targets;    // mass objects; empty means the whole character for behaviours
    std::optional<Pose> pose; // active pose events
    std::string clip;         // animation file, for animation events

    bool activeAt(int frame) const { return enabled && frame >= start && frame <= end; }
};

const std::vector<ParamDef> &eventSchema(EventKind k);

EventDef makeEvent(EventKind kind, int character, int frame, const std::string &behaviour = {});

} // namespace rd
