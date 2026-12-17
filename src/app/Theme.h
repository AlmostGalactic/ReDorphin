#pragma once

#include <imgui.h>

namespace rd::theme {

void apply(float scale);

constexpr ImU32 kPlayhead = IM_COL32(200, 30, 30, 255);
constexpr ImU32 kSelection = IM_COL32(49, 106, 197, 255);

constexpr ImU32 kBehaviour = IM_COL32(120, 160, 210, 255);
constexpr ImU32 kForce = IM_COL32(215, 110, 100, 255);
constexpr ImU32 kPose = IM_COL32(170, 140, 205, 255);
constexpr ImU32 kConstraint = IM_COL32(215, 180, 100, 255);
constexpr ImU32 kSever = IM_COL32(200, 120, 160, 255);
constexpr ImU32 kSimulation = IM_COL32(140, 185, 120, 255);

// Timeline.
constexpr ImU32 kTrackBg = IM_COL32(255, 255, 255, 255);
constexpr ImU32 kTrackAlt = IM_COL32(246, 246, 246, 255);
constexpr ImU32 kTrackOutside = IM_COL32(222, 222, 222, 255);
constexpr ImU32 kHeaderBg = IM_COL32(232, 232, 232, 255);
constexpr ImU32 kCharacterBg = IM_COL32(214, 220, 230, 255);
constexpr ImU32 kGridLine = IM_COL32(225, 225, 225, 255);
constexpr ImU32 kRowLine = IM_COL32(200, 200, 200, 255);
constexpr ImU32 kRulerBg = IM_COL32(236, 236, 236, 255);
constexpr ImU32 kRulerText = IM_COL32(60, 60, 60, 255);
constexpr ImU32 kRulerTick = IM_COL32(130, 130, 130, 255);
constexpr ImU32 kText = IM_COL32(0, 0, 0, 255);
constexpr ImU32 kTextDim = IM_COL32(100, 100, 100, 255);
constexpr ImU32 kCached = IM_COL32(110, 170, 110, 255);
constexpr ImU32 kBorder = IM_COL32(150, 150, 150, 255);

} // namespace rd::theme
