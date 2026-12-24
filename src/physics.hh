#pragma once

#include "../third_party/nugget/psyqo/fixed-point.hh"

namespace physics {
using namespace psyqo::fixed_point_literals;

// Gravity and velocities are written "per frame"; World divides them by the substep count.
constexpr psyqo::FixedPoint<> kGravity = 0.5_fp;
constexpr psyqo::FixedPoint<> kFriction = 0.004_fp;  // smaller values round to nothing at low speed

// Springs react to where their ends will be this many simulation steps from now.
constexpr int kSpringLookahead = 10;

// --- Screen ---
constexpr int kScreenW = 320;
constexpr int kScreenH = 240;  // covers NTSC.
constexpr int kBugFloorY = 180;  // raised floor for demo 2, so a sinking ball stays visible

}  // namespace physics
