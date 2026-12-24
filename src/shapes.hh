#pragma once

#include <stdint.h>

#include "math.hh"
#include "physics.hh"

namespace shapes {
using namespace psyqo::fixed_point_literals;
using namespace physics;

struct Line {
    psyqo::Vec2 posA = {0.0_fp, 0.0_fp};
    psyqo::Vec2 posB = {0.0_fp, 0.0_fp};
    psyqo::Vec2 dir = {1.0_fp, 0.0_fp};      // unit vector from A to B
    psyqo::Vec2 normal = {0.0_fp, -1.0_fp};  // unit vector, dir turned 90 degrees
    psyqo::FixedPoint<> len = 0.0_fp;

    Line() = default;
    Line(psyqo::Vec2 A, psyqo::Vec2 B) : posA(A), posB(B) {
        psyqo::Vec2 d = {B.x - A.x, B.y - A.y};
        if (!normalize(d, dir, len)) return;
        normal = {dir.y, -dir.x};
    }
};

// How a circle treats the screen edges (levels 1 and 2 of the video).
enum class Edges : uint8_t { None, Naive, Solid };

struct Circle {
    psyqo::Vec2 pos = {0.0_fp, 0.0_fp};
    psyqo::Vec2 vel = {0.0_fp, 0.0_fp};  // pixels per simulation step
    psyqo::FixedPoint<> radius = 9.0_fp;
    psyqo::FixedPoint<> restitution = 0.9_fp;
    Edges edges = Edges::None;
    psyqo::FixedPoint<> floorY = 240.0_fp;  // bottom edge used by the edge bounces
    bool pinned = false;  // never moves (rope and cloth anchors)

    void integrate(psyqo::FixedPoint<> gravity) {
        if (pinned) return;
        vel.y += gravity;
        pos += vel;
    }

    // The "obvious" bounce: flip the speed whenever the circle is past an edge.
    // It does not move the circle back, so it can flip every step and get stuck.
    void collideEdgesNaive() {
        const psyqo::FixedPoint<> right(kScreenW, 0), bottom = floorY;
        if (pos.x < radius || pos.x > right - radius) vel.x = -vel.x * restitution;
        if (pos.y < radius || pos.y > bottom - radius) vel.y = -vel.y * restitution;
    }

    // The fix: only bounce when moving towards the edge, and put the circle back inside.
    void collideEdgesSolid() {
        const psyqo::FixedPoint<> right(kScreenW, 0), bottom = floorY;
        if (pos.x < radius) {
            pos.x = radius;
            if (vel.x < 0.0_fp) vel.x = -vel.x * restitution;
        }
        if (pos.x > right - radius) {
            pos.x = right - radius;
            if (vel.x > 0.0_fp) vel.x = -vel.x * restitution;
        }
        if (pos.y < radius) {
            pos.y = radius;
            if (vel.y < 0.0_fp) vel.y = -vel.y * restitution;
        }
        if (pos.y > bottom - radius) {
            pos.y = bottom - radius;
            if (vel.y > 0.0_fp) vel.y = -vel.y * restitution;
        }
    }

    // A segment has three parts: the two ends and the middle.
    void collideWithLine(const Line& line) {
        if (pinned) return;

        // Cheap rejection: outside the segment's bounding box.
        const bool xUp = line.posA.x < line.posB.x, yUp = line.posA.y < line.posB.y;
        if (pos.x + radius < (xUp ? line.posA.x : line.posB.x)) return;
        if (pos.x - radius > (xUp ? line.posB.x : line.posA.x)) return;
        if (pos.y + radius < (yUp ? line.posA.y : line.posB.y)) return;
        if (pos.y - radius > (yUp ? line.posB.y : line.posA.y)) return;

        psyqo::Vec2 rel = {pos.x - line.posA.x, pos.y - line.posA.y};
        const auto along = dot(rel, line.dir);  // distance along the line

        psyqo::Vec2 n;
        psyqo::FixedPoint<> dist;
        if (along > 0.0_fp && along < line.len) {
            // Middle: use the line's normal, on whichever side the circle is.
            n = line.normal;
            dist = dot(rel, n);
            if (dist < 0.0_fp) {
                n = {-n.x, -n.y};
                dist = -dist;
            }
        } else {
            // Ends: the normal points from the end point to the circle.
            if (along >= line.len) rel = {pos.x - line.posB.x, pos.y - line.posB.y};
            if (!normalize(rel, n, dist)) return;
        }
        if (dist >= radius) return;

        const auto overlap = radius - dist;
        pos.x += n.x * overlap;
        pos.y += n.y * overlap;

        const auto vn = dot(vel, n);
        if (vn >= 0.0_fp) return;  // already moving away

        const psyqo::Vec2 tangent = {n.y, -n.x};
        // Same as "reverse the normal part, keep the sliding part", written as a
        // change to vel so fixed-point rounding cannot eat the sliding speed.
        const auto jn = -vn * (1.0_fp + restitution);
        const auto jt = dot(vel, tangent) * kFriction;

        vel.x += n.x * jn - tangent.x * jt;
        vel.y += n.y * jn - tangent.y * jt;
    }
};

// Circle against circle, both with the same mass.
// restitution 1: they swap normal speeds (elastic). 0: both end with the average.
inline void collideCircles(Circle& a, Circle& b, psyqo::FixedPoint<> restitution) {
    const psyqo::Vec2 between = {a.pos.x - b.pos.x, a.pos.y - b.pos.y};
    if (a.pinned && b.pinned) return;
    const auto minDist = a.radius + b.radius;
    if (between.x >= minDist || -between.x >= minDist) return;
    if (between.y >= minDist || -between.y >= minDist) return;

    psyqo::Vec2 n;
    psyqo::FixedPoint<> dist;
    if (!normalize(between, n, dist)) {  // same centre: pick any direction
        n = {1.0_fp, 0.0_fp};
        dist = 0.0_fp;
    }
    if (dist >= minDist) return;

    // Separate them, half each. A pinned circle stays put, so the other takes it all.
    const auto overlap = minDist - dist;
    const auto pushA = a.pinned ? 0.0_fp : b.pinned ? overlap : overlap / 2;
    const auto pushB = a.pinned ? overlap : b.pinned ? 0.0_fp : overlap / 2;
    a.pos.x += n.x * pushA;
    a.pos.y += n.y * pushA;
    b.pos.x -= n.x * pushB;
    b.pos.y -= n.y * pushB;

    // Work with the speed of a relative to b.
    const psyqo::Vec2 rel = {a.vel.x - b.vel.x, a.vel.y - b.vel.y};
    const auto vn = dot(rel, n);
    if (vn >= 0.0_fp) return;

    const psyqo::Vec2 tangent = {n.y, -n.x};
    const auto jn = vn * (1.0_fp + restitution) / 2;
    const auto jt = dot(rel, tangent) * kFriction / 2;
    const psyqo::Vec2 change = {n.x * jn + tangent.x * jt, n.y * jn + tangent.y * jt};

    if (a.pinned) {
        b.vel += change;
        b.vel += change;
    } else if (b.pinned) {
        a.vel -= change;
        a.vel -= change;
    } else {
        a.vel -= change;
        b.vel += change;
    }
}

struct Spring {
    uint8_t a = 0, b = 0;  // circle indices
    psyqo::FixedPoint<> target = 0.0_fp;
    psyqo::FixedPoint<> stiffness = 0.01_fp;

    void apply(Circle* circles) const {
        Circle& ca = circles[a];
        Circle& cb = circles[b];
        // Predicted positions, so the spring brakes before it overshoots.
        const psyqo::Vec2 d = {(cb.pos.x + cb.vel.x * kSpringLookahead) - (ca.pos.x + ca.vel.x * kSpringLookahead),
                               (cb.pos.y + cb.vel.y * kSpringLookahead) - (ca.pos.y + ca.vel.y * kSpringLookahead)};
        psyqo::Vec2 n;
        psyqo::FixedPoint<> len;
        if (!normalize(d, n, len)) return;

        const auto force = (len - target) * stiffness;  // positive: too long, pull together
        const psyqo::Vec2 change = {n.x * force, n.y * force};
        if (!ca.pinned) ca.vel += change;
        if (!cb.pinned) cb.vel -= change;
    }
};

}  // namespace shapes
