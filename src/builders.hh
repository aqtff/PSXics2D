#pragma once

#include "../third_party/nugget/psyqo/trigonometry.hh"
#include "world.hh"

// Ready-made shapes built from circles, lines and springs.
namespace physics {

inline psyqo::Vec2 point(int x, int y) { return {psyqo::FixedPoint<>(x, 0), psyqo::FixedPoint<>(y, 0)}; }

// Static outline through the points. closed joins the last one to the first.
inline void addPolygon(World& w, const psyqo::Vec2* points, int count, bool closed = true) {
    for (int i = 0; i + 1 < count; i++) w.addLine(points[i], points[i + 1]);
    if (closed && count > 2) w.addLine(points[count - 1], points[0]);
}

inline void addBox(World& w, int left, int top, int right, int bottom) {
    const psyqo::Vec2 p[] = {point(left, top), point(right, top), point(right, bottom), point(left, bottom)};
    addPolygon(w, p, 4);
}

// Returns the first node, or -1 if the whole shape does not fit.
inline int addRope(World& w, psyqo::Vec2 start, psyqo::Vec2 step, int count, psyqo::FixedPoint<> radius,
                   psyqo::FixedPoint<> stiffness) {
    if (w.circleCount + count > World::kMaxCircles) return -1;
    const int first = w.circleCount;
    for (int i = 0; i < count; i++) {
        const int n = w.addCircle({start.x + step.x * i, start.y + step.y * i}, radius);
        if (i > 0) w.addSpring(n - 1, n, stiffness);
    }
    return first;
}

// A grid of nodes. A brace stiffness above zero adds crossed diagonals (soft block).
inline int addGrid(World& w, psyqo::Vec2 origin, int cols, int rows, int spacingX, int spacingY,
                   psyqo::FixedPoint<> radius, psyqo::FixedPoint<> stiffness, psyqo::FixedPoint<> brace = 0.0_fp,
                   psyqo::Vec2 velocity = {0.0_fp, 0.0_fp}) {
    if (w.circleCount + cols * rows > World::kMaxCircles) return -1;
    const int first = w.circleCount;
    for (int y = 0; y < rows; y++) {
        for (int x = 0; x < cols; x++) {
            const psyqo::Vec2 offset = point(x * spacingX, y * spacingY);
            const int n = w.addCircle({origin.x + offset.x, origin.y + offset.y}, radius, velocity);
            if (x > 0) w.addSpring(n - 1, n, stiffness);
            if (y > 0) w.addSpring(n - cols, n, stiffness);
            if (x > 0 && y > 0 && brace > 0.0_fp) {
                w.addSpring(n - cols - 1, n, brace);
                w.addSpring(n - cols, n - 1, brace);
            }
        }
    }
    return first;
}

// A round soft body: a ring around a centre node. Returns the centre.
inline int addBlob(World& w, psyqo::Trig<>& trig, psyqo::Vec2 p, int size, int ring,
                   psyqo::Vec2 velocity = {0.0_fp, 0.0_fp}) {
    if (w.circleCount + ring + 1 > World::kMaxCircles) return -1;
    const psyqo::FixedPoint<> r(size, 0);
    const int centre = w.addCircle(p, 5.0_fp, velocity);
    for (int i = 0; i < ring; i++) {
        psyqo::Angle a(i * 2048 / ring, psyqo::Angle::RAW);
        w.addCircle({p.x + trig.cos(a) * r, p.y + trig.sin(a) * r}, 5.0_fp, velocity);
    }
    for (int i = 0; i < ring; i++) {
        const int n = centre + 1 + i;
        w.addSpring(centre, n, 0.002_fp);
        w.addSpring(n, centre + 1 + (i + 1) % ring, 0.00375_fp);
        w.addSpring(n, centre + 1 + (i + 2) % ring, 0.002_fp);
    }
    return centre;
}

}  // namespace physics