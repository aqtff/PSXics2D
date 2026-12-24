#pragma once

#include "../third_party/nugget/psyqo/trigonometry.hh"
#include "world.hh"

// Ready-made objects and shapes. Mostly used for demos but feel free to use them.
namespace physics {

inline psyqo::Vec2 point(int x, int y) { return {psyqo::FixedPoint<>(x, 0), psyqo::FixedPoint<>(y, 0)}; }

inline int freeObjects(const World& w) {
    int count = 0;
    for (int i = 0; i < World::kMaxObjects; i++) {
        if (!w.objects[i].used) count++;
    }
    return count;
}

// A moving circle. velocity is in the same units as World::push.
inline objects::ObjectId addBall(World& w, psyqo::Vec2 pos, psyqo::FixedPoint<> radius,
                                 psyqo::Vec2 velocity = {0.0_fp, 0.0_fp}, psyqo::FixedPoint<> restitution = 0.75_fp) {
    const auto id = w.create(pos);
    w.addBody(id);
    w.addCircleShape(id, radius, restitution);
    w.push(id, velocity.x, velocity.y);
    return id;
}

// A circle without a body: it never moves.
inline objects::ObjectId addPeg(World& w, psyqo::Vec2 pos, psyqo::FixedPoint<> radius,
                                psyqo::FixedPoint<> restitution = 1.0_fp) {
    const auto id = w.create(pos);
    w.addCircleShape(id, radius, restitution);
    return id;
}

inline objects::ObjectId addLine(World& w, psyqo::Vec2 a, psyqo::Vec2 b, psyqo::FixedPoint<> restitution = 0.75_fp) {
    const auto id = w.create(a);
    w.addLineShape(id, {b.x - a.x, b.y - a.y}, restitution);
    return id;
}

inline void makeStatic(World& w, objects::ObjectId id) {
    if (!w.isValid(id)) return;
    w.bodies[id.index].type = components::BodyType::Static;
    w.bodies[id.index].vel = {0.0_fp, 0.0_fp};
}

// Static outline through the points. closed joins the last one to the first.
inline void addPolygon(World& w, const psyqo::Vec2* points, int count, bool closed = true) {
    for (int i = 0; i + 1 < count; i++) addLine(w, points[i], points[i + 1]);
    if (closed && count > 2) addLine(w, points[count - 1], points[0]);
}

inline void addBox(World& w, int left, int top, int right, int bottom) {
    const psyqo::Vec2 p[] = {point(left, top), point(right, top), point(right, bottom), point(left, bottom)};
    addPolygon(w, p, 4);
}

// nodes must hold count ids. Returns false if the rope does not fit.
inline bool addRope(World& w, psyqo::Vec2 start, psyqo::Vec2 step, int count, psyqo::FixedPoint<> radius,
                    psyqo::FixedPoint<> stiffness, objects::ObjectId* nodes) {
    if (freeObjects(w) < count) return false;
    for (int i = 0; i < count; i++) {
        nodes[i] = addBall(w, {start.x + step.x * i, start.y + step.y * i}, radius);
        if (i > 0) w.addSpring(nodes[i - 1], nodes[i], stiffness);
    }
    return true;
}

// nodes must hold cols * rows ids. A brace stiffness above zero adds crossed diagonals.
inline bool addGrid(World& w, psyqo::Vec2 origin, int cols, int rows, int spacingX, int spacingY,
                    psyqo::FixedPoint<> radius, psyqo::FixedPoint<> stiffness, objects::ObjectId* nodes,
                    psyqo::FixedPoint<> brace = 0.0_fp, psyqo::Vec2 velocity = {0.0_fp, 0.0_fp}) {
    if (freeObjects(w) < cols * rows) return false;
    for (int y = 0; y < rows; y++) {
        for (int x = 0; x < cols; x++) {
            const int n = y * cols + x;
            const psyqo::Vec2 offset = point(x * spacingX, y * spacingY);
            nodes[n] = addBall(w, {origin.x + offset.x, origin.y + offset.y}, radius, velocity);
            if (x > 0) w.addSpring(nodes[n - 1], nodes[n], stiffness);
            if (y > 0) w.addSpring(nodes[n - cols], nodes[n], stiffness);
            if (x > 0 && y > 0 && brace > 0.0_fp) {
                w.addSpring(nodes[n - cols - 1], nodes[n], brace);
                w.addSpring(nodes[n - cols], nodes[n - 1], brace);
            }
        }
    }
    return true;
}

// A round soft body of up to 16 ring nodes. Returns the centre.
inline objects::ObjectId addBlob(World& w, psyqo::Trig<>& trig, psyqo::Vec2 p, int size, int ring,
                                 psyqo::Vec2 velocity = {0.0_fp, 0.0_fp}) {
    if (ring > 16 || freeObjects(w) < ring + 1) return {World::kInvalid, 0};
    const psyqo::FixedPoint<> r(size, 0);
    const auto centre = addBall(w, p, 5.0_fp, velocity);
    objects::ObjectId nodes[16];
    for (int i = 0; i < ring; i++) {
        psyqo::Angle a(i * 2048 / ring, psyqo::Angle::RAW);
        nodes[i] = addBall(w, {p.x + trig.cos(a) * r, p.y + trig.sin(a) * r}, 5.0_fp, velocity);
    }
    for (int i = 0; i < ring; i++) {
        w.addSpring(centre, nodes[i], 0.002_fp);
        w.addSpring(nodes[i], nodes[(i + 1) % ring], 0.00375_fp);
        w.addSpring(nodes[i], nodes[(i + 2) % ring], 0.002_fp);
    }
    return centre;
}

}  // namespace physics