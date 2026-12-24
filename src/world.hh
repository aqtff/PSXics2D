#pragma once

#include "shapes.hh"

namespace physics {

// Everything one demo simulates. Fixed-size arrays, no dynamic memory.
struct World {
    static constexpr int kMaxCircles = 32;
    static constexpr int kMaxLines = 12;
    static constexpr int kMaxSprings = 64;

    shapes::Circle circles[kMaxCircles];
    shapes::Line lines[kMaxLines];
    shapes::Spring springs[kMaxSprings];
    int circleCount = 0;
    int lineCount = 0;
    int springCount = 0;

    int substeps = 8;
    bool gravityOn = true;
    bool circlesCollide = true;
    bool screenBounds = true;
    psyqo::FixedPoint<> floorY = 240.0_fp;
    psyqo::FixedPoint<> pairRestitution = 1.0_fp;

    void clear() {
        circleCount = lineCount = springCount = 0;
        substeps = 8;
        gravityOn = true;
        circlesCollide = true;
        screenBounds = true;
        floorY = 240.0_fp;
        pairRestitution = 1.0_fp;
    }

    // velocity is in pixels per frame. Set substeps before adding circles.
    int addCircle(psyqo::Vec2 pos, psyqo::FixedPoint<> radius, psyqo::Vec2 velocity = {0.0_fp, 0.0_fp},
                  psyqo::FixedPoint<> restitution = 0.9_fp) {
        if (circleCount >= kMaxCircles) return -1;
        shapes::Circle c;
        c.pos = pos;
        c.radius = radius;
        c.vel = {velocity.x / substeps, velocity.y / substeps};
        c.restitution = restitution;
        c.edges = screenBounds ? shapes::Edges::Solid : shapes::Edges::None;
        c.floorY = floorY;
        circles[circleCount] = c;
        return circleCount++;
    }

    void addLine(psyqo::Vec2 a, psyqo::Vec2 b) {
        if (lineCount < kMaxLines) lines[lineCount++] = shapes::Line(a, b);
    }

    // The current distance between the two circles becomes the target length.
    void addSpring(int a, int b, psyqo::FixedPoint<> stiffness) {
        if (springCount >= kMaxSprings || a < 0 || b < 0) return;
        shapes::Spring& s = springs[springCount++];
        s.a = a;
        s.b = b;
        s.stiffness = stiffness;
        s.target = length({circles[b].pos.x - circles[a].pos.x, circles[b].pos.y - circles[a].pos.y});
    }

    int addPinned(psyqo::Vec2 pos, psyqo::FixedPoint<> radius) {
        const int n = addCircle(pos, radius);
        if (n >= 0) circles[n].pinned = true;
        return n;
    }

    // Changes a velocity, in pixels per frame. Each axis is capped to avoid passing through walls.
    void push(int i, psyqo::FixedPoint<> vx, psyqo::FixedPoint<> vy) {
        if (i < 0 || i >= circleCount || circles[i].pinned) return;
        const auto limit = 6.0_fp / substeps;
        auto& v = circles[i].vel;
        v.x += vx / substeps;
        v.y += vy / substeps;
        if (v.x > limit) v.x = limit;
        if (v.x < -limit) v.x = -limit;
        if (v.y > limit) v.y = limit;
        if (v.y < -limit) v.y = -limit;
    }

    // Moves a circle and stops it.
    void teleport(int i, psyqo::Vec2 pos) {
        if (i < 0 || i >= circleCount) return;
        circles[i].pos = pos;
        circles[i].vel = {0.0_fp, 0.0_fp};
    }

    void setBounciness(psyqo::FixedPoint<> value) {
        pairRestitution = value;
        for (int i = 0; i < circleCount; i++) circles[i].restitution = value;
    }

    // Advances one video frame.
    void step() {
        const auto gravity = gravityOn ? kGravity / (substeps * substeps) : psyqo::FixedPoint<>();
        for (int s = 0; s < substeps; s++) {
            for (int i = 0; i < springCount; i++) springs[i].apply(circles);
            for (int i = 0; i < circleCount; i++) circles[i].integrate(gravity);
            if (circlesCollide) {
                for (int i = 0; i < circleCount; i++) {
                    for (int j = i + 1; j < circleCount; j++) {
                        shapes::collideCircles(circles[i], circles[j], pairRestitution);
                    }
                }
            }
            for (int i = 0; i < circleCount; i++) {
                shapes::Circle& c = circles[i];
                for (int l = 0; l < lineCount; l++) c.collideWithLine(lines[l]);
                if (c.edges == shapes::Edges::Naive) c.collideEdgesNaive();
                if (c.edges == shapes::Edges::Solid) c.collideEdgesSolid();
            }
        }
    }
};

}  // namespace physics
