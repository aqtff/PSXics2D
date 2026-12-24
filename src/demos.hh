#pragma once

#include "../third_party/nugget/psyqo/trigonometry.hh"
#include "builders.hh"

// Sandbox scenes. Each setup function receives an empty World.
namespace demos {
using namespace psyqo::fixed_point_literals;
using physics::World;

inline psyqo::Vec2 at(int x, int y) { return physics::point(x, y); }
inline void addSegment(World& w, int x1, int y1, int x2, int y2) { w.addLine(at(x1, y1), at(x2, y2)); }
inline void addBox(World& w) { physics::addBox(w, 1, 22, 318, 238); }
inline void addPeg(World& w, int x, int y, int radius) { w.addPinned(at(x, y), psyqo::FixedPoint<>(radius, 0)); }
inline void addJelly(World& w, psyqo::Trig<>& trig, int x, int y, psyqo::Vec2 velocity, int ring = 8, int size = 28) {
    physics::addBlob(w, trig, at(x, y), size, ring, velocity);
}

inline void ballPit(World& w, psyqo::Trig<>&) {
    addBox(w);
    addSegment(w, 1, 180, 60, 237);
    addSegment(w, 318, 180, 259, 237);
    addPeg(w, 100, 150, 14);
    addPeg(w, 220, 150, 14);
    for (int i = 0; i < 24; i++) {
        const psyqo::FixedPoint<> radius(7 + (i % 3) * 2, 0);
        w.addCircle(at(30 + (i % 8) * 37, 46 + (i / 8) * 28), radius, {i % 2 ? 1.0_fp : -1.0_fp, 0.0_fp}, 0.8_fp);
    }
    w.pairRestitution = 0.75_fp;
}

// Balls run down the ramps; main.cpp lifts them back to the top.
inline void marbleRun(World& w, psyqo::Trig<>&) {
    addBox(w);
    addSegment(w, 1, 70, 200, 100);
    addSegment(w, 318, 125, 120, 155);
    addSegment(w, 1, 180, 170, 205);
    addSegment(w, 1, 222, 318, 237);
    addPeg(w, 260, 88, 9);
    addPeg(w, 60, 130, 9);
    addPeg(w, 250, 190, 9);
    for (int i = 0; i < 12; i++) {
        w.addCircle(at(16 + (i % 6) * 24, 36 + (i / 6) * 18), 7.0_fp);
    }
    w.pairRestitution = 0.75_fp;
}

// A net of springs hung between two anchors catches falling balls.
inline void trampoline(World& w, psyqo::Trig<>&) {
    addBox(w);
    addSegment(w, 1, 100, 45, 145);
    addSegment(w, 318, 100, 275, 145);
    const int net = physics::addRope(w, at(50, 150), at(20, 0), 12, 3.0_fp, 0.025_fp);
    w.circles[net].pinned = w.circles[net + 11].pinned = true;
    for (int i = 0; i < 10; i++) {
        w.addCircle(at(75 + (i % 5) * 42 + (i / 5) * 12, 45 + (i / 5) * 30), 10.0_fp);
    }
    w.pairRestitution = 0.75_fp;
}

inline void jellyPlayground(World& w, psyqo::Trig<>& trig) {
    addBox(w);
    addSegment(w, 1, 120, 120, 165);
    addSegment(w, 318, 150, 200, 195);
    addJelly(w, trig, 55, 60, {1.0_fp, 0.0_fp});
    addJelly(w, trig, 250, 65, {-1.0_fp, 0.0_fp});
    for (int i = 0; i < 5; i++) w.addCircle(at(110 + i * 24, 40), 8.0_fp);
    w.pairRestitution = 0.5_fp;
}

// A ball on a chain swings into a pyramid of balls on a shelf.
inline void wreckingBall(World& w, psyqo::Trig<>&) {
    addBox(w);
    addSegment(w, 168, 160, 250, 160);
    addSegment(w, 90, 238, 160, 205);
    addSegment(w, 160, 205, 230, 238);
    const int chain = physics::addRope(w, at(160, 32), at(-22, 0), 6, 3.0_fp, 0.03_fp);
    w.circles[chain].pinned = true;
    w.circles[chain].radius = 4.0_fp;
    w.circles[chain + 5].radius = 14.0_fp;
    for (int row = 0; row < 3; row++) {
        for (int i = 0; i < 3 - row; i++) {
            w.addCircle(at(180 + row * 10 + i * 19, 151 - row * 17), 9.0_fp);
        }
    }
    w.pairRestitution = 0.75_fp;
}

inline void zeroG(World& w, psyqo::Trig<>& trig) {
    w.gravityOn = false;
    addBox(w);
    addSegment(w, 160, 95, 195, 130);
    addSegment(w, 195, 130, 160, 165);
    addSegment(w, 160, 165, 125, 130);
    addSegment(w, 125, 130, 160, 95);
    physics::addGrid(w, at(30, 45), 4, 3, 24, 24, 6.0_fp, 0.01_fp, 0.008_fp, {1.25_fp, 0.75_fp});
    for (int i = 0; i < 3; i++) {  // spinning dumbbells
        const int x = 225 + i * 28;
        const int a = w.addCircle(at(x, 50), 7.0_fp, {-1.0_fp, 1.0_fp}, 1.0_fp);
        const int b = w.addCircle(at(x, 80), 7.0_fp, {0.5_fp, 1.0_fp}, 1.0_fp);
        w.addSpring(a, b, 0.01_fp);
    }
}

// A hanging sheet, pushed sideways so it swings.
inline void cloth(World& w, psyqo::Trig<>&) {
    const int sheet = physics::addGrid(w, at(76, 60), 7, 4, 28, 24, 2.0_fp, 0.007_fp, 0.0_fp, {1.5_fp, 0.0_fp});
    for (int x = 0; x < 7; x += 3) {
        w.circles[sheet + x].pinned = true;
    }
    w.pairRestitution = 0.75_fp;
}

// Three swinging ropes that hit each other and a floor full of balls.
inline void ropes(World& w, psyqo::Trig<>&) {
    addBox(w);
    for (int rope = 0; rope < 3; rope++) {
        const auto step = at((1 - rope) * 12, rope == 1 ? 14 : 3);
        const int first = physics::addRope(w, at(50 + rope * 110, 36), step, 8, 4.0_fp, 0.02_fp);
        w.circles[first].pinned = true;
    }
    for (int i = 0; i < 8; i++) w.addCircle(at(30 + i * 37, 220), 10.0_fp);
    w.pairRestitution = 0.75_fp;
}

// A square lattice of nodes, braced with both diagonals. spin tilts it as it falls.
inline void addBlock(World& w, int x, int y, int side, int gap, psyqo::FixedPoint<> spin) {
    const int first = w.circleCount;
    for (int row = 0; row < side; row++) {
        for (int col = 0; col < side; col++) {
            const psyqo::Vec2 velocity = {spin * (side - 1 - row), spin * col};
            const int n = w.addCircle(at(x + col * gap, y + row * gap), 4.0_fp, velocity);
            if (col > 0) w.addSpring(n - 1, n, 0.008_fp);
            if (row > 0) w.addSpring(n - side, n, 0.008_fp);
            if (row > 0 && col > 0) {
                w.addSpring(n - side - 1, n, 0.008_fp);
                w.addSpring(first + (row - 1) * side + col, n - 1, 0.008_fp);
            }
        }
    }
}

// A big and a small jelly cube falling onto the floor.
inline void softBodies(World& w, psyqo::Trig<>&) {
    addBox(w);
    addBlock(w, 40, 60, 4, 24, 0.35_fp);
    addBlock(w, 220, 50, 3, 24, -0.5_fp);
    w.pairRestitution = 0.75_fp;
}

struct Demo {
    const char* title;
    void (*setup)(World&, psyqo::Trig<>&);
};

enum { kBallPit, kMarbleRun, kTrampoline, kJelly, kWrecking, kZeroG, kCloth, kRopes, kSoftBodies, kDemoCount };

constexpr Demo kDemos[kDemoCount] = {
    {"1 - Ball Pit", ballPit},           {"2 - Marble Machine", marbleRun},
    {"3 - Trampoline Net", trampoline},  {"4 - Jelly Playground", jellyPlayground},
    {"5 - Wrecking Ball", wreckingBall}, {"6 - Zero-G Chaos", zeroG},
    {"7 - Cloth", cloth},                {"8 - Ropes", ropes},
    {"9 - Soft Bodies", softBodies},
};

inline void load(int index, World& w, psyqo::Trig<>& trig) {
    w.clear();
    w.floorY = 238.0_fp;  // set before any circle is added
    kDemos[index].setup(w, trig);
}

}  // namespace demos
