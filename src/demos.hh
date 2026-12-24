#pragma once

#include "../third_party/nugget/psyqo/trigonometry.hh"
#include "builders.hh"

// Sandbox scenes. Each setup function receives an empty World.
namespace demos {
using namespace psyqo::fixed_point_literals;
using namespace physics;

inline void ballPit(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    w.addLine(point(1, 180), point(60, 237));
    w.addLine(point(318, 180), point(259, 237));
    w.addPinned(point(100, 150), 14.0_fp);
    w.addPinned(point(220, 150), 14.0_fp);
    for (int i = 0; i < 24; i++) {
        const psyqo::FixedPoint<> radius(7 + (i % 3) * 2, 0);
        w.addCircle(point(30 + (i % 8) * 37, 46 + (i / 8) * 28), radius, {i % 2 ? 1.0_fp : -1.0_fp, 0.0_fp}, 0.8_fp);
    }
    w.pairRestitution = 0.75_fp;
}

// Balls run down the ramps; main.cpp lifts them back to the top.
inline void marbleRun(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    w.addLine(point(1, 70), point(200, 100));
    w.addLine(point(318, 125), point(120, 155));
    w.addLine(point(1, 180), point(170, 205));
    w.addLine(point(1, 222), point(318, 237));
    w.addPinned(point(260, 88), 9.0_fp);
    w.addPinned(point(60, 130), 9.0_fp);
    w.addPinned(point(250, 190), 9.0_fp);
    for (int i = 0; i < 12; i++) {
        w.addCircle(point(16 + (i % 6) * 24, 36 + (i / 6) * 18), 7.0_fp);
    }
    w.pairRestitution = 0.75_fp;
}

// A net of springs hung between two anchors catches falling balls.
inline void trampoline(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    w.addLine(point(1, 100), point(45, 145));
    w.addLine(point(318, 100), point(275, 145));
    const int net = addRope(w, point(50, 150), point(20, 0), 12, 3.0_fp, 0.00625_fp);
    w.circles[net].pinned = w.circles[net + 11].pinned = true;
    for (int i = 0; i < 10; i++) {
        w.addCircle(point(75 + (i % 5) * 42 + (i / 5) * 12, 45 + (i / 5) * 30), 10.0_fp);
    }
    w.pairRestitution = 0.75_fp;
}

inline void jellyPlayground(World& w, psyqo::Trig<>& trig) {
    addBox(w, 1, 22, 318, 238);
    w.addLine(point(1, 120), point(120, 165));
    w.addLine(point(318, 150), point(200, 195));
    addBlob(w, trig, point(55, 60), 28, 8, {1.0_fp, 0.0_fp});
    addBlob(w, trig, point(250, 65), 28, 8, {-1.0_fp, 0.0_fp});
    for (int i = 0; i < 5; i++) w.addCircle(point(110 + i * 24, 40), 8.0_fp);
    w.pairRestitution = 0.5_fp;
}

// A ball on a chain swings into a pyramid of balls on a shelf.
inline void wreckingBall(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    w.addLine(point(168, 160), point(250, 160));
    w.addLine(point(90, 238), point(160, 205));
    w.addLine(point(160, 205), point(230, 238));
    const int chain = addRope(w, point(160, 32), point(-22, 0), 6, 3.0_fp, 0.0075_fp);
    w.circles[chain].pinned = true;
    w.circles[chain].radius = 4.0_fp;
    w.circles[chain + 5].radius = 14.0_fp;
    for (int row = 0; row < 3; row++) {
        for (int i = 0; i < 3 - row; i++) {
            w.addCircle(point(180 + row * 10 + i * 19, 151 - row * 17), 9.0_fp);
        }
    }
    w.pairRestitution = 0.75_fp;
}

inline void zeroG(World& w, psyqo::Trig<>& trig) {
    w.gravityOn = false;
    addBox(w, 1, 22, 318, 238);
    w.addLine(point(160, 95), point(195, 130));
    w.addLine(point(195, 130), point(160, 165));
    w.addLine(point(160, 165), point(125, 130));
    w.addLine(point(125, 130), point(160, 95));
    addGrid(w, point(30, 45), 4, 3, 24, 24, 6.0_fp, 0.0025_fp, 0.002_fp, {1.25_fp, 0.75_fp});
    for (int i = 0; i < 3; i++) {  // spinning dumbbells
        const int x = 225 + i * 28;
        const int a = w.addCircle(point(x, 50), 7.0_fp, {-1.0_fp, 1.0_fp}, 1.0_fp);
        const int b = w.addCircle(point(x, 80), 7.0_fp, {0.5_fp, 1.0_fp}, 1.0_fp);
        w.addSpring(a, b, 0.0025_fp);
    }
}

// A hanging sheet, pushed sideways so it swings.
inline void cloth(World& w, psyqo::Trig<>&) {
    const int sheet = addGrid(w, point(76, 60), 7, 4, 28, 24, 2.0_fp, 0.00175_fp, 0.0_fp, {1.5_fp, 0.0_fp});
    for (int x = 0; x < 7; x += 3) {
        w.circles[sheet + x].pinned = true;
    }
    w.pairRestitution = 0.75_fp;
}

// Three swinging ropes that hit each other and a floor full of balls.
inline void ropes(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    for (int rope = 0; rope < 3; rope++) {
        const auto step = point((1 - rope) * 12, rope == 1 ? 14 : 3);
        const int first = addRope(w, point(50 + rope * 110, 36), step, 8, 4.0_fp, 0.005_fp);
        w.circles[first].pinned = true;
    }
    for (int i = 0; i < 8; i++) w.addCircle(point(30 + i * 37, 220), 10.0_fp);
    w.pairRestitution = 0.75_fp;
}

// A square lattice of nodes, braced with both diagonals. spin tilts it as it falls.
// A big and a small jelly falling onto the floor.
inline void softBodies(World& w, psyqo::Trig<>& trig) {
    addBox(w, 1, 22, 318, 238);
    addBlob(w, trig, point(80, 90), 40, 10, {0.35_fp, 0.0_fp});
    addBlob(w, trig, point(240, 75), 28, 8, {-0.5_fp, 0.0_fp});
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