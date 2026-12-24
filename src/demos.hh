#pragma once

#include "../third_party/nugget/psyqo/trigonometry.hh"
#include "builders.hh"

// Sandbox scenes. Each setup function receives an empty World.
namespace demos {
using namespace psyqo::fixed_point_literals;
using namespace physics;

inline void ballPit(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    addLine(w, point(1, 180), point(60, 237));
    addLine(w, point(318, 180), point(259, 237));
    addPeg(w, point(100, 150), 14.0_fp);
    addPeg(w, point(220, 150), 14.0_fp);
    for (int i = 0; i < 24; i++) {
        const psyqo::FixedPoint<> radius(7 + (i % 3) * 2, 0);
        addBall(w, point(30 + (i % 8) * 37, 46 + (i / 8) * 28), radius, {i % 2 ? 1.0_fp : -1.0_fp, 0.0_fp});
    }
}

// Balls run down the ramps; main.cpp lifts them back to the top.
inline void marbleRun(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    addLine(w, point(1, 70), point(200, 100));
    addLine(w, point(318, 125), point(120, 155));
    addLine(w, point(1, 180), point(170, 205));
    addLine(w, point(1, 222), point(318, 237));
    addPeg(w, point(260, 88), 9.0_fp);
    addPeg(w, point(60, 130), 9.0_fp);
    addPeg(w, point(250, 190), 9.0_fp);
    for (int i = 0; i < 12; i++) {
        addBall(w, point(16 + (i % 6) * 24, 36 + (i / 6) * 18), 7.0_fp);
    }
}

// A net of springs hung between two anchors catches falling balls.
inline void trampoline(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    addLine(w, point(1, 100), point(45, 145));
    addLine(w, point(318, 100), point(275, 145));
    objects::ObjectId net[12];
    if (addRope(w, point(50, 150), point(20, 0), 12, 3.0_fp, 0.00625_fp, net)) {
        makeStatic(w, net[0]);
        makeStatic(w, net[11]);
    }
    for (int i = 0; i < 10; i++) {
        addBall(w, point(75 + (i % 5) * 42 + (i / 5) * 12, 45 + (i / 5) * 30), 10.0_fp);
    }
}

inline void jellyPlayground(World& w, psyqo::Trig<>& trig) {
    addBox(w, 1, 22, 318, 238);
    addLine(w, point(1, 120), point(120, 165));
    addLine(w, point(318, 150), point(200, 195));
    addBlob(w, trig, point(55, 60), 28, 8, {1.0_fp, 0.0_fp});
    addBlob(w, trig, point(250, 65), 28, 8, {-1.0_fp, 0.0_fp});
    for (int i = 0; i < 5; i++) addBall(w, point(110 + i * 24, 40), 8.0_fp, {0.0_fp, 0.0_fp}, 0.5_fp);
}

// A ball on a chain swings into a pyramid of balls on a shelf.
inline void wreckingBall(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    addLine(w, point(168, 160), point(250, 160));
    addLine(w, point(90, 238), point(160, 205));
    addLine(w, point(160, 205), point(230, 238));
    objects::ObjectId chain[6];
    if (addRope(w, point(160, 32), point(-22, 0), 6, 3.0_fp, 0.0075_fp, chain)) {
        makeStatic(w, chain[0]);
        w.collisionShapes[chain[0].index].radius = 4.0_fp;
        w.collisionShapes[chain[5].index].radius = 14.0_fp;
    }
    for (int row = 0; row < 3; row++) {
        for (int i = 0; i < 3 - row; i++) {
            addBall(w, point(180 + row * 10 + i * 19, 151 - row * 17), 9.0_fp);
        }
    }
}

inline void zeroG(World& w, psyqo::Trig<>& trig) {
    w.gravityOn = false;
    addBox(w, 1, 22, 318, 238);
    addLine(w, point(160, 95), point(195, 130));
    addLine(w, point(195, 130), point(160, 165));
    addLine(w, point(160, 165), point(125, 130));
    addLine(w, point(125, 130), point(160, 95));
    objects::ObjectId block[12];
    addGrid(w, point(30, 45), 4, 3, 24, 24, 6.0_fp, 0.0025_fp, block, 0.002_fp, {1.25_fp, 0.75_fp});
    for (int i = 0; i < 3; i++) {  // spinning dumbbells
        const int x = 225 + i * 28;
        const auto a = addBall(w, point(x, 50), 7.0_fp, {-1.0_fp, 1.0_fp}, 1.0_fp);
        const auto b = addBall(w, point(x, 80), 7.0_fp, {0.5_fp, 1.0_fp}, 1.0_fp);
        w.addSpring(a, b, 0.0025_fp);
    }
}

// A hanging sheet, pushed sideways so it swings.
inline void cloth(World& w, psyqo::Trig<>&) {
    objects::ObjectId sheet[28];
    if (addGrid(w, point(76, 60), 7, 4, 28, 24, 2.0_fp, 0.00175_fp, sheet, 0.0_fp, {1.5_fp, 0.0_fp})) {
        for (int x = 0; x < 7; x += 3) makeStatic(w, sheet[x]);
    }
}

// Three swinging ropes that hit each other and a floor full of balls.
inline void ropes(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    for (int rope = 0; rope < 3; rope++) {
        const auto step = point((1 - rope) * 12, rope == 1 ? 14 : 3);
        objects::ObjectId nodes[8];
        if (addRope(w, point(50 + rope * 110, 36), step, 8, 4.0_fp, 0.005_fp, nodes)) makeStatic(w, nodes[0]);
    }
    for (int i = 0; i < 4; i++) addBall(w, point(45 + i * 77, 220), 10.0_fp);
}

// A big and a small jelly falling onto the floor.
inline void softBodies(World& w, psyqo::Trig<>& trig) {
    addBox(w, 1, 22, 318, 238);
    addBlob(w, trig, point(80, 90), 40, 10, {0.35_fp, 0.0_fp});
    addBlob(w, trig, point(240, 75), 28, 8, {-0.5_fp, 0.0_fp});
}

// The second ball has four times the gravity of the first.
inline void twoGravs(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    addBall(w, point(106, 40), 10.0_fp);
    const auto heavy = addBall(w, point(212, 40), 10.0_fp);
    if (w.isValid(heavy)) w.bodies[heavy.index].gravity = 0.5_fp;
}

// A heavy ball (mass 4) rolls into a light one (mass 1).
inline void mass(World& w, psyqo::Trig<>&) {
    addBox(w, 1, 22, 318, 238);
    const auto heavy = addBall(w, point(60, 218), 20.0_fp, {2.0_fp, 0.0_fp}, 0.9_fp);
    addBall(w, point(180, 226), 12.0_fp, {0.0_fp, 0.0_fp}, 0.9_fp);
    if (w.isValid(heavy)) w.bodies[heavy.index].invMass = 0.25_fp;  // 1 / 4
}

struct Demo {
    const char* title;
    void (*setup)(World&, psyqo::Trig<>&);
};

enum { kBallPit, kMarbleRun, kTrampoline, kJelly, kWrecking, kZeroG, kCloth, kRopes, kSoftBodies, kTwoGravs, kMass, kDemoCount};

constexpr Demo kDemos[kDemoCount] = {
    {"1 - Ball Pit", ballPit},           {"2 - Marble Machine", marbleRun},
    {"3 - Trampoline Net", trampoline},  {"4 - Jelly Playground", jellyPlayground},
    {"5 - Wrecking Ball", wreckingBall}, {"6 - Zero-G Chaos", zeroG},
    {"7 - Cloth", cloth},                {"8 - Ropes", ropes},
    {"9 - Soft Bodies", softBodies}, {"10 - Two gravities", twoGravs} , {"11 - Mass", mass}
};

inline void load(int index, World& w, psyqo::Trig<>& trig) {
    w.clear();
    kDemos[index].setup(w, trig);
}

}  // namespace demos