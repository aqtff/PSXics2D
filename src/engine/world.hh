#pragma once

#include <stdint.h>

#include "config.hh"
#include "math.hh"
#include "objects.hh"
#include "psyqo/fixed-point.hh"

namespace engine {
using namespace psyqo::fixed_point_literals;

// Everything one demo simulates. Fixed-size arrays, no dynamic memory.
struct World {
    static constexpr int kMaxSprings = 64;
    static constexpr int kMaxObjects = 32;
    static constexpr uint8_t kInvalid = 255;


    Object objects[kMaxObjects];
    Spring springs[kMaxSprings];
    Body bodies[kMaxObjects];
    CollisionShape collisionShapes[kMaxObjects];

    int substeps = 8;
    bool gravityOn = true;
    bool circlesCollide = true;
    bool screenBounds = true;

    // Sets values to default
    void clear() {
        for (int i = 0; i < kMaxObjects; i++) {
            if (objects[i].used) destroy({uint8_t(i), objects[i].generation});
        }
        for (int i = 0; i < kMaxSprings; i++) springs[i].used = false;
        substeps = 8;
        gravityOn = true;
        circlesCollide = true;
        screenBounds = true;
    }

    ObjectId create(psyqo::Vec2 pos = {0.0_fp,0.0_fp}, psyqo::FixedPoint<> angle = 0.0_fp) {
        for (int i = 0; i < kMaxObjects; i++) {
            if (objects[i].used) continue;   

            objects[i].used = true;          
            objects[i].pos = pos;
            objects[i].angle = angle;
            return {uint8_t(i), objects[i].generation};
        }
        return {kInvalid, 0};               
    }

    bool isValid(const ObjectId obj) const {
        if (obj.index>=kMaxObjects) return false;
        if (!objects[obj.index].used) return false;
        if (obj.generation!=objects[obj.index].generation) return false;

        return true;

    }

    void destroy(ObjectId obj) {
        if (!isValid(obj)) return;
        const uint8_t next = objects[obj.index].generation + 1;

        objects[obj.index] = {};
        bodies[obj.index] = {};
        collisionShapes[obj.index] = {};

        objects[obj.index].generation = next;  // old ids stop being valid
    }

    void addBody(ObjectId obj, psyqo::FixedPoint<> gravity = kGravity, psyqo::FixedPoint<> mass =1.0_fp){
        if (!isValid(obj)) return;
        bodies[obj.index].used = true;
        bodies[obj.index].type = BodyType::Dynamic;
        bodies[obj.index].vel = {0.0_fp ,0.0_fp };
        bodies[obj.index].rimSpeed = 0.0_fp;
        bodies[obj.index].gravity = gravity;
        bodies[obj.index].invMass = (mass<=0.0_fp) ? 0.0_fp : 1.0_fp / mass;
    }

    void addCircleShape(ObjectId obj, psyqo::FixedPoint<> radius = 9.0_fp,psyqo::FixedPoint<> restitution = 0.75_fp){
        if (!isValid(obj)) return;
        collisionShapes[obj.index].used = true;
        collisionShapes[obj.index].shape = ShapeType::Circle;
        collisionShapes[obj.index].restitution = restitution;
        collisionShapes[obj.index].radius = radius;
        
    }

    void addLineShape(ObjectId obj, psyqo::Vec2 pointB = {10.0_fp ,0.0_fp },psyqo::FixedPoint<> restitution = 0.75_fp){
        if (!isValid(obj)) return;
        collisionShapes[obj.index].used = true;
        collisionShapes[obj.index].shape = ShapeType::Line;
        collisionShapes[obj.index].restitution = restitution;
        collisionShapes[obj.index].pointB = pointB;
        auto& shape = collisionShapes[obj.index];
        if (!normalize(pointB, shape.dir, shape.len)) shape.len = 0.0_fp;

    }

    bool isStatic(uint8_t i) const {
        return !bodies[i].used || bodies[i].type == BodyType::Static;
    }

    void addSpring(ObjectId a, ObjectId b, psyqo::FixedPoint<> stiffness) {
        if (!isValid(a) || !isValid(b) || a.index == b.index) return;

        for (int i = 0; i < kMaxSprings; i++) {
            if (springs[i].used) continue;

            const auto& pa = objects[a.index].pos;
            const auto& pb = objects[b.index].pos;
            springs[i] = {true, a, b, length({pb.x - pa.x, pb.y - pa.y}), stiffness};
            return;
        }
    }

    // Pulls or pushes two bodies so their distance gets back to the spring's target length.
    // Only velocities change; positions are updated later by integrate().
    void applySpring(Spring& s) {
        // Remove the spring if one of its ends no longer exists.
        if (!isValid(s.a) || !isValid(s.b)) {
            s.used = false;
            return;
        }
        const uint8_t i = s.a.index, j = s.b.index;

        // Static ends don't move, so their velocity counts as zero.
        const bool staticA = isStatic(i), staticB = isStatic(j);
        const psyqo::Vec2 zero = {0.0_fp, 0.0_fp};
        const psyqo::Vec2 velA = staticA ? zero : bodies[i].vel;
        const psyqo::Vec2 velB = staticB ? zero : bodies[j].vel;
        const auto& posA = objects[i].pos;
        const auto& posB = objects[j].pos;

        // Predicted positions, so the spring brakes before it overshoots.
        const psyqo::Vec2 d = {(posB.x + velB.x * kSpringLookahead) - (posA.x + velA.x * kSpringLookahead),
                            (posB.y + velB.y * kSpringLookahead) - (posA.y + velA.y * kSpringLookahead)};
        psyqo::Vec2 n;
        psyqo::FixedPoint<> len;
        if (!normalize(d, n, len)) return;

        // force > 0: stretched, pull together. force < 0: compressed, push apart.
        const auto force = (len - s.target) * s.stiffness;  // positive: too long, pull together
        const psyqo::Vec2 change = {n.x * force, n.y * force};

        // invMass makes lighter bodies react more.
        if (!staticA) bodies[i].vel += change * bodies[i].invMass;
        if (!staticB) bodies[j].vel -= change * bodies[j].invMass;
    }

    
    // Resolves a collision between two circles: separates them, then changes velocity and spin.
    void collideCircles(uint8_t i, uint8_t j) {
        auto& objectA = objects[i];
        auto& objectB = objects[j];
        auto& bodyA = bodies[i];
        auto& bodyB = bodies[j];
        const auto& shapeA = collisionShapes[i];
        const auto& shapeB = collisionShapes[j];
        const bool staticA = isStatic(i), staticB = isStatic(j);

        // Vector from B's centre to A's centre.
        const psyqo::Vec2 between = {objectA.pos.x - objectB.pos.x, objectA.pos.y - objectB.pos.y};
        const auto minDist = shapeA.radius + shapeB.radius;

        // Cheap check: too far apart on one axis means they can't touch.
        if (between.x >= minDist || -between.x >= minDist) return;
        if (between.y >= minDist || -between.y >= minDist) return;

        psyqo::Vec2 n;
        psyqo::FixedPoint<> dist;
        if (!normalize(between, n, dist)) {  // same centre: pick any direction
            n = {1.0_fp, 0.0_fp};
            dist = 0.0_fp;
        }
        if (dist >= minDist) return;

        // Static bodies behave as if they had infinite mass.
        const auto invA = staticA ? 0.0_fp : bodyA.invMass;
        const auto invB = staticB ? 0.0_fp : bodyB.invMass;
        const auto total = invA + invB;
        if (total == 0.0_fp) return;

        // The lighter circle takes a bigger share of the correction.
        const auto shareA = invA / total;
        const auto shareB = invB / total;

        const auto overlap = minDist - dist;
        objectA.pos.x += n.x * (overlap * shareA);
        objectA.pos.y += n.y * (overlap * shareA);
        objectB.pos.x -= n.x * (overlap * shareB);
        objectB.pos.y -= n.y * (overlap * shareB);

        // Velocity of A as seen from B.
        const psyqo::Vec2 zero = {0.0_fp, 0.0_fp};
        const psyqo::Vec2 velA = staticA ? zero : bodyA.vel;
        const psyqo::Vec2 velB = staticB ? zero : bodyB.vel;
        const psyqo::Vec2 rel = {velA.x - velB.x, velA.y - velB.y};

        const auto vn = dot(rel, n);
        if (vn >= 0.0_fp) return;  // already moving apart

        const psyqo::Vec2 tangent = {n.y, -n.x};
        const auto restitution = (shapeA.restitution + shapeB.restitution) / 2;
        const auto mu = shapeA.friction < shapeB.friction ? shapeA.friction : shapeB.friction;

        // Bounce impulse along the normal (negative here).
        const auto jn = vn * (1.0_fp + restitution);

        // Sliding speed at the contact point: relative movement plus both spins.
        const auto rimA = staticA ? psyqo::FixedPoint<>() : bodyA.rimSpeed;
        const auto rimB = staticB ? psyqo::FixedPoint<>() : bodyB.rimSpeed;
        const auto slip = dot(rel, tangent) + rimA + rimB;

        // How much each body gives way to friction: 3 if it can roll, 1 if not.
        const int kA = bodyA.canRotate ? 3 : 1;
        const int kB = bodyB.canRotate ? 3 : 1;
        const auto give = (kA == kB) ? slip / kA : slip / (shareA * kA + shareB * kB);
        const auto jt = friction(give, -jn, mu);

        const psyqo::Vec2 change = {n.x * jn + tangent.x * jt, n.y * jn + tangent.y * jt};

        if (!staticA) bodyA.vel -= change * shareA;
        if (!staticB) bodyB.vel += change * shareB;

        if (!staticA && bodyA.canRotate) bodyA.rimSpeed -= jt * shareA * 2;
        if (!staticB && bodyB.canRotate) bodyB.rimSpeed -= jt * shareB * 2;
    }

    // Resolves a collision between a moving circle (i) and a line segment (j).
    void collideLine(uint8_t i, uint8_t j) {

        auto& body = bodies[i];
        if (!body.used || body.type == BodyType::Static) return;

        auto& pos = objects[i].pos;
        const auto& circle = collisionShapes[i];
        const auto& line = collisionShapes[j];
        const auto radius = circle.radius;

        const psyqo::Vec2 a = objects[j].pos;
        const psyqo::Vec2 b = {a.x + line.pointB.x, a.y + line.pointB.y};

        // Skip if the circle is outside the segment's bounding box.
        const bool xUp = a.x < b.x, yUp = a.y < b.y;
        if (pos.x + radius < (xUp ? a.x : b.x)) return;
        if (pos.x - radius > (xUp ? b.x : a.x)) return;
        if (pos.y + radius < (yUp ? a.y : b.y)) return;
        if (pos.y - radius > (yUp ? b.y : a.y)) return;

        const auto& dir = line.dir;
        const auto len = line.len;
        if (len == 0.0_fp) return;

        psyqo::Vec2 rel = {pos.x - a.x, pos.y - a.y};

        // Distance travelled along the line, measured from point a.
        const auto along = dot(rel, dir);

        psyqo::Vec2 n;
        psyqo::FixedPoint<> dist;

        // Middle of the segment: the normal is perpendicular to the line.
        if (along > 0.0_fp && along < len) {
            n = {dir.y, -dir.x};
            dist = dot(rel, n);

            // The circle is on the other side: flip the normal towards it.
            if (dist < 0.0_fp) {
                n = {-n.x, -n.y};
                dist = -dist;
            }

        // Past an end: the normal goes from that end point to the circle.
        } else {
            if (along >= len) rel = {pos.x - b.x, pos.y - b.y};
            if (!normalize(rel, n, dist)) return;
        }
        if (dist >= radius) return;

        // Push the circle out so it only touches the line.
        const auto overlap = radius - dist;
        pos.x += n.x * overlap;
        pos.y += n.y * overlap;

        const auto vn = dot(body.vel, n);
        if (vn >= 0.0_fp) return;

        const psyqo::Vec2 tangent = {n.y, -n.x};
        const auto restitution = (circle.restitution + line.restitution) / 2;
        const auto mu = circle.friction < line.friction ? circle.friction : line.friction;

        // Bounce impulse along the normal.
        const auto jn = -vn * (1.0_fp + restitution);

        // Sliding speed of the contact point: centre movement plus spin.
        const auto slip = dot(body.vel, tangent) + body.rimSpeed;

        // Friction impulse. For a solid disc, a third of the slip is enough to stop it.
        const auto jt = friction(body.canRotate ? slip / 3 : slip, jn, mu);

        body.vel.x += n.x * jn - tangent.x * jt;
        body.vel.y += n.y * jn - tangent.y * jt;
        if (body.canRotate) body.rimSpeed -= jt * 2;  // friction also spins the circle
    }

    // Changes a velocity, in pixels per frame. Each axis is capped to avoid passing through walls.
    void push(ObjectId obj, psyqo::FixedPoint<> vx, psyqo::FixedPoint<> vy) {
        if (!isValid(obj) || isStatic(obj.index)) return;
        const auto limit = 3.0_fp / substeps;
        auto& v = bodies[obj.index].vel;
        v.x += vx / (substeps * 2);
        v.y += vy / (substeps * 2);
        if (v.x > limit) v.x = limit;
        if (v.x < -limit) v.x = -limit;
        if (v.y > limit) v.y = limit;
        if (v.y < -limit) v.y = -limit;
    }

    // changes angular velocity, in radians per frame.
    void spin(ObjectId obj, psyqo::FixedPoint<> radiansPerStep) {
        if (!isValid(obj) || isStatic(obj.index)) return;
        bodies[obj.index].rimSpeed += radiansPerStep * collisionShapes[obj.index].radius / substeps;
    }

    // Moves an object and stops it.
    void teleport(ObjectId obj, psyqo::Vec2 pos) {
        if (!isValid(obj)) return;
        objects[obj.index].pos = pos;
        bodies[obj.index].vel = {0.0_fp, 0.0_fp};
    }


    // Advances one video frame.
    void step() {
        // Built once per frame, so the collision loops skip empty slots.
        uint8_t circles[kMaxObjects];
        uint8_t lines[kMaxObjects];
        int circleTotal = 0, lineTotal = 0;
        for (int i = 0; i < kMaxObjects; i++) {
            if (!objects[i].used || !collisionShapes[i].used) continue;
            if (collisionShapes[i].shape == ShapeType::Circle) circles[circleTotal++] = i;
            else lines[lineTotal++] = i;
        }

        for (int s = 0; s < substeps; s++) {
            for (int i = 0; i < kMaxSprings; i++) {
                if (springs[i].used) applySpring(springs[i]);
            }
            for (int i = 0; i < kMaxObjects; i++) {
                if (!objects[i].used || isStatic(i)) continue;
                bodies[i].integrate(objects[i].pos, objects[i].angle, collisionShapes[i].radius, substeps, gravityOn);
            }
            if (circlesCollide) {
                for (int a = 0; a < circleTotal; a++) {
                    for (int b = a + 1; b < circleTotal; b++) collideCircles(circles[a], circles[b]);
                }
            }
            for (int a = 0; a < circleTotal; a++) {
                for (int b = 0; b < lineTotal; b++) collideLine(circles[a], lines[b]);
            }
        }
    }
};

}  // namespace engine