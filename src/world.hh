#pragma once

#include "common/syscalls/syscalls.h"
#include "objects.hh"
#include "physics.hh"
#include <cstdint>

namespace physics {

// Everything one demo simulates. Fixed-size arrays, no dynamic memory.
struct World {
    static constexpr int kMaxSprings = 64;
    static constexpr int kMaxObjects = 32;
    static constexpr uint8_t kInvalid = 255;


    objects::Object objects[kMaxObjects];
    objects::Spring springs[kMaxSprings];
    components::Body bodies[kMaxObjects];
    components::CollisionShape collisionShapes[kMaxObjects];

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

    objects::ObjectId create(psyqo::Vec2 pos) {
        for (int i = 0; i < kMaxObjects; i++) {
            if (objects[i].used) continue;   

            objects[i].used = true;          
            objects[i].pos = pos;
            return {uint8_t(i), objects[i].generation};
        }
        return {kInvalid, 0};               
    }

    bool isValid(const objects::ObjectId obj) const {
        if (obj.index>=kMaxObjects) return false;
        if (!objects[obj.index].used) return false;
        if (obj.generation!=objects[obj.index].generation) return false;

        return true;

    }

    void destroy(objects::ObjectId obj) {
        if (!isValid(obj)) return;
        objects[obj.index].used = false;
        bodies[obj.index].used = false;
        bodies[obj.index].vel ={0.0_fp, 0.0_fp };
        collisionShapes[obj.index].used = false;
        objects[obj.index].generation += 1; 

    }

    void addBody(objects::ObjectId obj, psyqo::FixedPoint<> gravity = kGravity, psyqo::FixedPoint<> mass =1.0_fp){
        if (!isValid(obj)) return;
        bodies[obj.index].used = true;
        bodies[obj.index].type = components::BodyType::Dynamic;
        bodies[obj.index].vel = {0.0_fp ,0.0_fp };
        bodies[obj.index].gravity = gravity;
        bodies[obj.index].invMass = (mass<=0.0_fp) ? 0.0_fp : 1.0_fp / mass;
    }

    void addCircleShape(objects::ObjectId obj, psyqo::FixedPoint<> radius = 9.0_fp,psyqo::FixedPoint<> restitution = 0.75_fp){
        if (!isValid(obj)) return;
        collisionShapes[obj.index].used = true;
        collisionShapes[obj.index].shape = components::ShapeType::Circle;
        collisionShapes[obj.index].restitution = restitution;
        collisionShapes[obj.index].radius = radius;
        
    }

    void addLineShape(objects::ObjectId obj, psyqo::Vec2 pointB = {10.0_fp ,0.0_fp },psyqo::FixedPoint<> restitution = 0.75_fp){
        if (!isValid(obj)) return;
        collisionShapes[obj.index].used = true;
        collisionShapes[obj.index].shape = components::ShapeType::Line;
        collisionShapes[obj.index].restitution = restitution;
        collisionShapes[obj.index].pointB = pointB;
        auto& shape = collisionShapes[obj.index];
        if (!normalize(pointB, shape.dir, shape.len)) shape.len = 0.0_fp;

    }

    bool isStatic(uint8_t i) const {
        return !bodies[i].used || bodies[i].type == components::BodyType::Static;
    }

    void addSpring(objects::ObjectId a, objects::ObjectId b, psyqo::FixedPoint<> stiffness) {
        if (!isValid(a) || !isValid(b) || a.index == b.index) return;

        for (int i = 0; i < kMaxSprings; i++) {
            if (springs[i].used) continue;

            const auto& pa = objects[a.index].pos;
            const auto& pb = objects[b.index].pos;
            springs[i] = {true, a, b, length({pb.x - pa.x, pb.y - pa.y}), stiffness};
            return;
        }
    }

    void applySpring(objects::Spring& s) {
        if (!isValid(s.a) || !isValid(s.b)) {
            s.used = false;
            return;
        }

        const uint8_t i = s.a.index, j = s.b.index;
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

        const auto force = (len - s.target) * s.stiffness;  // positive: too long, pull together
        const psyqo::Vec2 change = {n.x * force, n.y * force};
        if (!staticA) bodies[i].vel += change * bodies[i].invMass;
        if (!staticB) bodies[j].vel -= change * bodies[j].invMass;
    }

    // Circle against circle, split by inverse mass.
    // restitution 1: elastic. 0: both end with the same normal speed.
    void collideCircles(uint8_t i, uint8_t j) {
        auto& objectA = objects[i];
        auto& objectB  = objects[j];
        auto& bodyA = bodies[i];
        auto& bodyB = bodies[j];
        auto& shapeA = collisionShapes[i];
        auto& shapeB  = collisionShapes[j];
        bool staticA = (bodyA.type==components::BodyType::Static || !bodyA.used);
        bool staticB = (bodyB.type==components::BodyType::Static || !bodyB.used);

        const psyqo::Vec2 between = {objectA.pos.x - objectB.pos.x, objectA.pos.y - objectB.pos.y};
        const auto minDist = shapeA.radius + shapeB.radius;
        if (between.x >= minDist || -between.x >= minDist) return;
        if (between.y >= minDist || -between.y >= minDist) return;

        psyqo::Vec2 n;
        psyqo::FixedPoint<> dist;
        if (!normalize(between, n, dist)) {  // same centre: pick any direction
            n = {1.0_fp, 0.0_fp};
            dist = 0.0_fp;
        }
        if (dist >= minDist) return;
        const auto restitution = (shapeA.restitution + shapeB.restitution) / 2;

        const auto invA = staticA ? 0.0_fp : bodyA.invMass;
        const auto invB = staticB ? 0.0_fp : bodyB.invMass;
        const auto total = invA + invB;
        if (total == 0.0_fp) return;

        const auto ShareA = invA / total;
        const auto ShareB = invB / total;   

        // Separate them, The lighter circle moves more.
        const auto overlap = minDist - dist;
        const auto pushA =  overlap * ShareA;
        const auto pushB = overlap * ShareB;
        objectA.pos.x += n.x * pushA;
        objectA.pos.y += n.y * pushA;
        objectB.pos.x -= n.x * pushB;
        objectB.pos.y -= n.y * pushB;

        // Work with the speed of a relative to b.
        const psyqo::Vec2 rel = {bodyA.vel.x - bodyB.vel.x, bodyA.vel.y - bodyB.vel.y};
        const auto vn = dot(rel, n);
        if (vn >= 0.0_fp) return;

        const psyqo::Vec2 tangent = {n.y, -n.x};
        const auto jn = vn * (1.0_fp + restitution);
        const auto jt = dot(rel, tangent) * kFriction;
        const psyqo::Vec2 change = {n.x * jn + tangent.x * jt, n.y * jn + tangent.y * jt};


        bodyA.vel -= change * ShareA;
        bodyB.vel += change * ShareB;
 
    }    

    void collideLine(uint8_t i, uint8_t j) {
        auto& body = bodies[i];
        if (!body.used || body.type == components::BodyType::Static) return;

        auto& pos = objects[i].pos;
        const auto& circle = collisionShapes[i];
        const auto& line = collisionShapes[j];
        const auto radius = circle.radius;

        const psyqo::Vec2 a = objects[j].pos;
        const psyqo::Vec2 b = {a.x + line.pointB.x, a.y + line.pointB.y};

        // Quick rejection: outside the segment's bounding box.
        const bool xUp = a.x < b.x, yUp = a.y < b.y;
        if (pos.x + radius < (xUp ? a.x : b.x)) return;
        if (pos.x - radius > (xUp ? b.x : a.x)) return;
        if (pos.y + radius < (yUp ? a.y : b.y)) return;
        if (pos.y - radius > (yUp ? b.y : a.y)) return;

        const auto& dir = line.dir;
        const auto len = line.len;
        if (len == 0.0_fp) return;

        psyqo::Vec2 rel = {pos.x - a.x, pos.y - a.y};
        const auto along = dot(rel, dir);

        psyqo::Vec2 n;
        psyqo::FixedPoint<> dist;
        if (along > 0.0_fp && along < len) {
            n = {dir.y, -dir.x};
            dist = dot(rel, n);
            if (dist < 0.0_fp) {
                n = {-n.x, -n.y};
                dist = -dist;
            }
        } else {
            if (along >= len) rel = {pos.x - b.x, pos.y - b.y};
            if (!normalize(rel, n, dist)) return;
        }
        if (dist >= radius) return;

        const auto overlap = radius - dist;
        pos.x += n.x * overlap;
        pos.y += n.y * overlap;

        const auto vn = dot(body.vel, n);
        if (vn >= 0.0_fp) return;

        const psyqo::Vec2 tangent = {n.y, -n.x};
        const auto restitution = (circle.restitution + line.restitution) / 2;
        const auto jn = -vn * (1.0_fp + restitution);
        const auto jt = dot(body.vel, tangent) * kFriction;

        body.vel.x += n.x * jn - tangent.x * jt;
        body.vel.y += n.y * jn - tangent.y * jt;
    }

    // Changes a velocity, in pixels per frame. Each axis is capped to avoid passing through walls.
    void push(objects::ObjectId obj, psyqo::FixedPoint<> vx, psyqo::FixedPoint<> vy) {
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

    // Moves an object and stops it.
    void teleport(objects::ObjectId obj, psyqo::Vec2 pos) {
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
            if (collisionShapes[i].shape == components::ShapeType::Circle) circles[circleTotal++] = i;
            else lines[lineTotal++] = i;
        }

        for (int s = 0; s < substeps; s++) {
            for (int i = 0; i < kMaxSprings; i++) {
                if (springs[i].used) applySpring(springs[i]);
            }
            for (int i = 0; i < kMaxObjects; i++) {
                if (!objects[i].used || isStatic(i)) continue;
                bodies[i].integrate(objects[i].pos, substeps, gravityOn);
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

}  // namespace physics