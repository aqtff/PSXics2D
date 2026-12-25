#pragma once

#include <stdint.h>

#include "config.hh"
#include "math.hh"
#include "objects.hh"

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

    ObjectId create(psyqo::Vec2 pos) {
        for (int i = 0; i < kMaxObjects; i++) {
            if (objects[i].used) continue;   

            objects[i].used = true;          
            objects[i].pos = pos;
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
        objects[obj.index].used = false;
        bodies[obj.index].used = false;
        bodies[obj.index].vel ={0.0_fp, 0.0_fp };
        collisionShapes[obj.index].used = false;
        objects[obj.index].generation += 1; 

    }

    void addBody(ObjectId obj, psyqo::FixedPoint<> gravity = kGravity, psyqo::FixedPoint<> mass =1.0_fp){
        if (!isValid(obj)) return;
        bodies[obj.index].used = true;
        bodies[obj.index].type = BodyType::Dynamic;
        bodies[obj.index].vel = {0.0_fp ,0.0_fp };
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

    // Resolves a collision between two circles: separates them, then changes their velocities.
    void collideCircles(uint8_t i, uint8_t j) {

        // Object components references
        auto& objectA = objects[i];
        auto& objectB  = objects[j];
        auto& bodyA = bodies[i];
        auto& bodyB = bodies[j];
        auto& shapeA = collisionShapes[i];
        auto& shapeB  = collisionShapes[j];
        bool staticA = (bodyA.type==BodyType::Static || !bodyA.used);
        bool staticB = (bodyB.type==BodyType::Static || !bodyB.used);

        // Vector from B's centre to A's centre.
        const psyqo::Vec2 between = {objectA.pos.x - objectB.pos.x, objectA.pos.y - objectB.pos.y};
        const auto minDist = shapeA.radius + shapeB.radius;

        // Cheap check: too far apart on one axis means they can't touch.
        if (between.x >= minDist || -between.x >= minDist) return;
        if (between.y >= minDist || -between.y >= minDist) return;

        psyqo::Vec2 n;
        psyqo::FixedPoint<> dist;

        // n: collision normal (B to A). dist: distance between centres.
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

        // How much of the correction each body takes (heavier takes less).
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

        // Velocity of A as seen from B.
        const psyqo::Vec2 rel = {bodyA.vel.x - bodyB.vel.x, bodyA.vel.y - bodyB.vel.y};
        const auto vn = dot(rel, n);

        // Already moving apart: nothing to bounce
        if (vn >= 0.0_fp) return;

        const psyqo::Vec2 tangent = {n.y, -n.x};
        const auto mu = shapeA.friction < shapeB.friction ? shapeA.friction : shapeB.friction;

        // jn: bounce along the normal. jt: friction along the tangent.
        const auto jn = vn * (1.0_fp + restitution);
        const auto jt = friction(dot(rel, tangent), -jn, mu);
        const psyqo::Vec2 change = {n.x * jn + tangent.x * jt, n.y * jn + tangent.y * jt};


        bodyA.vel -= change * ShareA;
        bodyB.vel += change * ShareB;
 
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
        const auto jt = friction(slip / 3, jn, mu);

        body.vel.x += n.x * jn - tangent.x * jt;
        body.vel.y += n.y * jn - tangent.y * jt;
        body.rimSpeed -= jt * 2;  // friction also spins the circle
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
    void spin(ObjectId obj, psyqo::FixedPoint<> av) {
        if (!isValid(obj) || isStatic(obj.index)) return;
        bodies[obj.index].rimSpeed += av * collisionShapes[obj.index].radius / substeps;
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