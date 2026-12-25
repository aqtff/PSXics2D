#pragma once

#include "psyqo/gpu.hh"
#include "psyqo/primitives/common.hh"
#include "psyqo/primitives/lines.hh"
#include "psyqo/primitives/triangles.hh"

#include "math.hh"
#include "world.hh"

namespace engine {
using namespace psyqo::fixed_point_literals;

// Draws any World. Call init once before draw.
class Renderer {
  public:
    void init() {
        for (int i = 0; i < kSegments; i++) {
            psyqo::Angle a(i * (2048 / kSegments), psyqo::Angle::RAW);
            m_cos[i] = trig.cos(a);
            m_sin[i] = trig.sin(a);
        }
    }

    void draw(psyqo::GPU& gpu, const World& w) {
        const psyqo::Color palette[4] = {{{.r = 0, .g = 135, .b = 81}}, {{.r = 41, .g = 120, .b = 220}},
                                         {{.r = 230, .g = 140, .b = 0}}, {{.r = 150, .g = 60, .b = 170}}};
        const psyqo::Color pinned = {{.r = 200, .g = 40, .b = 40}};
        const psyqo::Color black = {{.r = 0, .g = 0, .b = 0}};
        for (int i = 0; i < World::kMaxObjects; i++) {
            const auto& object = w.objects[i];
            const auto& shape = w.collisionShapes[i];
            if (!object.used || !shape.used) continue;
            if (shape.shape == ShapeType::Circle) {
                drawCircle(gpu, object.pos, shape.radius, w.isStatic(i) ? pinned : palette[i & 3]);
                const auto a = toAngle(object.angle);
                const psyqo::Vec2 edge = {object.pos.x + trig.cos(a) * shape.radius,
                                       object.pos.y + trig.sin(a) * shape.radius};
                drawLine(gpu, object.pos, edge, black);
            } else {
                const psyqo::Vec2 end = {object.pos.x + shape.pointB.x, object.pos.y + shape.pointB.y};
                drawLine(gpu, object.pos, end, black);
            }
        }
        for (int i = 0; i < World::kMaxSprings; i++) {
            const auto& s = w.springs[i];
            if (!s.used || !w.isValid(s.a) || !w.isValid(s.b)) continue;
            drawLine(gpu, w.objects[s.a.index].pos, w.objects[s.b.index].pos, black);
        }
    }

  private:
    static constexpr int kSegments = 32;
    psyqo::FixedPoint<> m_cos[kSegments];
    psyqo::FixedPoint<> m_sin[kSegments];

    void drawCircle(psyqo::GPU& gpu, const psyqo::Vec2& pos, psyqo::FixedPoint<> radius, psyqo::Color color) {
        psyqo::Prim::Triangle tri(color);
        tri.pointA = pos;
        const int stride = radius > 8.0_fp ? 1 : 2;
        const psyqo::Vec2 first = {pos.x + m_cos[0] * radius, pos.y + m_sin[0] * radius};
        tri.pointC = first;
        for (int i = stride; i <= kSegments; i += stride) {
            const int k = i % kSegments;
            tri.pointB = tri.pointC;
            const psyqo::Vec2 next = {pos.x + m_cos[k] * radius, pos.y + m_sin[k] * radius};
            tri.pointC = next;
            gpu.sendPrimitive(tri);
        }
    }

    void drawLine(psyqo::GPU& gpu, const psyqo::Vec2& a, const psyqo::Vec2& b, psyqo::Color color) {
        psyqo::Prim::Line line;
        line.pointA = a;
        line.pointB = b;
        line.setColor(color);
        gpu.sendPrimitive(line);
    }
};

}  // namespace engine