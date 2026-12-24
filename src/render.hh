#pragma once

#include "../third_party/nugget/psyqo/gpu.hh"
#include "../third_party/nugget/psyqo/primitives/common.hh"
#include "../third_party/nugget/psyqo/primitives/lines.hh"
#include "../third_party/nugget/psyqo/primitives/triangles.hh"
#include "../third_party/nugget/psyqo/trigonometry.hh"
#include "world.hh"

namespace physics {

// Draws any World. Call init once before draw.
class Renderer {
  public:
    void init(psyqo::Trig<>& trig) {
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
        for (int i = 0; i < w.circleCount; i++) {
            drawCircle(gpu, w.circles[i], w.circles[i].pinned ? pinned : palette[i & 3]);
        }
        for (int i = 0; i < w.springCount; i++) {
            drawLine(gpu, w.circles[w.springs[i].a].pos, w.circles[w.springs[i].b].pos, black);
        }
        for (int i = 0; i < w.lineCount; i++) drawLine(gpu, w.lines[i].posA, w.lines[i].posB, black);
    }

  private:
    static constexpr int kSegments = 32;
    psyqo::FixedPoint<> m_cos[kSegments];
    psyqo::FixedPoint<> m_sin[kSegments];

    void drawCircle(psyqo::GPU& gpu, const shapes::Circle& c, psyqo::Color color) {
        psyqo::Prim::Triangle tri(color);
        tri.pointA = c.pos;
        const int stride = c.radius > 8.0_fp ? 1 : 2;
        const psyqo::Vec2 first = {c.pos.x + m_cos[0] * c.radius, c.pos.y + m_sin[0] * c.radius};
        tri.pointC = first;
        for (int i = stride; i <= kSegments; i += stride) {
            const int k = i % kSegments;
            tri.pointB = tri.pointC;
            const psyqo::Vec2 next = {c.pos.x + m_cos[k] * c.radius, c.pos.y + m_sin[k] * c.radius};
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

}  // namespace physics