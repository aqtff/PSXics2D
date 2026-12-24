#include <stdint.h>
 
#include "../third_party/nugget/psyqo/application.hh"
#include "../third_party/nugget/psyqo/font.hh"
#include "../third_party/nugget/psyqo/gpu.hh"
#include "../third_party/nugget/psyqo/scene.hh"
#include "../third_party/nugget/psyqo/simplepad.hh"
#include "../third_party/nugget/psyqo/trigonometry.hh"
 
#include "demos.hh"
#include "engine.hh"
 
namespace {
 
using namespace physics;
using namespace psyqo::fixed_point_literals;
 
//  Application and scene
 
class PhysicsSim final : public psyqo::Application {
    void prepare() override;
    void createScene() override;
 
  public:
    psyqo::Font<> m_font;
    psyqo::Trig<> m_trig;
    psyqo::SimplePad m_input;
};
 
class Scene final : public psyqo::Scene {
    void start(StartReason reason) override;
    void frame() override;
 
    void loadDemo(int index);
    void handleInput();
    bool justPressed(psyqo::SimplePad::Button button);
    void kick();
    void drawText();
 
    const psyqo::Color white = {{.r = 255, .g = 255, .b = 255}};
    Renderer renderer;
 
    // Not pure black: the GPU treats it as transparent in text on some PSYQo versions.
    const psyqo::Color textColor = {{.r = 8, .g = 8, .b = 8}};
 
    World world;
    int demo = 0;
    uint16_t heldButtons = 0;  // buttons that were down last frame
};
 
PhysicsSim physicsSim;
Scene scene;
 
}  // namespace
 
void PhysicsSim::prepare() {
    psyqo::GPU::Configuration config;
    config.set(psyqo::GPU::Resolution::W320)
        .set(psyqo::GPU::VideoMode::NTSC)
        .set(psyqo::GPU::ColorMode::C15BITS)
        .set(psyqo::GPU::Interlace::PROGRESSIVE);
    gpu().initialize(config);
}
 
void PhysicsSim::createScene() {
    m_font.uploadSystemFont(gpu());
    m_input.initialize();
    pushScene(&scene);
}
 
void Scene::start(StartReason reason) {
    renderer.init(physicsSim.m_trig);
    loadDemo(demo);
}
 
void Scene::loadDemo(int index) {
    demo = index;
    demos::load(demo, world, physicsSim.m_trig);
}
 
// True only on the frame the button goes down, so holding it does nothing more.
bool Scene::justPressed(psyqo::SimplePad::Button button) {
    const uint16_t mask = 1 << button;
    const bool down = physicsSim.m_input.isButtonPressed(psyqo::SimplePad::Pad1, button);
    const bool was = heldButtons & mask;
    if (down) heldButtons |= mask;
    else heldButtons &= ~mask;
    return down && !was;
}
 
void Scene::handleInput() {
    const bool left = justPressed(psyqo::SimplePad::Left);
    const bool right = justPressed(psyqo::SimplePad::Right);
    const bool up = justPressed(psyqo::SimplePad::Up);
    const bool down = justPressed(psyqo::SimplePad::Down);
    const bool cross = justPressed(psyqo::SimplePad::Cross);
    const bool square = justPressed(psyqo::SimplePad::Square);
    const bool triangle = justPressed(psyqo::SimplePad::Triangle);
 
    if (left) return loadDemo((demo + demos::kDemoCount - 1) % demos::kDemoCount);
    if (right) return loadDemo((demo + 1) % demos::kDemoCount);
    if (triangle) return loadDemo(demo);
    if (cross) kick();
    if (square) world.gravityOn = !world.gravityOn;
 
}
 
void Scene::kick() {
    for (int i = 0; i < World::kMaxObjects; i++) {
        if (!world.objects[i].used) continue;
        world.push({uint8_t(i), world.objects[i].generation}, i & 1 ? 1.5_fp : -1.5_fp, -4.0_fp);
    }
}
 
void Scene::frame() {
    handleInput();
    world.step();
 
    // The marble machine's lift: from the bottom right back to the top left.
    if (demo == demos::kMarbleRun) {
        for (int i = 0; i < World::kMaxObjects; i++) {
            const auto& object = world.objects[i];
            if (!object.used || world.isStatic(i)) continue;
            if (object.pos.x > 295.0_fp && object.pos.y > 210.0_fp) {
                world.teleport({uint8_t(i), object.generation}, point(16, 36));
            }
        }
    }

    gpu().clear(white);
    renderer.draw(gpu(), world);
    drawText();
}
 
void Scene::drawText() {
    physicsSim.m_font.print(gpu(), demos::kDemos[demo].title, {{.x = 6, .y = 4}}, textColor);
    physicsSim.m_font.print(gpu(), "X:kick SQ:gravity TRI:reset", {{.x = 8, .y = 24}}, textColor);

}
 
int main() { return physicsSim.run(); }