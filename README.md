# PSXics2D

A 2D physics engine for the original PlayStation, built with [PSYQo](https://github.com/pcsx-redux/nugget).

> **Early development.** Expect bugs and API changes. **Rigid bodies are still in progress.**

## Features

- Objects with components: a body and a collision shape
- Circle–circle and circle–line collisions
- Gravity (per body), friction and restitution
- Springs, for chains, ropes, cloth and soft bodies
- Safe object handles, so you can destroy objects at runtime
- Fixed-point math, no dynamic memory

## Building

You need a MIPS toolchain, `make` and nugget in `third_party/nugget`.

```bash
make clean
make BUILD=ReleaseFast
```

## Quick start

```cpp
#include "engine.hh"

using namespace physics;
using namespace psyqo::fixed_point_literals;

World world;
Renderer renderer;

// Once (trig is a psyqo::Trig<>)
renderer.init(trig);
addBox(world, 1, 22, 318, 238);
addBall(world, point(100, 60), 10.0_fp);

// Every frame
world.step();
renderer.draw(gpu(), world);
```

## Objects and components

`create` returns an `ObjectId`, a handle to an empty object. Add what it needs:

```cpp
auto ball = world.create(point(100, 60));
world.addBody(ball);                          // makes it move
world.addCircleShape(ball, 10.0_fp, 0.8_fp);  // radius, restitution

auto floor = world.create(point(20, 200));
world.addLineShape(floor, point(280, 0));     // end point, relative to the object
```

| Object has | Behaviour |
|---|---|
| Shape and body | Moves and collides |
| Shape only | Static wall or bumper |
| Body only | Moves, collides with nothing |


```cpp
world.push(ball, 1.0_fp, -4.0_fp);       // add velocity (capped)
world.teleport(ball, point(50, 50));     // move and stop
world.bodies[ball.index].gravity = 0.5_fp;  // default is 0.125
world.addSpring(ball, other, 0.0025_fp);    // current distance = rest length
world.destroy(ball);
world.isValid(ball);                      // false from now on
```

Check `isValid` before using `bodies` or `collisionShapes` directly.

## Builders

These where mostly used for the demos, but feel free to use them

```cpp
addBall(world, point(60, 60), 8.0_fp);
addPeg(world, point(160, 150), 14.0_fp);                 // static circle
addLine(world, point(20, 180), point(200, 210));
addBox(world, 20, 40, 300, 220);

objects::ObjectId rope[8];
if (addRope(world, point(60, 50), point(12, 0), 8, 3.0_fp, 0.005_fp, rope)) {
    makeStatic(world, rope[0]);
}

objects::ObjectId block[12];                             // 4 x 3 soft block
addGrid(world, point(150, 60), 4, 3, 24, 24, 6.0_fp, 0.0025_fp, block, 0.002_fp);

addBlob(world, trig, point(80, 120), 28, 8);             // round soft body
```

## Demos

`demos.hh` has ten example scenes. The engine does not need it.

| Button | Action |
|---|---|
| Left / Right | Change scene |
| Cross | Kick everything |
| Square | Toggle gravity |
| Triangle | Reset scene |

## Source files

| File | Contents |
|---|---|
| `engine.hh` | Single include for your project |
| `objects.hh` | Handles, objects, springs and components |
| `world.hh` | The simulation |
| `builders.hh` | Ready-made objects and shapes |
| `render.hh` | Drawing |
| `math.hh`, `physics.hh` | Math helpers and constants |
| `demos.hh`, `main.cpp` | Demo program |

## Limits

- 32 objects (lines count too) and 64 springs per world.
- All circles have the same mass.
- There are no screen edges: anything that gets past a wall keeps going.
- The simulation advances per frame, so a lower frame rate means slower motion.

## Known issues

- Some demos run below 60 FPS (around 45) since the move to objects and components.
- The way circles are drawn is somewhat inefficient. I was too lazy to do it better, and I'm going to work on it.

## Roadmap

- [ ] Rigid bodies
- [ ] Sprites and other components
- [ ] Better performance