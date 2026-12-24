# PSXics2D

A 2D physics engine for the original PlayStation, built with [PSYQo](https://github.com/pcsx-redux/nugget).

> **Early development.** The project is just getting started: expect bugs and API changes. **Rigid bodies are still in progress and are not available yet.**

## Features

- Circles and line segments
- Circle–circle and circle–line collisions
- Gravity, friction and restitution (bounciness)
- Springs, for chains, ropes, cloth and soft bodies
- Pinned circles for anchors and bumpers

## Building

You need a MIPS toolchain, `make` and [nugget](https://github.com/pcsx-redux/nugget) in `third_party/nugget`.

```
project/
├── Makefile
├── src/            engine, demos and main.cpp
└── third_party/
    └── nugget/
```

Then run `make` from the project root.

## Quick start

```cpp
#include "engine.hh"

using namespace physics;
using namespace psyqo::fixed_point_literals;

World world;
Renderer renderer;

// Once, at startup (trig is a psyqo::Trig<>)
renderer.init(trig);
addBox(world, 1, 22, 318, 238);
world.addCircle(point(100, 60), 10.0_fp);

// Every frame
world.step();
renderer.draw(gpu(), world);
```

## Adding things

Positions are in pixels and velocities in pixels per frame.

### Basic objects

```cpp
// position, radius, velocity, restitution (the last two are optional)
int ball = world.addCircle(point(100, 60), 10.0_fp, {1.5_fp, 0.0_fp}, 0.8_fp);

world.addLine(point(20, 180), point(200, 210));           // wall or ramp
int anchor = world.addPinned(point(160, 40), 4.0_fp);     // never moves
world.addSpring(anchor, ball, 0.02_fp);                   // current distance = rest length
```

### Ready-made shapes

```cpp
// Box outline: left, top, right, bottom
addBox(world, 20, 40, 300, 220);

// Any polygon
const psyqo::Vec2 triangle[] = {point(100, 200), point(160, 140), point(220, 200)};
addPolygon(world, triangle, 3);

// Rope: start, step between nodes, count, radius, stiffness
int rope = addRope(world, point(60, 50), point(12, 0), 8, 3.0_fp, 0.02_fp);
world.circles[rope].pinned = true;

// Grid: origin, columns, rows, spacing x/y, radius, stiffness, diagonal stiffness
addGrid(world, point(150, 60), 4, 3, 24, 24, 6.0_fp, 0.01_fp, 0.008_fp);  // soft block
addGrid(world, point(70, 50), 7, 4, 28, 24, 2.0_fp, 0.007_fp);            // cloth

// Round soft body: centre, size, nodes in the ring
addBlob(world, trig, point(80, 120), 28, 8);
```

A shape that does not fit in the circle limit is not added and returns `-1`.

### Interaction and settings

```cpp
world.push(ball, 1.0_fp, -4.0_fp);      // change velocity
world.teleport(ball, point(50, 50));    // move and stop
world.setBounciness(0.5_fp);
world.gravityOn = false;
world.clear();                          // remove everything, restore defaults
```

By default a world uses 8 substeps, circle collisions and solid screen edges. Change `substeps`, `floorY` and `screenBounds` before adding circles.

## Demos

`demos.hh` has nine scenes that show what the engine can do. It is not needed to use the engine.

| Button | Action |
|---|---|
| Left / Right | Change scene |
| Up / Down | Change bounciness |
| Cross | Kick everything |
| Square | Toggle gravity |
| Triangle | Reset scene |

To add a scene, write a `void myScene(World&, psyqo::Trig<>&)` function, add an identifier before `kDemoCount` and add its entry to `kDemos` in the same position.

## Source files

| File | Contents |
|---|---|
| `engine.hh` | The single include for your project |
| `world.hh` | `World`, the simulation |
| `shapes.hh` | `Line`, `Circle`, `Spring` and collisions |
| `builders.hh` | Ready-made shapes |
| `render.hh` | Drawing |
| `math.hh`, `physics.hh` | Math helpers and constants |
| `demos.hh`, `main.cpp` | Demo program |

## Limits

- 32 circles, 12 lines and 64 springs per world (editable in `world.hh`; keep circles under 256).
- All circles have the same mass.
- Very fast or very small objects can pass through lines.
- Springs that are too stiff make the simulation unstable.

## Known issues
The way circles are drawn is extremely inefficient: each one is built from up to 32 triangles, sent to the GPU one at a time. I was too lazy to do it better, and I'm going to work on it.

## Roadmap
- [ ] Rigid bodies
- [ ] Faster circle rendering
