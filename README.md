# PSXics2D

A small 2D physics engine for the original PlayStation, built with [PSYQo](https://github.com/pcsx-redux/nugget).

> **Early development.** Expect bugs and API changes.

## Features

- Multiple independent physics worlds
- Objects built from reusable components (bodies and collision shapes)
- Circle–circle and circle–line collisions
- Per-body gravity, friction and restitution
- Springs for chains, ropes, cloth and soft bodies
- Fixed-point math and fixed-size storage (no dynamic memory allocation)
- A renderer that draws the contents of a world

## How the engine is organised

The engine is split into a few small parts. The main idea is that **a `World` owns the objects and simulation state**, while the renderer reads a world and draws it.

### World

`World` is the central part of the engine. It stores the objects, their components, and the settings used by the simulation. Calling `world.step()` advances that world's simulation by one frame: it applies springs, integrates moving bodies and resolves collisions.

A `World` is an ordinary object, so you can create more than one. Each instance has its own objects, springs and simulation settings; they do not share physics state. This makes it possible to keep several scenes or simulations around and switch between them by choosing which world to update and render.

For example:

```cpp
World menuWorld;
World levelWorld;

// Update and draw whichever world is currently active.
World& activeWorld = levelWorld;
activeWorld.step();
renderer.draw(gpu(), activeWorld);
```

You can reset a world with `clear()` and build its contents again. The engine currently does not provide a scene-file or save/load system; choosing, switching or rebuilding worlds is handled by the game.

### Objects and components

An object starts as an entry in a world's object array. `world.create(position)` returns an `ObjectId`, a small handle used to refer to that object safely.

Objects do not automatically move or collide. Their behaviour comes from the components you attach:

- **Body:** gives an object velocity, gravity and mass-related properties, allowing it to move during the simulation.
- **Collision shape:** defines the geometry used for collision detection. Currently, the supported shapes are circles and line segments.

This lets you create different kinds of objects from the same basic system. For example, a moving ball has both a body and a circle shape, while a stationary peg only needs a circle shape.

```cpp
using namespace engine;
using namespace psyqo::fixed_point_literals;

World world;

// A moving ball.
auto ball = world.create(point(100, 60));
world.addBody(ball);
world.addCircleShape(ball, 10.0_fp, 0.8_fp);

// A static floor: a line shape without a body.
auto floor = world.create(point(20, 200));
world.addLineShape(floor, point(280, 0));
```

The returned `ObjectId` should be checked with `world.isValid(id)` before accessing the object's components directly. `world.destroy(id)` removes an object and invalidates its handle.

### Springs

Springs connect two objects by their `ObjectId`s. When the distance between their endpoints changes from the spring's target length, the spring adjusts their velocities to pull them together or push them apart. They are useful for building ropes, chains, cloth-like grids and soft-body experiments.

```cpp
world.addSpring(ball, anotherBall, 0.0025_fp);
```

The `builders.hh` helpers provide higher-level ways to create common setups, including `addRope`, `addGrid` and `addBlob`.

### Renderer

`Renderer` is separate from the simulation. It does not update physics; it takes a `const World&` and draws the visible collision shapes and springs using the PSYQo GPU API.

Call `renderer.init()` once before drawing, then call `renderer.draw(gpu(), world)` when you want to display a world. Because the renderer receives the world as an argument, the same renderer can draw different world instances.

## Quick start

```cpp
#include "engine.hh"

using namespace engine;
using namespace psyqo::fixed_point_literals;

World world;
Renderer renderer;

// Initialise the renderer once.
renderer.init();

// Create a simple scene.
addBox(world, 1, 22, 318, 238);
addBall(world, point(100, 60), 10.0_fp);

// Every frame.
world.step();
renderer.draw(gpu(), world);
```

## Objects and helpers

You can create objects manually with `create()` and attach components yourself, or use the helpers in `builders.hh`:

```cpp
addBall(world, point(60, 60), 8.0_fp);                 // moving circle
addPeg(world, point(160, 150), 14.0_fp);               // static circle
addLine(world, point(20, 180), point(200, 210));       // line segment
addBox(world, 20, 40, 300, 220);                       // rectangle outline

ObjectId rope[8];
if (addRope(world, point(60, 50), point(12, 0), 8,
           3.0_fp, 0.005_fp, rope)) {
    makeStatic(world, rope[0]);
}

ObjectId block[12];
addGrid(world, point(150, 60), 4, 3, 24, 24,
       6.0_fp, 0.0025_fp, block, 0.002_fp);

addBlob(world, point(80, 120), 28, 8);
```

## Simulation controls

```cpp
world.push(ball, 1.0_fp, -4.0_fp);          // Add velocity (capped).
world.teleport(ball, point(50, 50));        // Move the object and stop it.
world.bodies[ball.index].gravity = 0.5_fp;  // Change this body's gravity.
world.destroy(ball);                        // Remove the object.
world.clear();                              // Reset the world.
```

Gravity and velocities are expressed per frame. The world uses substeps to advance the simulation in smaller increments. The `World` settings also let you toggle gravity and circle–circle collisions for a simulation.

## Source files

| File | Responsibility |
|---|---|
| `engine.hh` | Main include for the engine; gathers the public headers. |
| `world.hh` | World storage, simulation steps, springs and collision resolution. |
| `objects.hh` | Object IDs, objects, bodies, springs and collision-shape definitions. |
| `builders.hh` | Helpers for creating balls, pegs, lines, boxes, ropes, grids and blobs. |
| `render.hh` | Drawing worlds with the PSYQo GPU API. |
| `math.hh` | Fixed-point math helpers, vector operations and trigonometry access. |
| `config.hh` | Shared simulation and screen constants. |

## Building

You need a MIPS toolchain, `make` and nugget in `third_party/nugget`.

```bash
make clean
make BUILD=ReleaseFast
```

## Demos

The demo program contains example scenes showing the engine's features. Use the left and right buttons to switch scenes, Cross to kick the objects, Square to toggle gravity and Triangle to reset the current scene.

## Current limits

- 32 objects and 64 springs per world; line shapes also count as objects.
- Collision shapes are currently limited to circles and line segments.
- Rigid-body rotation, angular velocity and rotational inertia are not implemented yet.
- There is no built-in scene serialization or file-based world loading.
- The simulation advances in frame-based steps, so its speed depends on the game's update rate.

## Roadmap

- [ ] Implement rigid-body rotation, angular velocity and rotational inertia.
- [ ] Add angular collision response, including frictional torque.
- [ ] Improve contact handling and collision stability for stacks of objects.
- [ ] Add more collision shapes, such as boxes and convex polygons.
- [ ] Add broad-phase collision detection to reduce unnecessary collision checks.
- [ ] Improve the renderer's performance and support optional visual components/sprites.
- [ ] Make simulation timing less dependent on the frame rate.
- [ ] Add world/scene serialization so simulations can be saved and loaded.
- [ ] Profile and optimise performance on real PlayStation hardware.
