# CatPhysics

Physics engines behind one interface, each a shared library [CatEngine](https://github.com/Anythingsoup01/CatEngine)
loads at run time. A project picks its 2D and 3D engine (Project Settings > Physics), and a game can switch while it
runs: every body's state is read out of the old world and built again in the new one.

| Backend | Dimension | Engine | Source |
|---|---|---|---|
| `Box2D` | 2D | Box2D v3.2 | `Box2D/vendor/box2d` (submodule) |
| `Jolt` | 3D | Jolt Physics v5.7 | `Jolt/vendor/JoltPhysics` (submodule) |
| `Bullet` | 3D | Bullet Physics 3.25 | `Bullet/vendor/bullet3` (submodule) |
| `PhysX` | 3D | NVIDIA PhysX 5.9.1 (CPU) | `PhysX/vendor/PhysX` (submodule) |
| `Havok` | 3D | Havok Physics | your licensed SDK: `-DHAVOK_SDK_DIR=...` (a skeleton to fill in) |

## The interface

`include/CatPhysics/PhysicsAPI.h`, standard library only: a `Backend` makes `World`s; a world has bodies (static,
kinematic or dynamic; box, sphere, capsule, convex hull or triangle mesh shapes; sensors), steps, reports contacts,
answers raycasts, and takes forces. Interaction layers: a body's `Layer` and `LayerMask`.

A backend library exports `CatPhysicsCreateBackend` and `CatPhysicsApiVersion` (`CATPHYSICS_DECLARE_BACKEND`) and is
added with `catphysics_add_backend(<Name> DIMENSION 2|3 DESCRIPTION ... SOURCES ... LINKS ...)`, which also writes the
`<Name>.physics` manifest CatEngine reads. `-DCATPHYSICS_BUILD_<Name>=OFF` leaves one out.

An engine of your own can also be a class in a game's scripts: implement `CatPhysics::Backend` and `World`, then
`Physics::RegisterEngine("Mine", &engine)` and `Physics::SetEngine(Physics::Dimension::Three, "Mine")`.

## Testing a backend

    CatPhysicsTest build/Physics/Jolt.so

The same checks for each: a box falls and rests, contacts and sensors report, rays hit, forces move, layers filter,
and a body's state carries into a new world.
