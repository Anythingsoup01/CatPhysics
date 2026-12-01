// CatPhysicsTest <backend library>: the same checks for every backend.
#include <CatPhysics/PhysicsAPI.h>

#include <cmath>
#include <cstdio>
#include <dlfcn.h>

using namespace CatPhysics;

static int s_Failed = 0;
#define CHECK(cond, ...)                                                                                                 \
  do {                                                                                                                   \
    if (!(cond)) {                                                                                                       \
      ++s_Failed;                                                                                                        \
      std::printf("  FAIL line %d: %s  ", __LINE__, #cond);                                                              \
      std::printf(__VA_ARGS__);                                                                                          \
      std::printf("\n");                                                                                                 \
    }                                                                                                                    \
  } while (0)

int main(int argc, char **argv) {
  if (argc < 2) {
    std::printf("usage: CatPhysicsTest <backend.so>\n");
    return 2;
  }
  void *library = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
  if (!library) {
    std::printf("can't load %s: %s\n", argv[1], dlerror());
    return 2;
  }
  auto version = (uint32_t (*)())dlsym(library, "CatPhysicsApiVersion");
  auto create = (Backend * (*)()) dlsym(library, "CatPhysicsCreateBackend");
  if (!version || !create || version() != kApiVersion) {
    std::printf("not a CatPhysics backend (or another API version)\n");
    return 2;
  }
  std::unique_ptr<Backend> backend(create());
  const bool flat = backend->GetDimension() == Dimension::Two;
  std::printf("%s (%dD)\n", backend->GetName(), (int)backend->GetDimension());

  std::unique_ptr<World> world = backend->CreateWorld({0.0f, -9.81f, 0.0f});
  // Ground: a static box, top at y = 0.
  BodyDesc ground;
  ground.Type = BodyType::Static;
  ground.Position = {0.0f, -0.5f, 0.0f};
  ground.UserData = 1;
  ShapeDesc slab;
  slab.HalfExtents = {20.0f, 0.5f, 20.0f};
  ground.Shapes.push_back(slab);
  const BodyId groundId = world->CreateBody(ground);
  // A box dropped from 5 m.
  BodyDesc box;
  box.Position = {0.0f, 5.0f, 0.0f};
  box.UserData = 2;
  ShapeDesc cube;
  cube.HalfExtents = {0.5f, 0.5f, 0.5f};
  box.Shapes.push_back(cube);
  const BodyId boxId = world->CreateBody(box);
  // A sphere sensor at y = 2 the box falls through.
  BodyDesc sensor;
  sensor.Type = BodyType::Static;
  sensor.Position = {0.0f, 2.0f, 0.0f};
  sensor.UserData = 3;
  ShapeDesc ball;
  ball.Type = ShapeType::Sphere;
  ball.Radius = 0.6f;
  ball.Sensor = true;
  sensor.Shapes.push_back(ball);
  world->CreateBody(sensor);
  CHECK(groundId && boxId, "bodies made");

  bool touchedGround = false, sensed = false;
  std::vector<Contact> contacts;
  for (int i = 0; i < 180; ++i) { // three seconds
    world->Step(1.0f / 60.0f, 4);
    contacts.clear();
    world->GetContacts(contacts);
    for (const Contact &c : contacts) {
      const bool groundBox = (c.A == 1 && c.B == 2) || (c.A == 2 && c.B == 1);
      const bool sensorBox = (c.A == 3 && c.B == 2) || (c.A == 2 && c.B == 3);
      touchedGround |= groundBox && c.Begin && !c.Sensor;
      sensed |= sensorBox && c.Begin && c.Sensor;
    }
  }
  const BodyState rest = world->GetState(boxId);
  std::printf("  box after 3 s: y = %.3f, speed %.4f\n", rest.Position.y, std::abs(rest.LinearVelocity.y));
  CHECK(std::abs(rest.Position.y - 0.5f) < 0.05f, "resting on the ground (y %.3f)", rest.Position.y);
  CHECK(std::abs(rest.LinearVelocity.y) < 0.05f, "at rest");
  CHECK(touchedGround, "a contact with the ground was reported");
  CHECK(sensed, "the sensor reported the box passing");

  // Raycast down onto the box's top.
  RayHit hit;
  const bool rayHit = world->RayCast({0.0f, 10.0f, 0.0f}, {0.0f, -10.0f, 0.0f}, hit);
  CHECK(rayHit && hit.UserData == 2 && std::abs(hit.Point.y - 1.0f) < 0.05f, "ray hits the box top (%d, %llu, %.3f)", rayHit,
        (unsigned long long)hit.UserData, hit.Point.y);

  // Forces: an upward impulse lifts it.
  world->AddImpulse(boxId, {0.0f, 10.0f, 0.0f}, nullptr, true);
  world->Step(1.0f / 60.0f, 4);
  CHECK(world->GetState(boxId).LinearVelocity.y > 1.0f, "impulse moved it (%.2f)", world->GetState(boxId).LinearVelocity.y);

  // Moved by hand, and a turn (2D: about z).
  const float angle = 0.7f;
  const Quat turn = flat ? Quat{0.0f, 0.0f, std::sin(angle / 2), std::cos(angle / 2)} : Quat{0.0f, std::sin(angle / 2), 0.0f, std::cos(angle / 2)};
  world->SetTransform(boxId, {3.0f, 4.0f, 0.0f}, turn);
  world->SetVelocity(boxId, {1.0f, 0.0f, 0.0f}, {});
  const BodyState moved = world->GetState(boxId);
  CHECK(std::abs(moved.Position.x - 3.0f) < 1e-3f && std::abs(moved.Position.y - 4.0f) < 1e-3f, "SetTransform");
  CHECK(std::abs(std::abs(moved.Rotation.w) - std::cos(angle / 2)) < 1e-3f, "rotation kept (w %.3f)", moved.Rotation.w);

  // Switching engines: the state into a fresh world.
  std::unique_ptr<World> other = backend->CreateWorld(world->GetGravity());
  BodyDesc copy = box;
  copy.Position = moved.Position;
  copy.Rotation = moved.Rotation;
  copy.LinearVelocity = moved.LinearVelocity;
  copy.AngularVelocity = moved.AngularVelocity;
  const BodyId copied = other->CreateBody(copy);
  const BodyState state = other->GetState(copied);
  CHECK(std::abs(state.Position.x - 3.0f) < 1e-3f && std::abs(state.LinearVelocity.x - 1.0f) < 1e-3f, "state carried over");

  // Interaction layers: a box on layer 3 that ignores layer 0 falls through the ground (layer 0).
  {
    BodyDesc ghost = box;
    ghost.Position = {5.0f, 2.0f, 0.0f};
    ghost.UserData = 4;
    ghost.Layer = 3;
    ghost.LayerMask = ~1u;
    const BodyId ghostId = world->CreateBody(ghost);
    for (int i = 0; i < 90; ++i)
      world->Step(1.0f / 60.0f, 4);
    const float y = world->GetState(ghostId).Position.y;
    CHECK(y < -2.0f, "a body that ignores the ground's layer falls through it (y %.2f)", y);
    world->DestroyBody(ghostId);
  }

  world->DestroyBody(boxId);
  world->Step(1.0f / 60.0f, 1);
  CHECK(!world->RayCast({0.0f, 10.0f, 0.0f}, {0.0f, 1.2f, 0.0f}, hit), "destroyed body is gone");

  other.reset();
  world.reset();
  backend.reset();
  std::printf(s_Failed ? "FAILED (%d)\n" : "PASSED\n", s_Failed);
  return s_Failed != 0;
}
