#pragma once

// ---------------------------------------------------------------------------------------------
// CatPhysics: one interface over physics engines, so a game can switch between them.
//
// Each engine is a backend: a shared library (CatPhysics/<Name>) that exports
//
//     extern "C" CatPhysics::Backend *CatPhysicsCreateBackend();
//     extern "C" uint32_t CatPhysicsApiVersion(); // CatPhysics::kApiVersion
//
// (CATPHYSICS_DECLARE_BACKEND does both), or a class in a game's scripts registered at run
// time: anything implementing Backend and World. CatEngine loads the libraries it finds, picks
// one 2D and one 3D backend per project, and can swap them while the game runs: it reads every
// body's state out of the old world and builds them again in the new one.
//
// Units are the engine's: metres, seconds, kilograms, radians. 2D backends use x and y (z is
// ignored) and turn about z. This header has no dependencies beyond the standard library.
// ---------------------------------------------------------------------------------------------

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace CatPhysics {

constexpr uint32_t kApiVersion = 1;

struct Vec3 {
  float x = 0.0f, y = 0.0f, z = 0.0f;
};
// A rotation (unit quaternion).
struct Quat {
  float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
};

enum class Dimension : int { Two = 2, Three = 3 };
enum class BodyType : int { Static = 0, Dynamic, Kinematic };
enum class ShapeType : int {
  Box = 0, // HalfExtents (2D: x, y)
  Sphere,  // Radius (2D: a circle)
  Capsule, // Radius, HalfHeight (along y, between the caps' centres)
  Convex,  // Points: their hull
  Mesh,    // Points and Indices (triangles): static bodies only
};

struct ShapeDesc {
  ShapeType Type = ShapeType::Box;
  Vec3 HalfExtents{0.5f, 0.5f, 0.5f};
  float Radius = 0.5f;
  float HalfHeight = 0.5f;
  Vec3 Offset;    // from the body
  Quat Rotation;  // relative to the body
  float Density = 1.0f;
  float Friction = 0.5f;
  float Restitution = 0.0f;
  float RestitutionThreshold = 0.5f; // speeds below it don't bounce (where the engine has it)
  bool Sensor = false;               // reports overlaps, doesn't collide
  std::vector<Vec3> Points;          // Convex, Mesh
  std::vector<uint32_t> Indices;     // Mesh
};

struct BodyDesc {
  BodyType Type = BodyType::Dynamic;
  Vec3 Position;
  Quat Rotation;
  Vec3 LinearVelocity, AngularVelocity;
  float LinearDamping = 0.0f, AngularDamping = 0.05f;
  float GravityScale = 1.0f;
  bool FixedRotation = false; // doesn't turn
  bool Bullet = false;        // fast: continuous collision
  bool Enabled = true;
  bool Awake = true;
  uint64_t UserData = 0;      // the engine's id for it (an entity), reported back in contacts
  // Interaction layers: the body is on Layer (0..31) and collides with the layers in LayerMask.
  // Two bodies meet only if each one's mask has the other's layer (sensors too).
  uint32_t Layer = 0;
  uint32_t LayerMask = 0xFFFFFFFFu;
  std::vector<ShapeDesc> Shapes;
};

inline bool LayersCollide(uint32_t layerA, uint32_t maskA, uint32_t layerB, uint32_t maskB) {
  return ((maskA >> (layerB & 31)) & 1u) && ((maskB >> (layerA & 31)) & 1u);
}

using BodyId = uint64_t; // 0: none
constexpr BodyId kNoBody = 0;

struct BodyState {
  Vec3 Position;
  Quat Rotation;
  Vec3 LinearVelocity, AngularVelocity;
  bool Awake = true;
};

struct Contact {
  uint64_t A = 0, B = 0; // the bodies' UserData
  bool Begin = true;     // started touching (else stopped)
  bool Sensor = false;   // an overlap with a sensor
};

struct RayHit {
  uint64_t UserData = 0;
  Vec3 Point, Normal;
  float Fraction = 1.0f; // along the ray, 0..1
};

// One simulated world.
class World {
public:
  virtual ~World() = default;

  virtual void SetGravity(const Vec3 &gravity) = 0;
  virtual Vec3 GetGravity() const = 0;
  // Advances by `dt` seconds (the backend may split it into `subSteps`).
  virtual void Step(float dt, int subSteps) = 0;

  virtual BodyId CreateBody(const BodyDesc &desc) = 0;
  virtual void DestroyBody(BodyId body) = 0;

  virtual BodyState GetState(BodyId body) const = 0;
  virtual void SetTransform(BodyId body, const Vec3 &position, const Quat &rotation) = 0;
  virtual void SetVelocity(BodyId body, const Vec3 &linear, const Vec3 &angular) = 0;
  virtual void SetEnabled(BodyId body, bool enabled) = 0;
  virtual void SetBodyType(BodyId body, BodyType type) = 0;

  // `point`: in the world; null: at the centre of mass.
  virtual void AddForce(BodyId body, const Vec3 &force, const Vec3 *point, bool wake) = 0;
  virtual void AddImpulse(BodyId body, const Vec3 &impulse, const Vec3 *point, bool wake) = 0;
  virtual void AddTorque(BodyId body, const Vec3 &torque, bool wake) = 0;

  // What started and stopped touching during the last Step.
  virtual void GetContacts(std::vector<Contact> &out) = 0;
  // The nearest hit along from -> to (sensors ignored).
  virtual bool RayCast(const Vec3 &from, const Vec3 &to, RayHit &hit) const = 0;
};

// A physics engine.
class Backend {
public:
  virtual ~Backend() = default;
  virtual const char *GetName() const = 0;     // "Jolt"
  virtual Dimension GetDimension() const = 0;
  virtual std::unique_ptr<World> CreateWorld(const Vec3 &gravity) = 0;
};

} // namespace CatPhysics

#if defined(_WIN32)
#define CATPHYSICS_EXPORT extern "C" __declspec(dllexport)
#else
#define CATPHYSICS_EXPORT extern "C" __attribute__((visibility("default")))
#endif

// In one source file of a backend library: CATPHYSICS_DECLARE_BACKEND(MyBackend)
#define CATPHYSICS_DECLARE_BACKEND(BackendClass)                                                                          \
  CATPHYSICS_EXPORT CatPhysics::Backend *CatPhysicsCreateBackend() { return new BackendClass(); }                         \
  CATPHYSICS_EXPORT uint32_t CatPhysicsApiVersion() { return CatPhysics::kApiVersion; }
