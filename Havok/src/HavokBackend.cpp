// CatPhysics backend: Havok Physics (3D). Built only against a licensed Havok SDK.
//
// Havok's SDK is licensed and versions differ (hkpWorld in older SDKs, hknpWorld in newer ones),
// so this backend is a skeleton: each World method notes the Havok call it maps to. Until they're
// filled in against your SDK, CreateWorld says so and returns no world, and CatEngine runs 3D on
// another engine (with a warning). Every other backend (Jolt, PhysX, Bullet) is a complete example.
#include <CatPhysics/PhysicsAPI.h>

#include <cstdio>

// #include <Common/Base/hkBase.h>                   (hkBaseSystem::init, memory router)
// #include <Physics/Physics/hknpPhysics.h>           (hknpWorld, hknpBodyCinfo, shapes)

namespace CatPhysics {

namespace {

class HavokWorld final : public World {
public:
  explicit HavokWorld(const Vec3 &gravity) : m_Gravity(gravity) {
    // hknpWorldCinfo info; info.m_gravity = {gravity}; m_World = new hknpWorld(info);
    // A modify / collision filter (hknpGroupCollisionFilter) set up from LayersCollide().
  }
  void SetGravity(const Vec3 &gravity) override { m_Gravity = gravity; /* m_World->setGravity */ }
  Vec3 GetGravity() const override { return m_Gravity; }
  void Step(float, int) override { /* m_World->stepSingleThreaded(dt) (or with a task queue), subSteps times */ }
  BodyId CreateBody(const BodyDesc &) override {
    // Shapes: hknpBoxShape / hknpSphereShape / hknpCapsuleShape / hknpConvexShape::createFromVertices /
    // hknpCompressedMeshShape (static meshes), several in an hknpCompoundShape. hknpBodyCinfo with the
    // pose, motion type (static / keyframed / dynamic), material (friction, restitution), collision
    // filter info (Layer, LayerMask), trigger flag for sensors; m_World->createBody.
    return kNoBody;
  }
  void DestroyBody(BodyId) override { /* m_World->destroyBodies */ }
  BodyState GetState(BodyId) const override { return {}; /* getBody(id).getTransform(), getLinearVelocity... */ }
  void SetTransform(BodyId, const Vec3 &, const Quat &) override { /* setBodyTransform */ }
  void SetVelocity(BodyId, const Vec3 &, const Vec3 &) override { /* setBodyVelocity */ }
  void SetEnabled(BodyId, bool) override { /* addBodies / removeBodies */ }
  void SetBodyType(BodyId, BodyType) override { /* setBodyMotion */ }
  void AddForce(BodyId, const Vec3 &, const Vec3 *, bool) override { /* applyBodyImpulse(force * dt) */ }
  void AddImpulse(BodyId, const Vec3 &, const Vec3 *, bool) override { /* applyBodyImpulseAt / applyBodyLinearImpulse */ }
  void AddTorque(BodyId, const Vec3 &, bool) override { /* applyBodyAngularImpulse(torque * dt) */ }
  void GetContacts(std::vector<Contact> &) override { /* hknpContactSignal / trigger signals, gathered per Step */ }
  bool RayCast(const Vec3 &, const Vec3 &, RayHit &) const override { return false; /* castRay with a closest collector */ }

private:
  Vec3 m_Gravity;
};

class HavokBackend final : public Backend {
public:
  const char *GetName() const override { return "Havok"; }
  Dimension GetDimension() const override { return Dimension::Three; }
  std::unique_ptr<World> CreateWorld(const Vec3 &) override {
    std::fprintf(stderr, "CatPhysics: the Havok backend is a skeleton: fill in Havok/src/HavokBackend.cpp against your SDK\n");
    return nullptr;
  }
};

} // namespace

} // namespace CatPhysics

CATPHYSICS_DECLARE_BACKEND(CatPhysics::HavokBackend)
