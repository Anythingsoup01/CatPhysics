// CatPhysics backend: Jolt Physics (3D).
#include <CatPhysics/PhysicsAPI.h>

#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <map>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace CatPhysics {

namespace {

// Object layers: what doesn't move, and what does (sensors are "moving" so they notice statics).
namespace Layers {
constexpr JPH::ObjectLayer kStatic = 0;
constexpr JPH::ObjectLayer kMoving = 1;
} // namespace Layers
namespace BroadPhaseLayers {
constexpr JPH::BroadPhaseLayer kStatic(0);
constexpr JPH::BroadPhaseLayer kMoving(1);
} // namespace BroadPhaseLayers

class BroadPhaseLayerMap final : public JPH::BroadPhaseLayerInterface {
public:
  JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
  JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
    return layer == Layers::kStatic ? BroadPhaseLayers::kStatic : BroadPhaseLayers::kMoving;
  }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
  const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override {
    return layer == BroadPhaseLayers::kStatic ? "Static" : "Moving";
  }
#endif
};

class ObjectVsBroadPhase final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
  bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broad) const override {
    return layer == Layers::kMoving || broad == BroadPhaseLayers::kMoving; // (statics don't meet statics)
  }
};

class ObjectPairs final : public JPH::ObjectLayerPairFilter {
public:
  bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override { return a == Layers::kMoving || b == Layers::kMoving; }
};

// Interaction layers: a body's CollisionGroup carries its layer (group id) and mask (sub-group id).
class LayerFilter final : public JPH::GroupFilter {
public:
  bool CanCollide(const JPH::CollisionGroup &a, const JPH::CollisionGroup &b) const override {
    return LayersCollide(a.GetGroupID(), a.GetSubGroupID(), b.GetGroupID(), b.GetSubGroupID());
  }
};

JPH::Vec3 J(const Vec3 &v) { return {v.x, v.y, v.z}; }
JPH::Quat J(const Quat &q) { return JPH::Quat(q.x, q.y, q.z, q.w).Normalized(); }
Vec3 C(JPH::Vec3Arg v) { return {v.GetX(), v.GetY(), v.GetZ()}; }
Quat C(JPH::QuatArg q) { return {q.GetX(), q.GetY(), q.GetZ(), q.GetW()}; }

JPH::EMotionType MotionOf(BodyType type) {
  switch (type) {
  case BodyType::Static: return JPH::EMotionType::Static;
  case BodyType::Kinematic: return JPH::EMotionType::Kinematic;
  default: return JPH::EMotionType::Dynamic;
  }
}

BodyId Store(JPH::BodyID id) { return (BodyId)id.GetIndexAndSequenceNumber() + 1; }
JPH::BodyID Load(BodyId id) { return JPH::BodyID((JPH::uint32)(id - 1)); }

// One shape for a ShapeDesc (null if it can't be made).
JPH::RefConst<JPH::Shape> MakeShape(const ShapeDesc &s) {
  JPH::ShapeSettings::ShapeResult result;
  switch (s.Type) {
  case ShapeType::Box: {
    const JPH::Vec3 half(std::max(s.HalfExtents.x, 0.001f), std::max(s.HalfExtents.y, 0.001f), std::max(s.HalfExtents.z, 0.001f));
    JPH::BoxShapeSettings box(half, std::min(0.05f, half.ReduceMin() * 0.5f));
    box.SetDensity(s.Density);
    result = box.Create();
    break;
  }
  case ShapeType::Sphere: {
    JPH::SphereShapeSettings sphere(std::max(s.Radius, 0.001f));
    sphere.SetDensity(s.Density);
    result = sphere.Create();
    break;
  }
  case ShapeType::Capsule: {
    JPH::CapsuleShapeSettings capsule(std::max(s.HalfHeight, 0.001f), std::max(s.Radius, 0.001f));
    capsule.SetDensity(s.Density);
    result = capsule.Create();
    break;
  }
  case ShapeType::Convex: {
    JPH::Array<JPH::Vec3> points;
    for (const Vec3 &p : s.Points)
      points.push_back(J(p));
    JPH::ConvexHullShapeSettings hull(points.data(), (int)points.size());
    hull.SetDensity(s.Density);
    result = hull.Create();
    break;
  }
  case ShapeType::Mesh: {
    JPH::VertexList vertices;
    for (const Vec3 &p : s.Points)
      vertices.push_back(JPH::Float3(p.x, p.y, p.z));
    JPH::IndexedTriangleList triangles;
    for (size_t i = 0; i + 2 < s.Indices.size(); i += 3)
      triangles.push_back(JPH::IndexedTriangle(s.Indices[i], s.Indices[i + 1], s.Indices[i + 2]));
    result = JPH::MeshShapeSettings(vertices, triangles).Create();
    break;
  }
  }
  return result.HasError() ? nullptr : result.Get();
}

class JoltWorld final : public World, public JPH::ContactListener {
public:
  explicit JoltWorld(const Vec3 &gravity)
      : m_Temp(16 * 1024 * 1024),
        m_Jobs(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, (int)std::max(1u, std::thread::hardware_concurrency()) - 1) {
    m_System.Init(65536, 0, 65536, 16384, m_BroadPhase, m_ObjectVsBroadPhase, m_LayerPairs);
    m_System.SetGravity(J(gravity));
    m_System.SetContactListener(this);
  }
  ~JoltWorld() override {
    m_System.SetContactListener(nullptr);
    JPH::BodyInterface &bodies = m_System.GetBodyInterface();
    for (const auto &[id, info] : m_Bodies) {
      if (info.Added)
        bodies.RemoveBody(Load(id));
      bodies.DestroyBody(Load(id));
    }
  }

  void SetGravity(const Vec3 &gravity) override { m_System.SetGravity(J(gravity)); }
  Vec3 GetGravity() const override { return C(m_System.GetGravity()); }

  void Step(float dt, int subSteps) override {
    if (dt <= 0.0f)
      return;
    if (m_OptimizePending) { // (after bodies were added in bulk)
      m_System.OptimizeBroadPhase();
      m_OptimizePending = false;
    }
    m_System.Update(dt, std::max(subSteps, 1), &m_Temp, &m_Jobs);
  }

  BodyId CreateBody(const BodyDesc &desc) override {
    // One shape as it is, several (or one moved off the centre) as a compound.
    JPH::RefConst<JPH::Shape> shape;
    const ShapeDesc *material = desc.Shapes.empty() ? nullptr : &desc.Shapes.front();
    bool sensor = false;
    if (desc.Shapes.size() == 1 && Near(desc.Shapes[0].Offset) && desc.Shapes[0].Rotation.w > 0.99999f) {
      shape = MakeShape(desc.Shapes[0]);
    } else if (!desc.Shapes.empty()) {
      JPH::StaticCompoundShapeSettings compound;
      for (const ShapeDesc &s : desc.Shapes)
        if (JPH::RefConst<JPH::Shape> part = MakeShape(s))
          compound.AddShape(J(s.Offset), J(s.Rotation), part);
      const auto result = compound.Create();
      if (!result.HasError())
        shape = result.Get();
    }
    for (const ShapeDesc &s : desc.Shapes)
      sensor |= s.Sensor; // (Jolt: sensing is the body's)
    if (!shape) // (no colliders: a small sphere, so it still has mass and moves)
      shape = new JPH::SphereShape(0.05f);

    const JPH::EMotionType motion = MotionOf(desc.Type);
    const JPH::ObjectLayer layer = motion == JPH::EMotionType::Static && !sensor ? Layers::kStatic : Layers::kMoving;
    JPH::BodyCreationSettings settings(shape, JPH::RVec3(desc.Position.x, desc.Position.y, desc.Position.z), J(desc.Rotation), motion, layer);
    settings.mLinearVelocity = J(desc.LinearVelocity);
    settings.mAngularVelocity = J(desc.AngularVelocity);
    settings.mLinearDamping = desc.LinearDamping;
    settings.mAngularDamping = desc.AngularDamping;
    settings.mGravityFactor = desc.GravityScale;
    settings.mMotionQuality = desc.Bullet ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete;
    // (SetBodyType may make a static body move; never a triangle mesh, which has no mass to move with)
    settings.mAllowDynamicOrKinematic = !shape->MustBeStatic();
    settings.mIsSensor = sensor;
    settings.mUserData = desc.UserData;
    settings.mCollisionGroup = JPH::CollisionGroup(m_LayerFilter, desc.Layer & 31, desc.LayerMask);
    if (material) {
      settings.mFriction = material->Friction;
      settings.mRestitution = material->Restitution;
    }
    if (desc.FixedRotation)
      settings.mAllowedDOFs = JPH::EAllowedDOFs::TranslationX | JPH::EAllowedDOFs::TranslationY | JPH::EAllowedDOFs::TranslationZ;

    JPH::BodyInterface &bodies = m_System.GetBodyInterface();
    JPH::Body *body = bodies.CreateBody(settings);
    if (!body)
      return kNoBody; // (out of bodies)
    const BodyId id = Store(body->GetID());
    m_Bodies[id] = {desc.UserData, false};
    if (desc.Enabled) {
      bodies.AddBody(body->GetID(), desc.Awake && motion != JPH::EMotionType::Static ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
      m_Bodies[id].Added = true;
    }
    m_OptimizePending = true;
    return id;
  }

  void DestroyBody(BodyId id) override {
    const auto it = m_Bodies.find(id);
    if (it == m_Bodies.end())
      return;
    JPH::BodyInterface &bodies = m_System.GetBodyInterface();
    if (it->second.Added)
      bodies.RemoveBody(Load(id));
    bodies.DestroyBody(Load(id));
    m_Bodies.erase(it);
  }

  BodyState GetState(BodyId id) const override {
    BodyState state;
    if (!m_Bodies.contains(id))
      return state;
    const JPH::BodyInterface &bodies = m_System.GetBodyInterface();
    JPH::RVec3 position;
    JPH::Quat rotation;
    bodies.GetPositionAndRotation(Load(id), position, rotation);
    state.Position = {(float)position.GetX(), (float)position.GetY(), (float)position.GetZ()};
    state.Rotation = C(rotation);
    state.LinearVelocity = C(bodies.GetLinearVelocity(Load(id)));
    state.AngularVelocity = C(bodies.GetAngularVelocity(Load(id)));
    state.Awake = bodies.IsActive(Load(id));
    return state;
  }

  void SetTransform(BodyId id, const Vec3 &position, const Quat &rotation) override {
    if (m_Bodies.contains(id))
      m_System.GetBodyInterface().SetPositionAndRotation(Load(id), JPH::RVec3(position.x, position.y, position.z), J(rotation),
                                                         JPH::EActivation::Activate);
  }
  void SetVelocity(BodyId id, const Vec3 &linear, const Vec3 &angular) override {
    if (m_Bodies.contains(id))
      m_System.GetBodyInterface().SetLinearAndAngularVelocity(Load(id), J(linear), J(angular));
  }
  void SetEnabled(BodyId id, bool enabled) override {
    const auto it = m_Bodies.find(id);
    if (it == m_Bodies.end() || it->second.Added == enabled)
      return;
    JPH::BodyInterface &bodies = m_System.GetBodyInterface();
    enabled ? bodies.AddBody(Load(id), JPH::EActivation::Activate) : bodies.RemoveBody(Load(id));
    it->second.Added = enabled;
  }
  void SetBodyType(BodyId id, BodyType type) override {
    if (!m_Bodies.contains(id))
      return;
    JPH::BodyInterface &bodies = m_System.GetBodyInterface();
    if (type != BodyType::Static && bodies.GetShape(Load(id))->MustBeStatic())
      return; // (a triangle mesh only holds still; the engine rebuilds a moving one with its hull)
    bodies.SetMotionType(Load(id), MotionOf(type), JPH::EActivation::Activate);
    bodies.SetObjectLayer(Load(id), type == BodyType::Static ? Layers::kStatic : Layers::kMoving);
  }

  void AddForce(BodyId id, const Vec3 &force, const Vec3 *point, bool wake) override {
    if (!m_Bodies.contains(id))
      return;
    const JPH::EActivation activation = wake ? JPH::EActivation::Activate : JPH::EActivation::DontActivate;
    JPH::BodyInterface &bodies = m_System.GetBodyInterface();
    point ? bodies.AddForce(Load(id), J(force), JPH::RVec3(point->x, point->y, point->z), activation)
          : bodies.AddForce(Load(id), J(force), activation);
  }
  void AddImpulse(BodyId id, const Vec3 &impulse, const Vec3 *point, bool wake) override {
    if (!m_Bodies.contains(id))
      return;
    JPH::BodyInterface &bodies = m_System.GetBodyInterface();
    point ? bodies.AddImpulse(Load(id), J(impulse), JPH::RVec3(point->x, point->y, point->z)) : bodies.AddImpulse(Load(id), J(impulse));
    if (wake)
      bodies.ActivateBody(Load(id));
  }
  void AddTorque(BodyId id, const Vec3 &torque, bool wake) override {
    if (m_Bodies.contains(id))
      m_System.GetBodyInterface().AddTorque(Load(id), J(torque), wake ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
  }

  void GetContacts(std::vector<Contact> &out) override {
    std::scoped_lock lock(m_ContactsMutex);
    out.insert(out.end(), m_Contacts.begin(), m_Contacts.end());
    m_Contacts.clear();
  }

  bool RayCast(const Vec3 &from, const Vec3 &to, RayHit &hit) const override {
    // Sensors don't stop rays.
    class NotSensors final : public JPH::BodyFilter {
    public:
      bool ShouldCollideLocked(const JPH::Body &body) const override { return !body.IsSensor(); }
    } notSensors;
    const JPH::RRayCast ray(JPH::RVec3(from.x, from.y, from.z), J(to) - J(from));
    JPH::RayCastResult result;
    if (!m_System.GetNarrowPhaseQuery().CastRay(ray, result, {}, {}, notSensors))
      return false;
    JPH::BodyLockRead lock(m_System.GetBodyLockInterface(), result.mBodyID);
    if (!lock.Succeeded())
      return false;
    const JPH::Body &body = lock.GetBody();
    const JPH::RVec3 point = ray.GetPointOnRay(result.mFraction);
    hit.UserData = body.GetUserData();
    hit.Point = {(float)point.GetX(), (float)point.GetY(), (float)point.GetZ()};
    hit.Normal = C(body.GetWorldSpaceSurfaceNormal(result.mSubShapeID2, point));
    hit.Fraction = result.mFraction;
    return true;
  }

  // ---- Contacts (called from Jolt's threads during Step) ----
  void OnContactAdded(const JPH::Body &a, const JPH::Body &b, const JPH::ContactManifold &, JPH::ContactSettings &) override {
    Touch(a.GetID(), b.GetID(), a.GetUserData(), b.GetUserData(), a.IsSensor() || b.IsSensor(), +1);
  }
  void OnContactRemoved(const JPH::SubShapeIDPair &pair) override { Touch(pair.GetBody1ID(), pair.GetBody2ID(), 0, 0, false, -1); }

private:
  static bool Near(const Vec3 &v) { return std::abs(v.x) + std::abs(v.y) + std::abs(v.z) < 1e-6f; }

  // Sub-shape contacts counted per body pair: Begin at the first, End at the last.
  void Touch(JPH::BodyID a, JPH::BodyID b, uint64_t userA, uint64_t userB, bool sensor, int delta) {
    std::scoped_lock lock(m_ContactsMutex);
    const auto key = std::minmax(Store(a), Store(b));
    Pair &pair = m_Pairs[key];
    if (delta > 0) {
      pair.UserA = Store(a) == key.first ? userA : userB;
      pair.UserB = Store(a) == key.first ? userB : userA;
      pair.Sensor = sensor;
    }
    const int before = pair.Count;
    pair.Count = std::max(pair.Count + delta, 0);
    if (before == 0 && pair.Count > 0)
      m_Contacts.push_back({pair.UserA, pair.UserB, true, pair.Sensor});
    else if (before > 0 && pair.Count == 0) {
      m_Contacts.push_back({pair.UserA, pair.UserB, false, pair.Sensor});
      m_Pairs.erase(key);
    }
  }

  struct BodyInfo {
    uint64_t UserData = 0;
    bool Added = false;
  };
  struct Pair {
    int Count = 0;
    uint64_t UserA = 0, UserB = 0;
    bool Sensor = false;
  };

  JPH::Ref<LayerFilter> m_LayerFilter = new LayerFilter();
  BroadPhaseLayerMap m_BroadPhase;
  ObjectVsBroadPhase m_ObjectVsBroadPhase;
  ObjectPairs m_LayerPairs;
  JPH::TempAllocatorImpl m_Temp;
  JPH::JobSystemThreadPool m_Jobs;
  JPH::PhysicsSystem m_System;
  std::unordered_map<BodyId, BodyInfo> m_Bodies;
  bool m_OptimizePending = false;

  std::mutex m_ContactsMutex;
  std::vector<Contact> m_Contacts;
  std::map<std::pair<BodyId, BodyId>, Pair> m_Pairs;
};

// Jolt's process-wide setup, once while any backend exists.
class JoltBackend final : public Backend {
public:
  JoltBackend() {
    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();
  }
  ~JoltBackend() override {
    JPH::UnregisterTypes();
    delete JPH::Factory::sInstance;
    JPH::Factory::sInstance = nullptr;
  }
  const char *GetName() const override { return "Jolt"; }
  Dimension GetDimension() const override { return Dimension::Three; }
  std::unique_ptr<World> CreateWorld(const Vec3 &gravity) override { return std::make_unique<JoltWorld>(gravity); }
};

} // namespace

} // namespace CatPhysics

CATPHYSICS_DECLARE_BACKEND(CatPhysics::JoltBackend)
