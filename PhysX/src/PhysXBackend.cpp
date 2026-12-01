// CatPhysics backend: NVIDIA PhysX 5 (3D, CPU).
#include <CatPhysics/PhysicsAPI.h>

#include <PxPhysicsAPI.h>

#include <algorithm>
#include <map>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace CatPhysics {

namespace {

using namespace physx;

PxVec3 P(const Vec3 &v) { return {v.x, v.y, v.z}; }
PxQuat P(const Quat &q) { return PxQuat(q.x, q.y, q.z, q.w).getNormalized(); }
Vec3 C(const PxVec3 &v) { return {v.x, v.y, v.z}; }
Quat C(const PxQuat &q) { return {q.x, q.y, q.z, q.w}; }

// Interaction layers (word0: the layer's bit, word1: the mask), and triggers.
PxFilterFlags FilterShader(PxFilterObjectAttributes a0, PxFilterData d0, PxFilterObjectAttributes a1, PxFilterData d1, PxPairFlags &flags,
                           const void *, PxU32) {
  if (!((d0.word1 & d1.word0) && (d1.word1 & d0.word0)))
    return PxFilterFlag::eSUPPRESS;
  if (PxFilterObjectIsTrigger(a0) || PxFilterObjectIsTrigger(a1)) {
    flags = PxPairFlag::eTRIGGER_DEFAULT;
    return PxFilterFlag::eDEFAULT;
  }
  flags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_LOST | PxPairFlag::eDETECT_CCD_CONTACT;
  return PxFilterFlag::eDEFAULT;
}

struct Sdk {
  PxDefaultAllocator Allocator;
  PxDefaultErrorCallback Errors;
  PxFoundation *Foundation = nullptr;
  PxPhysics *Physics = nullptr;
};

struct BodyRecord {
  PxRigidActor *Actor = nullptr;
  PxRigidDynamic *Dynamic = nullptr; // (null: static)
  uint64_t UserData = 0;
  float GravityScale = 1.0f;
  bool InScene = false;
};

class PhysXWorld final : public World, public PxSimulationEventCallback {
public:
  PhysXWorld(Sdk &sdk, const Vec3 &gravity) : m_Sdk(sdk) {
    m_Dispatcher = PxDefaultCpuDispatcherCreate(std::max(1u, std::thread::hardware_concurrency()) - 1);
    PxSceneDesc desc(sdk.Physics->getTolerancesScale());
    desc.gravity = P(gravity);
    desc.cpuDispatcher = m_Dispatcher;
    desc.filterShader = FilterShader;
    desc.simulationEventCallback = this;
    desc.flags |= PxSceneFlag::eENABLE_CCD;
    m_Scene = sdk.Physics->createScene(desc);
    m_Gravity = gravity;
  }
  ~PhysXWorld() override {
    for (auto &[id, record] : m_Bodies)
      record.Actor->release();
    for (PxMaterial *material : m_Materials)
      material->release();
    m_Scene->release();
    m_Dispatcher->release();
  }

  void SetGravity(const Vec3 &gravity) override {
    m_Gravity = gravity;
    m_Scene->setGravity(P(gravity));
  }
  Vec3 GetGravity() const override { return m_Gravity; }

  void Step(float dt, int subSteps) override {
    if (dt <= 0.0f)
      return;
    subSteps = std::max(subSteps, 1);
    const float step = dt / (float)subSteps;
    for (int i = 0; i < subSteps; ++i) {
      // PhysX has no per-body gravity scale: the scaled share of gravity as an acceleration.
      for (auto &[id, record] : m_Bodies)
        if (record.Dynamic && record.InScene && record.GravityScale != 1.0f && !(record.Dynamic->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC))
          record.Dynamic->addForce(P(m_Gravity) * (record.GravityScale - 1.0f), PxForceMode::eACCELERATION, false);
      m_Scene->simulate(step);
      m_Scene->fetchResults(true);
    }
  }

  BodyId CreateBody(const BodyDesc &desc) override {
    PxPhysics &physics = *m_Sdk.Physics;
    const PxTransform pose(P(desc.Position), P(desc.Rotation));
    BodyRecord record;
    record.UserData = desc.UserData;
    record.GravityScale = desc.GravityScale;
    if (desc.Type == BodyType::Static) {
      record.Actor = physics.createRigidStatic(pose);
    } else {
      record.Dynamic = physics.createRigidDynamic(pose);
      record.Actor = record.Dynamic;
    }
    if (!record.Actor)
      return kNoBody;

    const PxFilterData filter(1u << (desc.Layer & 31), desc.LayerMask, 0, 0);
    for (const ShapeDesc &s : desc.Shapes) {
      PxMaterial *material = physics.createMaterial(s.Friction, s.Friction, s.Restitution);
      m_Materials.push_back(material);
      PxShape *shape = nullptr;
      PxTransform local(P(s.Offset), P(s.Rotation));
      switch (s.Type) {
      case ShapeType::Box:
        shape = PxRigidActorExt::createExclusiveShape(
            *record.Actor, PxBoxGeometry(std::max(s.HalfExtents.x, 0.001f), std::max(s.HalfExtents.y, 0.001f), std::max(s.HalfExtents.z, 0.001f)),
            *material);
        break;
      case ShapeType::Sphere:
        shape = PxRigidActorExt::createExclusiveShape(*record.Actor, PxSphereGeometry(std::max(s.Radius, 0.001f)), *material);
        break;
      case ShapeType::Capsule:
        shape = PxRigidActorExt::createExclusiveShape(*record.Actor, PxCapsuleGeometry(std::max(s.Radius, 0.001f), std::max(s.HalfHeight, 0.001f)),
                                                      *material);
        local.q = local.q * PxQuat(PxHalfPi, PxVec3(0.0f, 0.0f, 1.0f)); // (PhysX's capsules run along x; ours along y)
        break;
      case ShapeType::Mesh:
        if (desc.Type == BodyType::Static && s.Indices.size() >= 3)
          if (PxTriangleMesh *mesh = CookMesh(s)) {
            shape = PxRigidActorExt::createExclusiveShape(*record.Actor, PxTriangleMeshGeometry(mesh), *material);
            mesh->release(); // (the shape holds it)
            break;
          }
        [[fallthrough]]; // (a moving mesh: its hull)
      case ShapeType::Convex:
        if (PxConvexMesh *hull = CookHull(s)) {
          shape = PxRigidActorExt::createExclusiveShape(*record.Actor, PxConvexMeshGeometry(hull), *material);
          hull->release();
        }
        break;
      }
      if (!shape)
        continue;
      shape->setLocalPose(local);
      shape->setSimulationFilterData(filter);
      shape->setQueryFilterData(filter);
      if (s.Sensor) {
        shape->setFlag(PxShapeFlag::eSIMULATION_SHAPE, false);
        shape->setFlag(PxShapeFlag::eSCENE_QUERY_SHAPE, false); // (rays pass through)
        shape->setFlag(PxShapeFlag::eTRIGGER_SHAPE, true);
      }
    }
    if (desc.Shapes.empty()) { // (no colliders: a small sphere, so it still has mass)
      PxMaterial *material = physics.createMaterial(0.5f, 0.5f, 0.0f);
      m_Materials.push_back(material);
      PxRigidActorExt::createExclusiveShape(*record.Actor, PxSphereGeometry(0.05f), *material)->setSimulationFilterData(filter);
    }

    if (PxRigidDynamic *dynamic = record.Dynamic) {
      const float density = desc.Shapes.empty() ? 1.0f : desc.Shapes.front().Density;
      PxRigidBodyExt::updateMassAndInertia(*dynamic, std::max(density, 0.001f));
      dynamic->setLinearDamping(desc.LinearDamping);
      dynamic->setAngularDamping(desc.AngularDamping);
      if (desc.Type == BodyType::Kinematic)
        dynamic->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
      else {
        dynamic->setLinearVelocity(P(desc.LinearVelocity));
        dynamic->setAngularVelocity(P(desc.AngularVelocity));
      }
      if (desc.FixedRotation)
        dynamic->setRigidDynamicLockFlags(PxRigidDynamicLockFlag::eLOCK_ANGULAR_X | PxRigidDynamicLockFlag::eLOCK_ANGULAR_Y |
                                          PxRigidDynamicLockFlag::eLOCK_ANGULAR_Z);
      if (desc.Bullet)
        dynamic->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD, true);
    }
    const BodyId id = ++m_NextId;
    record.Actor->userData = (void *)(uintptr_t)id;
    BodyRecord &stored = m_Bodies[id] = record;
    if (desc.Enabled) {
      m_Scene->addActor(*stored.Actor);
      stored.InScene = true;
      if (stored.Dynamic && !desc.Awake && desc.Type == BodyType::Dynamic)
        stored.Dynamic->putToSleep();
    }
    return id;
  }

  void DestroyBody(BodyId id) override {
    const auto it = m_Bodies.find(id);
    if (it == m_Bodies.end())
      return;
    it->second.Actor->release(); // (leaves the scene too)
    m_Bodies.erase(it);
  }

  BodyState GetState(BodyId id) const override {
    BodyState state;
    const BodyRecord *record = Find(id);
    if (!record)
      return state;
    const PxTransform pose = record->Actor->getGlobalPose();
    state.Position = C(pose.p);
    state.Rotation = C(pose.q);
    if (record->Dynamic) {
      state.LinearVelocity = C(record->Dynamic->getLinearVelocity());
      state.AngularVelocity = C(record->Dynamic->getAngularVelocity());
      state.Awake = record->InScene && !record->Dynamic->isSleeping();
    } else {
      state.Awake = false;
    }
    return state;
  }

  void SetTransform(BodyId id, const Vec3 &position, const Quat &rotation) override {
    if (BodyRecord *record = Find(id))
      record->Actor->setGlobalPose(PxTransform(P(position), P(rotation)));
  }
  void SetVelocity(BodyId id, const Vec3 &linear, const Vec3 &angular) override {
    BodyRecord *record = Find(id);
    if (!record || !record->Dynamic || (record->Dynamic->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC))
      return;
    record->Dynamic->setLinearVelocity(P(linear));
    record->Dynamic->setAngularVelocity(P(angular));
  }
  void SetEnabled(BodyId id, bool enabled) override {
    BodyRecord *record = Find(id);
    if (!record || record->InScene == enabled)
      return;
    if (enabled)
      m_Scene->addActor(*record->Actor);
    else
      m_Scene->removeActor(*record->Actor);
    record->InScene = enabled;
  }
  void SetBodyType(BodyId id, BodyType type) override {
    // A static actor can't become a moving one (another kind of actor): the engine rebuilds it.
    BodyRecord *record = Find(id);
    if (record && record->Dynamic && type != BodyType::Static)
      record->Dynamic->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, type == BodyType::Kinematic);
  }

  void AddForce(BodyId id, const Vec3 &force, const Vec3 *point, bool wake) override { Push(id, force, point, wake, PxForceMode::eFORCE); }
  void AddImpulse(BodyId id, const Vec3 &impulse, const Vec3 *point, bool wake) override {
    Push(id, impulse, point, wake, PxForceMode::eIMPULSE);
  }
  void AddTorque(BodyId id, const Vec3 &torque, bool wake) override {
    if (BodyRecord *record = Find(id); record && record->Dynamic && record->InScene)
      record->Dynamic->addTorque(P(torque), PxForceMode::eFORCE, wake);
  }

  void GetContacts(std::vector<Contact> &out) override {
    out.insert(out.end(), m_Contacts.begin(), m_Contacts.end());
    m_Contacts.clear();
  }

  bool RayCast(const Vec3 &from, const Vec3 &to, RayHit &hit) const override {
    const PxVec3 origin = P(from), delta = P(to) - P(from);
    const float length = delta.magnitude();
    if (length < 1e-6f)
      return false;
    PxRaycastBuffer result;
    if (!m_Scene->raycast(origin, delta / length, length, result) || !result.hasBlock)
      return false;
    const BodyRecord *record = Find((BodyId)(uintptr_t)result.block.actor->userData);
    hit.UserData = record ? record->UserData : 0;
    hit.Point = C(result.block.position);
    hit.Normal = C(result.block.normal);
    hit.Fraction = result.block.distance / length;
    return true;
  }

  // ---- Events (during fetchResults) ----
  void onContact(const PxContactPairHeader &header, const PxContactPair *pairs, PxU32 count) override {
    const BodyId a = (BodyId)(uintptr_t)header.actors[0]->userData, b = (BodyId)(uintptr_t)header.actors[1]->userData;
    for (PxU32 i = 0; i < count; ++i) {
      if (pairs[i].events & PxPairFlag::eNOTIFY_TOUCH_FOUND)
        Touch(a, b, false, +1);
      if (pairs[i].events & PxPairFlag::eNOTIFY_TOUCH_LOST)
        Touch(a, b, false, -1);
    }
  }
  void onTrigger(PxTriggerPair *pairs, PxU32 count) override {
    for (PxU32 i = 0; i < count; ++i) {
      if (pairs[i].flags & (PxTriggerPairFlag::eREMOVED_SHAPE_TRIGGER | PxTriggerPairFlag::eREMOVED_SHAPE_OTHER))
        continue;
      const BodyId a = (BodyId)(uintptr_t)pairs[i].triggerActor->userData, b = (BodyId)(uintptr_t)pairs[i].otherActor->userData;
      Touch(a, b, true, pairs[i].status == PxPairFlag::eNOTIFY_TOUCH_FOUND ? +1 : -1);
    }
  }
  void onConstraintBreak(PxConstraintInfo *, PxU32) override {}
  void onWake(PxActor **, PxU32) override {}
  void onSleep(PxActor **, PxU32) override {}
  void onAdvance(const PxRigidBody *const *, const PxTransform *, const PxU32) override {}

private:
  BodyRecord *Find(BodyId id) {
    const auto it = m_Bodies.find(id);
    return it == m_Bodies.end() ? nullptr : &it->second;
  }
  const BodyRecord *Find(BodyId id) const { return const_cast<PhysXWorld *>(this)->Find(id); }

  void Push(BodyId id, const Vec3 &amount, const Vec3 *point, bool wake, PxForceMode::Enum mode) {
    BodyRecord *record = Find(id);
    if (!record || !record->Dynamic || !record->InScene || (record->Dynamic->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC))
      return;
    point ? PxRigidBodyExt::addForceAtPos(*record->Dynamic, P(amount), P(*point), mode, wake) : record->Dynamic->addForce(P(amount), mode, wake);
  }

  // Shape-pair touches counted per body pair: Begin at the first, End at the last.
  void Touch(BodyId a, BodyId b, bool sensor, int delta) {
    const auto key = std::minmax(a, b);
    int &count = m_Pairs[key];
    const int before = count;
    count = std::max(count + delta, 0);
    if (before == count)
      return;
    if (before == 0 || count == 0) {
      const BodyRecord *ra = Find(key.first), *rb = Find(key.second);
      m_Contacts.push_back({ra ? ra->UserData : 0, rb ? rb->UserData : 0, count > 0, sensor});
    }
    if (count == 0)
      m_Pairs.erase(key);
  }

  PxCookingParams Cooking() const { return PxCookingParams(m_Sdk.Physics->getTolerancesScale()); }
  PxConvexMesh *CookHull(const ShapeDesc &s) {
    if (s.Points.size() < 4)
      return nullptr;
    PxConvexMeshDesc desc;
    desc.points.count = (PxU32)s.Points.size();
    desc.points.stride = sizeof(Vec3);
    desc.points.data = s.Points.data();
    desc.flags = PxConvexFlag::eCOMPUTE_CONVEX;
    return PxCreateConvexMesh(Cooking(), desc, m_Sdk.Physics->getPhysicsInsertionCallback());
  }
  PxTriangleMesh *CookMesh(const ShapeDesc &s) {
    PxTriangleMeshDesc desc;
    desc.points.count = (PxU32)s.Points.size();
    desc.points.stride = sizeof(Vec3);
    desc.points.data = s.Points.data();
    desc.triangles.count = (PxU32)(s.Indices.size() / 3);
    desc.triangles.stride = 3 * sizeof(uint32_t);
    desc.triangles.data = s.Indices.data();
    return PxCreateTriangleMesh(Cooking(), desc, m_Sdk.Physics->getPhysicsInsertionCallback());
  }

  Sdk &m_Sdk;
  PxDefaultCpuDispatcher *m_Dispatcher = nullptr;
  PxScene *m_Scene = nullptr;
  Vec3 m_Gravity;
  std::unordered_map<BodyId, BodyRecord> m_Bodies;
  std::vector<PxMaterial *> m_Materials;
  BodyId m_NextId = 0;
  std::map<std::pair<BodyId, BodyId>, int> m_Pairs;
  std::vector<Contact> m_Contacts;
};

// The PhysX SDK (one foundation per process), while the backend exists.
class PhysXBackend final : public Backend {
public:
  PhysXBackend() {
    m_Sdk.Foundation = PxCreateFoundation(PX_PHYSICS_VERSION, m_Sdk.Allocator, m_Sdk.Errors);
    if (m_Sdk.Foundation)
      m_Sdk.Physics = PxCreatePhysics(PX_PHYSICS_VERSION, *m_Sdk.Foundation, PxTolerancesScale(), false, nullptr);
  }
  ~PhysXBackend() override {
    if (m_Sdk.Physics)
      m_Sdk.Physics->release();
    if (m_Sdk.Foundation)
      m_Sdk.Foundation->release();
  }
  const char *GetName() const override { return "PhysX"; }
  Dimension GetDimension() const override { return Dimension::Three; }
  std::unique_ptr<World> CreateWorld(const Vec3 &gravity) override {
    if (!m_Sdk.Physics)
      return nullptr;
    return std::make_unique<PhysXWorld>(m_Sdk, gravity);
  }

private:
  Sdk m_Sdk;
};

} // namespace

} // namespace CatPhysics

CATPHYSICS_DECLARE_BACKEND(CatPhysics::PhysXBackend)
