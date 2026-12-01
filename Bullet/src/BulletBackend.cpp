// CatPhysics backend: Bullet Physics 3 (3D).
#include <CatPhysics/PhysicsAPI.h>

#include <btBulletDynamicsCommon.h>
#include <BulletCollision/CollisionShapes/btTriangleIndexVertexArray.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <unordered_map>

namespace CatPhysics {

namespace {

btVector3 B(const Vec3 &v) { return {v.x, v.y, v.z}; }
btQuaternion B(const Quat &q) { return btQuaternion(q.x, q.y, q.z, q.w).normalized(); }
Vec3 C(const btVector3 &v) { return {v.x(), v.y(), v.z()}; }
Quat C(const btQuaternion &q) { return {q.x(), q.y(), q.z(), q.w()}; }

constexpr float kPi = 3.14159265358979f;

// A body and what its shapes need kept alive.
struct BodyRecord {
  std::unique_ptr<btRigidBody> Body;
  std::unique_ptr<btMotionState> Motion;
  std::vector<std::unique_ptr<btCollisionShape>> Shapes; // (the compound, if any, last)
  std::vector<std::unique_ptr<btTriangleIndexVertexArray>> Meshes;
  std::vector<std::vector<float>> Vertices;
  std::vector<std::vector<int>> Indices;
  uint64_t UserData = 0;
  int Group = 1, Mask = -1;
  float GravityScale = 1.0f;
  BodyType Type = BodyType::Dynamic;
  bool InWorld = false;
  bool Sensor = false;
};

class BulletWorld final : public World {
public:
  explicit BulletWorld(const Vec3 &gravity) {
    m_Dispatcher = std::make_unique<btCollisionDispatcher>(&m_Configuration);
    m_World = std::make_unique<btDiscreteDynamicsWorld>(m_Dispatcher.get(), &m_Broadphase, &m_Solver, &m_Configuration);
    m_World->setGravity(B(gravity));
  }
  ~BulletWorld() override {
    for (auto &[id, record] : m_Bodies)
      if (record.InWorld)
        m_World->removeRigidBody(record.Body.get());
  }

  void SetGravity(const Vec3 &gravity) override {
    m_World->setGravity(B(gravity));
    for (auto &[id, record] : m_Bodies) // (each its own share of it)
      record.Body->setGravity(B(gravity) * record.GravityScale);
  }
  Vec3 GetGravity() const override { return C(m_World->getGravity()); }

  void Step(float dt, int subSteps) override {
    if (dt <= 0.0f)
      return;
    subSteps = std::max(subSteps, 1);
    m_World->stepSimulation(dt, subSteps, dt / (float)subSteps);
    CollectContacts();
  }

  BodyId CreateBody(const BodyDesc &desc) override {
    BodyRecord record;
    record.UserData = desc.UserData;
    record.GravityScale = desc.GravityScale;
    record.Type = desc.Type;
    record.Group = (int)(1u << (desc.Layer & 31));
    record.Mask = (int)desc.LayerMask;

    // The shapes, a compound when there's more than one (or one off the centre).
    float volume = 0.0f;
    std::vector<std::pair<btCollisionShape *, btTransform>> parts;
    for (const ShapeDesc &s : desc.Shapes) {
      btCollisionShape *shape = MakeShape(s, desc.Type, record, volume);
      if (!shape)
        continue;
      record.Sensor |= s.Sensor;
      parts.push_back({shape, btTransform(B(s.Rotation), B(s.Offset))});
    }
    btCollisionShape *shape = nullptr;
    if (parts.size() == 1 && parts[0].second.getOrigin().length2() < 1e-12f && parts[0].second.getRotation().getAngle() < 1e-5f) {
      shape = parts[0].first;
    } else {
      auto compound = std::make_unique<btCompoundShape>();
      for (auto &[part, transform] : parts)
        compound->addChildShape(transform, part);
      if (parts.empty()) // (no colliders: a small sphere, so it still has mass)
        compound->addChildShape(btTransform::getIdentity(), Keep(record, std::make_unique<btSphereShape>(0.05f)));
      shape = Keep(record, std::move(compound));
    }

    // Mass from density and volume (moving bodies only).
    const float density = desc.Shapes.empty() ? 1.0f : desc.Shapes.front().Density;
    const float mass = desc.Type == BodyType::Dynamic ? std::max(volume * density, 0.001f) : 0.0f;
    btVector3 inertia(0, 0, 0);
    if (mass > 0.0f)
      shape->calculateLocalInertia(mass, inertia);
    record.Motion = std::make_unique<btDefaultMotionState>(btTransform(B(desc.Rotation), B(desc.Position)));
    btRigidBody::btRigidBodyConstructionInfo info(mass, record.Motion.get(), shape, inertia);
    if (!desc.Shapes.empty()) {
      info.m_friction = desc.Shapes.front().Friction;
      info.m_restitution = desc.Shapes.front().Restitution;
    }
    info.m_linearDamping = desc.LinearDamping;
    info.m_angularDamping = desc.AngularDamping;
    record.Body = std::make_unique<btRigidBody>(info);
    btRigidBody *body = record.Body.get();
    body->setLinearVelocity(B(desc.LinearVelocity));
    body->setAngularVelocity(B(desc.AngularVelocity));
    ApplyType(record);
    if (desc.FixedRotation)
      body->setAngularFactor(0.0f);
    if (desc.Bullet) {
      btVector3 center;
      btScalar radius;
      shape->getBoundingSphere(center, radius);
      body->setCcdMotionThreshold(radius * 0.5f);
      body->setCcdSweptSphereRadius(radius * 0.4f);
    }
    if (!desc.Awake)
      body->setActivationState(ISLAND_SLEEPING);

    const BodyId id = ++m_NextId;
    body->setUserIndex((int)id);
    auto &stored = m_Bodies[id] = std::move(record);
    if (desc.Enabled)
      AddToWorld(stored);
    return id;
  }

  void DestroyBody(BodyId id) override {
    const auto it = m_Bodies.find(id);
    if (it == m_Bodies.end())
      return;
    if (it->second.InWorld)
      m_World->removeRigidBody(it->second.Body.get());
    m_Bodies.erase(it);
  }

  BodyState GetState(BodyId id) const override {
    BodyState state;
    const auto it = m_Bodies.find(id);
    if (it == m_Bodies.end())
      return state;
    const btRigidBody *body = it->second.Body.get();
    const btTransform &transform = body->getWorldTransform();
    state.Position = C(transform.getOrigin());
    state.Rotation = C(transform.getRotation());
    state.LinearVelocity = C(body->getLinearVelocity());
    state.AngularVelocity = C(body->getAngularVelocity());
    state.Awake = body->isActive();
    return state;
  }

  void SetTransform(BodyId id, const Vec3 &position, const Quat &rotation) override {
    if (BodyRecord *record = Find(id)) {
      const btTransform transform(B(rotation), B(position));
      record->Body->setWorldTransform(transform);
      record->Motion->setWorldTransform(transform);
      record->Body->activate(true);
    }
  }
  void SetVelocity(BodyId id, const Vec3 &linear, const Vec3 &angular) override {
    if (BodyRecord *record = Find(id)) {
      record->Body->setLinearVelocity(B(linear));
      record->Body->setAngularVelocity(B(angular));
      record->Body->activate(true);
    }
  }
  void SetEnabled(BodyId id, bool enabled) override {
    BodyRecord *record = Find(id);
    if (!record || record->InWorld == enabled)
      return;
    if (enabled)
      AddToWorld(*record);
    else {
      m_World->removeRigidBody(record->Body.get());
      record->InWorld = false;
    }
  }
  void SetBodyType(BodyId id, BodyType type) override {
    BodyRecord *record = Find(id);
    if (!record || record->Type == type)
      return;
    const bool inWorld = record->InWorld;
    if (inWorld)
      m_World->removeRigidBody(record->Body.get());
    record->Type = type;
    btRigidBody *body = record->Body.get();
    if (type == BodyType::Dynamic) {
      const float mass = 1.0f;
      btVector3 inertia;
      body->getCollisionShape()->calculateLocalInertia(mass, inertia);
      body->setMassProps(mass, inertia);
    } else {
      body->setMassProps(0.0f, btVector3(0, 0, 0));
    }
    body->updateInertiaTensor();
    ApplyType(*record);
    record->InWorld = false;
    if (inWorld)
      AddToWorld(*record);
  }

  void AddForce(BodyId id, const Vec3 &force, const Vec3 *point, bool wake) override {
    if (BodyRecord *record = Find(id)) {
      btRigidBody *body = record->Body.get();
      point ? body->applyForce(B(force), B(*point) - body->getCenterOfMassPosition()) : body->applyCentralForce(B(force));
      if (wake)
        body->activate(true);
    }
  }
  void AddImpulse(BodyId id, const Vec3 &impulse, const Vec3 *point, bool wake) override {
    if (BodyRecord *record = Find(id)) {
      btRigidBody *body = record->Body.get();
      point ? body->applyImpulse(B(impulse), B(*point) - body->getCenterOfMassPosition()) : body->applyCentralImpulse(B(impulse));
      if (wake)
        body->activate(true);
    }
  }
  void AddTorque(BodyId id, const Vec3 &torque, bool wake) override {
    if (BodyRecord *record = Find(id)) {
      record->Body->applyTorque(B(torque));
      if (wake)
        record->Body->activate(true);
    }
  }

  void GetContacts(std::vector<Contact> &out) override {
    out.insert(out.end(), m_Contacts.begin(), m_Contacts.end());
    m_Contacts.clear();
  }

  bool RayCast(const Vec3 &from, const Vec3 &to, RayHit &hit) const override {
    // The nearest hit that isn't a sensor.
    struct Closest final : btCollisionWorld::ClosestRayResultCallback {
      using ClosestRayResultCallback::ClosestRayResultCallback;
      bool needsCollision(btBroadphaseProxy *proxy) const override {
        const auto *object = static_cast<const btCollisionObject *>(proxy->m_clientObject);
        return !(object->getCollisionFlags() & btCollisionObject::CF_NO_CONTACT_RESPONSE) &&
               ClosestRayResultCallback::needsCollision(proxy);
      }
    } closest(B(from), B(to));
    m_World->rayTest(B(from), B(to), closest);
    if (!closest.hasHit())
      return false;
    const auto it = m_Bodies.find((BodyId)closest.m_collisionObject->getUserIndex());
    hit.UserData = it != m_Bodies.end() ? it->second.UserData : 0;
    hit.Point = C(closest.m_hitPointWorld);
    hit.Normal = C(closest.m_hitNormalWorld.normalized());
    hit.Fraction = closest.m_closestHitFraction;
    return true;
  }

private:
  template <typename T> static T *Keep(BodyRecord &record, std::unique_ptr<T> shape) {
    T *raw = shape.get();
    record.Shapes.push_back(std::move(shape));
    return raw;
  }

  btCollisionShape *MakeShape(const ShapeDesc &s, BodyType type, BodyRecord &record, float &volume) {
    switch (s.Type) {
    case ShapeType::Box: {
      const btVector3 half(std::max(s.HalfExtents.x, 0.001f), std::max(s.HalfExtents.y, 0.001f), std::max(s.HalfExtents.z, 0.001f));
      volume += 8.0f * half.x() * half.y() * half.z();
      return Keep(record, std::make_unique<btBoxShape>(half));
    }
    case ShapeType::Sphere:
      volume += 4.0f / 3.0f * kPi * s.Radius * s.Radius * s.Radius;
      return Keep(record, std::make_unique<btSphereShape>(std::max(s.Radius, 0.001f)));
    case ShapeType::Capsule:
      volume += kPi * s.Radius * s.Radius * (2.0f * s.HalfHeight) + 4.0f / 3.0f * kPi * s.Radius * s.Radius * s.Radius;
      return Keep(record, std::make_unique<btCapsuleShape>(std::max(s.Radius, 0.001f), std::max(2.0f * s.HalfHeight, 0.0f)));
    case ShapeType::Mesh:
      if (type == BodyType::Static && s.Indices.size() >= 3) {
        auto &vertices = record.Vertices.emplace_back();
        for (const Vec3 &p : s.Points)
          vertices.insert(vertices.end(), {p.x, p.y, p.z});
        auto &indices = record.Indices.emplace_back(s.Indices.begin(), s.Indices.end());
        auto mesh = std::make_unique<btTriangleIndexVertexArray>((int)indices.size() / 3, indices.data(), 3 * sizeof(int), (int)s.Points.size(),
                                                                 vertices.data(), 3 * sizeof(float));
        btTriangleIndexVertexArray *raw = mesh.get();
        record.Meshes.push_back(std::move(mesh));
        return Keep(record, std::make_unique<btBvhTriangleMeshShape>(raw, true));
      }
      [[fallthrough]]; // (a moving mesh: its hull)
    case ShapeType::Convex: {
      auto hull = std::make_unique<btConvexHullShape>();
      btVector3 lo(1e30f, 1e30f, 1e30f), hi(-1e30f, -1e30f, -1e30f);
      for (const Vec3 &p : s.Points) {
        hull->addPoint(B(p), false);
        lo.setMin(B(p));
        hi.setMax(B(p));
      }
      hull->recalcLocalAabb();
      if (!s.Points.empty())
        volume += (hi - lo).x() * (hi - lo).y() * (hi - lo).z() * 0.6f; // (about a hull's share of its box)
      return Keep(record, std::move(hull));
    }
    }
    return nullptr;
  }

  void ApplyType(BodyRecord &record) {
    btRigidBody *body = record.Body.get();
    int flags = body->getCollisionFlags() & ~(btCollisionObject::CF_KINEMATIC_OBJECT | btCollisionObject::CF_STATIC_OBJECT |
                                              btCollisionObject::CF_NO_CONTACT_RESPONSE);
    if (record.Type == BodyType::Kinematic)
      flags |= btCollisionObject::CF_KINEMATIC_OBJECT;
    if (record.Type == BodyType::Static)
      flags |= btCollisionObject::CF_STATIC_OBJECT;
    if (record.Sensor)
      flags |= btCollisionObject::CF_NO_CONTACT_RESPONSE;
    body->setCollisionFlags(flags);
    if (record.Type == BodyType::Kinematic)
      body->setActivationState(DISABLE_DEACTIVATION);
  }

  void AddToWorld(BodyRecord &record) {
    btRigidBody *body = record.Body.get();
    body->setFlags(body->getFlags() | BT_DISABLE_WORLD_GRAVITY); // (its own share of it)
    m_World->addRigidBody(body, record.Group, record.Mask);
    body->setGravity(m_World->getGravity() * record.GravityScale);
    record.InWorld = true;
  }

  BodyRecord *Find(BodyId id) {
    const auto it = m_Bodies.find(id);
    return it == m_Bodies.end() ? nullptr : &it->second;
  }

  // Pairs touching now, against last step's: what began and what ended.
  void CollectContacts() {
    std::set<std::pair<BodyId, BodyId>> touching;
    const int manifolds = m_Dispatcher->getNumManifolds();
    for (int i = 0; i < manifolds; ++i) {
      const btPersistentManifold *manifold = m_Dispatcher->getManifoldByIndexInternal(i);
      bool contact = false;
      for (int c = 0; c < manifold->getNumContacts() && !contact; ++c)
        contact = manifold->getContactPoint(c).getDistance() <= 0.01f;
      if (!contact)
        continue;
      const BodyId a = (BodyId)manifold->getBody0()->getUserIndex(), b = (BodyId)manifold->getBody1()->getUserIndex();
      touching.insert(std::minmax(a, b));
    }
    auto contactOf = [&](const std::pair<BodyId, BodyId> &pair, bool begin) {
      const BodyRecord *a = Find(pair.first), *b = Find(pair.second);
      m_Contacts.push_back({a ? a->UserData : 0, b ? b->UserData : 0, begin, (a && a->Sensor) || (b && b->Sensor)});
    };
    for (const auto &pair : touching)
      if (!m_Touching.contains(pair))
        contactOf(pair, true);
    for (const auto &pair : m_Touching)
      if (!touching.contains(pair))
        contactOf(pair, false);
    m_Touching = std::move(touching);
  }

  BodyRecord *Find(BodyId id) const { return const_cast<BulletWorld *>(this)->Find(id); }

  btDefaultCollisionConfiguration m_Configuration;
  std::unique_ptr<btCollisionDispatcher> m_Dispatcher;
  btDbvtBroadphase m_Broadphase;
  btSequentialImpulseConstraintSolver m_Solver;
  std::unique_ptr<btDiscreteDynamicsWorld> m_World;
  std::unordered_map<BodyId, BodyRecord> m_Bodies;
  BodyId m_NextId = 0;
  std::set<std::pair<BodyId, BodyId>> m_Touching;
  std::vector<Contact> m_Contacts;
};

class BulletBackend final : public Backend {
public:
  const char *GetName() const override { return "Bullet"; }
  Dimension GetDimension() const override { return Dimension::Three; }
  std::unique_ptr<World> CreateWorld(const Vec3 &gravity) override { return std::make_unique<BulletWorld>(gravity); }
};

} // namespace

} // namespace CatPhysics

CATPHYSICS_DECLARE_BACKEND(CatPhysics::BulletBackend)
