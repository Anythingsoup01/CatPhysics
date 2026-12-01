// CatPhysics backend: Box2D v3 (2D).
#include <CatPhysics/PhysicsAPI.h>

#include <box2d/box2d.h>

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace CatPhysics {

namespace {

b2Vec2 V2(const Vec3 &v) { return {v.x, v.y}; }
Vec3 V3(b2Vec2 v) { return {v.x, v.y, 0.0f}; }

// The turn about z of a rotation.
float AngleZ(const Quat &q) { return std::atan2(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z)); }
Quat FromAngleZ(float angle) { return {0.0f, 0.0f, std::sin(angle * 0.5f), std::cos(angle * 0.5f)}; }

b2BodyType BodyTypeOf(BodyType type) {
  switch (type) {
  case BodyType::Static: return b2_staticBody;
  case BodyType::Kinematic: return b2_kinematicBody;
  default: return b2_dynamicBody;
  }
}

uint64_t UserDataOf(b2ShapeId shape) {
  if (!b2Shape_IsValid(shape))
    return 0;
  return (uint64_t)(uintptr_t)b2Body_GetUserData(b2Shape_GetBody(shape));
}

class Box2DWorld final : public World {
public:
  explicit Box2DWorld(const Vec3 &gravity) {
    b2WorldDef def = b2DefaultWorldDef();
    def.gravity = V2(gravity);
    m_World = b2CreateWorld(&def);
  }
  ~Box2DWorld() override { b2DestroyWorld(m_World); }

  void SetGravity(const Vec3 &gravity) override { b2World_SetGravity(m_World, V2(gravity)); }
  Vec3 GetGravity() const override { return V3(b2World_GetGravity(m_World)); }

  void Step(float dt, int subSteps) override {
    if (dt <= 0.0f)
      return;
    b2World_Step(m_World, dt, std::max(subSteps, 1));
    // Contacts and sensor overlaps, by the bodies' user data.
    const b2ContactEvents contacts = b2World_GetContactEvents(m_World);
    for (int i = 0; i < contacts.beginCount; ++i)
      m_Contacts.push_back({UserDataOf(contacts.beginEvents[i].shapeIdA), UserDataOf(contacts.beginEvents[i].shapeIdB), true, false});
    for (int i = 0; i < contacts.endCount; ++i)
      m_Contacts.push_back({UserDataOf(contacts.endEvents[i].shapeIdA), UserDataOf(contacts.endEvents[i].shapeIdB), false, false});
    const b2SensorEvents sensors = b2World_GetSensorEvents(m_World);
    for (int i = 0; i < sensors.beginCount; ++i)
      m_Contacts.push_back({UserDataOf(sensors.beginEvents[i].sensorShapeId), UserDataOf(sensors.beginEvents[i].visitorShapeId), true, true});
    for (int i = 0; i < sensors.endCount; ++i)
      m_Contacts.push_back({UserDataOf(sensors.endEvents[i].sensorShapeId), UserDataOf(sensors.endEvents[i].visitorShapeId), false, true});
  }

  BodyId CreateBody(const BodyDesc &desc) override {
    b2BodyDef def = b2DefaultBodyDef();
    def.type = BodyTypeOf(desc.Type);
    def.position = V2(desc.Position);
    def.rotation = b2MakeRot(AngleZ(desc.Rotation));
    def.linearVelocity = V2(desc.LinearVelocity);
    def.angularVelocity = desc.AngularVelocity.z;
    def.linearDamping = desc.LinearDamping;
    def.angularDamping = desc.AngularDamping;
    def.gravityScale = desc.GravityScale;
    def.motionLocks.angularZ = desc.FixedRotation;
    def.isBullet = desc.Bullet;
    def.isEnabled = desc.Enabled;
    def.isAwake = desc.Awake;
    def.userData = (void *)(uintptr_t)desc.UserData;
    const b2BodyId body = b2CreateBody(m_World, &def);

    for (const ShapeDesc &s : desc.Shapes) {
      b2ShapeDef shape = b2DefaultShapeDef();
      shape.density = s.Density;
      shape.material.friction = s.Friction;
      shape.material.restitution = s.Restitution;
      shape.isSensor = s.Sensor;
      shape.enableSensorEvents = true;
      shape.enableContactEvents = true;
      shape.filter.categoryBits = 1ull << (desc.Layer & 31);
      shape.filter.maskBits = desc.LayerMask;
      const b2Vec2 offset = V2(s.Offset);
      const float angle = AngleZ(s.Rotation);
      switch (s.Type) {
      case ShapeType::Box: {
        const b2Polygon box = b2MakeOffsetBox(s.HalfExtents.x, s.HalfExtents.y, offset, b2MakeRot(angle));
        b2CreatePolygonShape(body, &shape, &box);
        break;
      }
      case ShapeType::Sphere: {
        const b2Circle circle{offset, s.Radius};
        b2CreateCircleShape(body, &shape, &circle);
        break;
      }
      case ShapeType::Capsule: {
        const b2Rot rot = b2MakeRot(angle);
        const b2Vec2 up = b2RotateVector(rot, b2Vec2{0.0f, s.HalfHeight});
        const b2Capsule capsule{b2Sub(offset, up), b2Add(offset, up), s.Radius};
        b2CreateCapsuleShape(body, &shape, &capsule);
        break;
      }
      case ShapeType::Convex:
      case ShapeType::Mesh: { // (2D: a mesh's outline is its hull)
        std::vector<b2Vec2> points;
        for (const Vec3 &p : s.Points)
          points.push_back(b2Add(offset, b2RotateVector(b2MakeRot(angle), V2(p))));
        if (points.size() > B2_MAX_POLYGON_VERTICES)
          points.resize(B2_MAX_POLYGON_VERTICES);
        const b2Hull hull = b2ComputeHull(points.data(), (int)points.size());
        if (hull.count >= 3) {
          const b2Polygon polygon = b2MakePolygon(&hull, 0.0f);
          b2CreatePolygonShape(body, &shape, &polygon);
        }
        break;
      }
      }
    }
    const BodyId id = b2StoreBodyId(body);
    m_Bodies.insert(id);
    return id;
  }

  void DestroyBody(BodyId id) override {
    if (!m_Bodies.erase(id))
      return;
    b2DestroyBody(b2LoadBodyId(id));
  }

  BodyState GetState(BodyId id) const override {
    BodyState state;
    const b2BodyId body = b2LoadBodyId(id);
    if (!m_Bodies.contains(id) || !b2Body_IsValid(body))
      return state;
    state.Position = V3(b2Body_GetPosition(body));
    state.Rotation = FromAngleZ(b2Rot_GetAngle(b2Body_GetRotation(body)));
    state.LinearVelocity = V3(b2Body_GetLinearVelocity(body));
    state.AngularVelocity = {0.0f, 0.0f, b2Body_GetAngularVelocity(body)};
    state.Awake = b2Body_IsAwake(body);
    return state;
  }

  void SetTransform(BodyId id, const Vec3 &position, const Quat &rotation) override {
    if (m_Bodies.contains(id))
      b2Body_SetTransform(b2LoadBodyId(id), V2(position), b2MakeRot(AngleZ(rotation)));
  }
  void SetVelocity(BodyId id, const Vec3 &linear, const Vec3 &angular) override {
    if (!m_Bodies.contains(id))
      return;
    b2Body_SetLinearVelocity(b2LoadBodyId(id), V2(linear));
    b2Body_SetAngularVelocity(b2LoadBodyId(id), angular.z);
  }
  void SetEnabled(BodyId id, bool enabled) override {
    if (!m_Bodies.contains(id))
      return;
    enabled ? b2Body_Enable(b2LoadBodyId(id)) : b2Body_Disable(b2LoadBodyId(id));
  }
  void SetBodyType(BodyId id, BodyType type) override {
    if (m_Bodies.contains(id))
      b2Body_SetType(b2LoadBodyId(id), BodyTypeOf(type));
  }

  void AddForce(BodyId id, const Vec3 &force, const Vec3 *point, bool wake) override {
    if (!m_Bodies.contains(id))
      return;
    point ? b2Body_ApplyForce(b2LoadBodyId(id), V2(force), V2(*point), wake) : b2Body_ApplyForceToCenter(b2LoadBodyId(id), V2(force), wake);
  }
  void AddImpulse(BodyId id, const Vec3 &impulse, const Vec3 *point, bool wake) override {
    if (!m_Bodies.contains(id))
      return;
    point ? b2Body_ApplyLinearImpulse(b2LoadBodyId(id), V2(impulse), V2(*point), wake)
          : b2Body_ApplyLinearImpulseToCenter(b2LoadBodyId(id), V2(impulse), wake);
  }
  void AddTorque(BodyId id, const Vec3 &torque, bool wake) override {
    if (m_Bodies.contains(id))
      b2Body_ApplyTorque(b2LoadBodyId(id), torque.z, wake);
  }

  void GetContacts(std::vector<Contact> &out) override {
    out.insert(out.end(), m_Contacts.begin(), m_Contacts.end());
    m_Contacts.clear();
  }

  bool RayCast(const Vec3 &from, const Vec3 &to, RayHit &hit) const override {
    // The nearest hit that isn't a sensor (returning the fraction clips the ray there).
    struct Closest {
      bool Hit = false;
      RayHit Result;
    } closest;
    auto callback = [](b2ShapeId shape, b2Pos point, b2Vec2 normal, float fraction, void *context) -> float {
      if (b2Shape_IsSensor(shape))
        return -1.0f; // (ignored: the ray goes on)
      auto *c = static_cast<Closest *>(context);
      c->Hit = true;
      c->Result = {UserDataOf(shape), V3(point), V3(normal), fraction};
      return fraction;
    };
    const b2Vec2 origin = V2(from), translation = b2Sub(V2(to), origin);
    b2World_CastRay(m_World, origin, translation, b2DefaultQueryFilter(), callback, &closest);
    if (closest.Hit)
      hit = closest.Result;
    return closest.Hit;
  }

private:
  b2WorldId m_World;
  std::unordered_set<BodyId> m_Bodies;
  std::vector<Contact> m_Contacts;
};

class Box2DBackend final : public Backend {
public:
  const char *GetName() const override { return "Box2D"; }
  Dimension GetDimension() const override { return Dimension::Two; }
  std::unique_ptr<World> CreateWorld(const Vec3 &gravity) override { return std::make_unique<Box2DWorld>(gravity); }
};

} // namespace

} // namespace CatPhysics

CATPHYSICS_DECLARE_BACKEND(CatPhysics::Box2DBackend)
