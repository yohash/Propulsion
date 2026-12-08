using ECSPhysics2D;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEngine;
using Yohash.Propulsion.Core;
using PhysicsMaterial = ECSPhysics2D.PhysicsMaterial;

namespace Yohash.Propulsion.Entities.Samples
{
  /// <summary>
  /// Sample: five ECSPhysics2D bodies under gravity, each driven by forces from Propulsion's PD
  /// controllers while other forces act on them too. It shows both ways to start a controller:
  /// <c>AtRest</c> (hold wherever the body is) and <c>WithTarget</c> (start with the targets
  /// given, e.g. already in motion).
  ///
  ///   Left:    starts AtRest, holding its position and heading, and is kicked off-centre every
  ///            3 seconds by an ECSPhysics2D impulse. It recovers at its tuned frequency and
  ///            damping.
  ///   Middle:  launched along the circle at the target's speed, heading and turning rate, and
  ///            started WithTarget with that same motion, so it is on its target from the first
  ///            frame. Only the target position and angle are written after that; the history
  ///            components derive the target velocities, so it tracks with no lag.
  ///   Right:   starts AtRest, holds its position against a constant ECSPhysics2D "wind"
  ///            force, so it settles a little downwind, and snaps its heading between 0 and 90
  ///            degrees every 2 seconds, resetting its rotation history on each snap.
  ///   Missile: a small ball launched up and to the right at 9.2 m/s. It starts WithTarget (the
  ///            point 1.2 m above the middle box, and that point's velocity), so its controller
  ///            takes over from the launch without stopping it first. Its gains are soft
  ///            (0.5 Hz), so the launch velocity carries it up in an arc before it settles and
  ///            hovers above the box as it circles, trailing slightly on the turns. It flies
  ///            close enough to clip the box on its way up and about once a lap after that;
  ///            each hit knocks it aside and sets it spinning, and it has to wrestle its way
  ///            back. A rotation controller keeps it facing the point it's chasing, so it also
  ///            turns back from that spin and points where it's going.
  ///   Lifter:  far left, a box with a weak engine: MaxForce 14 N for its 9.8 N weight, and
  ///            MaxTorque 0.3 N m. Every 4 seconds its target jumps 5 m up or down and its
  ///            heading 90 degrees. Its stiff gains (3 Hz) ask for far more than it has, so it
  ///            climbs and turns as hard as it can, and starts braking in time to arrive
  ///            without overshooting.
  ///
  /// The bodies are created in code, like ECSPhysics2D's spawners, so the scene only needs a
  /// camera and this component. Turn on <b>ECS Physics 2D > Debug Draw Enabled</b> to see them.
  /// </summary>
  public class PdBodies2DSample : MonoBehaviour
  {
    private void Start()
    {
      var world = World.DefaultGameObjectInjectionWorld;
      if (world == null) {
        Debug.LogError("PdBodies2DSample: no default Entities world.");
        return;
      }
      var em = world.EntityManager;
      em.CreateSingleton<PdBodies2DSampleTag>();

      // left: at rest, holds where it is placed, and is kicked
      var holder = CreateBox(em, new float2(-5f, 1f));
      em.AddComponentData(holder, PdPosition2D.AtRest(new StablePdSettings(1.5f, 0.5f)));
      em.AddComponentData(holder, PdRotation2D.AtRest(new StablePdSettings(1.5f, 0.4f)));
      AddHistories(em, holder);
      em.AddComponentData(holder, new SampleKick { Interval = 3f, Impulse = new float2(3f, 4f), Offset = new float2(0f, 0.5f) });

      // middle: starts with a circling target already in motion, facing its direction of travel
      const float radius = 2f, period = 5f;
      float omega = 2f * math.PI / period;
      var center = new float2(0f, 1f);
      var start = center + new float2(radius, 0f);
      var startVelocity = new float2(0f, radius * omega);
      // the body itself is launched along the circle, facing and turning with its target, so it
      // really starts in motion rather than catching up from rest
      var follower = CreateBox(em, start, startVelocity, 0.5f * math.PI, omega);
      em.AddComponentData(follower, PdPosition2D.WithTarget(new StablePdSettings(2f, 1f), start, startVelocity));
      em.AddComponentData(follower, PdRotation2D.WithTarget(new StablePdSettings(3f, 1f), 0.5f * math.PI, omega));
      AddHistories(em, follower);
      em.AddComponentData(follower, new SampleTarget { Mode = SampleTargetMode.Circle, Center = center, Radius = radius, Period = period });

      // right: at rest, holds against the wind, and snaps its heading
      var vane = CreateBox(em, new float2(5f, 1f));
      em.AddComponentData(vane, PdPosition2D.AtRest(new StablePdSettings(1f, 1f)));
      em.AddComponentData(vane, PdRotation2D.AtRest(new StablePdSettings(2f, 0.7f)));
      AddHistories(em, vane);
      em.AddComponentData(vane, PhysicsForce.CreateCentralForce(new float2(4f, 0f)));
      em.AddComponentData(vane, new SampleTarget { Mode = SampleTargetMode.SnapHeading, Period = 4f });

      // missile: launched in motion, chasing the point above the middle box. Soft gains (0.5 Hz)
      // so its launch velocity visibly shapes the arc instead of being overpowered at once.
      // It also faces the point it's chasing: SampleChaseSystem aims its target angle there every
      // step, and it's launched already facing it.
      var hoverOffset = new float2(0f, 1.2f);
      var missileStart = new float2(-2f, -2.5f);
      var toChasePoint = start + hoverOffset - missileStart;
      float aim = math.atan2(toChasePoint.y, toChasePoint.x);
      var missile = CreateBall(em, missileStart, velocity: new float2(6f, 7f), angle: aim);
      em.AddComponentData(missile, PdPosition2D.WithTarget(new StablePdSettings(0.5f, 0.7f), start + hoverOffset, startVelocity));
      em.AddComponentData(missile, PdRotation2D.WithTarget(new StablePdSettings(3f, 1f), aim));
      AddHistories(em, missile);
      em.AddComponentData(missile, new SampleChase { Target = follower, Offset = hoverOffset });

      // lifter: a weak engine (MaxForce 14 N for its 1 kg) and motor (MaxTorque 0.3 N m). Its
      // target jumps 5 m every 4 seconds; with stiff gains, the caps shape how it gets there.
      var lifterStart = new float2(-8.5f, -2f);
      var lifter = CreateBox(em, lifterStart);
      var lift = PdPosition2D.AtRest(new StablePdSettings(3f, 1f));
      lift.MaxForce = 14f;
      em.AddComponentData(lifter, lift);
      var turn = PdRotation2D.AtRest(new StablePdSettings(4f, 1f));
      turn.MaxTorque = 0.3f;
      em.AddComponentData(lifter, turn);
      AddHistories(em, lifter);
      em.AddComponentData(lifter, new SampleTarget { Mode = SampleTargetMode.Lift, Center = lifterStart, Radius = 5f, Period = 8f });
    }

    // angularVelocity is in rad/s; ECSPhysics2D hands InitialAngularVelocity to Unity's 2D physics,
    // which works in degrees per second, so it's converted here
    private static Entity CreateBox(EntityManager em, float2 position, float2 velocity = default, float angle = 0f, float angularVelocity = 0f)
    {
      var entity = em.CreateEntity();
      var transform = LocalTransform.FromPosition(position.x, position.y, 0f);
      transform.Rotation = quaternion.RotateZ(angle);
      em.AddComponentData(entity, transform);
      em.AddComponentData(entity, new PhysicsBodyComponent {
        WorldIndex = 0,
        GravityScale = 1f,
        InitialLinearVelocity = velocity,
        InitialAngularVelocity = math.degrees(angularVelocity),
      });
      em.AddComponent<PhysicsDynamicTag>(entity);
      em.AddComponentData(entity, new PhysicsMaterial { Friction = 0.4f, Bounciness = 0.2f, Density = 1f });
      em.AddComponentData(entity, CollisionFilter.Default);
      em.AddComponentData(entity, new PhysicsShapeBox { Size = new float2(1f, 1f), Center = float2.zero, Rotation = 0f });
      return entity;
    }

    private static Entity CreateBall(EntityManager em, float2 position, float2 velocity, float angle = 0f)
    {
      var entity = em.CreateEntity();
      var transform = LocalTransform.FromPosition(position.x, position.y, 0f);
      transform.Rotation = quaternion.RotateZ(angle);
      em.AddComponentData(entity, transform);
      em.AddComponentData(entity, new PhysicsBodyComponent { WorldIndex = 0, GravityScale = 1f, InitialLinearVelocity = velocity });
      em.AddComponent<PhysicsDynamicTag>(entity);
      em.AddComponentData(entity, new PhysicsMaterial { Friction = 0.4f, Bounciness = 0.2f, Density = 1f });
      em.AddComponentData(entity, CollisionFilter.Default);
      em.AddComponentData(entity, new PhysicsShapeCircle { Radius = 0.25f, Center = float2.zero });
      return entity;
    }

    private static void AddHistories(EntityManager em, Entity entity)
    {
      em.AddComponentData(entity, new PdPositionHistory2D());
      em.AddComponentData(entity, new PdRotationHistory2D());
    }
  }
}
