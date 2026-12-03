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
  /// Sample: four ECSPhysics2D bodies under gravity, each driven by forces from Propulsion's PD
  /// controllers while other forces act on them too. It shows both ways to start a controller:
  /// <c>AtRest</c> (hold wherever the body is) and <c>WithTarget</c> (start with the targets
  /// given, e.g. already in motion).
  ///
  ///   Left:    starts AtRest, holding its position and heading, and is kicked off-centre every
  ///            3 seconds by an ECSPhysics2D impulse. It recovers at its tuned frequency and
  ///            damping.
  ///   Middle:  starts WithTarget, already moving with the target circling at 2 m radius, and
  ///            faces its direction of travel. Only the target position and angle are written
  ///            after that; the history components derive the target velocities, so it tracks
  ///            with no lag.
  ///   Right:   starts AtRest, holds its position against a constant ECSPhysics2D "wind"
  ///            force, so it settles a little downwind, and snaps its heading between 0 and 90
  ///            degrees every 2 seconds, resetting its rotation history on each snap.
  ///   Missile: a small ball launched from the bottom left at 8.6 m/s, in motion from its first
  ///            step. It starts WithTarget (the point 1.5 m above the middle box, moving with
  ///            it) and chases that point, arcing in under gravity compensation, then hovers
  ///            above the box as it circles.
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
      var follower = CreateBox(em, start);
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

      // missile: launched in motion, chasing the point above the middle box
      var hoverOffset = new float2(0f, 1.5f);
      var missile = CreateBall(em, new float2(-6f, -3f), velocity: new float2(5f, 7f));
      em.AddComponentData(missile, PdPosition2D.WithTarget(new StablePdSettings(1.2f, 0.6f), start + hoverOffset, startVelocity));
      em.AddComponentData(missile, new PdPositionHistory2D());
      em.AddComponentData(missile, new SampleChase { Target = follower, Offset = hoverOffset });
    }

    private static Entity CreateBox(EntityManager em, float2 position)
    {
      var entity = em.CreateEntity();
      em.AddComponentData(entity, LocalTransform.FromPosition(position.x, position.y, 0f));
      em.AddComponentData(entity, new PhysicsBodyComponent { WorldIndex = 0, GravityScale = 1f });
      em.AddComponent<PhysicsDynamicTag>(entity);
      em.AddComponentData(entity, new PhysicsMaterial { Friction = 0.4f, Bounciness = 0.2f, Density = 1f });
      em.AddComponentData(entity, CollisionFilter.Default);
      em.AddComponentData(entity, new PhysicsShapeBox { Size = new float2(1f, 1f), Center = float2.zero, Rotation = 0f });
      return entity;
    }

    private static Entity CreateBall(EntityManager em, float2 position, float2 velocity)
    {
      var entity = em.CreateEntity();
      em.AddComponentData(entity, LocalTransform.FromPosition(position.x, position.y, 0f));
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
