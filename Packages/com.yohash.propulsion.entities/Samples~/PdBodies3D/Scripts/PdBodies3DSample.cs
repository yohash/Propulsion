using System.Collections.Generic;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Physics;
using Unity.Physics.Authoring;
using Unity.Physics.Extensions;
using Unity.Transforms;
using UnityEngine;
using Yohash.Propulsion.Core;
using BoxCollider = Unity.Physics.BoxCollider;
using Collider = Unity.Physics.Collider;
using SphereCollider = Unity.Physics.SphereCollider;

namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>
  /// Sample: five Unity Physics bodies under gravity, each driven by Propulsion's PD controllers
  /// while other pushes act on them too. It shows both ways to start a controller:
  /// <c>AtRest</c> (hold wherever the body is) and <c>WithTarget</c> (start with the targets
  /// given, e.g. already in motion).
  ///
  ///   Left:    starts AtRest, holding its position and orientation, and is kicked off-centre
  ///            every 3 seconds. It recovers at its tuned frequency and damping.
  ///   Middle:  launched around a horizontal circle at the target's speed, facing and turning
  ///            with it, and started WithTarget with that same motion, so it is on its target
  ///            from the first frame. Only the target position and orientation are written after
  ///            that; the history components derive the target velocities.
  ///   Right:   starts AtRest, holds against a steady 4 N "wind", so it settles a little
  ///            downwind, and snaps its heading between 0 and 90 degrees every 2 seconds,
  ///            resetting its rotation history on each snap.
  ///   Missile: a small ball launched at about 7.8 m/s. It starts WithTarget (the point 1.5 m
  ///            above the middle box, and that point's velocity), so its controller takes over
  ///            from the launch without stopping it first. Its gains are soft (0.5 Hz), so the
  ///            launch carries it in an arc before it settles above the box.
  ///   Lifter:  far left, a box with a weak engine: MaxForce 14 N for its 9.8 N weight, and
  ///            MaxTorque 0.3 N m. Every 4 seconds its target jumps 5 m up or down and its
  ///            heading 90 degrees. Its stiff gains (3 Hz) ask for far more than it has, so it
  ///            climbs and turns as hard as it can, and starts braking in time to arrive
  ///            without overshooting.
  ///
  /// The bodies are created in code, so the scene only needs a camera and this component. They
  /// are drawn with Unity Physics' debug display (collider outlines); turn on <b>Gizmos</b> in the
  /// Game view to see them. No render pipeline or Entities Graphics is needed. The display only
  /// draws bodies with a <c>LocalToWorld</c>, which baking adds but code-created entities don't
  /// get, so <c>CreateBody</c> adds it.
  ///
  /// Bodies use Unity Physics' default damping (0.01 linear, 0.05 angular), which adds slightly
  /// to the controllers' own damping.
  /// </summary>
  public class PdBodies3DSample : MonoBehaviour
  {
    private readonly List<BlobAssetReference<Collider>> colliders = new List<BlobAssetReference<Collider>>();

    private void Start()
    {
      var world = World.DefaultGameObjectInjectionWorld;
      if (world == null) {
        Debug.LogError("PdBodies3DSample: no default Entities world.");
        return;
      }
      var em = world.EntityManager;
      em.CreateSingleton<PdBodies3DSampleTag>();
      em.CreateSingleton(new PhysicsDebugDisplayData { DrawColliders = 1 });

      // left: at rest, holds where it is placed, and is kicked
      var holder = CreateBox(em, new float3(-5f, 1f, 0f), quaternion.identity);
      em.AddComponentData(holder, PdPosition3D.AtRest(new StablePdSettings(1.5f, 0.5f)));
      em.AddComponentData(holder, PdRotation3D.AtRest(new StablePdSettings(1.5f, 0.4f)));
      AddHistories(em, holder);
      em.AddComponentData(holder, new SampleKick { Interval = 3f, Impulse = new float3(2f, 3f, 0f), Offset = new float3(0f, 0.5f, 0.3f) });

      // middle: launched around a horizontal circle, already moving with its target
      const float radius = 2f, period = 5f;
      float omega = 2f * math.PI / period;
      var center = new float3(0f, 1f, 0f);
      var start = center + new float3(radius, 0f, 0f);
      var startVelocity = new float3(0f, 0f, radius * omega);   // the circle's tangent at the start
      var startSpin = new float3(0f, -omega, 0f);               // facing the tangent turns it about -Y
      var follower = CreateBox(em, start, quaternion.identity, startVelocity, startSpin);
      em.AddComponentData(follower, PdPosition3D.WithTarget(new StablePdSettings(2f, 1f), start, startVelocity));
      em.AddComponentData(follower, PdRotation3D.WithTarget(new StablePdSettings(3f, 1f), quaternion.identity, startSpin));
      AddHistories(em, follower);
      em.AddComponentData(follower, new SampleTarget { Mode = SampleTargetMode.Circle, Center = center, Radius = radius, Period = period });

      // right: at rest, holds against the wind, and snaps its heading
      var vane = CreateBox(em, new float3(5f, 1f, 0f), quaternion.identity);
      em.AddComponentData(vane, PdPosition3D.AtRest(new StablePdSettings(1f, 1f)));
      em.AddComponentData(vane, PdRotation3D.AtRest(new StablePdSettings(2f, 0.7f)));
      AddHistories(em, vane);
      em.AddComponentData(vane, new SampleWind { Force = new float3(4f, 0f, 0f) });
      em.AddComponentData(vane, new SampleTarget { Mode = SampleTargetMode.SnapHeading, Period = 4f });

      // missile: launched in motion, chasing the point above the middle box. Soft gains (0.5 Hz)
      // so its launch velocity visibly shapes the arc instead of being overpowered at once.
      var hoverOffset = new float3(0f, 1.5f, 0f);
      var missile = CreateBall(em, new float3(-2f, -1.5f, -2f), new float3(4f, 6f, 3f));
      em.AddComponentData(missile, PdPosition3D.WithTarget(new StablePdSettings(0.5f, 0.7f), start + hoverOffset, startVelocity));
      em.AddComponentData(missile, new PdPositionHistory3D());
      em.AddComponentData(missile, new SampleChase { Target = follower, Offset = hoverOffset });

      // lifter: a weak engine (MaxForce 14 N for its 1 kg) and motor (MaxTorque 0.3 N m). Its
      // target jumps 5 m every 4 seconds; with stiff gains, the caps shape how it gets there.
      var lifterStart = new float3(-8.5f, -1f, 0f);
      var lifter = CreateBox(em, lifterStart, quaternion.identity);
      var lift = PdPosition3D.AtRest(new StablePdSettings(3f, 1f));
      lift.MaxForce = 14f;
      em.AddComponentData(lifter, lift);
      var turn = PdRotation3D.AtRest(new StablePdSettings(4f, 1f));
      turn.MaxTorque = 0.3f;
      em.AddComponentData(lifter, turn);
      AddHistories(em, lifter);
      em.AddComponentData(lifter, new SampleTarget { Mode = SampleTargetMode.Lift, Center = lifterStart, Radius = 5f, Period = 8f });
    }

    private void OnDestroy()
    {
      foreach (var collider in colliders) {
        if (collider.IsCreated) { collider.Dispose(); }
      }
      colliders.Clear();
    }

    private Entity CreateBox(EntityManager em, float3 position, quaternion rotation, float3 velocity = default, float3 angularVelocity = default)
    {
      var collider = BoxCollider.Create(new BoxGeometry {
        Center = float3.zero,
        Orientation = quaternion.identity,
        Size = new float3(1f, 1f, 1f),
        BevelRadius = 0.02f,
      });
      return CreateBody(em, collider, position, rotation, velocity, angularVelocity);
    }

    private Entity CreateBall(EntityManager em, float3 position, float3 velocity)
    {
      var collider = SphereCollider.Create(new SphereGeometry { Center = float3.zero, Radius = 0.25f });
      return CreateBody(em, collider, position, quaternion.identity, velocity, float3.zero);
    }

    private Entity CreateBody(EntityManager em, BlobAssetReference<Collider> collider, float3 position, quaternion rotation, float3 velocity, float3 angularVelocity)
    {
      colliders.Add(collider);
      var mass = PhysicsMass.CreateDynamic(collider.Value.MassProperties, 1f);
      var physicsVelocity = new PhysicsVelocity { Linear = velocity };
      // angularVelocity is world space; Unity Physics stores it in the body's inertia frame
      physicsVelocity.SetAngularVelocityWorldSpace(mass, rotation, angularVelocity);

      var entity = em.CreateEntity();
      em.AddComponentData(entity, LocalTransform.FromPositionRotation(position, rotation));
      // created in code, so add LocalToWorld ourselves (baking would): Unity Physics' debug
      // display only draws bodies that have it
      em.AddComponentData(entity, new LocalToWorld { Value = float4x4.TRS(position, rotation, new float3(1f)) });
      em.AddComponentData(entity, new PhysicsCollider { Value = collider });
      em.AddComponentData(entity, physicsVelocity);
      em.AddComponentData(entity, mass);
      em.AddComponentData(entity, new PhysicsDamping { Linear = 0.01f, Angular = 0.05f });
      em.AddSharedComponent(entity, new PhysicsWorldIndex(0));
      return entity;
    }

    private static void AddHistories(EntityManager em, Entity entity)
    {
      em.AddComponentData(entity, new PdPositionHistory3D());
      em.AddComponentData(entity, new PdRotationHistory3D());
    }
  }
}
