using System;
using System.Collections.Generic;
using Unity.Core;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Physics;
using Unity.Transforms;
using Yohash.Propulsion.Entities.UnityPhysics;
using Collider = Unity.Physics.Collider;
using SphereCollider = Unity.Physics.SphereCollider;
using BoxCollider = Unity.Physics.BoxCollider;

namespace Yohash.Propulsion.Entities.Tests.UnityPhysics
{
  /// <summary>
  /// A throwaway Entities world running every default system, including Unity Physics' and the
  /// Propulsion backend's, stepped one physics step at a time at 1/60 s. Bodies have no damping
  /// of their own unless a test gives them some, so measurements see only the controller.
  /// </summary>
  internal sealed class UnityPhysicsTestWorld : IDisposable
  {
    public const float Dt = 1f / 60f;

    public readonly World World;
    public EntityManager EntityManager => World.EntityManager;

    private readonly FixedStepSimulationSystemGroup fixedStep;
    private readonly List<BlobAssetReference<Collider>> colliders = new List<BlobAssetReference<Collider>>();
    private double elapsed;

    public UnityPhysicsTestWorld()
    {
      World = new World("Propulsion Unity Physics test world");
      var systems = DefaultWorldInitialization.GetAllSystems(WorldSystemFilterFlags.Default);
      DefaultWorldInitialization.AddSystemsToRootLevelSystemGroups(World, systems);

      fixedStep = World.GetExistingSystemManaged<FixedStepSimulationSystemGroup>();
      // no rate manager: each Step() runs the fixed-step group exactly once, at Dt
      fixedStep.RateManager = null;
    }

    /// <summary>Sets the world's PhysicsStep (gravity, sub-steps); without one, Unity Physics uses its defaults.</summary>
    public void SetPhysicsStep(float3 gravity, int substepCount)
    {
      var step = PhysicsStep.Default;
      step.Gravity = gravity;
      step.SubstepCount = substepCount;
      EntityManager.CreateSingleton(step);
    }

    public void Step()
    {
      elapsed += Dt;
      World.SetTime(new TimeData(elapsed, Dt));
      fixedStep.Update();
    }

    /// <summary>A 1 kg dynamic sphere, optionally offset from the body's origin, spawned moving.</summary>
    public Entity CreateSphere(
      float3 position,
      float radius = 0.5f,
      float3 offset = default,
      float3 velocity = default,
      float gravityFactor = 1f
    )
    {
      var collider = SphereCollider.Create(new SphereGeometry { Center = offset, Radius = radius });
      return CreateBody(collider, position, quaternion.identity, velocity, gravityFactor);
    }

    /// <summary>
    /// A 1 kg dynamic box: unequal sides give unequal principal inertia, and a rotated
    /// <paramref name="boxOrientation"/> tilts its principal axes away from the body's own axes.
    /// </summary>
    public Entity CreateBox(float3 position, float3 size, quaternion rotation, quaternion boxOrientation, float gravityFactor = 0f)
    {
      var collider = BoxCollider.Create(new BoxGeometry {
        Center = float3.zero,
        Orientation = boxOrientation,
        Size = size,
        BevelRadius = 0f,
      });
      return CreateBody(collider, position, rotation, float3.zero, gravityFactor);
    }

    private Entity CreateBody(BlobAssetReference<Collider> collider, float3 position, quaternion rotation, float3 velocity, float gravityFactor)
    {
      colliders.Add(collider);
      var entity = EntityManager.CreateEntity();
      EntityManager.AddComponentData(entity, LocalTransform.FromPositionRotation(position, rotation));
      EntityManager.AddComponentData(entity, new PhysicsCollider { Value = collider });
      EntityManager.AddComponentData(entity, new PhysicsVelocity { Linear = velocity });
      EntityManager.AddComponentData(entity, PhysicsMass.CreateDynamic(collider.Value.MassProperties, 1f));
      EntityManager.AddComponentData(entity, new PhysicsDamping { Linear = 0f, Angular = 0f });
      EntityManager.AddComponentData(entity, new PhysicsGravityFactor { Value = gravityFactor });
      EntityManager.AddSharedComponent(entity, new PhysicsWorldIndex(0));
      return entity;
    }

    public LocalTransform Transform(Entity entity) => EntityManager.GetComponentData<LocalTransform>(entity);
    public PhysicsVelocity Velocity(Entity entity) => EntityManager.GetComponentData<PhysicsVelocity>(entity);
    public PhysicsMass Mass(Entity entity) => EntityManager.GetComponentData<PhysicsMass>(entity);

    public float3 CenterOfMass(Entity entity) => UnityPhysicsState.CenterOfMass(Transform(entity), Mass(entity));
    public float3 AngularVelocity(Entity entity) => UnityPhysicsState.AngularVelocity(Velocity(entity), Mass(entity), Transform(entity));

    public void Dispose()
    {
      if (World.IsCreated) { World.Dispose(); }
      foreach (var collider in colliders) {
        if (collider.IsCreated) { collider.Dispose(); }
      }
    }
  }
}
