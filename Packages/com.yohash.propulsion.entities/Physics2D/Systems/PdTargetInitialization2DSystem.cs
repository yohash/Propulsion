using ECSPhysics2D;
using Unity.Burst;
using Unity.Entities;

namespace Yohash.Propulsion.Entities.Physics2D
{
  /// <summary>
  /// Starts controllers with their body at rest: for every <see cref="PdPosition2D"/> and
  /// <see cref="PdRotation2D"/> whose <c>TargetInitialized</c> is false, sets the target from the
  /// live body (its centre of mass and angle, with zero target velocity) and resets its history
  /// component, if it has one. Controllers created with <c>WithTarget</c> are left alone.
  ///
  /// Runs first in <see cref="Propulsion2DSystemGroup"/>, after ECSPhysics2D has created this
  /// step's bodies and shapes, the earliest point a new body's centre of mass is known. A body
  /// that isn't valid yet is initialised on the first step it is.
  /// </summary>
  [UpdateInGroup(typeof(Propulsion2DSystemGroup), OrderFirst = true)]
  [BurstCompile]
  public partial struct PdTargetInitialization2DSystem : ISystem
  {
    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
      state.RequireForUpdate<PhysicsWorldSingleton>();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
      foreach (var (controller, bodyComponent, entity) in SystemAPI
                 .Query<RefRW<PdPosition2D>, RefRO<PhysicsBodyComponent>>()
                 .WithAll<PhysicsDynamicTag>()
                 .WithEntityAccess()) {
        if (controller.ValueRO.TargetInitialized || !bodyComponent.ValueRO.IsValid) { continue; }
        var centerOfMass = EcsPhysics2DState.CenterOfMass(bodyComponent.ValueRO.Body);

        if (SystemAPI.HasComponent<PdPositionHistory2D>(entity)) {
          var history = SystemAPI.GetComponentRW<PdPositionHistory2D>(entity);
          PdTargetInitialization2D.Initialize(ref controller.ValueRW, ref history.ValueRW, centerOfMass);
        } else {
          PdTargetInitialization2D.Initialize(ref controller.ValueRW, centerOfMass);
        }
      }

      foreach (var (controller, bodyComponent, entity) in SystemAPI
                 .Query<RefRW<PdRotation2D>, RefRO<PhysicsBodyComponent>>()
                 .WithAll<PhysicsDynamicTag>()
                 .WithEntityAccess()) {
        if (controller.ValueRO.TargetInitialized || !bodyComponent.ValueRO.IsValid) { continue; }
        float angle = EcsPhysics2DState.Angle(bodyComponent.ValueRO.Body);

        if (SystemAPI.HasComponent<PdRotationHistory2D>(entity)) {
          var history = SystemAPI.GetComponentRW<PdRotationHistory2D>(entity);
          PdTargetInitialization2D.Initialize(ref controller.ValueRW, ref history.ValueRW, angle);
        } else {
          PdTargetInitialization2D.Initialize(ref controller.ValueRW, angle);
        }
      }
    }
  }
}
