using Unity.Burst;
using Unity.Entities;
using Unity.Physics;
using Unity.Transforms;

namespace Yohash.Propulsion.Entities.UnityPhysics
{
  /// <summary>
  /// Starts controllers with their body at rest: for every <see cref="PdPosition3D"/> and
  /// <see cref="PdRotation3D"/> whose <c>TargetInitialized</c> is false, sets the target from the
  /// body (its centre of mass and orientation, with zero target velocity) and resets its history
  /// component, if it has one. Controllers created with <c>WithTarget</c> are left alone.
  ///
  /// Inside <see cref="Propulsion3DSystemGroup"/> it runs <b>after derivation</b> and before
  /// control, so with a system writing the target every step, the jump from the body's pose to
  /// the written target is recorded, never read as a velocity.
  /// </summary>
  [UpdateInGroup(typeof(Propulsion3DSystemGroup))]
  [UpdateAfter(typeof(PdTargetVelocity3DSystem))]
  [BurstCompile]
  public partial struct PdTargetInitialization3DSystem : ISystem
  {
    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
      foreach (var (controller, transform, mass, entity) in SystemAPI
                 .Query<RefRW<PdPosition3D>, RefRO<LocalTransform>, RefRO<PhysicsMass>>()
                 .WithAll<PhysicsVelocity>()
                 .WithEntityAccess()) {
        if (controller.ValueRO.TargetInitialized) { continue; }
        var centerOfMass = UnityPhysicsState.CenterOfMass(transform.ValueRO, mass.ValueRO);

        if (SystemAPI.HasComponent<PdPositionHistory3D>(entity)) {
          var history = SystemAPI.GetComponentRW<PdPositionHistory3D>(entity);
          PdTargetInitialization3D.Initialize(ref controller.ValueRW, ref history.ValueRW, centerOfMass);
        } else {
          PdTargetInitialization3D.Initialize(ref controller.ValueRW, centerOfMass);
        }
      }

      foreach (var (controller, transform, entity) in SystemAPI
                 .Query<RefRW<PdRotation3D>, RefRO<LocalTransform>>()
                 .WithAll<PhysicsVelocity>()
                 .WithEntityAccess()) {
        if (controller.ValueRO.TargetInitialized) { continue; }
        var rotation = transform.ValueRO.Rotation;

        if (SystemAPI.HasComponent<PdRotationHistory3D>(entity)) {
          var history = SystemAPI.GetComponentRW<PdRotationHistory3D>(entity);
          PdTargetInitialization3D.Initialize(ref controller.ValueRW, ref history.ValueRW, rotation);
        } else {
          PdTargetInitialization3D.Initialize(ref controller.ValueRW, rotation);
        }
      }
    }
  }
}
