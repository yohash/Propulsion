using Unity.Burst;
using Unity.Entities;

namespace Yohash.Propulsion.Entities.UnityPhysics
{
  /// <summary>
  /// Derives target velocities for controllers that opted in with a
  /// <see cref="PdPositionHistory3D"/> or <see cref="PdRotationHistory3D"/>, before the
  /// controllers run. See those components for exactly what this overwrites, and how to reset
  /// it after a teleport.
  ///
  /// Uses the fixed-step group's <c>Time.DeltaTime</c>, the dt Unity Physics simulates with.
  /// Disabled history components are skipped.
  /// </summary>
  [UpdateInGroup(typeof(Propulsion3DSystemGroup), OrderFirst = true)]
  [BurstCompile]
  public partial struct PdTargetVelocity3DSystem : ISystem
  {
    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
      float dt = SystemAPI.Time.DeltaTime;

      foreach (var (controller, history) in SystemAPI
                 .Query<RefRW<PdPosition3D>, RefRW<PdPositionHistory3D>>()) {
        PdTargetDerivation3D.DeriveVelocity(ref controller.ValueRW, ref history.ValueRW, dt);
      }

      foreach (var (controller, history) in SystemAPI
                 .Query<RefRW<PdRotation3D>, RefRW<PdRotationHistory3D>>()) {
        PdTargetDerivation3D.DeriveAngularVelocity(ref controller.ValueRW, ref history.ValueRW, dt);
      }
    }
  }
}
