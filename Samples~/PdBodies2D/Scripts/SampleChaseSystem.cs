using ECSPhysics2D;
using Unity.Burst;
using Unity.Entities;
using Unity.Transforms;
using Yohash.Propulsion.Entities.Physics2D;

namespace Yohash.Propulsion.Entities.Samples
{
  /// <summary>
  /// Sample only: points each <see cref="SampleChase"/> body's position target at another entity,
  /// every step. Only the target <i>position</i> is written; the body's
  /// <see cref="PdPositionHistory2D"/> derives the target's velocity from it.
  ///
  /// Like any target writer, it runs before <see cref="Propulsion2DSystemGroup"/>. It reads the
  /// chased entity's <c>LocalTransform</c>, which ECSPhysics2D exports after each step.
  /// </summary>
  [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
  [UpdateBefore(typeof(Propulsion2DSystemGroup))]
  [BurstCompile]
  public partial struct SampleChaseSystem : ISystem
  {
    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
      state.RequireForUpdate<PdBodies2DSampleTag>();
      state.RequireForUpdate<PhysicsWorldSingleton>();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
      foreach (var (chase, controller) in SystemAPI.Query<RefRO<SampleChase>, RefRW<PdPosition2D>>()) {
        if (!SystemAPI.HasComponent<LocalTransform>(chase.ValueRO.Target)) { continue; }
        var target = SystemAPI.GetComponent<LocalTransform>(chase.ValueRO.Target);
        controller.ValueRW.TargetPosition = target.Position.xy + chase.ValueRO.Offset;
      }
    }
  }
}
