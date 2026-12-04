using Unity.Burst;
using Unity.Entities;
using Unity.Transforms;
using Yohash.Propulsion.Entities.UnityPhysics;

namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>
  /// Sample only: points each <see cref="SampleChase"/> body's position target at another entity,
  /// every step. Only the target <i>position</i> is written; the body's
  /// <see cref="PdPositionHistory3D"/> derives the target's velocity from it.
  /// </summary>
  [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
  [UpdateBefore(typeof(Propulsion3DSystemGroup))]
  [BurstCompile]
  public partial struct SampleChaseSystem : ISystem
  {
    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
      state.RequireForUpdate<PdBodies3DSampleTag>();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
      foreach (var (chase, controller) in SystemAPI.Query<RefRO<SampleChase>, RefRW<PdPosition3D>>()) {
        if (!SystemAPI.HasComponent<LocalTransform>(chase.ValueRO.Target)) { continue; }
        var target = SystemAPI.GetComponent<LocalTransform>(chase.ValueRO.Target);
        controller.ValueRW.TargetPosition = target.Position + chase.ValueRO.Offset;
      }
    }
  }
}
