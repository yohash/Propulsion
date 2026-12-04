using ECSPhysics2D;
using Unity.Burst;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using Yohash.Propulsion.Entities.Physics2D;

namespace Yohash.Propulsion.Entities.Samples
{
  /// <summary>
  /// Sample only: points each <see cref="SampleChase"/> body's position target at another entity,
  /// every step. If the body has a <see cref="PdRotation2D"/>, its target angle is aimed at that
  /// chase point too, so the body faces where it's going. Only the target <i>position</i> and
  /// <i>angle</i> are written; the body's <see cref="PdPositionHistory2D"/> and
  /// <see cref="PdRotationHistory2D"/> derive the target velocities from them.
  ///
  /// Like any target writer, it runs before <see cref="Propulsion2DSystemGroup"/>. It reads the
  /// chased entity's and its own <c>LocalTransform</c>, which ECSPhysics2D exports after each step.
  /// </summary>
  [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
  [UpdateBefore(typeof(Propulsion2DSystemGroup))]
  [BurstCompile]
  public partial struct SampleChaseSystem : ISystem
  {
    /// <summary>
    /// Closer than this (metres), the direction to the chase point is mostly noise, so the
    /// heading is left where it was rather than spun round by it.
    /// </summary>
    public const float MinAimDistance = 0.1f;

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

      foreach (var (chase, position, rotation, transform) in SystemAPI
                 .Query<RefRO<SampleChase>, RefRO<PdPosition2D>, RefRW<PdRotation2D>, RefRO<LocalTransform>>()) {
        var toPoint = position.ValueRO.TargetPosition - transform.ValueRO.Position.xy;
        if (math.lengthsq(toPoint) < MinAimDistance * MinAimDistance) { continue; }
        rotation.ValueRW.TargetAngle = math.atan2(toPoint.y, toPoint.x);
      }
    }
  }
}
