using Unity.Burst;
using Unity.Entities;
using Unity.Mathematics;
using Yohash.Propulsion.Entities.UnityPhysics;

namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>
  /// Sample only: moves the targets of bodies with a <see cref="SampleTarget"/>.
  ///
  /// This is the pattern for your own target writers: run in FixedStepSimulationSystemGroup,
  /// before <see cref="Propulsion3DSystemGroup"/>, and write only the target <i>positions and
  /// orientations</i>. The bodies' history components derive the target velocities.
  /// </summary>
  [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
  [UpdateBefore(typeof(Propulsion3DSystemGroup))]
  [BurstCompile]
  public partial struct SampleTargetSystem : ISystem
  {
    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
      state.RequireForUpdate<PdBodies3DSampleTag>();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
      float dt = SystemAPI.Time.DeltaTime;
      var up = new float3(0f, 1f, 0f);

      foreach (var (pattern, controller, entity) in SystemAPI
                 .Query<RefRO<SampleTarget>, RefRW<PdPosition3D>>()
                 .WithEntityAccess()) {
        var p = pattern.ValueRO;
        if (p.Mode == SampleTargetMode.Circle) {
          float theta = 2f * math.PI * p.Time / p.Period;
          controller.ValueRW.TargetPosition = p.Center + p.Radius * new float3(math.cos(theta), 0f, math.sin(theta));
        } else if (p.Mode == SampleTargetMode.Lift && Snapped(p, dt, out int phase)) {
          controller.ValueRW.TargetPosition = p.Center + up * (phase == 0 ? 0f : p.Radius);
          // a jump, not a move: reset the history so it isn't read as a huge velocity
          if (SystemAPI.HasComponent<PdPositionHistory3D>(entity)) {
            SystemAPI.GetComponentRW<PdPositionHistory3D>(entity).ValueRW.Initialized = false;
          }
        }
      }

      foreach (var (pattern, controller, entity) in SystemAPI
                 .Query<RefRO<SampleTarget>, RefRW<PdRotation3D>>()
                 .WithEntityAccess()) {
        var p = pattern.ValueRO;
        if (p.Mode == SampleTargetMode.Circle) {
          // face the direction of travel: the circle's tangent
          float theta = 2f * math.PI * p.Time / p.Period;
          var tangent = new float3(-math.sin(theta), 0f, math.cos(theta));
          controller.ValueRW.TargetRotation = quaternion.LookRotationSafe(tangent, up);
        } else if (p.Mode == SampleTargetMode.SnapHeading || p.Mode == SampleTargetMode.Lift) {
          if (Snapped(p, dt, out int phase)) {
            controller.ValueRW.TargetRotation = quaternion.RotateY(phase == 0 ? 0f : 0.5f * math.PI);
            // a snap is a jump, not a turn: reset the history so it isn't read as a huge angular
            // velocity for one step (a kick); it keeps the current one instead
            if (SystemAPI.HasComponent<PdRotationHistory3D>(entity)) {
              SystemAPI.GetComponentRW<PdRotationHistory3D>(entity).ValueRW.Initialized = false;
            }
          }
        }
      }

      foreach (var pattern in SystemAPI.Query<RefRW<SampleTarget>>()) {
        pattern.ValueRW.Time += dt;
      }
    }

    // true on the step a snapping pattern changes phase (every half Period), and which phase
    private static bool Snapped(in SampleTarget p, float dt, out int phase)
    {
      float half = 0.5f * p.Period;
      phase = (int)math.floor(p.Time / half) & 1;
      int previousPhase = (int)math.floor((p.Time - dt) / half) & 1;
      return phase != previousPhase;
    }
  }
}
