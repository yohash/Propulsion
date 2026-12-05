using Unity.Burst;
using Unity.Entities;
using Unity.Physics;
using Unity.Physics.Extensions;
using Unity.Physics.Systems;
using Yohash.Propulsion.Entities.UnityPhysics;
using Unity.Transforms;

namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>
  /// Sample only: periodically hits bodies with a <see cref="SampleKick"/> with an off-centre
  /// impulse, added to their velocity before the physics step like any other push, after
  /// Propulsion3DSystemGroup as the backend recommends for impulse writers. The body is
  /// knocked away and spun; its controllers then pull it back, at their tuned frequency and
  /// damping.
  /// </summary>
  [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
  [UpdateAfter(typeof(Propulsion3DSystemGroup))]
  [UpdateBefore(typeof(PhysicsSystemGroup))]
  [BurstCompile]
  public partial struct SampleKickSystem : ISystem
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
      foreach (var (kick, velocity, mass, transform) in SystemAPI
                 .Query<RefRW<SampleKick>, RefRW<PhysicsVelocity>, RefRO<PhysicsMass>, RefRO<LocalTransform>>()) {
        kick.ValueRW.Timer += dt;
        if (kick.ValueRO.Timer < kick.ValueRO.Interval) { continue; }
        kick.ValueRW.Timer -= kick.ValueRO.Interval;

        var t = transform.ValueRO;
        velocity.ValueRW.ApplyImpulse(mass.ValueRO, t.Position, t.Rotation, kick.ValueRO.Impulse, t.Position + kick.ValueRO.Offset);
      }
    }
  }
}
