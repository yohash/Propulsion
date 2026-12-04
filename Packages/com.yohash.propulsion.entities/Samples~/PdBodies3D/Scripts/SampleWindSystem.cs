using Unity.Burst;
using Unity.Entities;
using Unity.Physics;
using Unity.Physics.Extensions;
using Unity.Physics.Systems;

namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>
  /// Sample only: pushes bodies with a <see cref="SampleWind"/> with a steady force, as an
  /// impulse of force x dt added before every physics step. The controller resists it like a
  /// spring, so the body settles a little downwind: F / (m K).
  /// </summary>
  [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
  [UpdateBefore(typeof(PhysicsSystemGroup))]
  [BurstCompile]
  public partial struct SampleWindSystem : ISystem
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
      foreach (var (wind, velocity, mass) in SystemAPI
                 .Query<RefRO<SampleWind>, RefRW<PhysicsVelocity>, RefRO<PhysicsMass>>()) {
        velocity.ValueRW.ApplyLinearImpulse(mass.ValueRO, wind.ValueRO.Force * dt);
      }
    }
  }
}
