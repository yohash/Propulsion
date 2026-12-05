using Unity.Burst;
using Unity.Entities;
using Unity.Physics;
using Unity.Physics.Extensions;
using Unity.Physics.Systems;
using Yohash.Propulsion.Entities.UnityPhysics;

namespace Yohash.Propulsion.Entities.Tests.UnityPhysics
{
  /// <summary>
  /// Test only: pushes bodies with a <see cref="TestPush"/>, as an impulse of force x dt, ordered
  /// the way the backend recommends for impulse writers: after Propulsion3DSystemGroup, before
  /// PhysicsSystemGroup. Does nothing in a world without TestPush components.
  /// </summary>
  [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
  [UpdateAfter(typeof(Propulsion3DSystemGroup))]
  [UpdateBefore(typeof(PhysicsSystemGroup))]
  [BurstCompile]
  public partial struct TestPushSystem : ISystem
  {
    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
      state.RequireForUpdate<TestPush>();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
      float dt = SystemAPI.Time.DeltaTime;
      foreach (var (push, velocity, mass) in SystemAPI.Query<RefRO<TestPush>, RefRW<PhysicsVelocity>, RefRO<PhysicsMass>>()) {
        velocity.ValueRW.ApplyLinearImpulse(mass.ValueRO, push.ValueRO.Force * dt);
      }
    }
  }
}
