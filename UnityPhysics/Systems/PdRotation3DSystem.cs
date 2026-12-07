using Unity.Burst;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Physics;
using Unity.Transforms;

namespace Yohash.Propulsion.Entities.UnityPhysics
{
  /// <summary>
  /// Applies each <see cref="PdRotation3D"/> to its Unity Physics body.
  ///
  /// For each dynamic body, every physics step:
  ///   1. read the orientation and the <b>world-space</b> angular velocity (Unity Physics stores
  ///      it in the body's inertia frame) and the step's dt;
  ///   2. ask <see cref="PdControl3D"/> for the world-space angular acceleration, with gains
  ///      solved for that dt and one sub-step;
  ///   3. turn it into a torque with the body's own principal inertia and axes, and add the
  ///      angular impulse torque x dt to <c>PhysicsVelocity</c>, within the controller's
  ///      <see cref="PdRotation3D.MaxTorque"/>, if it has one.
  ///
  /// The velocity is only ever <b>added to</b>, never set. Locked rotation axes (infinite inertia)
  /// get no torque.
  /// </summary>
  [UpdateInGroup(typeof(Propulsion3DSystemGroup))]
  [UpdateAfter(typeof(PdTargetInitialization3DSystem))]
  [BurstCompile]
  public partial struct PdRotation3DSystem : ISystem
  {
    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
      state.RequireForUpdate<PdRotation3D>();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
      float dt = SystemAPI.Time.DeltaTime;

      foreach (var (controller, velocity, mass, transform) in SystemAPI
                 .Query<RefRW<PdRotation3D>, RefRW<PhysicsVelocity>, RefRO<PhysicsMass>, RefRO<LocalTransform>>()) {
        if (mass.ValueRO.HasInfiniteInertia) { continue; }

        float3 angularAcceleration = PdControl3D.AngularAcceleration(
          ref controller.ValueRW,
          transform.ValueRO.Rotation,
          UnityPhysicsState.AngularVelocity(velocity.ValueRO, mass.ValueRO, transform.ValueRO),
          dt,
          1,
          mass.ValueRO.InertiaOrientation,
          UnityPhysicsState.Inertia(mass.ValueRO, transform.ValueRO)
        );
        UnityPhysicsState.ApplyAngularAcceleration(ref velocity.ValueRW, mass.ValueRO, transform.ValueRO, angularAcceleration, dt);
      }
    }
  }
}
