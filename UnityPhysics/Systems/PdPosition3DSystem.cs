using Unity.Burst;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Physics;
using Unity.Transforms;

namespace Yohash.Propulsion.Entities.UnityPhysics
{
  /// <summary>
  /// Applies each <see cref="PdPosition3D"/> to its Unity Physics body.
  ///
  /// For each dynamic body, every physics step:
  ///   1. read the centre of mass and its velocity, the body's gravity (PhysicsStep.Gravity x
  ///      PhysicsGravityFactor, 1 if absent) and the step's dt;
  ///   2. ask <see cref="PdControl3D"/> for the acceleration, with gains solved for that dt and
  ///      <b>one sub-step</b>: the impulse changes the velocity once, before the step, so Unity
  ///      Physics' own sub-steps (PhysicsStep.SubstepCount) don't change the response. Unity
  ///      Physics does apply <i>gravity</i> once per sub-step, which leaves a fixed extra velocity
  ///      at every step boundary; the controller works with the velocity less that part
  ///      (<see cref="UnityPhysicsState.ControlVelocity"/>), so gravity, compensated or not, is
  ///      exact whatever the sub-step count;
  ///   3. add the linear impulse mass x acceleration x dt to <c>PhysicsVelocity</c>, within the
  ///      controller's <see cref="PdPosition3D.MaxForce"/>, if it has one.
  ///
  /// The velocity is only ever <b>added to</b>, never set, so the controller combines with every
  /// other system that pushes the body, and with gravity, contacts and the body's own damping.
  /// Other pushes should land <b>after</b> <see cref="Propulsion3DSystemGroup"/>: see there.
  /// </summary>
  [UpdateInGroup(typeof(Propulsion3DSystemGroup))]
  [UpdateAfter(typeof(PdTargetInitialization3DSystem))]
  [BurstCompile]
  public partial struct PdPosition3DSystem : ISystem
  {
    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
      state.RequireForUpdate<PdPosition3D>();
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
      float dt = SystemAPI.Time.DeltaTime;
      if (!SystemAPI.TryGetSingleton<PhysicsStep>(out var step)) { step = PhysicsStep.Default; }
      int engineSubSteps = math.max(1, step.SubstepCount);

      foreach (var (controller, velocity, mass, transform, entity) in SystemAPI
                 .Query<RefRW<PdPosition3D>, RefRW<PhysicsVelocity>, RefRO<PhysicsMass>, RefRO<LocalTransform>>()
                 .WithEntityAccess()) {
        if (mass.ValueRO.HasInfiniteMass) { continue; }

        float gravityFactor = SystemAPI.HasComponent<PhysicsGravityFactor>(entity)
          ? SystemAPI.GetComponent<PhysicsGravityFactor>(entity).Value
          : 1f;

        float3 gravity = UnityPhysicsState.Gravity(step, gravityFactor);
        float3 acceleration = PdControl3D.Acceleration(
          ref controller.ValueRW,
          UnityPhysicsState.CenterOfMass(transform.ValueRO, mass.ValueRO),
          UnityPhysicsState.ControlVelocity(velocity.ValueRO, gravity, dt, engineSubSteps),
          gravity,
          dt,
          1,
          UnityPhysicsState.Mass(mass.ValueRO, transform.ValueRO)
        );
        UnityPhysicsState.ApplyAcceleration(ref velocity.ValueRW, mass.ValueRO, transform.ValueRO, acceleration, dt);
      }
    }
  }
}
