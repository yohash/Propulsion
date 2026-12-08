using Unity.Mathematics;
using Unity.Physics;
using Unity.Physics.Extensions;
using Unity.Transforms;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.UnityPhysics
{
  /// <summary>
  /// Every read and write the Unity Physics backend makes on a body, in one place, already
  /// converted to what the controllers use: world space, metres, radians per second, and the
  /// body's mass and inertia with its uniform scale applied, as Unity Physics applies it.
  /// </summary>
  internal static class UnityPhysicsState
  {
    /// <summary>The body's centre of mass, world space. The position controller drives this point.</summary>
    public static float3 CenterOfMass(in LocalTransform transform, in PhysicsMass mass)
    {
      return mass.GetCenterOfMassWorldSpace(transform.Scale, transform.Position, transform.Rotation);
    }

    /// <summary>The velocity of the body's centre of mass, world space, as Unity Physics reports it.</summary>
    public static float3 LinearVelocity(in PhysicsVelocity velocity)
    {
      return velocity.Linear;
    }

    /// <summary>
    /// The velocity the position controller works with: the reported velocity, less the part of
    /// it that comes from Unity Physics applying gravity once per <b>sub-step</b>.
    ///
    /// With N sub-steps of h = dt / N, gravity G is added to the velocity at the start of each
    /// sub-step, before positions are integrated. Over a step the body therefore moves
    /// G dt^2 (N + 1) / (2N), not the G dt^2 of gravity applied once before the step, so at every
    /// step boundary the reported velocity carries a fixed extra G dt (N - 1) / (2N). Removing it
    /// makes the body follow the single-step model exactly (v1 = v0 + (a + G) dt,
    /// p1 = p0 + v1 dt), so gravity, compensated or not, behaves exactly whatever SubstepCount is.
    /// For N = 1 it is the reported velocity.
    /// </summary>
    public static float3 ControlVelocity(in PhysicsVelocity velocity, float3 gravity, float dt, int subSteps)
    {
      int n = math.max(1, subSteps);
      float fraction = (n - 1f) / (2f * n);   // 0 for one sub-step, 1/4 for two, 3/8 for four
      return velocity.Linear - gravity * (dt * fraction);
    }

    /// <summary>
    /// The body's angular velocity in <b>world space</b>, rad/s. Unity Physics stores it in the
    /// body's inertia frame.
    /// </summary>
    public static float3 AngularVelocity(in PhysicsVelocity velocity, in PhysicsMass mass, in LocalTransform transform)
    {
      return velocity.GetAngularVelocityWorldSpace(mass, transform.Rotation);
    }

    /// <summary>The gravitational acceleration on this body: world gravity x its gravity factor.</summary>
    public static float3 Gravity(in PhysicsStep step, float gravityFactor)
    {
      return step.Gravity * gravityFactor;
    }

    /// <summary>The body's mass (kg), with its scale applied; 0 for an infinite-mass body.</summary>
    public static float Mass(in PhysicsMass mass, in LocalTransform transform)
    {
      var scaled = mass.ApplyScale(transform.Scale);
      return scaled.InverseMass > 0f ? 1f / scaled.InverseMass : 0f;
    }

    /// <summary>
    /// The body's principal moments of inertia (kg m^2), with its scale applied, about the axes
    /// <c>PhysicsMass.InertiaOrientation</c> gives in the body's frame. A locked axis (infinite
    /// inertia) is 0.
    /// </summary>
    public static float3 Inertia(in PhysicsMass mass, in LocalTransform transform)
    {
      float3 inverseInertia = mass.ApplyScale(transform.Scale).InverseInertia;
      return math.select(float3.zero, 1f / inverseInertia, inverseInertia > 0f);
    }

    /// <summary>
    /// Adds the linear impulse that gives the body <paramref name="acceleration"/> over one step
    /// (mass x acceleration x dt). Bodies with infinite mass are unaffected, as for any impulse.
    /// </summary>
    public static void ApplyAcceleration(ref PhysicsVelocity velocity, in PhysicsMass mass, in LocalTransform transform, float3 acceleration, float dt)
    {
      var scaled = mass.ApplyScale(transform.Scale);
      if (scaled.InverseMass <= 0f) { return; }
      velocity.ApplyLinearImpulse(scaled, Mass(mass, transform) * acceleration * dt);
    }

    /// <summary>
    /// Adds the angular impulse that gives the body the world-space
    /// <paramref name="angularAcceleration"/> over one step: the torque it takes with the body's
    /// own principal inertia and axes (<see cref="MotionMath.AngularAccelerationToTorque"/>),
    /// times dt. Axes with infinite inertia (locked rotation) get no torque.
    /// </summary>
    public static void ApplyAngularAcceleration(ref PhysicsVelocity velocity, in PhysicsMass mass, in LocalTransform transform, float3 angularAcceleration, float dt)
    {
      var scaled = mass.ApplyScale(transform.Scale);
      if (!math.any(scaled.InverseInertia > 0f)) { return; }

      // principal moments; a locked axis is 0, so it gets no torque
      float3 inertia = Inertia(mass, transform);
      float3 torque = MotionMath.AngularAccelerationToTorque(
        angularAcceleration, transform.Rotation, scaled.InertiaOrientation, inertia);
      velocity.ApplyAngularImpulseWorldSpace(scaled, transform.Position, transform.Rotation, torque * dt);
    }
  }
}
