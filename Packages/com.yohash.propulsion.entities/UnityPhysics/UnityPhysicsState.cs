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

    /// <summary>The velocity of the body's centre of mass, world space.</summary>
    public static float3 LinearVelocity(in PhysicsVelocity velocity)
    {
      return velocity.Linear;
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

    /// <summary>
    /// Adds the linear impulse that gives the body <paramref name="acceleration"/> over one step
    /// (mass x acceleration x dt). Bodies with infinite mass are unaffected, as for any impulse.
    /// </summary>
    public static void ApplyAcceleration(ref PhysicsVelocity velocity, in PhysicsMass mass, in LocalTransform transform, float3 acceleration, float dt)
    {
      var scaled = mass.ApplyScale(transform.Scale);
      if (scaled.InverseMass <= 0f) { return; }
      float bodyMass = 1f / scaled.InverseMass;
      velocity.ApplyLinearImpulse(scaled, bodyMass * acceleration * dt);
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
      float3 inverseInertia = scaled.InverseInertia;
      if (!math.any(inverseInertia > 0f)) { return; }

      // principal moments; an axis with zero inverse inertia is locked: give it no torque
      float3 inertia = math.select(float3.zero, 1f / inverseInertia, inverseInertia > 0f);
      float3 torque = MotionMath.AngularAccelerationToTorque(
        angularAcceleration, transform.Rotation, scaled.InertiaOrientation, inertia);
      velocity.ApplyAngularImpulseWorldSpace(scaled, transform.Position, transform.Rotation, torque * dt);
    }
  }
}
