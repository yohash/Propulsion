using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// The engine-neutral part of 3D control: given a body's state, returns the acceleration a
  /// controller component asks for. Each physics backend reads the state from its engine, calls
  /// these, and applies the result. All the maths is in <c>com.yohash.propulsion.core</c>; this
  /// only wires a component's fields to it.
  ///
  /// Burst-compatible, no exceptions. Both functions update the controller's gains cache, which
  /// re-solves only when the settings, the timestep or the sub-step count change.
  /// </summary>
  public static class PdControl3D
  {
    /// <summary>
    /// The linear acceleration (m/s^2) for a <see cref="PdPosition3D"/>: multiply by the body's
    /// mass for the force.
    /// </summary>
    /// <param name="controller">The controller; its gains cache is updated.</param>
    /// <param name="position">The body's centre of mass, world space.</param>
    /// <param name="velocity">The body's centre-of-mass velocity, world space.</param>
    /// <param name="gravity">
    /// The gravitational acceleration acting on this body: the world's gravity times the body's
    /// gravity factor. Used only when <c>CompensateGravity</c> is set.
    /// </param>
    /// <param name="dt">The physics engine's timestep (s).</param>
    /// <param name="subSteps">The sub-steps a force is held across (1 for a velocity change applied before the step).</param>
    public static float3 Acceleration(
      ref PdPosition3D controller,
      float3 position,
      float3 velocity,
      float3 gravity,
      float dt,
      int subSteps
    )
    {
      var gains = controller.Cache.Resolve(controller.Settings, dt, subSteps);
      return StablePd.Acceleration(
        gains,
        position,
        velocity,
        controller.TargetPosition,
        controller.TargetVelocity,
        Feedforward(controller, gravity)
      );
    }

    /// <summary>
    /// The world-space angular acceleration (rad/s^2) for a <see cref="PdRotation3D"/>: convert it
    /// to a torque with the body's inertia (<c>MotionMath.AngularAccelerationToTorque</c>).
    /// </summary>
    /// <param name="controller">The controller; its gains cache is updated.</param>
    /// <param name="rotation">The body's orientation, a world-space unit quaternion.</param>
    /// <param name="angularVelocity">The body's angular velocity, <b>world space</b>, rad/s.</param>
    /// <param name="dt">The physics engine's timestep (s).</param>
    /// <param name="subSteps">The sub-steps a torque is held across (1 for a velocity change applied before the step).</param>
    public static float3 AngularAcceleration(
      ref PdRotation3D controller,
      quaternion rotation,
      float3 angularVelocity,
      float dt,
      int subSteps
    )
    {
      var gains = controller.Cache.Resolve(controller.Settings, dt, subSteps);
      // a default (all-zero) quaternion would make NaNs; treat it as "no rotation"
      var target = math.normalizesafe(controller.TargetRotation, quaternion.identity);
      return StablePd.AngularAcceleration(
        gains,
        rotation,
        angularVelocity,
        target,
        controller.TargetAngularVelocity,
        controller.Feedforward
      );
    }

    /// <summary>
    /// The feedforward acceleration a <see cref="PdPosition3D"/> asks for: its own
    /// <c>Feedforward</c>, minus gravity when <c>CompensateGravity</c> is set.
    /// </summary>
    public static float3 Feedforward(in PdPosition3D controller, float3 gravity)
    {
      return controller.CompensateGravity
        ? controller.Feedforward - gravity
        : controller.Feedforward;
    }
  }
}
