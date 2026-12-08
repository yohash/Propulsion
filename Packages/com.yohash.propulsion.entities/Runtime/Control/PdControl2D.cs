using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// The engine-neutral part of 2D control: given a body's state, returns the acceleration a
  /// controller component asks for. Each physics backend reads the state from its engine, calls
  /// these, and applies the result as a force or torque. All the maths is in
  /// <c>com.yohash.propulsion.core</c>; this only wires a component's fields to it.
  ///
  /// Burst-compatible, no exceptions. Both functions update the controller's gains cache, which
  /// re-solves only when the settings, the timestep or the sub-step count change.
  /// </summary>
  public static class PdControl2D
  {
    /// <summary>
    /// The linear acceleration (m/s^2) for a <see cref="PdPosition2D"/>: multiply by the body's
    /// mass for the force.
    /// </summary>
    /// <param name="controller">The controller; its gains cache is updated.</param>
    /// <param name="position">The body's centre of mass, world space.</param>
    /// <param name="velocity">The body's centre-of-mass velocity, world space.</param>
    /// <param name="gravity">
    /// The gravitational acceleration acting on this body: the world's gravity times the
    /// body's gravity scale. Used only when <c>CompensateGravity</c> is set.
    /// </param>
    /// <param name="dt">The physics engine's timestep (s).</param>
    /// <param name="subSteps">The sub-steps the engine runs per step, for a force held across them.</param>
    public static float2 Acceleration(
      ref PdPosition2D controller,
      float2 position,
      float2 velocity,
      float2 gravity,
      float dt,
      int subSteps
    )
    {
      return Acceleration(ref controller, position, velocity, gravity, dt, subSteps, 0f);
    }

    /// <summary>
    /// As <see cref="Acceleration(ref PdPosition2D, float2, float2, float2, float, int)"/>, limited
    /// to the controller's <c>MaxForce</c> for a body of <paramref name="mass"/> (kg): the approach
    /// speed is limited so the body can still stop in time, and the output is limited to
    /// MaxForce / mass by scaling back the feedback, keeping the feedforward (gravity compensation
    /// included) while it fits. See <see cref="PdLimits"/>. Unlimited when MaxForce or
    /// the mass is 0.
    /// </summary>
    public static float2 Acceleration(
      ref PdPosition2D controller,
      float2 position,
      float2 velocity,
      float2 gravity,
      float dt,
      int subSteps,
      float mass
    )
    {
      var gains = controller.Cache.Resolve(controller.Settings, dt, subSteps);
      float2 feedforward = Feedforward(controller, gravity);
      float2 acceleration = StablePd.Acceleration(
        gains,
        position,
        velocity,
        controller.TargetPosition,
        controller.TargetVelocity,
        feedforward
      );
      if (!(controller.MaxForce > 0f) || !(mass > 0f)) { return acceleration; }

      float maxAcceleration = controller.MaxForce / mass;
      acceleration = PdLimits.LimitApproach(
        acceleration,
        gains,
        position - controller.TargetPosition,
        velocity - controller.TargetVelocity,
        feedforward,
        maxAcceleration - math.length(feedforward)
      );
      return PdLimits.Clamp(acceleration, feedforward, maxAcceleration);
    }

    /// <summary>
    /// The angular acceleration (rad/s^2) for a <see cref="PdRotation2D"/>: multiply by the
    /// body's rotational inertia for the torque.
    /// </summary>
    /// <param name="controller">The controller; its gains cache is updated.</param>
    /// <param name="angle">The body's angle, in radians.</param>
    /// <param name="angularVelocity">The body's angular velocity, in <b>radians</b> per second.</param>
    /// <param name="dt">The physics engine's timestep (s).</param>
    /// <param name="subSteps">The sub-steps the engine runs per step, for a torque held across them.</param>
    public static float AngularAcceleration(
      ref PdRotation2D controller,
      float angle,
      float angularVelocity,
      float dt,
      int subSteps
    )
    {
      return AngularAcceleration(ref controller, angle, angularVelocity, dt, subSteps, 0f);
    }

    /// <summary>
    /// As <see cref="AngularAcceleration(ref PdRotation2D, float, float, float, int)"/>, limited
    /// to the controller's <c>MaxTorque</c> for a body of rotational <paramref name="inertia"/>
    /// (kg m^2): the turning speed is limited so the body can still stop in time, and the output is
    /// limited to MaxTorque / inertia, keeping the feedforward while it fits. See <see cref="PdLimits"/>.
    /// Unlimited when MaxTorque or the inertia is 0.
    /// </summary>
    public static float AngularAcceleration(
      ref PdRotation2D controller,
      float angle,
      float angularVelocity,
      float dt,
      int subSteps,
      float inertia
    )
    {
      var gains = controller.Cache.Resolve(controller.Settings, dt, subSteps);
      float acceleration = StablePd.AngularAcceleration(
        gains,
        angle,
        angularVelocity,
        controller.TargetAngle,
        controller.TargetAngularVelocity,
        controller.Feedforward
      );
      if (!(controller.MaxTorque > 0f) || !(inertia > 0f)) { return acceleration; }

      float maxAcceleration = controller.MaxTorque / inertia;
      acceleration = PdLimits.LimitApproach(
        acceleration,
        gains,
        MotionMath.WrapAngle(angle - controller.TargetAngle),
        angularVelocity - controller.TargetAngularVelocity,
        controller.Feedforward,
        maxAcceleration - math.abs(controller.Feedforward)
      );
      return PdLimits.Clamp(acceleration, controller.Feedforward, maxAcceleration);
    }

    /// <summary>
    /// The feedforward acceleration a <see cref="PdPosition2D"/> asks for: its own
    /// <c>Feedforward</c>, minus gravity when <c>CompensateGravity</c> is set.
    /// </summary>
    public static float2 Feedforward(in PdPosition2D controller, float2 gravity)
    {
      return controller.CompensateGravity
        ? controller.Feedforward - gravity
        : controller.Feedforward;
    }
  }
}
