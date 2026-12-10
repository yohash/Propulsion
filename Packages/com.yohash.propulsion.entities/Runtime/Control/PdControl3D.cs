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
      return Acceleration(ref controller, position, velocity, gravity, dt, subSteps, 0f);
    }

    /// <summary>
    /// As <see cref="Acceleration(ref PdPosition3D, float3, float3, float3, float, int)"/>, limited
    /// to the controller's <c>MaxForce</c> for a body of <paramref name="mass"/> (kg): the approach
    /// speed is limited so the body can still stop in time, and the output is limited to
    /// MaxForce / mass by scaling back the feedback, keeping the feedforward (gravity compensation
    /// included) while it fits. See <see cref="PdLimits"/>. Unlimited when MaxForce or
    /// the mass is 0.
    /// </summary>
    public static float3 Acceleration(
      ref PdPosition3D controller,
      float3 position,
      float3 velocity,
      float3 gravity,
      float dt,
      int subSteps,
      float mass
    )
    {
      var gains = controller.Cache.Resolve(controller.Settings, dt, subSteps);
      float3 feedforward = Feedforward(controller, gravity);
      float3 acceleration = StablePd.Acceleration(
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
      return AngularAcceleration(ref controller, rotation, angularVelocity, dt, subSteps, quaternion.identity, float3.zero);
    }

    /// <summary>
    /// As <see cref="AngularAcceleration(ref PdRotation3D, quaternion, float3, float, int)"/>,
    /// limited to the controller's <c>MaxTorque</c> for a body whose principal moments of inertia
    /// are <paramref name="inertiaTensor"/> (kg m^2), about axes rotated by
    /// <paramref name="inertiaTensorRotation"/> in the body's frame (Unity Physics'
    /// <c>PhysicsMass.InertiaOrientation</c>, PhysX's <c>Rigidbody.inertiaTensorRotation</c>).
    /// A zero moment is a locked axis: it takes no torque and no part in the limit.
    ///
    /// The turning speed is limited so the body can still stop in time, using the deceleration the
    /// cap allows about the axis n it is turning on: MaxTorque / |I n| minus |Feedforward| (|I n|
    /// is more than the inertia about n when n isn't a principal axis). The output is then limited
    /// until its torque is at most MaxTorque, by scaling back the feedback and keeping the
    /// feedforward while it fits. See <see cref="PdLimits"/>. Unlimited when MaxTorque is 0 or
    /// every moment is 0.
    /// </summary>
    public static float3 AngularAcceleration(
      ref PdRotation3D controller,
      quaternion rotation,
      float3 angularVelocity,
      float dt,
      int subSteps,
      quaternion inertiaTensorRotation,
      float3 inertiaTensor
    )
    {
      var gains = controller.Cache.Resolve(controller.Settings, dt, subSteps);
      // a default (all-zero) quaternion would make NaNs; treat it as "no rotation"
      var target = math.normalizesafe(controller.TargetRotation, quaternion.identity);
      float3 acceleration = StablePd.AngularAcceleration(
        gains,
        rotation,
        angularVelocity,
        target,
        controller.TargetAngularVelocity,
        controller.Feedforward
      );
      if (!(controller.MaxTorque > 0f) || !math.any(inertiaTensor > 0f)) { return acceleration; }

      // the approach limit, about the axis n of the error. Decelerating about n takes a torque of
      // |I n| per unit of angular acceleration, more than n.I.n when n isn't a principal axis,
      // so that is what the braking plan divides by
      float3 error = MotionMath.ToRotationVector(math.mul(rotation, math.inverse(target)));
      float errorAngle = math.length(error);
      if (errorAngle > 1e-6f) {
        float3 axis = error / errorAngle;
        float axisInertia = math.length(MotionMath.AngularAccelerationToTorque(axis, rotation, inertiaTensorRotation, inertiaTensor));
        if (axisInertia > 0f) {
          acceleration = PdLimits.LimitApproach(
            acceleration,
            gains,
            error,
            angularVelocity - controller.TargetAngularVelocity,
            controller.Feedforward,
            controller.MaxTorque / axisInertia - math.length(controller.Feedforward)
          );
        }
      }

      // the cap, on the torque the body's own inertia turns this into: the feedback is scaled
      // back first, keeping the feedforward while it fits
      float3 feedforward = controller.Feedforward;
      float3 feedback = acceleration - feedforward;
      float3 feedforwardTorque = MotionMath.AngularAccelerationToTorque(feedforward, rotation, inertiaTensorRotation, inertiaTensor);
      float3 feedbackTorque = MotionMath.AngularAccelerationToTorque(feedback, rotation, inertiaTensorRotation, inertiaTensor);
      float s = PdLimits.FeedbackScale(feedforwardTorque, feedbackTorque, controller.MaxTorque);
      if (s > 0f) { return feedforward + s * feedback; }
      float torque = math.length(feedforwardTorque);
      return torque > controller.MaxTorque ? feedforward * (controller.MaxTorque / torque) : feedforward;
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
