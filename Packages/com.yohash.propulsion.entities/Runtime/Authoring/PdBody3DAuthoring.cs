using UnityEngine;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// Bakes stable PD control onto a 3D physics body: <see cref="PdPosition3D"/> and/or
  /// <see cref="PdRotation3D"/>, each optionally with its target-velocity history.
  ///
  /// Add it next to the body's own physics authoring, e.g. a standard Rigidbody and Collider,
  /// which Unity Physics bakes into a dynamic body. The controllers are baked <b>at rest</b>: on
  /// the body's first physics step they take their targets from the body itself (its centre of
  /// mass and orientation), so the body holds exactly where it was placed, even if its colliders
  /// are offset from the GameObject. Your systems then move the targets at runtime.
  ///
  /// The body's own Linear and Angular Damping still apply on top of the controller's damping:
  /// they belong to the body, like friction.
  ///
  /// This component does nothing at runtime on its own: it needs a physics backend, e.g. the
  /// Unity Physics backend, which compiles when <c>com.unity.physics</c> is installed.
  /// </summary>
  [DisallowMultipleComponent]
  [AddComponentMenu("Propulsion/PD Body 3D")]
  public class PdBody3DAuthoring : MonoBehaviour
  {
    [Header("Position")]
    [Tooltip("Drive the body's centre of mass towards a target position. The body starts at rest: its first target is wherever its centre of mass is on its first step, so it holds where it was placed.")]
    public bool ControlPosition = true;

    [Tooltip("Natural frequency of the position response, in Hz. With damping 1, the error falls to ~5% after about 0.75 / frequency seconds.")]
    [Min(0f)]
    public float PositionFrequency = 2f;

    [Tooltip("Damping ratio of the position response: 1 is critically damped (fastest without overshoot), below 1 overshoots, above 1 is sluggish. The body's own damping adds to it.")]
    [Min(0f)]
    public float PositionDamping = 1f;

    [Tooltip("Cancel this body's gravity exactly (world gravity x gravity factor), so it holds its target with no sag. Only gravity is cancelled; every other force still acts.")]
    public bool CompensateGravity = true;

    [Tooltip("The most force the controller may apply, in newtons: the strength of the body's engine. 0 is unlimited. With a cap, the body plans its approach so it can still stop in time, and arrives without overshooting. Gravity compensation counts against it: a cap below the body's weight can't hold it up.")]
    [Min(0f)]
    public float MaxForce = 0f;

    [Tooltip("Derive the target's velocity from how far the target moves each step (adds PdPositionHistory3D). Turn off if your code sets TargetVelocity itself: while on, it OVERWRITES TargetVelocity every step.")]
    public bool DerivePositionTargetVelocity = true;

    [Header("Rotation")]
    [Tooltip("Turn the body towards a target orientation, the shortest way. The body starts at rest: its first target is its own orientation on its first step.")]
    public bool ControlRotation = true;

    [Tooltip("Natural frequency of the rotation response, in Hz.")]
    [Min(0f)]
    public float RotationFrequency = 2f;

    [Tooltip("Damping ratio of the rotation response: 1 is critically damped. The body's own angular damping adds to it.")]
    [Min(0f)]
    public float RotationDamping = 1f;

    [Tooltip("The most torque the controller may apply, in newton metres. 0 is unlimited. With a cap, the body plans its turn so it can still stop in time, and arrives without overshooting.")]
    [Min(0f)]
    public float MaxTorque = 0f;

    [Tooltip("Derive the target's angular velocity from how far the target orientation turns each step (adds PdRotationHistory3D). Turn off if your code sets TargetAngularVelocity itself: while on, it OVERWRITES it every step.")]
    public bool DeriveRotationTargetVelocity = true;
  }
}
