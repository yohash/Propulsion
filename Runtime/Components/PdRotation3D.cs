using Unity.Entities;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// Turns a 3D body towards a target orientation with a stable PD controller.
  ///
  /// Each physics step, the backend's control system reads the body's orientation and angular
  /// velocity from the physics engine, computes the angular acceleration that turns it towards
  /// the target with exactly the requested frequency and damping, converts it to a torque with
  /// the body's own inertia (any shape, any principal axes), and <b>adds</b> it to the body's
  /// motion (for Unity Physics, as an angular impulse), so it combines with every other torque on
  /// the body.
  ///
  /// The body always turns the shortest way: a quaternion and its negation are the same target.
  ///
  /// <b>Create it with <see cref="AtRest"/> or <see cref="WithTarget"/>.</b> By default
  /// (<see cref="TargetInitialized"/> false) the controller starts with the body at rest: on its
  /// first step it takes its target orientation from the body.
  ///
  /// Orientations are world-space unit quaternions; angular velocities are <b>world-space</b>
  /// vectors in <b>radians per second</b>. (Unity Physics stores a body's angular velocity in
  /// its inertia frame; the backend converts it, so everything on this component is world
  /// space.)
  /// </summary>
  public struct PdRotation3D : IComponentData
  {
    /// <summary>Frequency (Hz) and damping ratio of the response.</summary>
    public StablePdSettings Settings;

    /// <summary>
    /// The orientation the body should have, a world-space unit quaternion. Overwritten on the
    /// first step unless <see cref="TargetInitialized"/> is set, as <see cref="WithTarget"/> does.
    /// </summary>
    public quaternion TargetRotation;

    /// <summary>
    /// How fast the target orientation is turning: a world-space angular velocity, in radians
    /// per second. Leave it zero for a fixed orientation.
    ///
    /// Overwritten every step when the entity has a <see cref="PdRotationHistory3D"/>.
    /// </summary>
    public float3 TargetAngularVelocity;

    /// <summary>
    /// An extra world-space angular acceleration (rad/s^2) you know about, added to the output:
    /// for example the target's own angular acceleration. Zero by default.
    /// </summary>
    public float3 Feedforward;

    /// <summary>
    /// The most torque (N m) the controller may apply. 0 (the default) is unlimited.
    ///
    /// With a cap, the controller plans its turn so it can still stop in time, and arrives
    /// without overshooting. <see cref="Feedforward"/> counts against the cap. Errors small
    /// enough to need less than the cap get exactly the tuned response.
    /// </summary>
    public float MaxTorque;

    /// <summary>
    /// False (the default): on the controller's next step, the backend sets the target from the
    /// body itself (TargetRotation = its orientation, TargetAngularVelocity = 0), resets any
    /// <see cref="PdRotationHistory3D"/>, and sets this to true. The body starts at rest.
    ///
    /// True: the targets are used exactly as written. <see cref="WithTarget"/> sets it.
    ///
    /// <b>A target written without setting this is replaced on the first step.</b> Set it back
    /// to false at runtime to hold the body's current orientation, e.g. after a teleport.
    /// </summary>
    public bool TargetInitialized;

    /// <summary>Internal: the gains solved for the current settings and timestep.</summary>
    public PdGainsCache Cache;

    /// <summary>
    /// A controller that starts with the body <b>at rest</b>: on its first step it holds the
    /// body's current orientation.
    /// </summary>
    public static PdRotation3D AtRest(in StablePdSettings settings)
    {
      return new PdRotation3D { Settings = settings, TargetRotation = quaternion.identity };
    }

    /// <summary>
    /// A controller that starts with the target orientation and world-space angular velocity
    /// (rad/s) given, used exactly as written, e.g. for a body launched spinning.
    /// </summary>
    public static PdRotation3D WithTarget(in StablePdSettings settings, quaternion targetRotation, float3 targetAngularVelocity = default)
    {
      return new PdRotation3D {
        Settings = settings,
        TargetRotation = targetRotation,
        TargetAngularVelocity = targetAngularVelocity,
        TargetInitialized = true,
      };
    }
  }
}
