using Unity.Entities;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// Turns a 2D body towards a target angle with a stable PD controller.
  ///
  /// Each physics step, the backend's control system reads the body's angle and angular
  /// velocity from the physics engine, computes the angular acceleration that turns it towards
  /// the target with exactly the requested frequency and damping, and applies it as a
  /// <b>torque</b> (rotational inertia x angular acceleration). The torque is added to the
  /// engine's own accumulator, so it combines with every other torque on the body.
  ///
  /// The body always turns the short way round: an error of 350 degrees is a turn of -10.
  ///
  /// <b>Create it with <see cref="AtRest"/> or <see cref="WithTarget"/>.</b> By default
  /// (<see cref="TargetInitialized"/> false) the controller starts with the body at rest: on its
  /// first step it takes its target angle from the body.
  ///
  /// Angles are in <b>radians</b> (counter-clockwise), angular velocities in <b>radians per
  /// second</b>. (Unity's 2D physics reports angular velocity in degrees per second; the
  /// backend converts it, so everything on this component is radians.)
  /// </summary>
  public struct PdRotation2D : IComponentData
  {
    /// <summary>Frequency (Hz) and damping ratio of the response.</summary>
    public StablePdSettings Settings;

    /// <summary>
    /// The angle the body should face, in radians. Any value; it is wrapped. Overwritten on the
    /// first step unless <see cref="TargetInitialized"/> is set, as <see cref="WithTarget"/> does.
    /// </summary>
    public float TargetAngle;

    /// <summary>
    /// How fast the target angle is turning, in radians per second. Leave it zero for a fixed
    /// heading.
    ///
    /// Overwritten every step when the entity has a <see cref="PdRotationHistory2D"/>.
    /// </summary>
    public float TargetAngularVelocity;

    /// <summary>
    /// An extra angular acceleration (rad/s^2) you know about, added to the output: for example
    /// the target's own angular acceleration. Zero by default.
    /// </summary>
    public float Feedforward;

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
    /// body itself (TargetAngle = its angle, TargetAngularVelocity = 0), resets any
    /// <see cref="PdRotationHistory2D"/>, and sets this to true. The body starts at rest.
    ///
    /// True: the targets are used exactly as written. <see cref="WithTarget"/> sets it.
    ///
    /// <b>A target written without setting this is replaced on the first step.</b> Set it back
    /// to false at runtime to hold the body's current heading, e.g. after a teleport.
    /// </summary>
    public bool TargetInitialized;

    /// <summary>Internal: the gains solved for the current settings and timestep.</summary>
    public PdGainsCache Cache;

    /// <summary>
    /// A controller that starts with the body <b>at rest</b>: on its first step it holds the
    /// body's current heading.
    /// </summary>
    public static PdRotation2D AtRest(in StablePdSettings settings)
    {
      return new PdRotation2D { Settings = settings };
    }

    /// <summary>
    /// A controller that starts with the target angle (radians) and angular velocity (rad/s)
    /// given, used exactly as written, e.g. for a body launched spinning.
    /// </summary>
    public static PdRotation2D WithTarget(in StablePdSettings settings, float targetAngle, float targetAngularVelocity = 0f)
    {
      return new PdRotation2D {
        Settings = settings,
        TargetAngle = targetAngle,
        TargetAngularVelocity = targetAngularVelocity,
        TargetInitialized = true,
      };
    }
  }
}
