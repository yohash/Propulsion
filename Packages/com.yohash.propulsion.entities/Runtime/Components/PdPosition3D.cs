using Unity.Entities;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// Drives a 3D body's centre of mass towards a target position with a stable PD controller.
  ///
  /// Each physics step, the backend's control system reads the body's state from the physics
  /// engine, computes the acceleration that moves it towards the target with exactly the
  /// requested frequency and damping, and applies it to the body. It <b>adds</b> to the body's
  /// motion (for Unity Physics, as a linear impulse, mass x acceleration x dt), never overwriting
  /// it, so it combines with everything else acting on the body: gravity, contacts, explosions and
  /// your own systems.
  ///
  /// <b>Create it with <see cref="AtRest"/> or <see cref="WithTarget"/>.</b> By default
  /// (<see cref="TargetInitialized"/> false) the controller starts with the body at rest: on its
  /// first step it takes its target from the body, so the body holds exactly where it is.
  ///
  /// Write <see cref="TargetPosition"/> (and <see cref="TargetVelocity"/>, unless the entity
  /// also has a <see cref="PdPositionHistory3D"/>) from a system that runs before the backend's
  /// system group, e.g. <c>[UpdateBefore(typeof(Propulsion3DSystemGroup))]</c>.
  ///
  /// Positions are world-space metres, velocities metres per second.
  /// </summary>
  public struct PdPosition3D : IComponentData
  {
    /// <summary>Frequency (Hz) and damping ratio of the response.</summary>
    public StablePdSettings Settings;

    /// <summary>
    /// Where the body's centre of mass should be. Overwritten on the first step unless
    /// <see cref="TargetInitialized"/> is set, as <see cref="WithTarget"/> does.
    /// </summary>
    public float3 TargetPosition;

    /// <summary>
    /// How fast the target is moving. The controller matches it, so a moving target is tracked
    /// without lag. Leave it zero for a stationary target.
    ///
    /// Overwritten every step when the entity has a <see cref="PdPositionHistory3D"/>.
    /// </summary>
    public float3 TargetVelocity;

    /// <summary>
    /// An extra acceleration you know about, added to the output: for example the target's own
    /// acceleration, so a speeding-up target is tracked without lag. Zero by default.
    /// </summary>
    public float3 Feedforward;

    /// <summary>
    /// Cancels this body's gravity exactly (the physics world's gravity times the body's
    /// gravity factor), so the body holds its target with no sag. Without it, the body settles
    /// g / K below the target (about 7.6 cm at 2 Hz with 60 Hz physics).
    ///
    /// Only gravity is cancelled. Every other force still acts on the body, and the controller
    /// pushes back against it at its tuned stiffness.
    /// </summary>
    public bool CompensateGravity;

    /// <summary>
    /// The most force (N) the controller may apply: the body's engine, thruster or motor
    /// strength. 0 (the default) is unlimited.
    ///
    /// With a cap, the controller plans its approach so it can still stop in time, and arrives
    /// without overshooting, instead of braking too late. Everything it applies counts against
    /// the cap, gravity compensation and <see cref="Feedforward"/> included. Those are kept in
    /// full while they fit, and the feedback gets what's left, so a hovering body keeps its lift
    /// while it moves sideways. If the cap can't carry them, the body falls short, e.g. a
    /// hovering body whose cap is less than its weight sinks.
    /// Errors small enough to need less than the cap get exactly the tuned response.
    /// </summary>
    public float MaxForce;

    /// <summary>
    /// False (the default): on the controller's next step, the backend sets the target from the
    /// body itself (TargetPosition = its centre of mass, TargetVelocity = 0), resets any
    /// <see cref="PdPositionHistory3D"/>, and sets this to true. The body starts at rest, holding
    /// exactly where it is, with no kick, whatever its colliders.
    ///
    /// True: the targets are used exactly as written. <see cref="WithTarget"/> sets it.
    ///
    /// <b>A target written without setting this (e.g. <c>new PdPosition3D { TargetPosition = b }</c>)
    /// is replaced on the first step.</b> Writers that update the target every step lose only
    /// that step; a target written once is lost. Use <see cref="WithTarget"/> for those.
    ///
    /// Set it back to false at runtime to hold the body wherever it is then, e.g. after a
    /// teleport.
    /// </summary>
    public bool TargetInitialized;

    /// <summary>Internal: the gains solved for the current settings and timestep.</summary>
    public PdGainsCache Cache;

    /// <summary>
    /// A controller that starts with the body <b>at rest</b>: on its first step it holds the body
    /// exactly where it is. Move the target later from your own systems.
    /// </summary>
    public static PdPosition3D AtRest(in StablePdSettings settings, bool compensateGravity = true)
    {
      return new PdPosition3D {
        Settings = settings,
        CompensateGravity = compensateGravity,
      };
    }

    /// <summary>
    /// A controller that starts with the targets given, used exactly as written: a target to go
    /// to and stay at (leave <paramref name="targetVelocity"/> zero), or a moving target to
    /// follow from the start, e.g. for a body launched <b>in motion</b>.
    /// </summary>
    public static PdPosition3D WithTarget(
      in StablePdSettings settings,
      float3 targetPosition,
      float3 targetVelocity = default,
      bool compensateGravity = true
    )
    {
      return new PdPosition3D {
        Settings = settings,
        TargetPosition = targetPosition,
        TargetVelocity = targetVelocity,
        CompensateGravity = compensateGravity,
        TargetInitialized = true,
      };
    }
  }
}
