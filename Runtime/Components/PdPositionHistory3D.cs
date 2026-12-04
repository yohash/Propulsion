using Unity.Entities;
using Unity.Mathematics;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// <b>Opt-in: derives <see cref="PdPosition3D.TargetVelocity"/> for you, from how far the
  /// target moved since the last physics step.</b> The 3D counterpart of
  /// <see cref="PdPositionHistory2D"/>; everything said there applies here.
  ///
  /// WHAT IT DOES
  ///
  /// Every physics step, before the controller runs, the backend's derivation system sets
  ///
  ///     TargetVelocity = (TargetPosition - PreviousTarget) / dt
  ///
  /// and remembers the current target. dt is the physics engine's own timestep.
  ///
  /// WHEN TO ADD IT, AND WHEN NOT
  ///
  /// Add it when your code only ever moves the target <i>position</i>. Leave it off when you know
  /// the target's velocity: <b>while this component is present and enabled it overwrites
  /// TargetVelocity every step, so any value you write there is lost.</b>
  ///
  /// TELEPORTS, RE-TARGETING AND STARTING IN MOTION
  ///
  /// Set <see cref="Initialized"/> to false whenever you jump the target, or the jump is read as
  /// one step of enormous velocity (a violent kick). On that step, and on the very first step,
  /// nothing is derived: TargetVelocity keeps its current value, so a controller created with
  /// <c>PdPosition3D.WithTarget(settings, target, targetVelocity)</c> starts in motion, and one
  /// started <c>AtRest</c> keeps its zero velocity.
  ///
  /// ACCURACY AND ORDERING
  ///
  /// Exact for a target moving at constant velocity; one step late when it changes. Move the
  /// target in a system that runs before the backend's system group (for Unity Physics:
  /// <c>[UpdateBefore(typeof(Propulsion3DSystemGroup))]</c>). Inside that group, derivation runs
  /// first, then target initialisation, then control.
  ///
  /// This is an enableable component: disabling it pauses derivation and leaves TargetVelocity
  /// alone. Re-enabling it resumes from <see cref="PreviousTarget"/>, so set
  /// <see cref="Initialized"/> to false at the same time if the target moved in between.
  /// </summary>
  public struct PdPositionHistory3D : IComponentData, IEnableableComponent
  {
    /// <summary>The target position on the previous physics step.</summary>
    public float3 PreviousTarget;

    /// <summary>
    /// False until the first derivation, and whenever you set it to false: the next step then
    /// keeps the current TargetVelocity and only records the target, instead of deriving a jump.
    /// Set it to false after teleporting or re-targeting. (Target initialisation resets it too.)
    /// </summary>
    public bool Initialized;
  }
}
