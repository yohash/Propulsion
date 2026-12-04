using Unity.Entities;
using Unity.Mathematics;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// <b>Opt-in: derives <see cref="PdRotation3D.TargetAngularVelocity"/> for you, from how far
  /// the target orientation turned since the last physics step.</b> The 3D counterpart of
  /// <see cref="PdRotationHistory2D"/>.
  ///
  /// WHAT IT DOES
  ///
  /// Every physics step, before the controller runs, the backend's derivation system sets
  /// TargetAngularVelocity to the world-space angular velocity that turns PreviousTarget into
  /// TargetRotation in one step, the shortest way (a quaternion and its negation are the same
  /// orientation, so a sign flip between steps is not read as a full turn), and remembers the
  /// current target.
  ///
  /// WHEN TO ADD IT, AND WHEN NOT
  ///
  /// Add it when your code only ever sets the target <i>orientation</i>: aiming at a moving
  /// point, facing the direction of travel. Leave it off when you know the target's angular
  /// velocity: <b>while this component is present and enabled it overwrites
  /// TargetAngularVelocity every step.</b>
  ///
  /// SNAPPING, AND STARTING IN MOTION
  ///
  /// Set <see cref="Initialized"/> to false whenever you snap the target to a new orientation,
  /// or the snap is read as one very fast turn (a kick). On that step, and on the very first,
  /// nothing is derived: TargetAngularVelocity keeps its current value, so a controller created
  /// with <c>PdRotation3D.WithTarget</c> can start turning at the angular velocity given.
  ///
  /// ACCURACY AND ORDERING
  ///
  /// Exact for a target turning at a constant rate below half a turn per step; one step late
  /// when the rate changes. Ordering is as for <see cref="PdPositionHistory3D"/>.
  ///
  /// This is an enableable component: disabling it pauses derivation and leaves
  /// TargetAngularVelocity alone.
  /// </summary>
  public struct PdRotationHistory3D : IComponentData, IEnableableComponent
  {
    /// <summary>The target orientation on the previous physics step.</summary>
    public quaternion PreviousTarget;

    /// <summary>
    /// False until the first derivation, and whenever you set it to false: the next step then
    /// keeps the current TargetAngularVelocity and only records the target. Set it to false after
    /// snapping to a new orientation. (Target initialisation resets it too.)
    /// </summary>
    public bool Initialized;
  }
}
