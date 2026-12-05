using Unity.Entities;
using Unity.Physics.Systems;

namespace Yohash.Propulsion.Entities.UnityPhysics
{
  /// <summary>
  /// Runs Propulsion's 3D control each physics step: first the target-velocity derivation, then
  /// target initialisation (controllers starting at rest), then the position and rotation
  /// controllers.
  ///
  /// It sits in FixedStepSimulationSystemGroup before Unity Physics' <c>PhysicsSystemGroup</c>,
  /// which reads every body's <c>PhysicsVelocity</c> when it builds the step. Unity Physics has no
  /// force accumulator: anything that pushes a body adds to its velocity before the step, and the
  /// controllers do the same.
  ///
  /// <b>Unlike Box2D's accumulator, the order of pushes matters here.</b> The controllers read the
  /// body's velocity, so an impulse another system adds <i>before</i> this group is read as the
  /// body's own motion and partly cancelled by the damper on the step it lands: a steady push
  /// then settles the body at F / (m K) x (1 - D dt) instead of F / (m K) (0.66 of it at 2 Hz,
  /// critically damped, 60 Hz physics). A push added <i>after</i> this group, and before
  /// PhysicsSystemGroup, acts exactly as a force would.
  ///
  /// So order your systems:
  ///   - <b>target writers before this group:</b>
  ///     <c>[UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]</c>
  ///     <c>[UpdateBefore(typeof(Propulsion3DSystemGroup))]</c>;
  ///   - <b>impulse writers (pushes, explosions, wind) after it:</b>
  ///     <c>[UpdateAfter(typeof(Propulsion3DSystemGroup))]</c>
  ///     <c>[UpdateBefore(typeof(PhysicsSystemGroup))]</c>.
  /// </summary>
  [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
  [UpdateBefore(typeof(PhysicsSystemGroup))]
  public partial class Propulsion3DSystemGroup : ComponentSystemGroup
  {
  }
}
