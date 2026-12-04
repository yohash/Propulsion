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
  /// force accumulator: anything that pushes a body adds to its velocity before the step. The
  /// controllers do the same, adding impulses alongside every other system that does, so the
  /// order among them doesn't matter: each controller computes from the body's state, not from
  /// other impulses.
  ///
  /// Order the systems that move your targets before this group:
  /// <c>[UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]</c>
  /// <c>[UpdateBefore(typeof(Propulsion3DSystemGroup))]</c>.
  /// </summary>
  [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
  [UpdateBefore(typeof(PhysicsSystemGroup))]
  public partial class Propulsion3DSystemGroup : ComponentSystemGroup
  {
  }
}
