using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// The maths behind <see cref="PdPositionHistory3D"/> and <see cref="PdRotationHistory3D"/>:
  /// derives a target's velocity from its change since the previous step. The backend systems
  /// call these; they are public so you can derive velocities the same way in your own systems.
  ///
  /// Burst-compatible, no exceptions. An invalid timestep (dt &lt;= 0) changes nothing.
  /// </summary>
  public static class PdTargetDerivation3D
  {
    /// <summary>
    /// Sets <c>controller.TargetVelocity</c> from the target's movement since the previous step,
    /// and records the current target. When <c>history.Initialized</c> is false (the first step,
    /// or after a reset), TargetVelocity is left as it is and only the target is recorded.
    /// </summary>
    public static void DeriveVelocity(ref PdPosition3D controller, ref PdPositionHistory3D history, float dt)
    {
      if (!(dt > 0f)) { return; }

      if (history.Initialized) {
        controller.TargetVelocity = (controller.TargetPosition - history.PreviousTarget) / dt;
      }

      history.PreviousTarget = controller.TargetPosition;
      history.Initialized = true;
    }

    /// <summary>
    /// Sets <c>controller.TargetAngularVelocity</c> (world space, rad/s) from the target
    /// orientation's change since the previous step, the shortest way. When
    /// <c>history.Initialized</c> is false (the first step, or after a reset),
    /// TargetAngularVelocity is left as it is and only the target is recorded.
    /// </summary>
    public static void DeriveAngularVelocity(ref PdRotation3D controller, ref PdRotationHistory3D history, float dt)
    {
      if (!(dt > 0f)) { return; }

      var target = math.normalizesafe(controller.TargetRotation, quaternion.identity);
      if (history.Initialized) {
        controller.TargetAngularVelocity = MotionMath.AngularVelocity(history.PreviousTarget, target, dt);
      }

      history.PreviousTarget = target;
      history.Initialized = true;
    }
  }
}
