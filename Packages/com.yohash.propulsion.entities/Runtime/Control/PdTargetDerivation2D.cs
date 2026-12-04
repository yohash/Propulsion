using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// The maths behind <see cref="PdPositionHistory2D"/> and <see cref="PdRotationHistory2D"/>:
  /// derives a target's velocity from its change since the previous step. The backend systems
  /// call these; they are public so you can derive velocities the same way in your own systems.
  ///
  /// Burst-compatible, no exceptions. An invalid timestep (dt &lt;= 0) changes nothing.
  /// </summary>
  public static class PdTargetDerivation2D
  {
    /// <summary>
    /// Sets <c>controller.TargetVelocity</c> from the target's movement since the previous
    /// step, and records the current target. When <c>history.Initialized</c> is false (the first
    /// step, or after a reset) there is no previous target to measure from, so TargetVelocity is
    /// left as it is (zero for a controller started at rest; the given velocity for one started
    /// in motion with <c>WithTarget</c>), and only the target is recorded.
    /// </summary>
    public static void DeriveVelocity(ref PdPosition2D controller, ref PdPositionHistory2D history, float dt)
    {
      if (!(dt > 0f)) { return; }

      if (history.Initialized) {
        controller.TargetVelocity = (controller.TargetPosition - history.PreviousTarget) / dt;
      }

      history.PreviousTarget = controller.TargetPosition;
      history.Initialized = true;
    }

    /// <summary>
    /// Sets <c>controller.TargetAngularVelocity</c> from the target angle's change since the
    /// previous step, the short way round. When <c>history.Initialized</c> is false (the first
    /// step, or after a reset), TargetAngularVelocity is left as it is, and only the target is
    /// recorded.
    /// </summary>
    public static void DeriveAngularVelocity(ref PdRotation2D controller, ref PdRotationHistory2D history, float dt)
    {
      if (!(dt > 0f)) { return; }

      if (history.Initialized) {
        controller.TargetAngularVelocity = MotionMath.AngularVelocity(history.PreviousTarget, controller.TargetAngle, dt);
      }

      history.PreviousTarget = controller.TargetAngle;
      history.Initialized = true;
    }
  }
}
