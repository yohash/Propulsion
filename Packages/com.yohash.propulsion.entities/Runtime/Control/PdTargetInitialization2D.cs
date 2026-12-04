using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// The maths behind <see cref="PdPosition2D.TargetInitialized"/> and
  /// <see cref="PdRotation2D.TargetInitialized"/>: a controller that hasn't been initialised
  /// takes its target from the body, so the body starts at rest, holding exactly where it is.
  /// The backend systems call these each step after derivation and before control, so a target
  /// written every step is never read as a velocity jump.
  ///
  /// Burst-compatible, no exceptions. Each returns true if it initialised the controller, and
  /// does nothing to a controller that is already initialised.
  /// </summary>
  public static class PdTargetInitialization2D
  {
    /// <summary>
    /// Sets TargetPosition to the body's centre of mass and TargetVelocity to zero, and marks
    /// the controller initialised.
    /// </summary>
    public static bool Initialize(ref PdPosition2D controller, float2 centerOfMass)
    {
      if (controller.TargetInitialized) { return false; }
      controller.TargetPosition = centerOfMass;
      controller.TargetVelocity = float2.zero;
      controller.TargetInitialized = true;
      return true;
    }

    /// <summary>
    /// As <see cref="Initialize(ref PdPosition2D, float2)"/>, and also resets the history, so
    /// its next derivation starts from the new target instead of jumping to it.
    /// </summary>
    public static bool Initialize(ref PdPosition2D controller, ref PdPositionHistory2D history, float2 centerOfMass)
    {
      if (!Initialize(ref controller, centerOfMass)) { return false; }
      history.Initialized = false;
      return true;
    }

    /// <summary>
    /// Sets TargetAngle to the body's angle (wrapped) and TargetAngularVelocity to zero, and
    /// marks the controller initialised.
    /// </summary>
    public static bool Initialize(ref PdRotation2D controller, float angle)
    {
      if (controller.TargetInitialized) { return false; }
      controller.TargetAngle = MotionMath.WrapAngle(angle);
      controller.TargetAngularVelocity = 0f;
      controller.TargetInitialized = true;
      return true;
    }

    /// <summary>
    /// As <see cref="Initialize(ref PdRotation2D, float)"/>, and also resets the history.
    /// </summary>
    public static bool Initialize(ref PdRotation2D controller, ref PdRotationHistory2D history, float angle)
    {
      if (!Initialize(ref controller, angle)) { return false; }
      history.Initialized = false;
      return true;
    }
  }
}
