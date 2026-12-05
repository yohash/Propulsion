using Unity.Mathematics;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// The maths behind <see cref="PdPosition3D.TargetInitialized"/> and
  /// <see cref="PdRotation3D.TargetInitialized"/>: a controller that hasn't been initialised takes
  /// its target from the body, so the body starts at rest, holding exactly where it is. The
  /// backend systems call these each step after derivation and before control, so a target
  /// written every step is never read as a velocity jump.
  ///
  /// Burst-compatible, no exceptions. Each returns true if it initialised the controller, and
  /// does nothing to a controller that is already initialised.
  /// </summary>
  public static class PdTargetInitialization3D
  {
    /// <summary>
    /// Sets TargetPosition to the body's centre of mass and TargetVelocity to zero, and marks the
    /// controller initialised.
    /// </summary>
    public static bool Initialize(ref PdPosition3D controller, float3 centerOfMass)
    {
      if (controller.TargetInitialized) { return false; }
      controller.TargetPosition = centerOfMass;
      controller.TargetVelocity = float3.zero;
      controller.TargetInitialized = true;
      return true;
    }

    /// <summary>
    /// As <see cref="Initialize(ref PdPosition3D, float3)"/>, and also resets the history, so its
    /// next derivation starts from the new target instead of jumping to it.
    /// </summary>
    public static bool Initialize(ref PdPosition3D controller, ref PdPositionHistory3D history, float3 centerOfMass)
    {
      if (!Initialize(ref controller, centerOfMass)) { return false; }
      history.Initialized = false;
      return true;
    }

    /// <summary>
    /// Sets TargetRotation to the body's orientation (normalised) and TargetAngularVelocity to
    /// zero, and marks the controller initialised.
    /// </summary>
    public static bool Initialize(ref PdRotation3D controller, quaternion rotation)
    {
      if (controller.TargetInitialized) { return false; }
      controller.TargetRotation = math.normalizesafe(rotation, quaternion.identity);
      controller.TargetAngularVelocity = float3.zero;
      controller.TargetInitialized = true;
      return true;
    }

    /// <summary>
    /// As <see cref="Initialize(ref PdRotation3D, quaternion)"/>, and also resets the history.
    /// </summary>
    public static bool Initialize(ref PdRotation3D controller, ref PdRotationHistory3D history, quaternion rotation)
    {
      if (!Initialize(ref controller, rotation)) { return false; }
      history.Initialized = false;
      return true;
    }
  }
}
