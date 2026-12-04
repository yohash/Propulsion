using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests
{
  /// <summary>
  /// One physics step as Unity Physics takes it after an impulse: the velocity changes once,
  /// before the step, then the body moves at the new velocity (however many sub-steps it splits
  /// the step into).
  /// </summary>
  internal static class SingleStepIntegrator3D
  {
    public static void Step(ref float3 position, ref float3 velocity, float3 acceleration, float dt)
    {
      velocity += acceleration * dt;
      position += velocity * dt;
    }

    public static void Step(ref quaternion rotation, ref float3 angularVelocity, float3 angularAcceleration, float dt)
    {
      angularVelocity += angularAcceleration * dt;
      rotation = MotionMath.Integrate(rotation, angularVelocity, dt);
    }
  }
}
