using Unity.Entities;
using Unity.Mathematics;

namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>
  /// Sample only: every Interval seconds, <see cref="SampleKickSystem"/> hits the body with an
  /// off-centre impulse, which knocks it off its position and spins it.
  /// </summary>
  public struct SampleKick : IComponentData
  {
    public float Interval;
    public float3 Impulse;

    /// <summary>Where the impulse lands, relative to the body's position.</summary>
    public float3 Offset;

    public float Timer;
  }
}
