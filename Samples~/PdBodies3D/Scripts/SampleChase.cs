using Unity.Entities;
using Unity.Mathematics;

namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>
  /// Sample only: <see cref="SampleChaseSystem"/> sets this body's position target to another
  /// entity's position plus <see cref="Offset"/>, every step.
  /// </summary>
  public struct SampleChase : IComponentData
  {
    public Entity Target;
    public float3 Offset;
  }
}
