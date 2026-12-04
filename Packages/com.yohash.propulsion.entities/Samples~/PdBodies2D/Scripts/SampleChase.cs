using Unity.Entities;
using Unity.Mathematics;

namespace Yohash.Propulsion.Entities.Samples
{
  /// <summary>
  /// Sample only: <see cref="SampleChaseSystem"/> sets this body's position target to another
  /// entity's position plus <see cref="Offset"/>, every step. If the body also has a
  /// <see cref="PdRotation2D"/>, its target angle is pointed at that same chase point.
  /// </summary>
  public struct SampleChase : IComponentData
  {
    public Entity Target;
    public float2 Offset;
  }
}
