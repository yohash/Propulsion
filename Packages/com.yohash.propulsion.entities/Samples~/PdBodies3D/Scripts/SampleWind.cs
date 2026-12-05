using Unity.Entities;
using Unity.Mathematics;

namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>Sample only: a steady force (N) <see cref="SampleWindSystem"/> pushes the body with.</summary>
  public struct SampleWind : IComponentData
  {
    public float3 Force;
  }
}
