using Unity.Entities;
using Unity.Mathematics;

namespace Yohash.Propulsion.Entities.Tests.UnityPhysics
{
  /// <summary>Test only: a steady force <see cref="TestPushSystem"/> pushes the body with.</summary>
  public struct TestPush : IComponentData
  {
    public float3 Force;
  }
}
