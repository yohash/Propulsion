using Unity.Entities;

namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>
  /// Sample only: a singleton created by <see cref="PdBodies3DSample"/>. The sample's systems
  /// require it, so they do nothing in any other scene.
  /// </summary>
  public struct PdBodies3DSampleTag : IComponentData
  {
  }
}
