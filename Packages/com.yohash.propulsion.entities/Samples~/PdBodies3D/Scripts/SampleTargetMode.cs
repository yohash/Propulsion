namespace Yohash.Propulsion.Entities.Samples.Bodies3D
{
  /// <summary>How <see cref="SampleTargetSystem"/> moves a body's targets.</summary>
  public enum SampleTargetMode : byte
  {
    /// <summary>The position target circles Center at Radius (in the XZ plane), facing the direction of travel.</summary>
    Circle,

    /// <summary>The heading snaps between 0 and 90 degrees about Y every half Period.</summary>
    SnapHeading,
  }
}
