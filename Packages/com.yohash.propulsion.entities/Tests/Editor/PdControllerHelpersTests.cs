using NUnit.Framework;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests
{
  public class PdControllerHelpersTests
  {
    private static readonly StablePdSettings Settings = new StablePdSettings(3f, 0.7f);

    [Test]
    public void TheDefaultControllerStartsAtRest()
    {
      Assert.IsFalse(new PdPosition2D().TargetInitialized);
      Assert.IsFalse(new PdRotation2D().TargetInitialized);
    }

    [Test]
    public void AtRestLeavesTheTargetToTheBody()
    {
      var pd = PdPosition2D.AtRest(Settings);
      Assert.AreEqual(Settings, pd.Settings);
      Assert.IsFalse(pd.TargetInitialized);
      Assert.IsTrue(pd.CompensateGravity, "compensates gravity by default, like the authoring");
      Assert.IsFalse(PdPosition2D.AtRest(Settings, compensateGravity: false).CompensateGravity);

      var rotation = PdRotation2D.AtRest(Settings);
      Assert.AreEqual(Settings, rotation.Settings);
      Assert.IsFalse(rotation.TargetInitialized);
    }

    [Test]
    public void WithTargetUsesTheTargetsAsGiven()
    {
      var pd = PdPosition2D.WithTarget(Settings, new float2(1f, 2f), new float2(3f, 4f), compensateGravity: false);
      Assert.AreEqual(Settings, pd.Settings);
      Assert.AreEqual(new float2(1f, 2f), pd.TargetPosition);
      Assert.AreEqual(new float2(3f, 4f), pd.TargetVelocity);
      Assert.IsFalse(pd.CompensateGravity);
      Assert.IsTrue(pd.TargetInitialized);

      var rotation = PdRotation2D.WithTarget(Settings, 1.5f, -2f);
      Assert.AreEqual(1.5f, rotation.TargetAngle);
      Assert.AreEqual(-2f, rotation.TargetAngularVelocity);
      Assert.IsTrue(rotation.TargetInitialized);
    }

    [Test]
    public void WithTargetDefaultsToAStationaryTarget()
    {
      Assert.AreEqual(float2.zero, PdPosition2D.WithTarget(Settings, new float2(1f, 1f)).TargetVelocity);
      Assert.AreEqual(0f, PdRotation2D.WithTarget(Settings, 1f).TargetAngularVelocity);
    }
  }
}
