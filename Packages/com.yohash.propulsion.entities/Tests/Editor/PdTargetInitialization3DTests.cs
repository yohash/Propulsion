using NUnit.Framework;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests
{
  public class PdTargetInitialization3DTests
  {
    private static readonly StablePdSettings Settings = new StablePdSettings(2f, 1f);

    [Test]
    public void ControllersAtRestTakeTheirTargetsFromTheBody()
    {
      var pd = PdPosition3D.AtRest(Settings);
      pd.TargetVelocity = new float3(3f, 3f, 3f);
      Assert.IsTrue(PdTargetInitialization3D.Initialize(ref pd, new float3(1f, 2f, 3f)));
      Assert.AreEqual(new float3(1f, 2f, 3f), pd.TargetPosition);
      Assert.AreEqual(float3.zero, pd.TargetVelocity);
      Assert.IsTrue(pd.TargetInitialized);

      var rotation = PdRotation3D.AtRest(Settings);
      var history = new PdRotationHistory3D { Initialized = true };
      var body = quaternion.AxisAngle(math.normalize(new float3(1f, 1f, 0f)), 0.7f);
      Assert.IsTrue(PdTargetInitialization3D.Initialize(ref rotation, ref history, new quaternion(body.value * 3f)));
      Assert.Less(math.length(rotation.TargetRotation.value - body.value), 1e-5f, "normalised");
      Assert.AreEqual(float3.zero, rotation.TargetAngularVelocity);
      Assert.IsFalse(history.Initialized);
    }

    [Test]
    public void ControllersWithTargetsAreLeftAlone()
    {
      var pd = PdPosition3D.WithTarget(Settings, new float3(4f, 5f, 6f), new float3(1f, 0f, 0f));
      var before = pd;
      Assert.IsFalse(PdTargetInitialization3D.Initialize(ref pd, float3.zero));
      Assert.AreEqual(before, pd);
    }

    [Test]
    public void InitialisingAfterDerivationNeverReadsAPerStepWritersTargetAsAJump()
    {
      // the backend's order each step: a writer sets the target, derivation, initialisation
      const float dt = 1f / 60f;
      var pd = PdPosition3D.AtRest(Settings);
      var history = new PdPositionHistory3D();
      var written = new float3(0.5f, 0f, 0f);
      for (int step = 1; step <= 4; step++) {
        pd.TargetPosition = written;
        PdTargetDerivation3D.DeriveVelocity(ref pd, ref history, dt);
        PdTargetInitialization3D.Initialize(ref pd, ref history, float3.zero);
        Assert.AreEqual(float3.zero, pd.TargetVelocity, $"step {step}: no jump read as a velocity");
      }
    }

    [Test]
    public void TheHelpersStartAtRestOrWithTheTargetsGiven()
    {
      Assert.IsFalse(new PdPosition3D().TargetInitialized);
      Assert.IsFalse(PdPosition3D.AtRest(Settings).TargetInitialized);
      Assert.IsTrue(PdPosition3D.AtRest(Settings).CompensateGravity);
      Assert.IsFalse(PdRotation3D.AtRest(Settings).TargetInitialized);

      var pd = PdPosition3D.WithTarget(Settings, new float3(1f, 2f, 3f), new float3(4f, 5f, 6f), compensateGravity: false);
      Assert.IsTrue(pd.TargetInitialized);
      Assert.AreEqual(new float3(4f, 5f, 6f), pd.TargetVelocity);
      Assert.IsFalse(pd.CompensateGravity);
      var rotation = PdRotation3D.WithTarget(Settings, quaternion.RotateY(1f), new float3(0f, 2f, 0f));
      Assert.IsTrue(rotation.TargetInitialized);
      Assert.AreEqual(new float3(0f, 2f, 0f), rotation.TargetAngularVelocity);
    }
  }
}
