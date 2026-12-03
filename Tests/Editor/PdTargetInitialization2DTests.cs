using NUnit.Framework;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests
{
  public class PdTargetInitialization2DTests
  {
    private static readonly StablePdSettings Settings = new StablePdSettings(2f, 1f);

    [Test]
    public void APositionControllerAtRestTakesItsTargetFromTheBody()
    {
      var pd = PdPosition2D.AtRest(Settings);
      pd.TargetPosition = new float2(9f, 9f);
      pd.TargetVelocity = new float2(3f, 3f);

      Assert.IsTrue(PdTargetInitialization2D.Initialize(ref pd, new float2(1.5f, -2f)));
      Assert.AreEqual(new float2(1.5f, -2f), pd.TargetPosition);
      Assert.AreEqual(float2.zero, pd.TargetVelocity);
      Assert.IsTrue(pd.TargetInitialized);
    }

    [Test]
    public void AnInitialisedControllerIsLeftAlone()
    {
      var pd = PdPosition2D.WithTarget(Settings, new float2(4f, 5f), new float2(1f, 0f));
      var before = pd;
      Assert.IsFalse(PdTargetInitialization2D.Initialize(ref pd, new float2(-7f, 7f)));
      Assert.AreEqual(before, pd);

      var rotation = PdRotation2D.WithTarget(Settings, 1f, 2f);
      var rotationBefore = rotation;
      Assert.IsFalse(PdTargetInitialization2D.Initialize(ref rotation, -2f));
      Assert.AreEqual(rotationBefore, rotation);
    }

    [Test]
    public void InitialisingResetsTheHistory()
    {
      var pd = PdPosition2D.AtRest(Settings);
      var history = new PdPositionHistory2D { PreviousTarget = new float2(50f, 50f), Initialized = true };
      Assert.IsTrue(PdTargetInitialization2D.Initialize(ref pd, ref history, new float2(1f, 1f)));
      Assert.IsFalse(history.Initialized);

      // so the next derivation keeps the zero velocity instead of reading a 49 m jump
      PdTargetDerivation2D.DeriveVelocity(ref pd, ref history, 1f / 60f);
      Assert.AreEqual(float2.zero, pd.TargetVelocity);
      Assert.AreEqual(new float2(1f, 1f), history.PreviousTarget);

      // an initialised controller doesn't touch its history either
      history.Initialized = true;
      Assert.IsFalse(PdTargetInitialization2D.Initialize(ref pd, ref history, new float2(8f, 8f)));
      Assert.IsTrue(history.Initialized);
    }

    [Test]
    public void ARotationControllerAtRestTakesTheBodysAngleWrapped()
    {
      var rotation = PdRotation2D.AtRest(Settings);
      rotation.TargetAngularVelocity = 5f;
      var history = new PdRotationHistory2D { PreviousTarget = 3f, Initialized = true };

      Assert.IsTrue(PdTargetInitialization2D.Initialize(ref rotation, ref history, 2f * math.PI + 0.5f));
      Assert.AreEqual(0.5f, rotation.TargetAngle, 1e-5f);
      Assert.AreEqual(0f, rotation.TargetAngularVelocity);
      Assert.IsTrue(rotation.TargetInitialized);
      Assert.IsFalse(history.Initialized);
    }

    [Test]
    public void ClearingTheFlagReHoldsWhereverTheBodyIsNow()
    {
      var pd = PdPosition2D.WithTarget(Settings, new float2(10f, 0f), new float2(2f, 0f));
      pd.TargetInitialized = false;   // e.g. after a teleport
      Assert.IsTrue(PdTargetInitialization2D.Initialize(ref pd, new float2(-3f, 4f)));
      Assert.AreEqual(new float2(-3f, 4f), pd.TargetPosition);
      Assert.AreEqual(float2.zero, pd.TargetVelocity);
    }
  }
}
