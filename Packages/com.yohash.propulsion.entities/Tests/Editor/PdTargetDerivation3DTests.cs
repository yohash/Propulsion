using NUnit.Framework;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests
{
  public class PdTargetDerivation3DTests
  {
    private const float Dt = 1f / 60f;

    [Test]
    public void FirstStepKeepsTheTargetVelocityAndThenDerives()
    {
      var velocity = new float3(1f, -2f, 0.5f);
      var pd = PdPosition3D.WithTarget(new StablePdSettings(2f, 1f), float3.zero, velocity);
      var history = new PdPositionHistory3D();

      PdTargetDerivation3D.DeriveVelocity(ref pd, ref history, Dt);
      Assert.AreEqual(velocity, pd.TargetVelocity, "step 1: kept");

      pd.TargetPosition += velocity * Dt;
      PdTargetDerivation3D.DeriveVelocity(ref pd, ref history, Dt);
      Assert.Less(math.length(pd.TargetVelocity - velocity), 1e-3f, "step 2: derived");
    }

    [Test]
    public void AngularVelocityIsDerivedFromATurningTarget()
    {
      var omega = new float3(0.2f, 1.5f, -0.4f);
      var pd = PdRotation3D.WithTarget(new StablePdSettings(2f, 1f), quaternion.identity);
      var history = new PdRotationHistory3D();
      PdTargetDerivation3D.DeriveAngularVelocity(ref pd, ref history, Dt);

      pd.TargetRotation = MotionMath.Integrate(pd.TargetRotation, omega, Dt);
      PdTargetDerivation3D.DeriveAngularVelocity(ref pd, ref history, Dt);
      Assert.Less(math.length(pd.TargetAngularVelocity - omega), 1e-3f);
    }

    [Test]
    public void ASignFlippedQuaternionIsNotAFullTurn()
    {
      var q = quaternion.AxisAngle(new float3(0f, 1f, 0f), 0.3f);
      var pd = PdRotation3D.WithTarget(new StablePdSettings(2f, 1f), q);
      var history = new PdRotationHistory3D();
      PdTargetDerivation3D.DeriveAngularVelocity(ref pd, ref history, Dt);

      pd.TargetRotation = new quaternion(-q.value);   // the same orientation
      PdTargetDerivation3D.DeriveAngularVelocity(ref pd, ref history, Dt);
      Assert.Less(math.length(pd.TargetAngularVelocity), 1e-2f);
    }

    [Test]
    public void ResettingKeepsTheAngularVelocityInsteadOfAKick()
    {
      var pd = PdRotation3D.WithTarget(new StablePdSettings(2f, 1f), quaternion.identity, new float3(0f, 0.25f, 0f));
      var history = new PdRotationHistory3D();
      PdTargetDerivation3D.DeriveAngularVelocity(ref pd, ref history, Dt);

      pd.TargetRotation = quaternion.AxisAngle(new float3(1f, 0f, 0f), 2f);   // a snap
      history.Initialized = false;
      PdTargetDerivation3D.DeriveAngularVelocity(ref pd, ref history, Dt);
      Assert.AreEqual(new float3(0f, 0.25f, 0f), pd.TargetAngularVelocity);
    }

    [Test]
    public void InvalidTimestepChangesNothing()
    {
      var pd = PdPosition3D.WithTarget(new StablePdSettings(2f, 1f), new float3(1f, 1f, 1f), new float3(7f, 7f, 7f));
      var history = new PdPositionHistory3D { PreviousTarget = new float3(-3f, 2f, 0f), Initialized = true };
      var (pdBefore, historyBefore) = (pd, history);
      foreach (float dt in new[] { 0f, -Dt, float.NaN }) {
        PdTargetDerivation3D.DeriveVelocity(ref pd, ref history, dt);
      }
      Assert.AreEqual(pdBefore, pd);
      Assert.AreEqual(historyBefore, history);
    }
  }
}
