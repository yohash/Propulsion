using NUnit.Framework;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests
{
  /// <summary>
  /// MaxForce and MaxTorque on the 3D controllers, run with Unity Physics' single-step response.
  /// </summary>
  public class PdControlLimits3DTests
  {
    private const float Dt = 1f / 60f;
    private static readonly float3 Gravity = new float3(0f, -9.81f, 0f);

    [Test]
    public void NoCapGivesTheUncappedOutputExactly()
    {
      var position = PdPosition3D.WithTarget(new StablePdSettings(2f, 1f), new float3(10f, 3f, -2f), float3.zero);
      position.CompensateGravity = true;
      var uncappedPosition = position;
      var p = new float3(-1f, 2f, 1f);
      var v = new float3(3f, -4f, 0.5f);
      Assert.AreEqual(
        PdControl3D.Acceleration(ref uncappedPosition, p, v, Gravity, Dt, 1),
        PdControl3D.Acceleration(ref position, p, v, Gravity, Dt, 1, 2f));

      var rotation = PdRotation3D.WithTarget(new StablePdSettings(2f, 1f), quaternion.Euler(1f, 2f, 0.5f), float3.zero);
      var uncappedRotation = rotation;
      var q = quaternion.Euler(-0.3f, 0.1f, 0.2f);
      var w = new float3(0.5f, -1f, 2f);
      float3 expected = PdControl3D.AngularAcceleration(ref uncappedRotation, q, w, Dt, 1);
      Assert.AreEqual(expected, PdControl3D.AngularAcceleration(ref rotation, q, w, Dt, 1, quaternion.identity, new float3(1f, 2f, 3f)), "MaxTorque 0");
      rotation.MaxTorque = 0.5f;
      Assert.AreEqual(expected, PdControl3D.AngularAcceleration(ref rotation, q, w, Dt, 1, quaternion.identity, float3.zero), "no inertia");
    }

    [Test]
    public void ACappedStepNeverExceedsTheCapAndDoesNotOvershoot()
    {
      float3 step = new float3(4f, 8f, -8f);   // 12 m
      foreach (float frequency in new[] { 1f, 3f, 6f }) {
        var pd = PdPosition3D.WithTarget(new StablePdSettings(frequency, 1f), step, float3.zero);
        pd.MaxForce = 20f;
        float3 p = float3.zero, v = float3.zero;
        float peak = 0f, overshoot = 0f;
        for (int k = 0; k < 900; k++) {
          float3 a = PdControl3D.Acceleration(ref pd, p, v, float3.zero, Dt, 1, 4f);
          peak = math.max(peak, 4f * math.length(a));
          SingleStepIntegrator3D.Step(ref p, ref v, a, Dt);
          overshoot = math.max(overshoot, math.dot(p, math.normalize(step)) / 12f - 1f);
        }
        Assert.LessOrEqual(peak, 20f * 1.0001f, $"{frequency} Hz");
        Assert.Less(overshoot, 0.02f, $"{frequency} Hz");
        Assert.Less(math.length(p - step), 1e-3f, $"{frequency} Hz");
      }
    }

    [Test]
    public void AnEngineThatCantCarryTheWeightSinksAtTheShortfall()
    {
      var pd = PdPosition3D.WithTarget(new StablePdSettings(2f, 1f), float3.zero, float3.zero);
      pd.CompensateGravity = true;
      pd.MaxForce = 16f;   // 2 kg: 8 m/s^2 against 9.81
      float3 p = float3.zero, v = float3.zero;
      for (int k = 0; k < 120; k++) {
        float3 a = PdControl3D.Acceleration(ref pd, p, v, Gravity, Dt, 1, 2f);
        SingleStepIntegrator3D.Step(ref p, ref v, a + Gravity, Dt);
      }
      Assert.AreEqual(-1.81f * 2f, v.y, 0.01f);
    }

    [Test]
    public void ACappedSidewaysMoveKeepsItsGravityCompensation()
    {
      var target = new float3(4f, 0f, -3f);
      var pd = PdPosition3D.WithTarget(new StablePdSettings(3f, 1f), target, float3.zero, compensateGravity: true);
      pd.MaxForce = 14f;
      float3 p = float3.zero, v = float3.zero;
      float lowest = 0f, furthest = 0f;
      for (int k = 0; k < 600; k++) {
        float3 a = PdControl3D.Acceleration(ref pd, p, v, Gravity, Dt, 1, 1f);
        Assert.LessOrEqual(math.length(a), 14.001f);
        SingleStepIntegrator3D.Step(ref p, ref v, a + Gravity, Dt);
        lowest = math.min(lowest, p.y);
        furthest = math.max(furthest, math.dot(p, math.normalize(target)));
      }
      Assert.Greater(lowest, -1e-3f, "no sinking during the move");
      Assert.Less(furthest, 5f * 1.02f, "no overshoot");
      Assert.Less(math.length(p - target), 1e-3f);
    }

    private static readonly quaternion InertiaRotation = quaternion.Euler(0.4f, -0.7f, 0.2f);
    private static readonly float3 Inertia = new float3(1f, 4f, 9f);

    // the world angular acceleration a torque gives the body (no gyroscopic terms, as the core)
    private static float3 Torque(float3 angularAcceleration, quaternion rotation)
    {
      return MotionMath.AngularAccelerationToTorque(angularAcceleration, rotation, InertiaRotation, Inertia);
    }

    [Test]
    public void ACappedTurnNeverExceedsTheTorqueAndDoesNotOvershoot()
    {
      const float maxTorque = 3f;
      float3 axis = math.normalize(new float3(1f, 2f, -1f));
      var target = quaternion.AxisAngle(axis, 2.5f);
      var pd = PdRotation3D.WithTarget(new StablePdSettings(3f, 1f), target, float3.zero);
      pd.MaxTorque = maxTorque;
      quaternion q = quaternion.identity;
      float3 w = float3.zero;
      float peak = 0f, minProgress = 1f;
      float3 startError = MotionMath.ToRotationVector(math.mul(q, math.inverse(target)));
      for (int k = 0; k < 1200; k++) {
        float3 a = PdControl3D.AngularAcceleration(ref pd, q, w, Dt, 1, InertiaRotation, Inertia);
        peak = math.max(peak, math.length(Torque(a, q)));
        SingleStepIntegrator3D.Step(ref q, ref w, a, Dt);
        float3 error = MotionMath.ToRotationVector(math.mul(q, math.inverse(target)));
        // how far past the target, along the turn: negative is beyond it
        minProgress = math.min(minProgress, math.dot(error, startError) / math.lengthsq(startError));
      }
      Assert.LessOrEqual(peak, maxTorque * 1.0001f);
      Assert.Greater(minProgress, -0.02f);
      Assert.Less(math.length(MotionMath.ToRotationVector(math.mul(q, math.inverse(target)))), 1e-3f);
    }

    [Test]
    public void ATurnOffThePrincipalAxesBrakesInTime()
    {
      // Braking about an axis n that isn't principal takes a torque of |I n|, more than the
      // n.I.n "inertia about n". Planned with n.I.n, these turns overshot by up to 35%.
      const float maxTorque = 0.5f;
      var random = new Random(12345);
      foreach (var inertia in new[] { new float3(1f, 4f, 9f), new float3(0.2f, 1f, 5f), new float3(1f, 1f, 25f) }) {
        for (int i = 0; i < 12; i++) {
          float3 axis = random.NextFloat3Direction();
          var target = quaternion.AxisAngle(axis, 2.5f);
          var pd = PdRotation3D.WithTarget(new StablePdSettings(4f, 1f), target, float3.zero);
          pd.MaxTorque = maxTorque;
          quaternion q = quaternion.identity;
          float3 w = float3.zero;
          float3 startError = MotionMath.ToRotationVector(math.inverse(target));
          float leastProgress = 1f;
          for (int k = 0; k < 1800; k++) {
            float3 a = PdControl3D.AngularAcceleration(ref pd, q, w, Dt, 1, quaternion.identity, inertia);
            Assert.LessOrEqual(math.length(MotionMath.AngularAccelerationToTorque(a, q, quaternion.identity, inertia)), maxTorque * 1.0001f);
            SingleStepIntegrator3D.Step(ref q, ref w, a, Dt);
            float3 error = MotionMath.ToRotationVector(math.mul(q, math.inverse(target)));
            leastProgress = math.min(leastProgress, math.dot(error, startError) / math.lengthsq(startError));
          }
          string label = $"inertia {inertia}, axis {axis}";
          Assert.Greater(leastProgress, -0.02f, label + ": overshot");
          Assert.Less(math.length(MotionMath.ToRotationVector(math.mul(q, math.inverse(target)))), 1e-3f, label);
        }
      }
    }

    [Test]
    public void ALockedAxisTakesNoPartInTheLimit()
    {
      // the error is about the locked x axis only: nothing to limit, and no NaNs
      var pd = PdRotation3D.WithTarget(new StablePdSettings(3f, 1f), quaternion.RotateX(2f), float3.zero);
      pd.MaxTorque = 0.1f;
      var uncapped = pd;
      uncapped.MaxTorque = 0f;
      float3 inertia = new float3(0f, 1f, 1f);
      float3 a = PdControl3D.AngularAcceleration(ref pd, quaternion.identity, float3.zero, Dt, 1, quaternion.identity, inertia);
      Assert.IsFalse(math.any(math.isnan(a)));
      Assert.AreEqual(PdControl3D.AngularAcceleration(ref uncapped, quaternion.identity, float3.zero, Dt, 1), a);
    }
  }
}
