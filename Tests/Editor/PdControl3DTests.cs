using NUnit.Framework;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests
{
  /// <summary>
  /// The engine-neutral 3D control functions, driven the way Unity Physics applies an impulse:
  /// one velocity change before the step (subSteps = 1).
  /// </summary>
  public class PdControl3DTests
  {
    private const float Dt = 1f / 60f;
    private static readonly float3 Gravity = new float3(0f, -9.81f, 0f);

    // e[k+2] = S e[k+1] - P e[k] for the exact poles of the requested frequency and damping
    private static void AssertPolesAreExact(float[] error, float frequency, float damping)
    {
      double omega = 2.0 * math.PI_DBL * frequency;
      double decay = math.exp(-damping * omega * Dt);
      double sum = 2.0 * decay * math.cos(omega * math.sqrt(1.0 - damping * damping) * Dt);
      double product = decay * decay;
      for (int k = 0; k + 2 < error.Length; k++) {
        double residual = error[k + 2] - sum * error[k + 1] + product * error[k];
        Assert.Less(math.abs(residual), 2e-5 * math.max(1.0, math.abs(error[k])), $"step {k}");
      }
    }

    [Test]
    public void AccelerationIsTheCoreLawWithTheComponentsFields()
    {
      var pd = PdPosition3D.WithTarget(new StablePdSettings(2f, 0.7f), new float3(1f, 2f, 3f), new float3(0.5f, 0f, -0.5f));
      pd.Feedforward = new float3(0.1f, 0.2f, 0.3f);
      float3 p = new float3(-1f, 3f, 0f), v = new float3(0.3f, 0.4f, 0.5f);

      float3 a = PdControl3D.Acceleration(ref pd, p, v, Gravity, Dt, 1);
      var gains = StablePd.Gains(pd.Settings, Dt, 1);
      float3 expected = StablePd.Acceleration(gains, p, v, pd.TargetPosition, pd.TargetVelocity, pd.Feedforward - Gravity);
      Assert.Less(math.length(a - expected), 1e-4f);
      Assert.AreEqual(1, pd.Cache.SolvedSubSteps);
    }

    [Test]
    public void FeedforwardSubtractsGravityOnlyWhenCompensating()
    {
      var pd = PdPosition3D.WithTarget(new StablePdSettings(2f, 1f), float3.zero, compensateGravity: false);
      pd.Feedforward = new float3(1f, 1f, 1f);
      Assert.AreEqual(new float3(1f, 1f, 1f), PdControl3D.Feedforward(pd, Gravity));
      pd.CompensateGravity = true;
      Assert.AreEqual(new float3(1f, 1f + 9.81f, 1f), PdControl3D.Feedforward(pd, Gravity));
    }

    [Test]
    public void PositionHasExactlyTheRequestedFrequencyAndDamping()
    {
      const float frequency = 2f, damping = 0.3f;
      var direction = math.normalize(new float3(1f, 2f, -1f));
      var pd = PdPosition3D.WithTarget(new StablePdSettings(frequency, damping), direction, compensateGravity: false);
      float3 p = float3.zero, v = float3.zero;
      var error = new float[120];
      for (int k = 0; k < error.Length; k++) {
        error[k] = math.dot(p - pd.TargetPosition, direction);
        SingleStepIntegrator3D.Step(ref p, ref v, PdControl3D.Acceleration(ref pd, p, v, float3.zero, Dt, 1), Dt);
      }
      AssertPolesAreExact(error, frequency, damping);
    }

    [Test]
    public void HoldsItsTargetUnderGravityWhenCompensating()
    {
      var target = new float3(0f, 3f, 0f);
      var pd = PdPosition3D.WithTarget(new StablePdSettings(2f, 1f), target);
      float3 p = target, v = float3.zero;
      for (int k = 0; k < 600; k++) {
        SingleStepIntegrator3D.Step(ref p, ref v, PdControl3D.Acceleration(ref pd, p, v, Gravity, Dt, 1) + Gravity, Dt);
      }
      Assert.Less(math.length(p - target), 1e-4f);
    }

    [Test]
    public void RotationHasExactlyTheRequestedFrequencyAndDamping()
    {
      const float frequency = 2f, damping = 0.3f;
      var axis = math.normalize(new float3(0.3f, 1f, -0.2f));
      var pd = PdRotation3D.WithTarget(new StablePdSettings(frequency, damping), quaternion.AxisAngle(axis, 1f));
      quaternion q = quaternion.identity;
      float3 w = float3.zero;
      var error = new float[120];
      for (int k = 0; k < error.Length; k++) {
        // a single-axis turn: the error is the angle about that axis
        error[k] = math.dot(MotionMath.ToRotationVector(math.mul(q, math.inverse(pd.TargetRotation))), axis);
        SingleStepIntegrator3D.Step(ref q, ref w, PdControl3D.AngularAcceleration(ref pd, q, w, Dt, 1), Dt);
      }
      AssertPolesAreExact(error, frequency, damping);
    }

    [Test]
    public void RotationTurnsTheShortestWay()
    {
      // from +170 to -170 degrees about Y: the short way is +20 degrees, through 180
      var up = new float3(0f, 1f, 0f);
      var pd = PdRotation3D.WithTarget(new StablePdSettings(2f, 1f), quaternion.AxisAngle(up, math.radians(-170f)));
      quaternion q = quaternion.AxisAngle(up, math.radians(170f));
      float3 w = float3.zero;
      for (int k = 0; k < 300; k++) {
        SingleStepIntegrator3D.Step(ref q, ref w, PdControl3D.AngularAcceleration(ref pd, q, w, Dt, 1), Dt);
        float angle = math.abs(MotionMath.WrapAngle(2f * math.atan2(q.value.y, q.value.w)));
        Assert.Greater(angle, math.radians(165f), $"step {k}: went the long way");
      }
      Assert.Less(math.length(MotionMath.ToRotationVector(math.mul(q, math.inverse(pd.TargetRotation)))), 1e-3f);
    }

    [Test]
    public void ADefaultQuaternionTargetIsTreatedAsIdentityNotNaN()
    {
      var pd = new PdRotation3D { Settings = new StablePdSettings(2f, 1f), TargetInitialized = true };
      var alpha = PdControl3D.AngularAcceleration(ref pd, quaternion.AxisAngle(new float3(1f, 0f, 0f), 0.5f), float3.zero, Dt, 1);
      Assert.IsFalse(math.any(math.isnan(alpha)));
      Assert.Less(alpha.x, 0f, "turns back towards identity");
    }
  }
}
