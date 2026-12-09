using NUnit.Framework;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests
{
  /// <summary>
  /// MaxForce and MaxTorque on the 2D controllers, run with Box2D's sub-stepped integrator.
  /// </summary>
  public class PdControlLimits2DTests
  {
    private const float Dt = 1f / 60f;
    private const int SubSteps = 4;
    private static readonly float2 Gravity = new float2(0f, -9.81f);

    private struct StepResult
    {
      public float Overshoot;      // past the target, as a fraction of the step
      public float MaxForce;
      public float FinalError;
    }

    private static StepResult PositionStep(StablePdSettings settings, float maxForce, float mass, float2 step, float seconds, bool plainClamp = false)
    {
      var pd = PdPosition2D.WithTarget(settings, step, float2.zero);
      pd.MaxForce = plainClamp ? 0f : maxForce;
      float2 p = float2.zero, v = float2.zero;
      float2 direction = math.normalize(step);
      var result = new StepResult();
      for (int k = 0; k < (int)(seconds / Dt); k++) {
        float2 a = PdControl2D.Acceleration(ref pd, p, v, float2.zero, Dt, SubSteps, mass);
        if (plainClamp) { a = PdLimits.ClampMagnitude(a, maxForce / mass); }
        result.MaxForce = math.max(result.MaxForce, mass * math.length(a));
        SubSteppedIntegrator.Step(ref p, ref v, a, Dt, SubSteps);
        result.Overshoot = math.max(result.Overshoot, (math.dot(p, direction) - math.length(step)) / math.length(step));
      }
      result.FinalError = math.length(p - step);
      return result;
    }

    [Test]
    public void NoCapGivesTheUncappedOutputExactly()
    {
      var capped = PdPosition2D.WithTarget(new StablePdSettings(2f, 1f), new float2(10f, 3f), float2.zero);
      var uncapped = capped;
      capped.CompensateGravity = uncapped.CompensateGravity = true;

      var p = new float2(-1f, 2f);
      var v = new float2(3f, -4f);
      float2 expected = PdControl2D.Acceleration(ref uncapped, p, v, Gravity, Dt, SubSteps);
      Assert.AreEqual(expected, PdControl2D.Acceleration(ref capped, p, v, Gravity, Dt, SubSteps, 2f), "MaxForce 0");
      capped.MaxForce = 5f;
      Assert.AreEqual(expected, PdControl2D.Acceleration(ref capped, p, v, Gravity, Dt, SubSteps, 0f), "mass 0");
    }

    [Test]
    public void BelowTheCapTheOutputIsExact()
    {
      var capped = PdPosition2D.WithTarget(new StablePdSettings(2f, 1f), new float2(0.05f, 0f), float2.zero);
      var uncapped = capped;
      capped.MaxForce = 100f;
      Assert.AreEqual(
        PdControl2D.Acceleration(ref uncapped, float2.zero, float2.zero, float2.zero, Dt, SubSteps),
        PdControl2D.Acceleration(ref capped, float2.zero, float2.zero, float2.zero, Dt, SubSteps, 1f));
    }

    [Test]
    public void ACappedStepNeverExceedsTheCapAndDoesNotOvershoot()
    {
      foreach (float frequency in new[] { 1f, 2f, 4f, 6f }) {
        foreach (float maxAcceleration in new[] { 2f, 10f, 50f }) {
          var result = PositionStep(new StablePdSettings(frequency, 1f), maxAcceleration * 3f, 3f, new float2(10f, 0f), 15f);
          string label = $"{frequency} Hz, cap {maxAcceleration} m/s^2";
          Assert.LessOrEqual(result.MaxForce, maxAcceleration * 3f * 1.0001f, label);
          Assert.Less(result.Overshoot, 0.02f, label);
          Assert.Less(result.FinalError, 1e-3f, label);
        }
      }
    }

    [Test]
    public void APlainClampWouldOvershoot()
    {
      // why the approach is limited: the same steps, only clamped, brake too late
      foreach (float frequency in new[] { 2f, 4f, 6f }) {
        foreach (float maxAcceleration in new[] { 2f, 10f }) {
          var result = PositionStep(new StablePdSettings(frequency, 1f), maxAcceleration, 1f, new float2(10f, 0f), 30f, plainClamp: true);
          // measured: 60.4% (2 Hz, cap 10) to 92.7% (6 Hz, cap 2)
          Assert.Greater(result.Overshoot, 0.59f, $"{frequency} Hz, cap {maxAcceleration} m/s^2");
          Assert.Less(result.Overshoot, 0.94f, $"{frequency} Hz, cap {maxAcceleration} m/s^2");
        }
      }
    }

    [Test]
    public void AnUnderdampedCapNeverOvershootsMoreThanUncapped()
    {
      foreach (float damping in new[] { 0.3f, 0.5f, 0.7f }) {
        foreach (float frequency in new[] { 1f, 2f, 4f, 6f }) {
          var settings = new StablePdSettings(frequency, damping);
          var uncapped = PositionStep(settings, 0f, 1f, new float2(10f, 0f), 30f);
          foreach (float maxAcceleration in new[] { 2f, 10f, 50f }) {
            var capped = PositionStep(settings, maxAcceleration, 1f, new float2(10f, 0f), 30f);
            Assert.LessOrEqual(capped.Overshoot, uncapped.Overshoot, $"damping {damping}, {frequency} Hz, cap {maxAcceleration} m/s^2");
          }
        }
      }
    }

    [Test]
    public void TheCappedForceKeepsTheErrorsDirection()
    {
      var pd = PdPosition2D.WithTarget(new StablePdSettings(3f, 1f), new float2(30f, 40f), float2.zero);
      pd.MaxForce = 5f;
      float2 a = PdControl2D.Acceleration(ref pd, float2.zero, float2.zero, float2.zero, Dt, SubSteps, 1f);
      Assert.AreEqual(5f, math.length(a), 1e-4f);
      Assert.AreEqual(0.6f, a.x / 5f, 1e-4f);
      Assert.AreEqual(0.8f, a.y / 5f, 1e-4f);
    }

    private static float2 Hover(float maxForce, out float2 velocity)
    {
      var pd = PdPosition2D.WithTarget(new StablePdSettings(2f, 1f), float2.zero, float2.zero);
      pd.CompensateGravity = true;
      pd.MaxForce = maxForce;
      float2 p = float2.zero;
      velocity = float2.zero;
      for (int k = 0; k < 120; k++) {
        float2 a = PdControl2D.Acceleration(ref pd, p, velocity, Gravity, Dt, SubSteps, 1f);
        SubSteppedIntegrator.Step(ref p, ref velocity, a + Gravity, Dt, SubSteps);
      }
      return p;
    }

    [Test]
    public void AnEngineThatCantCarryTheWeightSinksAtTheShortfall()
    {
      // 8 N against 9.81 N of weight: it pushes up with all it has and sinks at 1.81 m/s^2
      float2 p = Hover(8f, out float2 v);
      Assert.AreEqual(-1.81f * 2f, v.y, 0.01f);
      Assert.AreEqual(-0.5f * 1.81f * 4f, p.y, 0.05f);
      Assert.AreEqual(0f, p.x, 1e-6f);
    }

    [Test]
    public void AnEngineThatCanCarryTheWeightHolds()
    {
      float2 p = Hover(12f, out _);
      Assert.Less(math.length(p), 1e-4f);
    }

    [Test]
    public void ACappedSidewaysMoveKeepsItsGravityCompensation()
    {
      // the cap goes to the feedback, never the feedforward: moving sideways, a hovering body
      // keeps all of its lift and holds its altitude
      var pd = PdPosition2D.WithTarget(new StablePdSettings(3f, 1f), new float2(5f, 0f), float2.zero, compensateGravity: true);
      pd.MaxForce = 14f;
      float2 p = float2.zero, v = float2.zero;
      float lowest = 0f, furthest = 0f;
      for (int k = 0; k < 600; k++) {
        float2 a = PdControl2D.Acceleration(ref pd, p, v, Gravity, Dt, SubSteps, 1f);
        Assert.LessOrEqual(math.length(a), 14.001f);
        SubSteppedIntegrator.Step(ref p, ref v, a + Gravity, Dt, SubSteps);
        lowest = math.min(lowest, p.y);
        furthest = math.max(furthest, p.x);
      }
      Assert.Greater(lowest, -1e-3f, "no sinking during the move");
      Assert.Less(furthest, 5f * 1.02f, "no overshoot");
      Assert.Less(math.length(p - new float2(5f, 0f)), 1e-3f);
    }

    [Test]
    public void ACappedControllerTracksAMovingTarget()
    {
      float2 targetVelocity = new float2(3f, 0f);
      var pd = PdPosition2D.WithTarget(new StablePdSettings(2f, 1f), float2.zero, targetVelocity);
      pd.MaxForce = 10f;
      float2 p = new float2(0f, -5f), v = float2.zero;
      float maxAcceleration = 0f;
      for (int k = 0; k < 600; k++) {
        pd.TargetPosition = targetVelocity * (k * Dt);
        float2 a = PdControl2D.Acceleration(ref pd, p, v, float2.zero, Dt, SubSteps, 1f);
        maxAcceleration = math.max(maxAcceleration, math.length(a));
        SubSteppedIntegrator.Step(ref p, ref v, a, Dt, SubSteps);
      }
      Assert.LessOrEqual(maxAcceleration, 10.001f);
      Assert.Less(math.length(p - targetVelocity * (600 * Dt)), 1e-3f);
    }

    [Test]
    public void ACappedTurnNeverExceedsTheTorqueAndDoesNotOvershoot()
    {
      const float inertia = 2f, maxTorque = 1f, step = 3f;
      var pd = PdRotation2D.WithTarget(new StablePdSettings(3f, 1f), step, 0f);
      pd.MaxTorque = maxTorque;
      float angle = 0f, w = 0f, peakTorque = 0f, peakAngle = 0f;
      for (int k = 0; k < 900; k++) {
        float a = PdControl2D.AngularAcceleration(ref pd, angle, w, Dt, SubSteps, inertia);
        peakTorque = math.max(peakTorque, math.abs(a * inertia));
        SubSteppedIntegrator.Step(ref angle, ref w, a, Dt, SubSteps);
        peakAngle = math.max(peakAngle, angle);
      }
      Assert.LessOrEqual(peakTorque, maxTorque * 1.0001f);
      Assert.Less((peakAngle - step) / step, 0.02f);
      Assert.AreEqual(step, angle, 1e-3f);
    }

    [Test]
    public void TheTurnTakesTheShortWayAcrossTheWrap()
    {
      // 179 degrees to -179 degrees: a 2 degree turn, positive
      var pd = PdRotation2D.WithTarget(new StablePdSettings(3f, 1f), math.radians(-179f), 0f);
      pd.MaxTorque = 0.01f;
      float a = PdControl2D.AngularAcceleration(ref pd, math.radians(179f), 0f, Dt, SubSteps, 1f);
      Assert.Greater(a, 0f);
      Assert.LessOrEqual(a, 0.01f);
    }
  }
}
