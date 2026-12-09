using NUnit.Framework;
using Unity.Mathematics;

namespace Yohash.Propulsion.Core.Tests
{
  /// <summary>
  /// The figures the README gives for <see cref="PdLimits"/>, measured on a capped 10 m step:
  /// <see cref="StablePd"/>, then <see cref="PdLimits.LimitApproach(float2, in StablePdGains, float2, float2, float2, float)"/>
  /// and <see cref="PdLimits.Clamp(float2, float2, float)"/>, as the README's example calls them, under semi-implicit
  /// Euler with 4 sub-steps (Box2D's default). Propulsion Entities' PdControlLimits tests measure the
  /// same through its controllers.
  /// </summary>
  public class PdLimitsResponseTests
  {
    private const float Dt = 1f / 60f;
    private const int SubSteps = 4;
    private static readonly float2 Step = new float2(10f, 0f);

    private struct StepResult
    {
      public float Overshoot;        // past the target, as a fraction of the step
      public float PeakAcceleration;
      public float FinalError;
    }

    private enum Limit { None, Capped, PlainClamp }

    private static StepResult RunStep(StablePdSettings settings, Limit limit, float maxAcceleration, float seconds)
    {
      var gains = StablePd.Gains(settings, Dt, SubSteps);
      float2 p = float2.zero, v = float2.zero;
      var result = new StepResult();
      for (int k = 0; k < (int)(seconds / Dt); k++) {
        float2 a = StablePd.Acceleration(gains, p, v, Step, float2.zero, float2.zero);
        if (limit == Limit.Capped) {
          a = PdLimits.LimitApproach(a, gains, p - Step, v, float2.zero, maxAcceleration);
          a = PdLimits.Clamp(a, float2.zero, maxAcceleration);
        } else if (limit == Limit.PlainClamp) {
          a = PdLimits.ClampMagnitude(a, maxAcceleration);
        }
        result.PeakAcceleration = math.max(result.PeakAcceleration, math.length(a));
        float h = Dt / SubSteps;
        for (int i = 0; i < SubSteps; i++) {
          v += a * h;
          p += v * h;
        }
        result.Overshoot = math.max(result.Overshoot, (p.x - Step.x) / Step.x);
      }
      result.FinalError = math.length(p - Step);
      return result;
    }

    [Test]
    public void ACappedStepNeverExceedsTheCapAndOvershootsUnderTwoPercent()
    {
      foreach (float frequency in new[] { 1f, 2f, 4f, 6f }) {
        foreach (float maxAcceleration in new[] { 2f, 10f, 50f }) {
          var result = RunStep(new StablePdSettings(frequency, 1f), Limit.Capped, maxAcceleration, 15f);
          string label = $"{frequency} Hz, cap {maxAcceleration} m/s^2";
          Assert.LessOrEqual(result.PeakAcceleration, maxAcceleration * 1.0001f, label);
          Assert.Less(result.Overshoot, 0.02f, label);
          Assert.Less(result.FinalError, 1e-3f, label);
        }
      }
    }

    [Test]
    public void APlainClampOvershootsBy60To93Percent()
    {
      // why the approach is limited: the same steps, only clamped, brake too late
      foreach (float frequency in new[] { 2f, 4f, 6f }) {
        foreach (float maxAcceleration in new[] { 2f, 10f }) {
          var result = RunStep(new StablePdSettings(frequency, 1f), Limit.PlainClamp, maxAcceleration, 30f);
          string label = $"{frequency} Hz, cap {maxAcceleration} m/s^2";
          // measured: 60.4% (2 Hz, cap 10) to 92.7% (6 Hz, cap 2)
          Assert.Greater(result.Overshoot, 0.59f, label);
          Assert.Less(result.Overshoot, 0.94f, label);
        }
      }
    }

    [Test]
    public void AnUnderdampedCapNeverOvershootsMoreThanUncapped()
    {
      foreach (float damping in new[] { 0.3f, 0.5f, 0.7f }) {
        foreach (float frequency in new[] { 1f, 2f, 4f, 6f }) {
          var settings = new StablePdSettings(frequency, damping);
          var uncapped = RunStep(settings, Limit.None, 0f, 30f);
          foreach (float maxAcceleration in new[] { 2f, 10f, 50f }) {
            var capped = RunStep(settings, Limit.Capped, maxAcceleration, 30f);
            Assert.LessOrEqual(capped.Overshoot, uncapped.Overshoot, $"damping {damping}, {frequency} Hz, cap {maxAcceleration} m/s^2");
          }
        }
      }
    }
  }
}
