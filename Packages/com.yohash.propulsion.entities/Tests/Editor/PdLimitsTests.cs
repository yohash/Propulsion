using NUnit.Framework;
using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests
{
  public class PdLimitsTests
  {
    [Test]
    public void ApproachSpeedLimitIsTheStoppingSpeedWithTheMargin()
    {
      // v^2 = 2 a d, planned with 80% of a
      Assert.AreEqual(math.sqrt(2f * 0.8f * 5f * 10f), PdLimits.ApproachSpeedLimit(10f, 5f), 1e-5f);
      Assert.AreEqual(0f, PdLimits.ApproachSpeedLimit(10f, -3f), "no braking left: approach at no speed");
      Assert.AreEqual(0f, PdLimits.ApproachSpeedLimit(0f, 5f));
    }

    [Test]
    public void ClampMagnitudeKeepsTheDirection()
    {
      Assert.AreEqual(new float2(3f, 4f), PdLimits.ClampMagnitude(new float2(3f, 4f), 5f), "at the cap: unchanged");
      float2 clamped = PdLimits.ClampMagnitude(new float2(6f, 8f), 5f);
      Assert.AreEqual(3f, clamped.x, 1e-5f);
      Assert.AreEqual(4f, clamped.y, 1e-5f);
      float3 clamped3 = PdLimits.ClampMagnitude(new float3(0f, 0f, -10f), 2f);
      Assert.AreEqual(new float3(0f, 0f, -2f), clamped3);
    }

    [Test]
    public void ClampScalesBackTheFeedbackAndKeepsTheFeedforward()
    {
      // 9.81 up of feedforward, 20 sideways of feedback, a cap of 14: the lift is kept
      var feedforward = new float2(0f, 9.81f);
      float2 clamped = PdLimits.Clamp(feedforward + new float2(20f, 0f), feedforward, 14f);
      Assert.AreEqual(9.81f, clamped.y, 1e-4f);
      Assert.AreEqual(14f, math.length(clamped), 1e-4f);

      Assert.AreEqual(new float2(3f, 9.81f), PdLimits.Clamp(new float2(3f, 9.81f), feedforward, 14f), "within the cap: unchanged");
    }

    [Test]
    public void AFeedforwardBeyondTheCapIsScaledDownAlone()
    {
      var feedforward = new float3(0f, 9.81f, 0f);
      float3 clamped = PdLimits.Clamp(feedforward + new float3(5f, 0f, 0f), feedforward, 8f);
      Assert.AreEqual(new float3(0f, 8f, 0f), clamped);
      Assert.AreEqual(-8f, PdLimits.Clamp(3f, -9f, 8f), "1D: the feedforward's sign, not the output's");
      Assert.AreEqual(8f, PdLimits.Clamp(20f, 2f, 8f));
    }

    [Test]
    public void FeedbackScaleIsTheLargestThatFits()
    {
      var feedforward = new float3(0f, 3f, 0f);
      var feedback = new float3(8f, 0f, 0f);
      float s = PdLimits.FeedbackScale(feedforward, feedback, 5f);
      Assert.AreEqual(0.5f, s, 1e-5f, "|(4, 3)| = 5");
      Assert.AreEqual(1f, PdLimits.FeedbackScale(feedforward, feedback, 20f));
      Assert.AreEqual(0f, PdLimits.FeedbackScale(feedforward, feedback, 3f));
    }

    [Test]
    public void LimitApproachLeavesTheOutputAloneWithinTheLimit()
    {
      var gains = StablePd.Gains(new StablePdSettings(2f, 1f), 1f / 60f, 1);
      var unlimited = new float2(1.234f, -5.678f);
      // a small error: the commanded approach speed is well within what can be stopped
      Assert.AreEqual(unlimited, PdLimits.LimitApproach(unlimited, gains, new float2(0.01f, 0f), float2.zero, float2.zero, 100f));
    }

    [Test]
    public void LimitApproachSlowsTheCommandedSpeedToTheLimit()
    {
      var gains = StablePd.Gains(new StablePdSettings(2f, 1f), 1f / 60f, 1);
      float error = 10f, brake = 5f;
      float limited = PdLimits.LimitApproach(-999f, gains, error, 0f, 0f, brake);
      // at rest, the feedback asks for the limited speed towards the target
      Assert.AreEqual(-gains.Damper * PdLimits.ApproachSpeedLimit(error, brake), limited, 1e-3f);

      // already approaching at the limit: no more acceleration
      float atLimit = PdLimits.LimitApproach(-999f, gains, error, -PdLimits.ApproachSpeedLimit(error, brake), 0f, brake);
      Assert.AreEqual(0f, atLimit, 1e-3f);
    }

    [Test]
    public void WithoutDampingTheApproachIsNotLimited()
    {
      var gains = StablePd.Gains(new StablePdSettings(2f, 0f), 1f / 60f, 1);
      Assert.AreEqual(-7f, PdLimits.LimitApproach(-7f, gains, 10f, 0f, 0f, 1f));
    }
  }
}
