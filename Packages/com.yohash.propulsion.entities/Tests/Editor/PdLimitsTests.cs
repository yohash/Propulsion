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
