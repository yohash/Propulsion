using Unity.Mathematics;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities
{
  /// <summary>
  /// The maths behind <c>MaxForce</c> and <c>MaxTorque</c>: limits a controller's output to what
  /// its actuator can deliver, without the overshoot a plain clamp causes.
  ///
  /// THE PROBLEM WITH A PLAIN CLAMP
  ///
  /// A stiff controller asks for hard braking just before the target. Clamped, it can't brake
  /// that hard, so it overshoots: 20 to 90% on a 10 m step, critically damped, depending on the
  /// cap and the frequency, and it can take tens of seconds to settle.
  ///
  /// WHAT THIS DOES INSTEAD
  ///
  /// The PD law is rewritten as a velocity command, a = ff + D (v_cmd - de) with
  /// v_cmd = -(K / D) e, which is exactly -K e - D de + ff. The commanded approach speed is then
  /// limited to what the capped acceleration can still stop in the remaining distance,
  /// |v_cmd| &lt;= sqrt(2 x <see cref="BrakingMargin"/> x a_brake x |e|), where a_brake is the cap
  /// minus what the feedforward already uses. Finally the whole output, feedforward included, is
  /// scaled down to the cap, keeping its direction.
  ///
  /// Wherever neither limit is reached (small errors, near the target) the controller's own
  /// output is returned unchanged, so the tuned frequency and damping are exact there. Over a
  /// sweep of frequencies, damping ratios and caps, a capped step never overshoots more than the
  /// same controller uncapped (at most 1.5% critically damped), and a body whose cap can't carry
  /// its weight sinks at exactly the shortfall.
  ///
  /// Burst-compatible, no exceptions.
  /// </summary>
  public static class PdLimits
  {
    /// <summary>
    /// The fraction of the available deceleration the approach speed is planned with, leaving a
    /// margin for the discrete step and for other forces.
    /// </summary>
    public const float BrakingMargin = 0.8f;

    private const float MinimumDamper = 1e-6f;

    /// <summary>
    /// The highest approach speed (towards the target) from which <paramref name="brakingAcceleration"/>
    /// can still stop in <paramref name="distance"/>, with the braking margin.
    /// </summary>
    public static float ApproachSpeedLimit(float distance, float brakingAcceleration)
    {
      return math.sqrt(2f * BrakingMargin * math.max(0f, brakingAcceleration) * math.max(0f, distance));
    }

    /// <summary>Scales <paramref name="value"/> down so its length is at most <paramref name="max"/>, keeping its direction.</summary>
    public static float2 ClampMagnitude(float2 value, float max)
    {
      float lengthSq = math.lengthsq(value);
      return lengthSq > max * max ? value * (max / math.sqrt(lengthSq)) : value;
    }

    /// <summary>Scales <paramref name="value"/> down so its length is at most <paramref name="max"/>, keeping its direction.</summary>
    public static float3 ClampMagnitude(float3 value, float max)
    {
      float lengthSq = math.lengthsq(value);
      return lengthSq > max * max ? value * (max / math.sqrt(lengthSq)) : value;
    }

    /// <summary>
    /// Applies the approach-speed limit to a controller's output. <paramref name="unlimited"/> is
    /// the controller's own acceleration (feedforward included), returned unchanged when the
    /// approach speed is within the limit. Otherwise the feedback is recomputed with the limited
    /// speed command. Does not clamp: see <see cref="ClampMagnitude(float2, float)"/>.
    /// </summary>
    public static float2 LimitApproach(float2 unlimited, in StablePdGains gains, float2 error, float2 errorRate, float2 feedforward, float brakingAcceleration)
    {
      if (!(gains.Damper > MinimumDamper)) { return unlimited; }
      float2 command = -(gains.Stiffness / gains.Damper) * error;
      float limit = ApproachSpeedLimit(math.length(error), brakingAcceleration);
      float speed = math.length(command);
      if (speed <= limit) { return unlimited; }
      return feedforward + gains.Damper * (command * (limit / speed) - errorRate);
    }

    /// <inheritdoc cref="LimitApproach(float2, in StablePdGains, float2, float2, float2, float)"/>
    public static float3 LimitApproach(float3 unlimited, in StablePdGains gains, float3 error, float3 errorRate, float3 feedforward, float brakingAcceleration)
    {
      if (!(gains.Damper > MinimumDamper)) { return unlimited; }
      float3 command = -(gains.Stiffness / gains.Damper) * error;
      float limit = ApproachSpeedLimit(math.length(error), brakingAcceleration);
      float speed = math.length(command);
      if (speed <= limit) { return unlimited; }
      return feedforward + gains.Damper * (command * (limit / speed) - errorRate);
    }

    /// <inheritdoc cref="LimitApproach(float2, in StablePdGains, float2, float2, float2, float)"/>
    public static float LimitApproach(float unlimited, in StablePdGains gains, float error, float errorRate, float feedforward, float brakingAcceleration)
    {
      if (!(gains.Damper > MinimumDamper)) { return unlimited; }
      float command = -(gains.Stiffness / gains.Damper) * error;
      float limit = ApproachSpeedLimit(math.abs(error), brakingAcceleration);
      if (math.abs(command) <= limit) { return unlimited; }
      return feedforward + gains.Damper * (math.sign(command) * limit - errorRate);
    }
  }
}
