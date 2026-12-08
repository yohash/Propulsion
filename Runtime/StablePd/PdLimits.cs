using Unity.Mathematics;

namespace Yohash.Propulsion.Core
{
  /// <summary>
  /// Limits a <see cref="StablePd"/> controller's output to what its actuator can deliver (a
  /// maximum force or torque, as an acceleration), without the overshoot a plain clamp causes.
  /// Propulsion Entities' <c>MaxForce</c> and <c>MaxTorque</c> are built on it.
  ///
  /// THE PROBLEM WITH A PLAIN CLAMP
  ///
  /// A stiff controller asks for hard braking just before the target. Clamped, it can't brake
  /// that hard, so it overshoots: by 50 to 90% on a 10 m step, critically damped, at 2 to 6 Hz
  /// with caps of 2 and 10 m/s^2.
  ///
  /// WHAT THIS DOES INSTEAD
  ///
  /// The PD law is rewritten as a velocity command, a = ff + D (v_cmd - de) with
  /// v_cmd = -(K / D) e, which is exactly -K e - D de + ff. The commanded approach speed is then
  /// limited to what the capped acceleration can still stop in the remaining distance,
  /// |v_cmd| &lt;= sqrt(2 x <see cref="BrakingMargin"/> x a_brake x |e|), where a_brake is the cap
  /// minus what the feedforward already uses. Finally the output is limited to the cap by
  /// scaling back the feedback, keeping the feedforward (e.g. gravity compensation) in full, as
  /// the braking plan assumes. Only a feedforward larger than the cap is itself scaled down.
  ///
  /// Wherever neither limit is reached (small errors, near the target) the controller's own
  /// output is returned unchanged, so the tuned frequency and damping are exact there. On a
  /// 10 m step at 1 to 6 Hz with caps of 2 to 50 m/s^2, a critically damped controller
  /// overshoots by under 2%, and an underdamped one (damping 0.3 to 0.7) never by more than it
  /// would uncapped. A body whose cap can't carry its weight sinks at exactly the shortfall.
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

    /// <summary>
    /// The largest s in [0, 1] for which |<paramref name="feedforward"/> + s x <paramref name="feedback"/>|
    /// is at most <paramref name="max"/>: how much of the feedback fits beside the feedforward.
    /// 0 when the feedforward alone reaches <paramref name="max"/>.
    /// </summary>
    public static float FeedbackScale(float3 feedforward, float3 feedback, float max)
    {
      float maxSq = max * max;
      float c = math.lengthsq(feedforward) - maxSq;
      if (!(c < 0f)) { return 0f; }
      if (math.lengthsq(feedforward + feedback) <= maxSq) { return 1f; }
      // |ff + s fb|^2 = max^2: a s^2 + 2 b s + c = 0, with c < 0, so one positive root
      float a = math.lengthsq(feedback);
      float b = math.dot(feedforward, feedback);
      return math.saturate((math.sqrt(b * b - a * c) - b) / a);
    }

    /// <summary>
    /// Limits a controller's <paramref name="output"/> (feedforward plus feedback) to a length of
    /// <paramref name="max"/>. The feedback is scaled back first, so the feedforward (e.g.
    /// gravity compensation) is kept in full while it fits. A feedforward longer than
    /// <paramref name="max"/> is scaled down to it, with no feedback.
    /// </summary>
    public static float2 Clamp(float2 output, float2 feedforward, float max)
    {
      float s = FeedbackScale(new float3(feedforward, 0f), new float3(output - feedforward, 0f), max);
      return s > 0f ? feedforward + s * (output - feedforward) : ClampMagnitude(feedforward, max);
    }

    /// <inheritdoc cref="Clamp(float2, float2, float)"/>
    public static float3 Clamp(float3 output, float3 feedforward, float max)
    {
      float s = FeedbackScale(feedforward, output - feedforward, max);
      return s > 0f ? feedforward + s * (output - feedforward) : ClampMagnitude(feedforward, max);
    }

    /// <inheritdoc cref="Clamp(float2, float2, float)"/>
    public static float Clamp(float output, float feedforward, float max)
    {
      return math.abs(feedforward) < max
        ? math.clamp(output, -max, max)
        : math.sign(feedforward) * max;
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
    /// speed command. Does not clamp: see <see cref="Clamp(float2, float2, float)"/>.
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
