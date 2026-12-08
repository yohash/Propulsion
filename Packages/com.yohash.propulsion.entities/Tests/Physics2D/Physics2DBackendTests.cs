using ECSPhysics2D;
using NUnit.Framework;
using Unity.Entities;
using Unity.Mathematics;
using Yohash.Propulsion.Core;
using Yohash.Propulsion.Entities.Physics2D;

namespace Yohash.Propulsion.Entities.Tests.Physics2D
{
  /// <summary>
  /// The ECSPhysics2D backend in a real Entities world, against the real Box2D v3 engine
  /// (UnityEngine.LowLevelPhysics2D), with its default 4 sub-steps.
  /// </summary>
  public class Physics2DBackendTests
  {
    private Physics2DTestWorld test;

    [SetUp]
    public void SetUp() => test = new Physics2DTestWorld();

    [TearDown]
    public void TearDown() => test.Dispose();

    // a controller with an explicit target (WithTarget), used as given from the first step
    private PdPosition2D AddPosition(Entity entity, float frequency, float damping, float2 target, bool compensateGravity)
    {
      var controller = PdPosition2D.WithTarget(new StablePdSettings(frequency, damping), target, float2.zero, compensateGravity);
      test.EntityManager.AddComponentData(entity, controller);
      return controller;
    }

    private PdPosition2D Position(Entity entity) => test.EntityManager.GetComponentData<PdPosition2D>(entity);

    // ******************************************************************
    //    SET-UP AND WIRING
    // ******************************************************************

    [Test]
    public void GainsAreSolvedForTheEnginesTimestepAndSubSteps()
    {
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      AddPosition(ball, 2f, 1f, new float2(1f, 0f), compensateGravity: false);
      test.Step();

      var cache = Position(ball).Cache;
      Assert.AreEqual(test.Dt, cache.Gains.Dt, "ECSPhysics2D's FixedDeltaTime");
      Assert.AreEqual(4, cache.SolvedSubSteps, "the default world's sub-steps");
      Assert.Greater(test.Body(ball).mass, 0f, "shapes exist before control runs");
    }

    // ******************************************************************
    //    MEASURED IN THE ENGINE
    // ******************************************************************

    [TestCase(2f, 0.3f)]
    [TestCase(6f, 0.2f)]
    [TestCase(10f, 0.1f)]
    public void PositionHasTheRequestedFrequencyAndDampingInTheEngine(float frequency, float damping)
    {
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      AddPosition(ball, frequency, damping, new float2(1f, 0f), compensateGravity: false);
      test.Step();   // creates the body; the error is recorded from here

      var error = new float[90];
      for (int k = 0; k < error.Length; k++) {
        error[k] = test.CenterOfMass(ball).x - 1f;
        test.Step();
      }

      var measured = MeasuredResponse.Fit(error, test.Dt);
      TestContext.WriteLine($"requested {frequency} Hz, damping {damping}: measured {measured}");
      Assert.AreEqual(frequency, measured.Frequency, 0.005 * frequency);
      Assert.AreEqual(damping, measured.Damping, 0.01);
    }

    [Test]
    public void RotationHasTheRequestedFrequencyAndDampingInTheEngine()
    {
      const float frequency = 2f, damping = 0.3f;
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      test.EntityManager.AddComponentData(ball, PdRotation2D.WithTarget(new StablePdSettings(frequency, damping), 1f));
      test.Step();

      var error = new float[90];
      for (int k = 0; k < error.Length; k++) {
        error[k] = test.Angle(ball) - 1f;
        test.Step();
      }

      // unconverted degrees per second would make the damping ~57x too strong
      var measured = MeasuredResponse.Fit(error, test.Dt);
      TestContext.WriteLine($"requested {frequency} Hz, damping {damping}: measured {measured}");
      Assert.AreEqual(frequency, measured.Frequency, 0.01 * frequency);
      Assert.AreEqual(damping, measured.Damping, 0.01);
    }

    [Test]
    public void RotationTurnsTheShortWayAcrossTheWrap()
    {
      // start at +3 rad: the short way to -3 is +0.28 rad through PI
      var ball = test.CreateBall(float2.zero, gravityScale: 0f, angle: 3f);
      test.EntityManager.AddComponentData(ball, PdRotation2D.WithTarget(new StablePdSettings(2f, 1f), -3f));
      test.Step();

      for (int k = 0; k < 180; k++) {
        Assert.Greater(math.abs(test.Angle(ball)), 2.9f, $"step {k}: went the long way");
        test.Step();
      }
      Assert.AreEqual(0f, MotionMath.WrapAngle(test.Angle(ball) + 3f), 1e-3f);
    }

    // ******************************************************************
    //    GRAVITY
    // ******************************************************************

    [Test]
    public void HoldsItsTargetUnderGravityWhenCompensating()
    {
      var start = new float2(0f, 5f);
      var ball = test.CreateBall(start, gravityScale: 1f);
      AddPosition(ball, 2f, 1f, start, compensateGravity: true);
      for (int k = 0; k < 300; k++) { test.Step(); }

      Assert.Less(math.length(test.CenterOfMass(ball) - start), 1e-3f);
    }

    [Test]
    public void FollowsTheBodysGravityScale()
    {
      // e.g. gravity that differs per team or per body: a negative scale flips it
      var start = new float2(0f, 5f);
      var ball = test.CreateBall(start, gravityScale: -2f);
      AddPosition(ball, 2f, 1f, start, compensateGravity: true);
      for (int k = 0; k < 300; k++) { test.Step(); }

      Assert.Less(math.length(test.CenterOfMass(ball) - start), 1e-3f);
    }

    [Test]
    public void SagsByGravityOverStiffnessWithoutCompensation()
    {
      var start = new float2(0f, 5f);
      var ball = test.CreateBall(start, gravityScale: 1f);
      AddPosition(ball, 2f, 1f, start, compensateGravity: false);
      for (int k = 0; k < 300; k++) { test.Step(); }

      float gravity = -test.Physics.GetWorld(0).gravity.y;
      float sag = gravity / Position(ball).Cache.Gains.Stiffness;
      Assert.AreEqual(start.y - sag, test.CenterOfMass(ball).y, 1e-3f);
    }

    [Test]
    public void ThePositionControllerDrivesTheCentreOfMass()
    {
      // the circle sits 0.5 m right of the body's origin, so the centre of mass does too
      var target = new float2(0f, 5f);
      var ball = test.CreateBall(target, gravityScale: 1f, shapeOffset: new float2(0.5f, 0f));
      AddPosition(ball, 2f, 1f, target, compensateGravity: true);
      for (int k = 0; k < 300; k++) { test.Step(); }

      Assert.Less(math.length(test.CenterOfMass(ball) - target), 1e-3f, "the centre of mass is on target");
      Assert.Less(math.length(test.Origin(ball) - (target - new float2(0.5f, 0f))), 1e-3f,
        "so the origin, given as the target, has moved by the offset");
    }

    // ******************************************************************
    //    STARTING AT REST
    // ******************************************************************

    [Test]
    public void ABodyAtRestWithOffsetShapesDoesNotMoveOnStart()
    {
      var origin = new float2(0f, 5f);
      var ball = test.CreateBall(origin, gravityScale: 1f, shapeOffset: new float2(0.5f, 0f));
      test.EntityManager.AddComponentData(ball, PdPosition2D.AtRest(new StablePdSettings(2f, 1f)));
      test.Step();

      var centerOfMass = origin + new float2(0.5f, 0f);
      Assert.IsTrue(Position(ball).TargetInitialized);
      Assert.Less(math.length(Position(ball).TargetPosition - centerOfMass), 1e-4f, "the target is the body's centre of mass");

      for (int k = 0; k < 300; k++) { test.Step(); }
      Assert.Less(math.length(test.Origin(ball) - origin), 1e-3f, "it holds exactly where it was placed");
    }

    [Test]
    public void ABodyAtRestThatSpawnsMovingComesToRestWhereItSpawned()
    {
      var spawn = new float2(0f, 2f);
      var ball = test.CreateBall(spawn, gravityScale: 0f, velocity: new float2(3f, 0f));
      test.EntityManager.AddComponentData(ball, PdPosition2D.AtRest(new StablePdSettings(2f, 1f), compensateGravity: false));
      for (int k = 0; k < 600; k++) { test.Step(); }

      Assert.Less(math.length(test.CenterOfMass(ball) - spawn), 1e-3f);
    }

    [Test]
    public void ARotationAtRestHoldsTheBodysAngle()
    {
      var ball = test.CreateBall(float2.zero, gravityScale: 0f, angle: 1.2f);
      test.EntityManager.AddComponentData(ball, PdRotation2D.AtRest(new StablePdSettings(2f, 1f)));
      test.Step();
      Assert.AreEqual(1.2f, test.EntityManager.GetComponentData<PdRotation2D>(ball).TargetAngle, 1e-4f);

      for (int k = 0; k < 120; k++) { test.Step(); }
      Assert.AreEqual(1.2f, test.Angle(ball), 1e-3f);
    }

    // a body at rest with a history component and a system writing its target every step
    // (the authoring workflow): the target velocity on each of the first steps
    private float[] TargetSpeedsWithAPerStepWriter(float2 writtenTarget, int steps)
    {
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      test.EntityManager.AddComponentData(ball, PdPosition2D.AtRest(new StablePdSettings(2f, 1f), compensateGravity: false));
      test.EntityManager.AddComponentData(ball, new PdPositionHistory2D());

      var speeds = new float[steps];
      for (int k = 0; k < steps; k++) {
        var controller = Position(ball);
        controller.TargetPosition = writtenTarget;
        test.EntityManager.SetComponentData(ball, controller);
        test.Step();
        speeds[k] = math.length(Position(ball).TargetVelocity);
      }
      return speeds;
    }

    [Test]
    public void AnAtRestBodyWithAPerStepWriterIsNotKickedWhenTheWriterTakesOver()
    {
      // the writer holds the target 0.5 m from where the body was placed. Read as a velocity,
      // that jump would be 0.5 / dt = 30 m/s for one step.
      var speeds = TargetSpeedsWithAPerStepWriter(new float2(0.5f, 0f), 5);
      for (int k = 0; k < speeds.Length; k++) {
        Assert.Less(speeds[k], 1e-3f, $"step {k + 1}: the target velocity stays zero");
      }
    }

    [Test]
    public void AnAtRestBodyWithAPerStepWriterGoesToTheWrittenTarget()
    {
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      test.EntityManager.AddComponentData(ball, PdPosition2D.AtRest(new StablePdSettings(2f, 1f), compensateGravity: false));
      test.EntityManager.AddComponentData(ball, new PdPositionHistory2D());

      for (int k = 0; k < 300; k++) {
        var controller = Position(ball);
        controller.TargetPosition = new float2(0.5f, 0f);
        test.EntityManager.SetComponentData(ball, controller);
        test.Step();
      }
      Assert.AreEqual(0.5f, test.CenterOfMass(ball).x, 1e-3f, "the writer's target wins from step 2");
    }

    [Test]
    public void ReHoldingWhileAWriterIsActiveDoesNotKick()
    {
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      test.EntityManager.AddComponentData(ball, PdPosition2D.WithTarget(new StablePdSettings(2f, 1f), float2.zero, float2.zero, compensateGravity: false));
      test.EntityManager.AddComponentData(ball, new PdPositionHistory2D());

      var written = new float2(2f, 0f);
      for (int k = 0; k < 40; k++) {
        var controller = Position(ball);
        controller.TargetPosition = written;
        // re-hold halfway: one step held where the body is, then the writer's target returns
        if (k == 15) { controller.TargetInitialized = false; }
        test.EntityManager.SetComponentData(ball, controller);
        test.Step();
        if (k >= 15) {
          Assert.Less(math.length(Position(ball).TargetVelocity), 1e-3f, $"step {k + 1}: no velocity kick");
        }
      }
    }

    [Test]
    public void ClearingTheFlagReHoldsWhereverTheBodyIsThen()
    {
      // heading for x = 2; halfway there, give up and hold wherever it is
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      AddPosition(ball, 2f, 1f, new float2(2f, 0f), compensateGravity: false);
      for (int k = 0; k < 15; k++) { test.Step(); }

      var controller = Position(ball);
      controller.TargetInitialized = false;
      test.EntityManager.SetComponentData(ball, controller);
      float2 there = test.CenterOfMass(ball);
      test.Step();

      Assert.Less(math.length(Position(ball).TargetPosition - there), 1e-4f, "re-held where it was");
      Assert.Greater(there.x, 0.2f);
      Assert.Less(there.x, 1.8f);
      for (int k = 0; k < 300; k++) { test.Step(); }
      Assert.AreEqual(there.x, test.CenterOfMass(ball).x, 1e-3f);
    }

    // ******************************************************************
    //    SLEEPING
    // ******************************************************************

    [Test]
    public void ACompensatedBodyOnItsTargetFallsAsleepAndStaysAsleepUntilTheTargetMoves()
    {
      var start = new float2(0f, 5f);
      var ball = test.CreateBall(start, gravityScale: 1f);
      AddPosition(ball, 2f, 1f, start, compensateGravity: true);
      test.EntityManager.AddComponentData(ball, PdRotation2D.AtRest(new StablePdSettings(2f, 1f)));

      int asleepAt = -1;
      for (int k = 0; k < 600 && asleepAt < 0; k++) {
        test.Step();
        if (!test.Awake(ball)) { asleepAt = k; }
      }
      Assert.GreaterOrEqual(asleepAt, 0, "Box2D puts a body at rest on its target to sleep");

      // the controllers' output includes -gravity, but the net acceleration is zero: no wake-ups
      for (int k = 0; k < 120; k++) {
        test.Step();
        Assert.IsFalse(test.Awake(ball), $"woken {k + 1} steps after falling asleep");
      }
      Assert.Less(math.length(test.CenterOfMass(ball) - start), 1e-3f, "asleep where it was held");

      // moving the target wakes it, and it goes there
      var controller = Position(ball);
      controller.TargetPosition = start + new float2(1f, 0f);
      test.EntityManager.SetComponentData(ball, controller);
      test.Step();
      Assert.IsTrue(test.Awake(ball), "woken by the new target");
      for (int k = 0; k < 300; k++) { test.Step(); }
      Assert.Less(math.length(test.CenterOfMass(ball) - controller.TargetPosition), 1e-3f);
    }

    [Test]
    public void AnUncompensatedBodyRestingOnTheGroundAtItsTargetStaysAsleep()
    {
      // a ball dropped onto a static ground, left to settle and sleep with no controller
      test.CreateGround(new float2(0f, -0.5f), new float2(20f, 1f));
      var ball = test.CreateBall(new float2(0f, 0.6f), gravityScale: 1f);
      int asleepAt = -1;
      for (int k = 0; k < 600 && asleepAt < 0; k++) {
        test.Step();
        if (!test.Awake(ball)) { asleepAt = k; }
      }
      Assert.GreaterOrEqual(asleepAt, 0, "the ball settles and sleeps on the ground");

      // now hold it where it rests, without gravity compensation: its output is ~0, its net
      // acceleration is gravity, which the ground carries. It must not be woken.
      var resting = test.CenterOfMass(ball);
      AddPosition(ball, 2f, 1f, resting, compensateGravity: false);
      for (int k = 0; k < 300; k++) {
        test.Step();
        Assert.IsFalse(test.Awake(ball), $"woken {k + 1} steps after the controller was added");
      }

      // moving the target sideways wakes it, and it rolls there along the ground
      var controller = Position(ball);
      controller.TargetPosition = resting + new float2(1f, 0f);
      test.EntityManager.SetComponentData(ball, controller);
      test.Step();
      Assert.IsTrue(test.Awake(ball), "woken by the new target");
      for (int k = 0; k < 300; k++) { test.Step(); }
      Assert.AreEqual(controller.TargetPosition.x, test.CenterOfMass(ball).x, 5e-3f);
    }

    // ******************************************************************
    //    FORCES COMBINE
    // ******************************************************************

    [Test]
    public void OtherForcesStillActAndSettleToAnOffset()
    {
      // ECSPhysics2D's own continuous force, applied to the same body: both add to Box2D's
      // accumulator, and the controller resists it like a spring, settling F / (m K) off target
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      AddPosition(ball, 2f, 1f, float2.zero, compensateGravity: false);
      test.EntityManager.AddComponentData(ball, PhysicsForce.CreateCentralForce(new float2(3f, 0f)));
      for (int k = 0; k < 300; k++) { test.Step(); }

      float offset = 3f / (test.Body(ball).mass * Position(ball).Cache.Gains.Stiffness);
      Assert.AreEqual(offset, test.CenterOfMass(ball).x, 1e-3f);
      Assert.AreEqual(0f, test.CenterOfMass(ball).y, 1e-3f);
    }

    // ******************************************************************
    //    TARGET VELOCITY
    // ******************************************************************

    private float TrackingLag(bool derive)
    {
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      AddPosition(ball, 2f, 1f, float2.zero, compensateGravity: false);
      if (derive) { test.EntityManager.AddComponentData(ball, new PdPositionHistory2D()); }

      // the target moves at 1 m/s; only its position is written
      float time = 0f;
      for (int k = 0; k < 300; k++) {
        var controller = Position(ball);
        controller.TargetPosition = new float2(time, 0f);
        test.EntityManager.SetComponentData(ball, controller);
        test.Step();
        time += test.Dt;
      }
      // the error at the start of the next step, against that step's target
      return test.CenterOfMass(ball).x - time;
    }

    [Test]
    public void TheHistoryComponentTracksAMovingTargetWithoutLag()
    {
      Assert.AreEqual(0f, TrackingLag(derive: true), 2e-3f);
    }

    [Test]
    public void WithoutTheHistoryAMovingTargetIsTrailed()
    {
      Assert.Less(TrackingLag(derive: false), -0.1f);
    }

    [Test]
    public void DisablingTheHistoryLeavesTheSuppliedVelocityAlone()
    {
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      var controller = AddPosition(ball, 2f, 1f, new float2(1f, 0f), compensateGravity: false);
      controller.TargetVelocity = new float2(0.5f, 0f);
      test.EntityManager.SetComponentData(ball, controller);
      test.EntityManager.AddComponentData(ball, new PdPositionHistory2D());
      test.EntityManager.SetComponentEnabled<PdPositionHistory2D>(ball, false);

      test.Step();
      Assert.AreEqual(new float2(0.5f, 0f), Position(ball).TargetVelocity);

      test.EntityManager.SetComponentEnabled<PdPositionHistory2D>(ball, true);
      test.Step();
      Assert.AreEqual(new float2(0.5f, 0f), Position(ball).TargetVelocity, "first enabled step: nothing to derive from, so kept");
      test.Step();
      Assert.AreEqual(float2.zero, Position(ball).TargetVelocity, "then derived: the target isn't moving");
    }

    // ******************************************************************
    //    STARTING IN MOTION
    // ******************************************************************

    private float SpeedAfterTheFirstStep(bool withTarget)
    {
      // launched at 5 m/s; a follower writes only the target position, moving at the same speed
      var spawn = float2.zero;
      var launch = new float2(5f, 0f);
      var ball = test.CreateBall(spawn, gravityScale: 0f, velocity: launch);
      var settings = new StablePdSettings(2f, 1f);
      test.EntityManager.AddComponentData(ball, withTarget
        ? PdPosition2D.WithTarget(settings, spawn, launch, compensateGravity: false)
        : PdPosition2D.AtRest(settings, compensateGravity: false));
      test.EntityManager.AddComponentData(ball, new PdPositionHistory2D());

      test.Step();
      return EcsPhysics2DState.LinearVelocity(test.Body(ball)).x;
    }

    [Test]
    public void AFollowerLaunchedWithTargetKeepsItsSpeed()
    {
      Assert.AreEqual(5f, SpeedAfterTheFirstStep(withTarget: true), 1e-3f);
    }

    [Test]
    public void AFollowerStartedAtRestIsBrakedToAHalt()
    {
      // at rest means hold where it spawned: the first step brakes the launch hard
      Assert.Less(SpeedAfterTheFirstStep(withTarget: false), 4.5f);
    }

    [Test]
    public void AFollowerLaunchedWithTargetTracksItsMovingTarget()
    {
      var launch = new float2(5f, 0f);
      var ball = test.CreateBall(float2.zero, gravityScale: 0f, velocity: launch);
      test.EntityManager.AddComponentData(ball, PdPosition2D.WithTarget(new StablePdSettings(2f, 1f), float2.zero, launch, compensateGravity: false));
      test.EntityManager.AddComponentData(ball, new PdPositionHistory2D());

      float time = 0f;
      float worst = 0f;
      for (int k = 0; k < 120; k++) {
        var controller = Position(ball);
        controller.TargetPosition = launch * time;
        test.EntityManager.SetComponentData(ball, controller);
        test.Step();
        time += test.Dt;
        // read only after a step: before the first one, ECSPhysics2D hasn't created the body
        worst = math.max(worst, math.abs(test.CenterOfMass(ball).x - launch.x * time));
      }
      Assert.Less(worst, 2e-3f, "on its target from launch, with no braking transient");
    }

    // ******************************************************************
    //    FORCE AND TORQUE LIMITS
    // ******************************************************************

    // a 0.5 m ball of density 1, as Physics2DTestWorld makes it
    private const float BallMass = math.PI * 0.25f;

    [Test]
    public void ACappedStepStaysWithinTheCapAndDoesNotOvershoot()
    {
      const float maxAcceleration = 5f;
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      var controller = PdPosition2D.WithTarget(new StablePdSettings(3f, 1f), new float2(10f, 0f), float2.zero);
      controller.MaxForce = maxAcceleration * BallMass;
      test.EntityManager.AddComponentData(ball, controller);

      float2 previous = float2.zero;
      float peak = 0f, furthest = 0f;
      for (int k = 0; k < 600; k++) {
        test.Step();
        float2 velocity = EcsPhysics2DState.LinearVelocity(test.Body(ball));
        peak = math.max(peak, math.length(velocity - previous) / test.Dt);
        furthest = math.max(furthest, test.CenterOfMass(ball).x);
        previous = velocity;
      }
      Assert.AreEqual(BallMass, test.Body(ball).mass, 1e-4f);
      Assert.LessOrEqual(peak, maxAcceleration * 1.01f, "never more than MaxForce");
      Assert.Less(furthest, 10.2f, "no overshoot past 2%");
      Assert.AreEqual(10f, test.CenterOfMass(ball).x, 1e-2f);
    }

    [Test]
    public void ACappedSidewaysMoveKeepsItsLift()
    {
      // the cap scales back the feedback, never the gravity compensation: a hovering ball moved
      // 5 m sideways by a 1.4 x weight engine holds its altitude
      var start = new float2(0f, 5f);
      var ball = test.CreateBall(start, gravityScale: 1f);
      float gravity = -test.Physics.GetWorld(0).gravity.y;
      var controller = PdPosition2D.WithTarget(new StablePdSettings(3f, 1f), start + new float2(5f, 0f), float2.zero, compensateGravity: true);
      controller.MaxForce = 1.4f * BallMass * gravity;
      test.EntityManager.AddComponentData(ball, controller);

      float lowest = start.y;
      for (int k = 0; k < 300; k++) {
        test.Step();
        lowest = math.min(lowest, test.CenterOfMass(ball).y);
      }
      Assert.Greater(lowest, start.y - 1e-2f, "no sinking during the move");
      Assert.Less(math.length(test.CenterOfMass(ball) - controller.TargetPosition), 1e-2f);
    }

    [Test]
    public void AnEngineThatCantCarryTheWeightSinksAtTheShortfall()
    {
      // MaxForce is 80% of the ball's weight: it pushes up with all of it, and sinks at 0.2 g
      var start = new float2(0f, 5f);
      var ball = test.CreateBall(start, gravityScale: 1f);
      float gravity = -test.Physics.GetWorld(0).gravity.y;
      var controller = PdPosition2D.WithTarget(new StablePdSettings(2f, 1f), start, float2.zero, compensateGravity: true);
      controller.MaxForce = 0.8f * BallMass * gravity;
      test.EntityManager.AddComponentData(ball, controller);

      for (int k = 0; k < 10; k++) { test.Step(); }
      float before = EcsPhysics2DState.LinearVelocity(test.Body(ball)).y;
      for (int k = 0; k < 60; k++) { test.Step(); }
      float after = EcsPhysics2DState.LinearVelocity(test.Body(ball)).y;
      Assert.AreEqual(-0.2f * gravity * 60f * test.Dt, after - before, 0.01f * gravity);
    }

    [Test]
    public void APushStrongerThanTheCapOverpowersIt()
    {
      // a 2 N push against a 1 N engine: it is pushed away at (2 - 1) / m
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      var controller = PdPosition2D.WithTarget(new StablePdSettings(2f, 1f), float2.zero, float2.zero);
      controller.MaxForce = 1f;
      test.EntityManager.AddComponentData(ball, controller);
      test.EntityManager.AddComponentData(ball, PhysicsForce.CreateCentralForce(new float2(2f, 0f)));

      for (int k = 0; k < 120; k++) { test.Step(); }
      float before = EcsPhysics2DState.LinearVelocity(test.Body(ball)).x;
      for (int k = 0; k < 60; k++) { test.Step(); }
      float after = EcsPhysics2DState.LinearVelocity(test.Body(ball)).x;
      Assert.AreEqual(60f * test.Dt / BallMass, after - before, 0.02f * 60f * test.Dt / BallMass);
    }

    [Test]
    public void ACappedTurnStaysWithinTheTorqueAndDoesNotOvershoot()
    {
      const float maxAngularAcceleration = 4f, step = 3f;
      var ball = test.CreateBall(float2.zero, gravityScale: 0f);
      var controller = PdRotation2D.WithTarget(new StablePdSettings(3f, 1f), step);
      controller.MaxTorque = maxAngularAcceleration * 0.5f * BallMass * 0.25f;   // m r^2 / 2
      test.EntityManager.AddComponentData(ball, controller);

      float previous = 0f, peak = 0f, furthest = 0f;
      for (int k = 0; k < 360; k++) {
        test.Step();
        float angularVelocity = EcsPhysics2DState.AngularVelocity(test.Body(ball));
        peak = math.max(peak, math.abs(angularVelocity - previous) / test.Dt);
        furthest = math.max(furthest, test.Angle(ball));
        previous = angularVelocity;
      }
      Assert.LessOrEqual(peak, maxAngularAcceleration * 1.01f, "never more than MaxTorque");
      Assert.Less(furthest, step * 1.02f, "no overshoot past 2%");
      Assert.AreEqual(step, test.Angle(ball), 1e-3f);
    }
  }
}
