using NUnit.Framework;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Physics;
using Unity.Physics.Extensions;
using Yohash.Propulsion.Core;

namespace Yohash.Propulsion.Entities.Tests.UnityPhysics
{
  /// <summary>
  /// The Unity Physics backend in a real Entities world, against the real Unity Physics engine.
  /// </summary>
  public class UnityPhysicsBackendTests
  {
    private const float Dt = UnityPhysicsTestWorld.Dt;
    private static readonly float3 Up = new float3(0f, 1f, 0f);

    private UnityPhysicsTestWorld test;

    [SetUp]
    public void SetUp() => test = new UnityPhysicsTestWorld();

    [TearDown]
    public void TearDown() => test.Dispose();

    private PdPosition3D AddPosition(Entity entity, float frequency, float damping, float3 target, bool compensateGravity)
    {
      var controller = PdPosition3D.WithTarget(new StablePdSettings(frequency, damping), target, float3.zero, compensateGravity);
      test.EntityManager.AddComponentData(entity, controller);
      return controller;
    }

    private PdPosition3D Position(Entity entity) => test.EntityManager.GetComponentData<PdPosition3D>(entity);
    private PdRotation3D Rotation(Entity entity) => test.EntityManager.GetComponentData<PdRotation3D>(entity);

    // a body turning about world Y only: its angle about Y
    private float AngleAboutUp(Entity entity)
    {
      var q = test.Transform(entity).Rotation;
      return MotionMath.WrapAngle(2f * math.atan2(q.value.y, q.value.w));
    }

    private void WriteTargetPosition(Entity entity, float3 target)
    {
      var controller = Position(entity);
      controller.TargetPosition = target;
      test.EntityManager.SetComponentData(entity, controller);
    }

    // ******************************************************************
    //    WIRING
    // ******************************************************************

    [Test]
    public void GainsAreSolvedForTheFixedStepAndOneSubStep()
    {
      var ball = test.CreateSphere(float3.zero, gravityFactor: 0f);
      AddPosition(ball, 2f, 1f, new float3(1f, 0f, 0f), compensateGravity: false);
      test.Step();

      var cache = Position(ball).Cache;
      Assert.AreEqual(Dt, cache.Gains.Dt, 1e-7f);
      Assert.AreEqual(1, cache.SolvedSubSteps, "an impulse before the step: one sub-step, whatever SubstepCount");
    }

    // ******************************************************************
    //    MEASURED IN THE ENGINE
    // ******************************************************************

    private MeasuredResponse MeasurePosition(float frequency, float damping)
    {
      var ball = test.CreateSphere(float3.zero, gravityFactor: 0f);
      AddPosition(ball, frequency, damping, new float3(1f, 0f, 0f), compensateGravity: false);
      var error = new float[90];
      for (int k = 0; k < error.Length; k++) {
        test.Step();
        error[k] = test.CenterOfMass(ball).x - 1f;
      }
      var measured = MeasuredResponse.Fit(error, Dt);
      TestContext.WriteLine($"requested {frequency} Hz, damping {damping}: measured {measured}");
      return measured;
    }

    [TestCase(2f, 0.3f)]
    [TestCase(6f, 0.2f)]
    [TestCase(10f, 0.1f)]
    public void PositionHasTheRequestedFrequencyAndDampingInTheEngine(float frequency, float damping)
    {
      var measured = MeasurePosition(frequency, damping);
      Assert.AreEqual(frequency, measured.Frequency, 0.005 * frequency);
      Assert.AreEqual(damping, measured.Damping, 0.01);
    }

    [TestCase(2f, 0.3f)]
    [TestCase(6f, 0.2f)]
    public void SubStepsDontChangeTheResponse(float frequency, float damping)
    {
      // Unity Physics split into 2 sub-steps: the impulse still changes the velocity once,
      // before the step, so one-sub-step gains stay exact (Propulsion Core's "Unity Physics" row)
      test.SetPhysicsStep(float3.zero, substepCount: 2);
      var measured = MeasurePosition(frequency, damping);
      Assert.AreEqual(frequency, measured.Frequency, 0.005 * frequency);
      Assert.AreEqual(damping, measured.Damping, 0.01);
    }

    private MeasuredResponse MeasureRotation(Entity body, float frequency, float damping)
    {
      test.EntityManager.AddComponentData(body, PdRotation3D.WithTarget(new StablePdSettings(frequency, damping), quaternion.AxisAngle(Up, 1f)));
      var error = new float[90];
      for (int k = 0; k < error.Length; k++) {
        test.Step();
        error[k] = AngleAboutUp(body) - 1f;
      }
      var measured = MeasuredResponse.Fit(error, Dt);
      TestContext.WriteLine($"requested {frequency} Hz, damping {damping}: measured {measured}");
      return measured;
    }

    [Test]
    public void RotationHasTheRequestedFrequencyAndDampingWithUnequalInertia()
    {
      // a 1 x 2 x 3 box: three different principal moments
      var box = test.CreateBox(float3.zero, new float3(1f, 2f, 3f), quaternion.identity, quaternion.identity);
      var measured = MeasureRotation(box, 2f, 0.3f);
      Assert.AreEqual(2f, measured.Frequency, 0.01 * 2f);
      Assert.AreEqual(0.3f, measured.Damping, 0.01);
    }

    [Test]
    public void RotationHasTheRequestedFrequencyAndDampingWithTiltedPrincipalAxes()
    {
      // the box's principal axes are tilted away from the turn: the torque has to use the full
      // inertia tensor, or the effective gain (and so the frequency) would be off
      var tilt = quaternion.AxisAngle(math.normalize(new float3(1f, 0f, 1f)), 0.6f);
      var box = test.CreateBox(float3.zero, new float3(1f, 2f, 3f), quaternion.identity, tilt);
      var measured = MeasureRotation(box, 2f, 0.3f);
      Assert.AreEqual(2f, measured.Frequency, 0.01 * 2f);
      Assert.AreEqual(0.3f, measured.Damping, 0.01);
    }

    [Test]
    public void RotationTurnsTheShortestWay()
    {
      // from +170 to -170 degrees about Y: the short way is +20 degrees, through 180
      var box = test.CreateBox(float3.zero, new float3(1f, 1f, 1f), quaternion.AxisAngle(Up, math.radians(170f)), quaternion.identity);
      test.EntityManager.AddComponentData(box, PdRotation3D.WithTarget(new StablePdSettings(2f, 1f), quaternion.AxisAngle(Up, math.radians(-170f))));
      for (int k = 0; k < 180; k++) {
        test.Step();
        Assert.Greater(math.abs(AngleAboutUp(box)), math.radians(165f), $"step {k}: went the long way");
      }
      Assert.AreEqual(0f, MotionMath.WrapAngle(AngleAboutUp(box) - math.radians(-170f)), 1e-3f);
    }

    // ******************************************************************
    //    GRAVITY AND THE BODY'S OWN DAMPING
    // ******************************************************************

    [TestCase(1)]
    [TestCase(2)]
    [TestCase(4)]
    public void HoldsItsTargetUnderGravityWhenCompensating(int substepCount)
    {
      // Unity Physics applies gravity once per sub-step; without the backend's correction for
      // it, 2 and 4 sub-steps would hold the body 6.5 mm and 9.8 mm high at 2 Hz
      test.SetPhysicsStep(PhysicsStep.Default.Gravity, substepCount);
      var start = new float3(0f, 5f, 0f);
      var ball = test.CreateSphere(start);
      AddPosition(ball, 2f, 1f, start, compensateGravity: true);
      for (int k = 0; k < 300; k++) { test.Step(); }
      Assert.Less(math.length(test.CenterOfMass(ball) - start), 1e-3f);
    }

    [Test]
    public void FollowsTheBodysGravityFactor()
    {
      var start = new float3(0f, 5f, 0f);
      var ball = test.CreateSphere(start, gravityFactor: -2f);
      AddPosition(ball, 2f, 1f, start, compensateGravity: true);
      for (int k = 0; k < 300; k++) { test.Step(); }
      Assert.Less(math.length(test.CenterOfMass(ball) - start), 1e-3f);
    }

    [TestCase(1)]
    [TestCase(2)]
    public void SagsByGravityOverStiffnessWithoutCompensation(int substepCount)
    {
      test.SetPhysicsStep(PhysicsStep.Default.Gravity, substepCount);
      var start = new float3(0f, 5f, 0f);
      var ball = test.CreateSphere(start);
      AddPosition(ball, 2f, 1f, start, compensateGravity: false);
      for (int k = 0; k < 300; k++) { test.Step(); }
      float sag = 9.81f / Position(ball).Cache.Gains.Stiffness;
      Assert.AreEqual(start.y - sag, test.CenterOfMass(ball).y, 1e-3f);
    }

    [Test]
    public void TheBodysOwnDampingAddsToTheControllers()
    {
      // documented behaviour: PhysicsDamping belongs to the body and acts on top of the controller
      var ball = test.CreateSphere(float3.zero, gravityFactor: 0f);
      test.EntityManager.SetComponentData(ball, new PhysicsDamping { Linear = 2f, Angular = 0f });
      AddPosition(ball, 2f, 0.3f, new float3(1f, 0f, 0f), compensateGravity: false);
      var error = new float[90];
      for (int k = 0; k < error.Length; k++) {
        test.Step();
        error[k] = test.CenterOfMass(ball).x - 1f;
      }
      var measured = MeasuredResponse.Fit(error, Dt);
      TestContext.WriteLine($"damping 0.3 plus the body's linear damping 2: measured {measured}");
      Assert.Greater(measured.Damping, 0.33, "the body's damping (about c / 2 omega = 0.08) is added");
    }

    // ******************************************************************
    //    IMPULSES COMBINE
    // ******************************************************************

    [Test]
    public void ImpulsesAddedAfterTheGroupActAsForcesAndSettleToAnOffset()
    {
      // another system pushing with a steady 3 N, ordered as recommended (after
      // Propulsion3DSystemGroup, before PhysicsSystemGroup): the controller resists it like a
      // spring, settling F / (m K) off target, as a force does in 2D
      var ball = test.CreateSphere(float3.zero, gravityFactor: 0f);
      AddPosition(ball, 2f, 1f, float3.zero, compensateGravity: false);
      test.EntityManager.AddComponentData(ball, new TestPush { Force = new float3(3f, 0f, 0f) });
      for (int k = 0; k < 300; k++) { test.Step(); }

      float offset = 3f / Position(ball).Cache.Gains.Stiffness;   // 1 kg
      Assert.AreEqual(offset, test.CenterOfMass(ball).x, 1e-3f);
    }

    [Test]
    public void ImpulsesAddedBeforeTheGroupArePartlyReadAsTheBodysVelocity()
    {
      // the documented reason for that ordering: a push added before the group is in the
      // velocity the controller reads, so its damper cancels part of it on the step it lands,
      // settling the body at F (1 - D dt) / (m K)
      var ball = test.CreateSphere(float3.zero, gravityFactor: 0f);
      AddPosition(ball, 2f, 1f, float3.zero, compensateGravity: false);
      for (int k = 0; k < 300; k++) {
        var velocity = test.Velocity(ball);
        velocity.ApplyLinearImpulse(test.Mass(ball), new float3(3f, 0f, 0f) * Dt);
        test.EntityManager.SetComponentData(ball, velocity);
        test.Step();
      }
      var gains = Position(ball).Cache.Gains;
      float offset = 3f * (1f - gains.Damper * Dt) / gains.Stiffness;
      Assert.AreEqual(offset, test.CenterOfMass(ball).x, 1e-3f);
    }

    [Test]
    public void BodiesWithInfiniteMassAreLeftAlone()
    {
      var ball = test.CreateSphere(float3.zero, gravityFactor: 0f);
      var mass = test.Mass(ball);
      mass.InverseMass = 0f;
      mass.InverseInertia = float3.zero;
      test.EntityManager.SetComponentData(ball, mass);
      AddPosition(ball, 2f, 1f, new float3(5f, 0f, 0f), compensateGravity: false);
      test.EntityManager.AddComponentData(ball, PdRotation3D.WithTarget(new StablePdSettings(2f, 1f), quaternion.RotateY(1f)));
      for (int k = 0; k < 30; k++) { test.Step(); }

      Assert.AreEqual(float3.zero, test.Velocity(ball).Linear);
      Assert.AreEqual(float3.zero, test.Velocity(ball).Angular);
    }

    // ******************************************************************
    //    INITIAL CONDITIONS
    // ******************************************************************

    [Test]
    public void ABodyAtRestWithAnOffsetColliderDoesNotMoveOnStart()
    {
      var origin = new float3(0f, 5f, 0f);
      var ball = test.CreateSphere(origin, offset: new float3(0.5f, 0f, 0f));
      test.EntityManager.AddComponentData(ball, PdPosition3D.AtRest(new StablePdSettings(2f, 1f)));
      test.Step();
      Assert.Less(math.length(Position(ball).TargetPosition - (origin + new float3(0.5f, 0f, 0f))), 1e-4f, "the target is the centre of mass");

      for (int k = 0; k < 300; k++) { test.Step(); }
      Assert.Less(math.length(test.Transform(ball).Position - origin), 1e-3f, "it holds exactly where it was placed");
    }

    [Test]
    public void ABodyAtRestThatSpawnsMovingComesToRestWhereItSpawned()
    {
      var spawn = new float3(0f, 2f, 0f);
      var ball = test.CreateSphere(spawn, velocity: new float3(3f, 0f, 1f), gravityFactor: 0f);
      test.EntityManager.AddComponentData(ball, PdPosition3D.AtRest(new StablePdSettings(2f, 1f), compensateGravity: false));
      for (int k = 0; k < 600; k++) { test.Step(); }
      Assert.Less(math.length(test.CenterOfMass(ball) - spawn), 1e-3f);
    }

    [Test]
    public void ARotationAtRestHoldsTheBodysOrientation()
    {
      var start = quaternion.AxisAngle(math.normalize(new float3(1f, 2f, 0.5f)), 1.2f);
      var box = test.CreateBox(float3.zero, new float3(1f, 2f, 3f), start, quaternion.identity);
      test.EntityManager.AddComponentData(box, PdRotation3D.AtRest(new StablePdSettings(2f, 1f)));
      for (int k = 0; k < 120; k++) { test.Step(); }
      var drift = MotionMath.ToRotationVector(math.mul(test.Transform(box).Rotation, math.inverse(start)));
      Assert.Less(math.length(drift), 1e-3f);
    }

    [Test]
    public void AFollowerLaunchedWithTargetKeepsItsSpeedAndTracks()
    {
      var launch = new float3(5f, 0f, 2f);
      var ball = test.CreateSphere(float3.zero, velocity: launch, gravityFactor: 0f);
      test.EntityManager.AddComponentData(ball, PdPosition3D.WithTarget(new StablePdSettings(2f, 1f), float3.zero, launch, compensateGravity: false));
      test.EntityManager.AddComponentData(ball, new PdPositionHistory3D());

      float time = 0f, worst = 0f;
      for (int k = 0; k < 120; k++) {
        WriteTargetPosition(ball, launch * time);
        test.Step();
        time += Dt;
        if (k == 0) { Assert.Less(math.length(test.Velocity(ball).Linear - launch), 1e-3f, "no braking on the first step"); }
        worst = math.max(worst, math.length(test.CenterOfMass(ball) - launch * time));
      }
      Assert.Less(worst, 2e-3f, "on its target from launch");
    }

    [Test]
    public void AnAtRestBodyWithAPerStepWriterIsNotKicked()
    {
      var ball = test.CreateSphere(float3.zero, gravityFactor: 0f);
      test.EntityManager.AddComponentData(ball, PdPosition3D.AtRest(new StablePdSettings(2f, 1f), compensateGravity: false));
      test.EntityManager.AddComponentData(ball, new PdPositionHistory3D());

      var written = new float3(0.5f, 0f, 0f);
      for (int k = 0; k < 300; k++) {
        WriteTargetPosition(ball, written);
        test.Step();
        if (k < 5) { Assert.Less(math.length(Position(ball).TargetVelocity), 1e-3f, $"step {k + 1}: no jump read as a velocity"); }
      }
      Assert.Less(math.length(test.CenterOfMass(ball) - written), 1e-3f, "the writer's target wins from step 2");
    }

    [Test]
    public void ClearingTheFlagReHoldsWhereverTheBodyIsThen()
    {
      var ball = test.CreateSphere(float3.zero, gravityFactor: 0f);
      AddPosition(ball, 2f, 1f, new float3(2f, 0f, 0f), compensateGravity: false);
      for (int k = 0; k < 15; k++) { test.Step(); }

      var controller = Position(ball);
      controller.TargetInitialized = false;
      test.EntityManager.SetComponentData(ball, controller);
      float3 there = test.CenterOfMass(ball);
      test.Step();
      Assert.Less(math.length(Position(ball).TargetPosition - there), 1e-4f, "re-held where it was");

      for (int k = 0; k < 300; k++) { test.Step(); }
      Assert.Less(math.length(test.CenterOfMass(ball) - there), 1e-3f);
    }
  }
}
