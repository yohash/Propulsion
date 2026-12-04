using System;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Physics.Systems;
using Yohash.Propulsion.Entities.UnityPhysics;

namespace Yohash.Propulsion.Entities.Tests.UnityPhysics
{
  /// <summary>
  /// Checks the update order Entities actually builds from the backend's ordering attributes,
  /// rather than trusting the attributes.
  /// </summary>
  public class UnityPhysicsSystemOrderTests
  {
    private UnityPhysicsTestWorld test;

    [SetUp]
    public void SetUp() => test = new UnityPhysicsTestWorld();

    [TearDown]
    public void TearDown() => test.Dispose();

    private static int IndexIn(ComponentSystemGroup group, SystemHandle system)
    {
      group.SortSystems();
      using var systems = group.GetAllSystems(Allocator.Temp);
      for (int i = 0; i < systems.Length; i++) {
        if (systems[i] == system) { return i; }
      }
      throw new InvalidOperationException($"{system} isn't in {group.GetType().Name}");
    }

    private SystemHandle Unmanaged<T>() where T : unmanaged, ISystem
    {
      return test.World.Unmanaged.GetExistingUnmanagedSystem<T>();
    }

    [Test]
    public void DerivationRunsFirstInTheGroupThenInitialisationThenControl()
    {
      var group = test.World.GetExistingSystemManaged<Propulsion3DSystemGroup>();
      int derivation = IndexIn(group, Unmanaged<PdTargetVelocity3DSystem>());
      int initialisation = IndexIn(group, Unmanaged<PdTargetInitialization3DSystem>());
      int position = IndexIn(group, Unmanaged<PdPosition3DSystem>());
      int rotation = IndexIn(group, Unmanaged<PdRotation3DSystem>());

      Assert.AreEqual(0, derivation, "derivation is the group's first system");
      Assert.Less(derivation, initialisation, "derivation before initialisation");
      Assert.Less(initialisation, position, "initialisation before position control");
      Assert.Less(initialisation, rotation, "initialisation before rotation control");
    }

    [Test]
    public void TheGroupRunsBeforeThePhysicsSystemGroup()
    {
      var fixedStep = test.World.GetExistingSystemManaged<FixedStepSimulationSystemGroup>();
      int group = IndexIn(fixedStep, test.World.GetExistingSystemManaged<Propulsion3DSystemGroup>().SystemHandle);
      int physics = IndexIn(fixedStep, test.World.GetExistingSystemManaged<PhysicsSystemGroup>().SystemHandle);
      Assert.Less(group, physics, "the impulses are in PhysicsVelocity before Unity Physics builds the step");
    }
  }
}
