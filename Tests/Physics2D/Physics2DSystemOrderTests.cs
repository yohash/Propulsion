using System;
using ECSPhysics2D;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Yohash.Propulsion.Entities.Physics2D;

namespace Yohash.Propulsion.Entities.Tests.Physics2D
{
  /// <summary>
  /// Checks that the update order Entities actually builds from the backend's ordering
  /// attributes is the one the controllers rely on, rather than trusting the attributes.
  /// </summary>
  public class Physics2DSystemOrderTests
  {
    private Physics2DTestWorld test;

    [SetUp]
    public void SetUp() => test = new Physics2DTestWorld();

    [TearDown]
    public void TearDown() => test.Dispose();

    // the position of a system among a group's direct children, in update order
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
      var group = test.World.GetExistingSystemManaged<Propulsion2DSystemGroup>();

      int initialisation = IndexIn(group, Unmanaged<PdTargetInitialization2DSystem>());
      int derivation = IndexIn(group, Unmanaged<PdTargetVelocity2DSystem>());
      int position = IndexIn(group, Unmanaged<PdPosition2DSystem>());
      int rotation = IndexIn(group, Unmanaged<PdRotation2DSystem>());

      // initialisation after derivation: its history reset then covers the target a writer set
      // this step, so a per-step writer's first target is never read as a velocity jump
      Assert.AreEqual(0, derivation, "derivation is the group's first system");
      Assert.Less(derivation, initialisation, "derivation before initialisation");
      Assert.Less(initialisation, position, "initialisation before position control");
      Assert.Less(initialisation, rotation, "initialisation before rotation control");
    }

    [Test]
    public void TheGroupRunsAfterBodyAndShapeCreationAndBeforeTheSimulation()
    {
      var fixedStep = test.World.GetExistingSystemManaged<FixedStepSimulationSystemGroup>();
      int group = IndexIn(fixedStep, test.World.GetExistingSystemManaged<Propulsion2DSystemGroup>().SystemHandle);

      Assert.Greater(group, IndexIn(fixedStep, Unmanaged<BuildPhysicsWorldSystem>()), "after BuildPhysicsWorldSystem");
      Assert.Greater(group, IndexIn(fixedStep, Unmanaged<ShapeCreationSystem>()), "after ShapeCreationSystem");
      Assert.Greater(group, IndexIn(fixedStep, Unmanaged<CompoundShapeBuilderSystem>()), "after CompoundShapeBuilderSystem");
      Assert.Less(group, IndexIn(fixedStep, Unmanaged<PhysicsSimulationSystem>()), "before PhysicsSimulationSystem");
    }
  }
}
