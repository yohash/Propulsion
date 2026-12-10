# Propulsion Entities

Stable PD control for Unity ECS physics bodies, in 2D and 3D. Add a component, set a target, and the body is pushed towards it by **forces** (in Unity Physics, the equivalent impulses), with exactly the frequency and damping you ask for. They are added to what the physics engine already applies, never overwriting anything, so they combine with everything else in the scene: gravity, contacts, explosions, force fields and your own systems. Knock a controlled body away and it recovers at its tuned rate; push it steadily and it leans into the push like a spring.

All the maths comes from [Propulsion Core](https://github.com/yohash/Propulsion/blob/main/Packages/com.yohash.propulsion.core/README.md). This package holds the components, authoring and per-engine systems.

| Physics backend | Status | Compiles when installed |
|---|---|---|
| **ECSPhysics2D** (`com.ecsphysics2d.core`, Box2D v3 via `UnityEngine.LowLevelPhysics2D`) | ✅ 0.1.0 | `com.ecsphysics2d.core` 0.3.0 or newer |
| **Unity Physics** (`com.unity.physics`, 3D) | ✅ 0.2.0 | `com.unity.physics` 1.4.6 or newer |

Each backend lives in its own assembly, which compiles only when its physics package is installed. Neither physics package is a hard dependency.

Requires Unity 6 (6000.3) or newer and Entities 1.4.4 or newer.

**Documentation:** this README covers setup and behaviour. [How the force and torque limits work](Documentation~/force-and-torque-limits.md) goes deeper: the capped control step with diagrams, and a ledger of every place it approximates the physically exact response.

## Installation

Unity can't resolve a package's git-hosted dependencies by itself, so install them first, in this order. Use **+ > Add package from git URL...** in the Package Manager:

1. **Propulsion Core:** `https://github.com/yohash/Propulsion.git#upm-core`
2. **Your physics package:** ECSPhysics2D for 2D (`https://github.com/yohash/ECSPhysics2D.git#upm`), and/or Unity Physics for 3D (`com.unity.physics`, from Unity's registry: **+ > Add package by name...**)
3. **Propulsion Entities:** `https://github.com/yohash/Propulsion.git#upm-entities`

Pin releases with tags instead, e.g. `#core-v0.2.0` and `#entities-v0.4.1`. Entities 0.4 needs Core 0.2.0 or newer. Entities, Burst and Mathematics come from Unity's registry automatically.

## Quick start

**In the editor:** add **Propulsion > PD Body 2D** (`PdBody2DAuthoring`) to a GameObject in a subscene whose entity also gets an ECSPhysics2D body. The controllers start **at rest**, so the body holds exactly where it was placed, whatever its shapes.

**In code:** add the components to any dynamic body, created with one of the two helpers (see [Initial conditions](#initial-conditions)):

```csharp
using Unity.Mathematics;
using Yohash.Propulsion.Core;
using Yohash.Propulsion.Entities;

var settings = new StablePdSettings(frequency: 2f, damping: 1f);

// this body holds wherever it is
entityManager.AddComponentData(holder, PdPosition2D.AtRest(settings));
entityManager.AddComponentData(holder, PdRotation2D.AtRest(settings));

// this one goes to a target (a stationary one here)
entityManager.AddComponentData(mover, PdPosition2D.WithTarget(settings, new float2(0f, 3f)));
entityManager.AddComponentData(mover, PdRotation2D.WithTarget(settings, math.radians(90f)));

entityManager.AddComponentData(mover, new PdPositionHistory2D());   // optional: derive TargetVelocity
```

**In 3D (Unity Physics)** it's the same, with `PdPosition3D` / `PdRotation3D` (a `float3` position, a `quaternion` orientation and world-space angular velocity) and their 3D histories. In the editor, add **Propulsion > PD Body 3D** (`PdBody3DAuthoring`) next to a standard `Rigidbody` and `Collider`, which Unity Physics bakes into a dynamic body.

```csharp
entityManager.AddComponentData(body, PdPosition3D.AtRest(settings));
entityManager.AddComponentData(body, PdRotation3D.WithTarget(settings, quaternion.RotateY(math.radians(90f))));
```

**Then move the targets** from your own system, ordered before the backend's group (`Propulsion2DSystemGroup` or `Propulsion3DSystemGroup`):

```csharp
[UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
[UpdateBefore(typeof(Propulsion2DSystemGroup))]
public partial struct MoveMyTargetsSystem : ISystem
{
  public void OnUpdate(ref SystemState state)
  {
    foreach (var controller in SystemAPI.Query<RefRW<PdPosition2D>>()) {
      controller.ValueRW.TargetPosition = new float2(0f, 3f);   // wherever it should go
    }
  }
}
```

## Initial conditions

A controller has to start somewhere. Create it with one of two helpers, for a body that starts **at rest** or one that starts **in motion**:

| Helper | Starts with | Use it for |
|---|---|---|
| `PdPosition2D.AtRest(settings)`, `PdRotation2D.AtRest(settings)` | The body's own pose on its first physics step: its centre of mass and angle, with zero target velocity. | Bodies that should hold wherever they're placed or spawned, with no kick. This is also what authoring does. |
| `PdPosition2D.WithTarget(settings, target, targetVelocity)`, `PdRotation2D.WithTarget(settings, angle, angularVelocity)` | The targets given, used exactly as written. | A fixed target to go to (leave the velocity zero), or a moving target to follow from the start, e.g. a missile launched with some velocity and guided to its target. |

How it works: each controller has a `TargetInitialized` flag. **At rest is the default** (`false`): on the controller's first step, the backend sets its target from the body, resets its history component, and sets the flag. `WithTarget` sets the flag, so the targets are left alone.

- **Re-holding:** set `TargetInitialized = false` at any time to hold the body wherever it is then, e.g. after teleporting it.
- **Limitation: a target written without the flag is replaced.** `new PdPosition2D { TargetPosition = b }`, or any controller left at the default, is treated as at rest, so `b` is replaced by the body's pose on the first step. A system that writes the target every step loses only that first step, with no velocity kick even when a history component is present: initialisation runs after derivation, so the jump to the written target is recorded, not read as a velocity. A target written once at spawn is lost, so use `WithTarget` for those.
- **Starting in motion with a history component:** on its first step a history component has nothing to measure from, so it keeps the `TargetVelocity` it was given. A follower created with `WithTarget(settings, target, targetVelocity)` therefore starts moving at that velocity, with no braking kick, and derives from the second step on.

## Components

| Component | What it does |
|---|---|
| `PdPosition2D` | Drives the body's **centre of mass** towards `TargetPosition`, with a force. Has `Settings` (frequency in Hz, damping ratio), `TargetVelocity`, `Feedforward` (an extra known acceleration), `CompensateGravity`, `MaxForce` and `TargetInitialized`. Create it with `AtRest` or `WithTarget`. |
| `PdRotation2D` | Turns the body towards `TargetAngle` (radians), the short way round, with a torque. Has `Settings`, `TargetAngularVelocity` (rad/s), `Feedforward`, `MaxTorque` and `TargetInitialized`. Create it with `AtRest` or `WithTarget`. |
| `PdPositionHistory2D` | **Opt-in.** Derives `PdPosition2D.TargetVelocity` every step from how far the target moved. See [Target velocity](#target-velocity-supplied-or-derived). |
| `PdRotationHistory2D` | **Opt-in.** The same for `PdRotation2D.TargetAngularVelocity`, wrap-safe. |
| `PdPosition3D`, `PdRotation3D` | The 3D controllers: a `float3` target position, and a world-space `quaternion` target orientation with a world-space angular velocity (rad/s). The rotation turns the shortest way, using the body's own inertia, whatever its shape. Same fields, helpers and initial conditions as 2D. |
| `PdPositionHistory3D`, `PdRotationHistory3D` | **Opt-in.** The 3D derivation; the rotation's is the shortest way, so a quaternion sign flip isn't a turn. |
| `PdGainsCache` | Embedded in each controller: the gains solved for the current settings, timestep and sub-step count. Internal; never authored. |

**Choosing settings:** with damping 1, the error to a stationary target falls to about 5% after `0.75 / frequency` seconds. Damping below 1 overshoots; above 1 is sluggish. Any frequency is stable. See Propulsion Core's README for the details.

## How the forces combine

Every physics step, after ECSPhysics2D creates the step's bodies and shapes and before it simulates, `Propulsion2DSystemGroup` reads each body's state, computes the acceleration its controllers ask for, and calls `ApplyForceToCenter(mass x acceleration)` and `ApplyTorque(inertia x angular acceleration)`.

- **Nothing on the body is ever overwritten.** The force and torque go into Box2D's accumulator, next to ECSPhysics2D's `PhysicsForce`, `PhysicsImpulse`, force fields and explosions, and anything your own systems apply.
- **Order doesn't matter** among those force writers: each controller computes from the body's position and velocity, not from the other forces.
- **Other forces are disturbances the controller resists, like a spring.** A steady push `F` settles the body `F / (m K)` off target, where K is its stiffness; a kick is recovered at the tuned frequency and damping. Passive effects such as drag zones only add damping, so they can't destabilise it.
- **Mass and inertia are read from the engine** every step, so the response is right whatever the body's shapes and density.
- **Sub-steps are handled exactly.** Box2D v3 splits each step into sub-steps (4 by default), and a force is held across them. The gains are solved for the world's actual sub-step count and timestep, so the response keeps exactly the requested frequency and damping. Gains solved for one step would lose that, and at low damping can go unstable.

**In Unity Physics** there is no force accumulator: anything that pushes a body adds to its `PhysicsVelocity` before the step. `Propulsion3DSystemGroup` runs before `PhysicsSystemGroup` and does the same, adding the linear impulse `mass x acceleration x dt` and the angular impulse `torque x dt`, with the torque from the body's own principal inertia and axes. It only ever adds to the velocity, so it combines with every other system that pushes the body.

- **Order your impulse writers after `Propulsion3DSystemGroup`** (and before `PhysicsSystemGroup`): `[UpdateAfter(typeof(Propulsion3DSystemGroup))]`, `[UpdateBefore(typeof(PhysicsSystemGroup))]`. Unlike Box2D's accumulator, order matters here: the controllers read the body's velocity, so a push added *before* the group is read as the body's own motion, and the damper cancels part of it on the step it lands. A steady push then settles the body at `F / (m K) x (1 - D dt)` instead of `F / (m K)` (0.66 of it at 2 Hz, critically damped, 60 Hz physics). After the group, a push acts exactly like a force. Target writers still go *before* the group.
- **Sub-steps don't change the response.** The velocity changes once, before the step, so the gains are solved for one sub-step whatever `PhysicsStep.SubstepCount` is. Unity Physics does apply *gravity* once per sub-step, which leaves a fixed extra `G dt (N - 1) / (2N)` in the velocity at every step boundary; the backend takes it out before control, so gravity, compensated or not, is exact for any sub-step count.

## The body's own damping

A physics body can have damping (drag) of its own: `PhysicsDamping` in Unity Physics (from a `Rigidbody`'s Linear and Angular Damping, or Unity Physics' body authoring, which defaults to 0.01 and 0.05), and `LinearDamping` / `AngularDamping` on ECSPhysics2D's `PhysicsBodyComponent`. **It belongs to the body, like friction, and acts on top of the controller.** So a controller with damping 0 on a body with drag still loses a little energy.

The effect is small: drag `c` raises the effective damping ratio by about `c / (2 x 2pi x frequency)`, e.g. 0.002 for an angular damping of 0.05 at 2 Hz, but 0.04 at 0.1 Hz. Set the body's damping to 0 for the controller's damping alone.

## Target velocity: supplied or derived

The controller tracks the target's **velocity** as well as its position. A moving target with `TargetVelocity` left at zero is trailed by a steady lag of about `speed x D / K`: roughly 0.16 m for each 1 m/s of target speed, at 2 Hz and critically damped. There are two ways to give it the velocity.

**Supply it:** write `TargetVelocity` yourself, next to `TargetPosition`. Exact, and the right choice when you know it, e.g. when following another physics body (use its velocity) or a path with a known speed.

**Derive it:** add `PdPositionHistory2D` (or `PdRotationHistory2D`). Every step, before the controllers run, the backend sets

```
TargetVelocity = (TargetPosition - previous TargetPosition) / dt
```

using the physics engine's own `dt`. You then only ever write the target position.

- **It overwrites `TargetVelocity` every step.** Any value you write there is lost while the history component is present and enabled. Remove it or disable it (`SetComponentEnabled<PdPositionHistory2D>(entity, false)`) to supply the velocity yourself.
- **After a teleport or re-target, set `Initialized = false`.** Otherwise the jump reads as one step of enormous velocity, and the body gets a violent kick. With the reset, that step derives nothing (the current `TargetVelocity` is kept) and derivation resumes from the new position.
- **The first step keeps `TargetVelocity` too,** so a follower can start in motion (see [Initial conditions](#initial-conditions)).
- **It's exact for steady motion,** and one step late when the target changes speed or direction.
- **Angles are wrap-safe:** a target crossing ±180° reads as a small turn, not a full spin.
- `PdBody2DAuthoring` adds the history components by default ("Derive target velocity").

## Gravity

`CompensateGravity` (on by default in authoring) cancels exactly the gravity acting on the body, read each step: the physics world's gravity times the body's gravity scale (ECSPhysics2D), or `PhysicsStep.Gravity` times `PhysicsGravityFactor` (Unity Physics; a factor of 1 if the body has none). A negative or changing scale works too. Without it, a position controller settles `g / K` below its target, about 7.6 cm at 2 Hz with 60 Hz physics.

Only gravity is cancelled. Every other force still acts on the body, which is what lets a controlled body be pushed around. A body resting on the ground with a target above it lifts off and hovers there.

## Force and torque limits

By default a controller applies whatever force it needs. Set `MaxForce` (N) or `MaxTorque` (N m) to give it the strength of a real engine or motor instead; 0 is unlimited. In authoring, they're **Max Force** and **Max Torque**.

```csharp
var lifter = PdPosition2D.AtRest(settings);
lifter.MaxForce = 14f;   // a 1 kg body: 1.4x its weight
```

The cap is part of the control law, not a clamp on its output:

- **It plans its approach.** Clamping a stiff controller's output makes it brake too late: a 10 m step, critically damped at 2 to 6 Hz with caps of 2 and 10 m/s², overshoots by 60 to 93%. Instead, the speed it approaches its target at is limited to what the capped force can still stop from, over the remaining distance (with a 20% margin). On a 10 m step at 1 to 6 Hz with caps of 2 to 50 m/s², a critically damped controller then overshoots by under 2%, and an underdamped one (damping 0.3 to 0.7) never by more than it would uncapped.
- **Below the cap, nothing changes.** Errors small enough to need less than the cap get exactly the tuned frequency and damping.
- **Everything counts against it,** gravity compensation and `Feedforward` included. When the output is over the cap, the feedback is scaled back first: the feedforward is kept in full while it fits, so a hovering body moving sideways keeps all its lift and holds its altitude. Only a feedforward larger than the cap is itself scaled down. So a body whose engine can't carry its weight pushes up with all it has and sinks at the shortfall, and one that catches extra weight (or a harder push than its cap) is overpowered and drifts, then recovers if it can.
- **3D torque** is capped on the torque the body's own inertia turns the output into, and the approach plans with the deceleration the cap allows about the axis the body is turning on, `MaxTorque / |I·n| − |Feedforward|` (`|I·n|` is more than the inertia about that axis when it isn't a principal axis). Locked axes play no part.
- **In code,** the backends call the `PdControl2D` / `PdControl3D` overloads that take the body's mass (and inertia); the overloads without them are unlimited. The maths is Propulsion Core's `PdLimits`.
- **Outside ECS,** any code calling Propulsion Core's `StablePd` can cap its output the same way: see the core's README, **PdLimits**. The MonoBehaviour package (`com.yohash.propulsion`) has no limits yet.

**In depth:** [How the force and torque limits work](Documentation~/force-and-torque-limits.md) walks through each step with diagrams, and has a ledger of every approximation the controller makes, what the best case would be, and what each one costs.

## Units and conventions

- World space, metres, seconds, **radians** and radians per second. Unity's 2D physics reports angular velocity in degrees per second; the backend converts it, so everything on these components is radians.
- Positions are the body's **centre of mass**. For shapes centred on the GameObject this is its position; for offset shapes, starting `AtRest` takes care of the difference.
- 2D rotation is about Z, counter-clockwise.
- 3D orientations are world-space unit quaternions, and 3D angular velocities are **world-space** vectors in rad/s. Unity Physics stores a body's angular velocity in its inertia frame; the backend converts it.

## ECSPhysics2D backend details

- **Timestep:** `PhysicsWorldSingleton.FixedDeltaTime`, the `dt` ECSPhysics2D simulates its worlds with. It can differ from the fixed-step group's `Time.DeltaTime`.
- **Sub-steps:** read per body from the live physics world it belongs to, so several worlds with different sub-step counts are handled.
- **Schedule:** `Propulsion2DSystemGroup` is in `FixedStepSimulationSystemGroup`, after `BuildPhysicsWorldSystem`, `ShapeCreationSystem` and `CompoundShapeBuilderSystem`, and before `PhysicsSimulationSystem`. It runs `PdTargetVelocity2DSystem`, then `PdTargetInitialization2DSystem` (controllers starting at rest take their targets from the body), then `PdPosition2DSystem` and `PdRotation2DSystem`. Initialisation comes after derivation so that, with a system writing the target every step, the jump from the body's pose to the written target is never read as a velocity.
- **Sleeping bodies** stay asleep while either the controller's feedback (its response to position and velocity error) or the net acceleration they'd feel (its output plus gravity) is negligible. So a body at rest on its target stays asleep whether it's hovering with gravity compensated, resting on the ground without it, or hanging at its sag. Moving its target wakes it. This is judged without `MaxForce`, so a body whose engine can't lift it, resting on its target, isn't woken every step.
- The systems run on the main thread, as ECSPhysics2D's own force systems do.

## Unity Physics backend details

- **Timestep:** the fixed-step group's `Time.DeltaTime`, the `dt` Unity Physics simulates with.
- **Sub-steps:** gains are solved for 1, whatever `PhysicsStep.SubstepCount` is, and the velocity the position controller works with has the per-sub-step gravity term taken out (see [How the forces combine](#how-the-forces-combine)).
- **Impulse writers** (pushes, explosions, wind) belong after `Propulsion3DSystemGroup` and before `PhysicsSystemGroup`; target writers before the group.
- **Schedule:** `Propulsion3DSystemGroup` is in `FixedStepSimulationSystemGroup`, before `PhysicsSystemGroup`. It runs `PdTargetVelocity3DSystem`, then `PdTargetInitialization3DSystem`, then `PdPosition3DSystem` and `PdRotation3DSystem`, in the same order as 2D, for the same reason.
- **Mass and inertia** come from `PhysicsMass`, with the body's uniform scale applied as Unity Physics applies it. Bodies with infinite mass or inertia are left alone, and locked rotation axes get no torque.
- **Centre of mass:** the body's `LocalTransform` plus `PhysicsMass.CenterOfMass`. Unity Physics bodies don't sleep, so there's no sleep handling.

## Sample

**PD bodies 2D (ECSPhysics2D):** import it from the package's **Samples** tab. Five bodies under gravity, started both ways:

- a box starts `AtRest`, holds its pose and is kicked off-centre every 3 seconds;
- a box is launched along a circle and starts `WithTarget` with the same motion, so it's on its target from the first frame, then follows it with derived target velocities;
- a box starts `AtRest`, holds against a constant wind force and snaps its heading;
- a missile is launched at 9.2 m/s and starts `WithTarget`, so its controller takes over from the launch without stopping it. Its soft gains let the launch carry it up in an arc (peaking around 12 m/s) before it hovers 1.2 m above the circling box. That's close enough to clip the box on the way up and about once a lap after that; each hit knocks it spinning, and it has to fight its way back. A rotation controller keeps it facing the point it's chasing.
- a **lifter**, far left, with a weak engine and motor (`MaxForce` 14 N for its 1 kg, `MaxTorque` 0.3 N m). Every 4 seconds its target jumps 5 m and its heading 90 degrees; its stiff gains ask for far more than it has, so it climbs and turns as hard as it can, and brakes in time to arrive without overshooting.

Open `PdBodies2D.unity`, enable **ECS Physics 2D > Debug Draw Enabled**, and press Play.

**PD bodies 3D (Unity Physics):** the same five bodies in 3D: a box kicked off-centre, a box launched around a horizontal circle, a box holding against a steady wind while snapping its heading, a missile launched in motion that chases the point above the circling box, and the capped lifter. The bodies are drawn with Unity Physics' debug display (collider outlines), so no render pipeline or Entities Graphics is needed. Open `PdBodies3D.unity`, turn on **Gizmos** in the Game view, and press Play. (The debug display only draws bodies with a `LocalToWorld`. Baked bodies have one; the sample's bodies are created in code, so it adds it. Do the same for bodies you create in code and want to see.)

## Tests

- **`yohash.propulsion.entities.tests.editor`** needs no physics package. It covers:
  - the gains cache;
  - the control functions under Box2D's sub-stepped integrator (exact poles, gravity, offsets under other forces, the angle wrap);
  - target initialisation and the `AtRest` / `WithTarget` helpers;
  - target-velocity derivation, including teleport resets and starting in motion;
  - force and torque limits: never above the cap, overshoot under 2% across frequencies and caps (where a plain clamp overshoots by over 50%), underdamped no worse than uncapped, unchanged below the cap, lift kept on a sideways move, a weak engine sinking at its shortfall, moving targets, and 2D and 3D turns (tilted inertia, locked axes).
- **`yohash.propulsion.entities.tests.editor`** also covers the 3D controllers, derivation and initialisation: exact poles, the shortest turn, quaternion sign flips and the per-step-writer order.
- **`yohash.propulsion.entities.tests.unityphysics`** compiles only with Unity Physics installed. It measures frequency and damping in the engine for position (also with `SubstepCount` = 2) and for rotation (unequal and tilted principal axes), and checks gravity and gravity factors, the body's own damping adding to the controller's, other impulses, infinite-mass bodies, initial conditions, the system order, and force and torque limits (a capped step and turn, a weak engine sinking, a push overpowering the cap).
- **`yohash.propulsion.entities.tests.physics2d`** compiles only with ECSPhysics2D installed. It runs the backend in a real Entities world against Box2D v3. It measures frequency and damping in the engine, and checks gravity compensation, forces combining with ECSPhysics2D's own `PhysicsForce`, sleeping, moving-target tracking, bodies starting at rest (offset shapes, spawned moving, re-holding), followers launched in motion, and force and torque limits.

To run them from the package, add it to your project's `testables`:

```json
"testables": ["com.yohash.propulsion.entities"]
```

## License

MIT. See [LICENSE.md](LICENSE.md) and [Third Party Notices.md](Third%20Party%20Notices.md).
