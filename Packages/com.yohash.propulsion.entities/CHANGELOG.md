# Changelog

All notable changes to this package will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.4.1] - 2026-12-10

Documentation only.

### Documented

- 3D rotation's approach limit: the README, the limits page and `PdControl3D.AngularAcceleration`'s summary now describe it as the deceleration the cap allows about the turn axis, `MaxTorque / |I·n| − |Feedforward|`. They called `|I·n|` "the torque it takes" and left out the feedforward. Behaviour is unchanged.

## [0.4.0] - 2026-12-08

The force and torque limits' maths moves to Propulsion Core 0.2.0, and the limits get their own documentation page.
It contains a breaking API change: see **Migrating from 0.3** below.

### Migrating from 0.3

| 0.3 | 0.4 |
|---|---|
| `Yohash.Propulsion.Entities.PdLimits` | `Yohash.Propulsion.Core.PdLimits`: update Propulsion Core to 0.2.0 first, then add `using Yohash.Propulsion.Core;` |

### Changed

- `PdLimits` moved to Propulsion Core 0.2.0, unchanged, as `Yohash.Propulsion.Core.PdLimits`, so any `StablePd` controller can be capped the same way. Behaviour is identical. Code calling it with `using Yohash.Propulsion.Core;` (which `StablePdSettings` already needs) compiles unchanged; code naming `Yohash.Propulsion.Entities.PdLimits` must switch namespace. Its tests moved with it.
- Requires Propulsion Core 0.2.0: update the core before this package.

### Documented

- [How the force and torque limits work](Documentation~/force-and-torque-limits.md): the capped control step with diagrams, and a ledger of every approximation it makes, the best case, and the cost of each. Linked from the README.
- A plain clamp overshoots by 60 to 93% on the documented 10 m steps, not 50 to 90% as 0.3.0's README said. `APlainClampWouldOvershoot` now checks both ends.

## [0.3.0] - 2026-12-07

Force and torque limits.

### Added

- `MaxForce` on `PdPosition2D` / `PdPosition3D` and `MaxTorque` on `PdRotation2D` / `PdRotation3D`: the strength of the body's engine or motor, in N and N m. 0 (the default) is unlimited, so existing controllers are unchanged.
  - The approach speed is limited to what the capped acceleration can still stop from. On a 10 m step, critically damped, a capped controller overshoots by under 2%, where a plain clamp overshoots by 50 to 90% (2 to 6 Hz, caps of 2 and 10 m/s²). Underdamped (0.3 to 0.7), it never overshoots more than uncapped.
  - The output, gravity compensation and feedforward included, is then limited to the cap by scaling back the feedback, keeping the feedforward while it fits: a hovering body moving sideways holds its altitude, an engine that can't carry its weight sinks at the shortfall, and a push stronger than the cap overpowers it.
  - Below the cap, the output is exactly the uncapped controller's.
  - The 3D torque cap uses the body's principal inertia and axes, and plans its braking with the torque it takes to decelerate about the turn's axis; locked axes play no part.
  - Entities only for now: Propulsion Core and the MonoBehaviour package have no limits yet.
- `PdLimits`, and `PdControl2D` / `PdControl3D` overloads taking the body's mass and inertia. The existing overloads stay unlimited.
- Both backends pass each body's mass and inertia (scaled, in Unity Physics).
- **Max Force** and **Max Torque** in `PdBody2DAuthoring` and `PdBody3DAuthoring`.
- Samples: a capped lifter in 2D and 3D, climbing 5 m and turning 90 degrees every 4 seconds.
- Tests: the limits in EditMode, and in both engines.

### Changed

- ECSPhysics2D: a sleeping body's wake check is judged without `MaxForce`, so a weak engine resting on its target stays asleep.

## [0.2.0] - 2026-12-06

The Unity Physics (3D) backend, alongside ECSPhysics2D.

### Added

- `PdPosition3D` and `PdRotation3D`: drive a 3D body's centre of mass towards a target position, and its orientation towards a world-space quaternion target, the shortest way, with exactly the requested frequency and damping. The rotation's torque uses the body's own principal inertia and axes, so any shape works. Same fields, initial conditions and helpers as 2D: `TargetInitialized` (at rest by default), `AtRest(settings)` and `WithTarget(settings, target, targetVelocity)`, `Feedforward`, and `CompensateGravity` on the position controller.
- `PdPositionHistory3D` and `PdRotationHistory3D` (opt-in, enableable): derived target velocities, the rotation's the shortest way, so a quaternion sign flip isn't a turn. They keep the current target velocity on their first step and after a reset.
- `PdControl3D`, `PdTargetDerivation3D` and `PdTargetInitialization3D`: the engine-neutral functions. A default (all-zero) quaternion target is treated as identity rather than producing NaNs.
- `PdBody3DAuthoring` and its baker: placed next to a standard `Rigidbody` and `Collider`, which Unity Physics bakes. Controllers are baked at rest.
- **Unity Physics backend** (`yohash.propulsion.entities.unityphysics`), compiled only when `com.unity.physics` 1.4.6+ is installed:
  - `Propulsion3DSystemGroup`, before `PhysicsSystemGroup`: derivation, then target initialisation, then `PdPosition3DSystem` and `PdRotation3DSystem`;
  - outputs applied as linear and angular impulses, only ever added to `PhysicsVelocity`, so they combine with every other push;
  - gains solved for the fixed-step `dt` and one sub-step, which stays exact whatever `PhysicsStep.SubstepCount` is;
  - gravity from `PhysicsStep.Gravity` × `PhysicsGravityFactor`; world angular velocity converted from Unity Physics' inertia frame; mass and inertia scaled with the body; infinite-mass bodies and locked rotation axes left alone.
  - Unity Physics applies gravity once per sub-step; the position controller takes the resulting fixed term (`G dt (N − 1) / (2N)`) out of the velocity it works with, so gravity, compensated or not, is exact for any `SubstepCount`.
- Sample: **PD bodies 3D (Unity Physics)**, drawn with Unity Physics' debug display.
- Tests: the 3D controllers in EditMode, and engine tests that measure frequency and damping in Unity Physics, for position (including with 2 sub-steps) and rotation (unequal and tilted principal axes).

### Documented

- A body's own damping (`PhysicsDamping`, or ECSPhysics2D's `LinearDamping` / `AngularDamping`) belongs to the body, like friction, and acts on top of the controller's damping.
- In Unity Physics, impulse writers (pushes, explosions, wind) belong after `Propulsion3DSystemGroup` and before `PhysicsSystemGroup`. A push added before the group is read as the body's own velocity and partly cancelled by the damper, settling a steady push at `F (1 − D dt) / (m K)` instead of `F / (m K)`.

## [0.1.0] - 2026-12-05

The first release: stable PD control for Unity ECS physics bodies, built on `com.yohash.propulsion.core` 0.1.0, with the ECSPhysics2D backend. (The Unity Physics backend follows in 0.2.0.)

### Added

- `PdPosition2D` and `PdRotation2D`: drive a 2D body's centre of mass towards a target position, and its angle towards a target angle (the short way round), with exactly the requested frequency and damping.
  - Outputs are applied as forces and torques, added to the engine's accumulator, so they combine with every other force on the body.
  - `TargetVelocity` / `TargetAngularVelocity` for moving targets, and `Feedforward` for known extra accelerations.
  - `CompensateGravity` cancels the body's gravity (world gravity × gravity scale) exactly.
- Initial conditions: controllers start **at rest** by default. A controller whose `TargetInitialized` flag is false takes its target from the body on its first step (centre of mass and angle, zero target velocity), so bodies hold exactly where they're placed or spawned, whatever their shapes. Two helpers create controllers either way:
  - `AtRest(settings)`, to hold wherever the body is;
  - `WithTarget(settings, target, targetVelocity)`, to use the targets as given, including bodies launched in motion.

  Clearing the flag at runtime re-holds the body wherever it is.
- `PdPositionHistory2D` and `PdRotationHistory2D` (opt-in, enableable): derive the target velocities from the targets' movement each step, with a reset for teleports and snaps. On their first step, and after a reset, they keep the current target velocity, so a follower can start in motion.
- `PdGainsCache`, embedded in each controller: gains are re-solved only when the settings, timestep or sub-step count change.
- `PdControl2D`, `PdTargetDerivation2D` and `PdTargetInitialization2D`: the engine-neutral, Burst-compatible functions the backends call.
- `PdBody2DAuthoring` and its baker: frequency and damping per controller, "Compensate gravity" and "Derive target velocity". Controllers are baked at rest.
- **ECSPhysics2D backend** (`yohash.propulsion.entities.physics2d`), compiled only when `com.ecsphysics2d.core` 0.3.0+ is installed:
  - `Propulsion2DSystemGroup`, scheduled after body and shape creation and before the simulation;
  - `PdTargetInitialization2DSystem`, `PdTargetVelocity2DSystem`, `PdPosition2DSystem` and `PdRotation2DSystem`;
  - gains solved for ECSPhysics2D's `FixedDeltaTime` and each world's sub-step count;
  - angular velocity converted from Unity's degrees per second.
- Sample: **PD bodies 2D (ECSPhysics2D)**: bodies started at rest and in motion, including a missile launched and guided to a moving target, turning to face it and knocked about by the box it chases.
- EditMode tests, plus engine tests that measure frequency and damping in Box2D v3.
