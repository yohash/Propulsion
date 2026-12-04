# Changelog

All notable changes to this package will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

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
