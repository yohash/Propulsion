# How the force and torque limits work

This page walks through what a controller does when it has a `MaxForce` or `MaxTorque`, and lists every place where it departs from the best physically accurate response.

**In short:** below the cap, a controller is exact for the physics engine's integrator. Above it, the cap keeps the feedforward exactly and plans its braking with two simplifications:

- a **conservative** braking budget, which makes some moves slower than they could be;
- a deliberate **20% margin**.

Everything else that approximates is listed in [the ledger](#the-ledger).

The maths is Propulsion Core's `PdLimits` (in the core since 0.2.0), so it applies to any `StablePd` controller; this package wires it to the physics engines. The core's README shows how to call it directly.

Figures are for a 1 kg body with a 14 N engine (the samples' lifter) unless stated, as of 0.3.0.

## The control step

Each physics step, for each controlled body:

1. **Read the body.** Mass, inertia, centre of mass, velocity and gravity come from the engine every step. *Exact.*
2. **Compute the uncapped output.** The stable PD from Propulsion Core, with K and D solved for the engine's sub-stepped integrator. Its output is `a = ff + fb`, a feedforward plus a feedback. *Exact for the integrator, with three approximations of its own (see the ledger).*
3. **Limit the approach speed.** Command no faster than the cap can still stop from. *Conservative.*
4. **Cap the output.** Keep the feedforward, and scale the feedback to fit. *Exact.*
5. **Apply.** A force into Box2D's accumulator, or an impulse into Unity Physics' velocity. *Exact.*

With no cap (`MaxForce` or `MaxTorque` 0), steps 3 and 4 are skipped, and the output is exactly the uncapped controller's.

## The cap keeps the feedforward

The cap is a circle of radius `a_max = MaxForce / mass` around zero acceleration. The output starts at the feedforward's tip: for a hovering body, 9.81 m/s² straight up. The feedback reaches out from there.

![A 5 m sideways move. Scaling the whole output to the cap leaves 0.63 m/s² of lift; scaling only the feedback keeps all 9.81, with 9.99 m/s² left for the move.](images/cap-clamp.svg)

When the output is over the cap, only the feedback is shortened, until the output touches the circle:

```
|ff + s·fb| = a_max,   s in [0, 1]
s = (√(b² − a·c) − b) / a
a = |fb|²,   b = ff·fb,   c = |ff|² − a_max²
```

- **When the feedforward fits** (`c < 0`), there is exactly one positive root.
- **When the whole output already fits,** `s = 1` and nothing changes.
- **When the feedforward alone exceeds the cap,** it is scaled down to the cap on its own, and the feedback gets nothing. That's how a weak engine sinks at its shortfall.

For 3D rotation, the same solve runs on torques: the feedforward and the feedback are each turned into a torque with the body's inertia, and `s` is solved against `MaxTorque`.

Scaling the whole output instead would also scale away the gravity compensation. Before release, on the 5 m sideways move above, that made the body sink 0.585 m in Box2D. `ACappedSidewaysMoveKeepsItsLift` checks that it now holds its altitude in both engines.

## The approach limit and its braking budget

**Why it's needed.** Clipping a stiff controller's output makes it brake too late. On a 10 m step, critically damped at 2–6 Hz with caps of 2 and 10 m/s², a plain clamp overshoots by 60–93%.

**The rewrite.** The PD law can be written as a velocity command:

```
a = ff + D·(v_cmd − ė),   v_cmd = −(K/D)·e
```

That's the same as `ff − K·e − D·ė`.

**The limit.** The commanded speed is limited to what the braking budget can still stop from, with a 20% margin:

```
|v_cmd| ≤ √(2 · 0.8 · a_brake · |e|)
```

When the limit isn't active, the output is unchanged. At the moment it switches on, the two forms agree, so the output never jumps.

**The budget.** `a_brake = a_max − |ff|`: the dashed circle below.

![The braking available from the feedforward's tip, by direction: 4.19 m/s² to stop a descent, 9.99 sideways and 23.8 to stop a climb. The plan assumes 4.19 in every direction.](images/braking-budget.svg)

That is the true budget only when braking a descent. In any other direction the body can brake harder. The true budget in direction `u` is the distance from the feedforward's tip to the cap circle:

```
a_brake(u) = −ff·u + √((ff·u)² − |ff|² + a_max²)
```

Using one value for every direction is safe but slow. In an offline model of the controller (continuous-time gains, 3 Hz, critically damped, Box2D's 4 sub-steps), the time to come within 1% of a 5 m step and stop is:

| Move | Now | Direction-aware budget | Time-optimal bound |
|---|---|---|---|
| Sideways | about 1.98 s | about 1.45 s | 1.41 s |
| Climb | about 2.30 s | about 1.68 s | 1.68 s |
| Drop | about 1.77 s | about 1.77 s | 1.68 s |

The bound is bang-bang: full thrust, then full braking, arriving exactly. Planning with 100% of the budget instead of 80% overshoots by about 3%, and settles no sooner.

### In 3D rotation

The approach plans with `MaxTorque / |I·n| − |Feedforward|`, where `n` is the axis of the error: the deceleration the cap allows about `n`, minus what the feedforward uses, as in the linear case. Decelerating about `n` at rate `α` takes a torque of `α·|I·n|`. That is more than the inertia about `n` (`nᵀI n`) whenever `n` isn't a principal axis.

Before release the plan used `nᵀI n`, which over-promised braking. The 20% margin hid this up to a ratio `|I·n| / nᵀI n` of 1.25 (= 1/0.8). Beyond that, turns overshot by up to 35% on elongated bodies.

![Overshoot of 72 capped 2.5 rad turns about random axes on three bodies, against how far the turn axis is from principal: up to 35% planned with nᵀI n, at most 0.04% with |I·n|.](images/turn-axis-overshoot.svg)

`ATurnOffThePrincipalAxesBrakesInTime` covers 36 skewed axes on three inertias, up to 1 : 25.

## The ledger

Every place the control step departs from the best physically accurate response, roughly in the order the step runs. The kinds are:

- **Exact:** matches the engine;
- **Conservative:** safe, but slower than possible;
- **Approximation:** close, with a known error;
- **Design choice:** deliberate behaviour you might want differently.

| Where | What we assume | Best case | Effect | Kind |
|---|---|---|---|---|
| Gains (`StablePd.Gains`) | The engine integrates with semi-implicit Euler, the force held across its sub-steps. | The same: that is how Box2D and Unity Physics integrate. | The requested frequency and damping, measured in both engines. | Exact |
| Mass, inertia, gravity | Read from the engine each step. Unity Physics' per-sub-step gravity is corrected: `G·dt·(N−1)/(2N)`. | The same. | Holds a hover to under 1 mm at any sub-step count. | Exact |
| The cap | Keeps the feedforward, and shortens the feedback to fit. | The same. | Holds altitude on sideways moves. | Exact |
| Other forces | Contacts, pushes and wind aren't modelled; the controller sees only their effect on the body. | Feed known ones forward with `Feedforward`. | A steady push settles `F/(mK)` off target: the intended spring. | Design choice |
| Derived target velocity | Backward difference of the target, each step. | The target's true velocity and acceleration. | One step late on speed changes; exact for steady motion. | Approximation |
| 3D rotation error | The error's rate is `ω − ω_target`. | The rotation vector's true rate, which differs from ω at large angles. | Exact as the error shrinks; the core predicts the error on the rotation manifold to soften it. | Approximation |
| Gyroscopic torque | Left out (`ω × Iω`). | Real rigid bodies precess. | Matches Unity Physics, which leaves it out too; would matter for fast-spinning bodies. | Approximation |
| Braking budget | `a_brake = a_max − \|ff\|` in every direction. | The distance from the feedforward's tip to the cap circle, by direction. | Sideways moves and climbs about 37% slower; drops unchanged. | Conservative |
| Braking margin | Plan with 80% of the braking budget. | 100%, with perfect knowledge. | Sideways moves and climbs 5–8% slower; at 100% they overshoot about 3% and settle no sooner. | Design choice |
| 3D turning inertia | `MaxTorque / \|I·n\|` about the turn axis `n`. | The same. | Under 0.04% overshoot across random axes. | Exact |
| Constant during braking | The feedforward, gravity and outside forces stay as they are until the body stops. | Plan with their future values. | A decelerating target, a push or a contact eats into braking; the margin absorbs small ones. | Approximation |
| Approach geometry | Only the commanded speed along the error is limited; sideways velocity is damped, not planned. | A time-optimal path in 2D or 3D. | Not measured: an arrival that starts with sideways velocity isn't planned. | Approximation |
| Saturated feedback | Shortened, keeping the PD's direction. | Time-optimal thrust allocation. | Not measured alone. With a direction-aware budget, a sideways move would arrive within 3% of the bang-bang bound. | Design choice |
| Overloaded feedforward | If `\|ff\| > a_max`: all thrust to the feedforward, none to the feedback. | A split would keep some steering. | A sinking body can't steer sideways while overloaded. | Design choice |
| 3D torque budget | One budget for the torque vector's length. | Some motors have a limit per axis. | A real per-axis motor may be stronger than modelled. | Design choice |
| Damping 0 | No approach limit (it needs D > 0); a plain clamp. | Plan with K alone. | An undamped capped controller overshoots, as uncapped. | Approximation |
| Sleep check (ECSPhysics2D) | A body whose feedback or net acceleration is under 0.001 (m/s² or rad/s²) is left asleep. | Engine-native wake rules. | A heuristic threshold, judged uncapped. | Approximation |

## Where the numbers come from

| Figure | Source |
|---|---|
| Overshoot under 2% critically damped (1–6 Hz, caps 2–50 m/s²) | `ACappedStepNeverExceedsTheCapAndDoesNotOvershoot`, and `ACappedStepNeverExceedsTheCapAndOvershootsUnderTwoPercent` in Propulsion Core |
| Underdamped (0.3–0.7) never worse than uncapped | `AnUnderdampedCapNeverOvershootsMoreThanUncapped`, in this package and in Propulsion Core |
| Plain clamp 60–93% | `APlainClampWouldOvershoot`, and `APlainClampOvershootsBy60To93Percent` in Propulsion Core |
| Weak engine sinking at the shortfall | `AnEngineThatCantCarryTheWeightSinksAtTheShortfall`, in EditMode and both engines |
| Altitude held on a sideways move | `ACappedSidewaysMoveKeepsItsGravityCompensation`, and `ACappedSidewaysMoveKeepsItsLift` in both engines |
| Off-axis 3D turns | `ATurnOffThePrincipalAxesBrakesInTime` |
| Move times, and the 80% vs 100% margin | An offline model, not a test. Approximate. |
| The 3D sweep and the 35% figure | A one-off sweep during development, before the fix shipped |

The tests are `PdLimitsTests` and `PdLimitsResponseTests` in Propulsion Core's `Tests/Editor`, `PdControlLimits2DTests` and `PdControlLimits3DTests` in this package's `Tests/Editor`, and the two engine test assemblies.

## Possible improvements

- **A direction-aware braking budget.** Using `a_brake(u)` above, with `u` the braking direction, makes sideways moves and climbs from rest about 25–30% faster in an offline model, with overshoot under 0.15%. Used as it is, though, it isn't safe: when the body moves across the approach line, or the controller corrects across it, the brake doesn't push along `u`, and the model overshoots by up to 100%. [Issue #12](https://github.com/yohash/Propulsion/issues/12) has the data and a version that falls back to today's budget in those cases.
- **Limits in the MonoBehaviour package.** `PdLimits` is in Propulsion Core, but `com.yohash.propulsion` doesn't build on the core yet, so its controllers have no limits.
