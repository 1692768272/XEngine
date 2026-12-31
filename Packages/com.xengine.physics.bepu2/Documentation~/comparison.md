# Comparison with the built-in physics

What you can notice after a switch from the built-in physics (Jitter2) to this package. Back to the
[overview](index.md).

- **[doc]** marks a built-in behaviour that contradicts the documentation of the built-in physics. This package follows
  the documentation there.
- Numbers were measured with default settings: 60 Hz, 2 substeps, 8 iterations.
- *(from the code)* marks a built-in behaviour that was read in its source and not measured.

Groups: [the same](#the-same-on-both-sides) · [bodies](#bodies) · [colliders](#colliders) ·
[contacts and events](#contacts-and-events) · [queries](#queries) · [joints](#joints) ·
[character controller](#character-controller) · [wheels](#wheels) · [trigger volume](#trigger-volume) ·
[terrain](#terrain) · [settings](#settings) · [editor](#editor)

## The same on both sides

- All serialized fields and their defaults. This package only adds `MeshCollider.DoubleSided`.
- The center of mass is always the origin of the object. Damping is the share of the velocity that is lost per step.
- The layer collision matrix, ignored pairs, and the rule that joined bodies do not collide. How two materials are combined.
- The order of events in a step. `Stay` also comes in the step of `Enter` and goes on while both sides sleep.
- `MovePosition`, `MoveRotation` and Transform edits are teleports. A platform that is moved like that does not carry what
  stands on it. Give it a velocity instead.
- A child with its own dynamic or kinematic rigidbody does not follow when its parent is moved.
- Angles, distances and motor speeds of a joint are those of the connected body relative to the owner.
- `MinDistance` and `MaxDistance` of a `DistanceLimitConstraint` are relative to `TargetDistance`, although the built-in
  documentation calls them distances.

## Bodies

| Topic | Built-in | This package |
|---|---|---|
| `AddForce`, `AddTorque`, gravity | Act one step late | Act in the next step. A falling body is about 3 % further down after one second |
| `AddTorque` on a sleeping body | Does not wake it. The torque waits until something else does | Wakes it |
| Velocity of a static body | The setter throws | Ignored |
| `Mass` at runtime with a concave Mesh Collider | The setter throws | Works |
| Transform edit in `FixedUpdate`, or in a frame without a step | Overwritten in the same frame | Carried out. Parts you did not edit go on as simulated, interpolation included |
| `Transform.Position` and `Rigidbody3D.Position` both written | The Transform wins | The last one wins |
| Parent of a static rigidbody moves | The picture moves, the collider stays | Both move |
| Scale of a parent changes at runtime | Ignored by bodies below it | Counts |
| Colliders of a disabled `Rigidbody3D` | Disappear from the world | Become static, or join the next enabled rigidbody above |
| `Continuous` modes against a thin mesh wall, 200 m/s | Passes through **[doc]** | Stops at the surface |
| Door of 5 cm that falls on a mesh floor from 4 m, 100 ways of falling | 23 go through, in every mode | 13 go through as `Discrete`, none as `Continuous` |
| `Continuous` modes, first step after setting a velocity | Not protected: a bullet can pass a wall right at the muzzle | Protected |
| `Continuous` modes and bouncing | The ball stops for a step and loses its speed: 60 m/s in, 4 m/s out at bounciness 0.8 | 60 m/s in, 48 m/s out |
| `Continuous`, `ContinuousDynamic` against dynamic bodies | Not swept, or only if both sides ask for it | Swept |
| Balls and lying capsules at rest | Creep on and never fall asleep | Come to rest and fall asleep after `DeactivationTime` |
| A stack of 10 boxes, 20 s without sleeping | Drifts up to 17 cm sideways | Drifts 3 mm |
| Members only here | | `IntegrateInSubsteps`, for forces that are computed in `PreSubStep`. `TryGetBody`, for the body in the simulation |

## Colliders

| Topic | Built-in | This package |
|---|---|---|
| `Center` of a scaled static collider | Scaled twice. The collider is not where its gizmo is | Scaled once, as the gizmo shows |
| `Center` together with `Rotation` | `Center` is not turned. The gizmo turns it | Turned by `Rotation`, as the gizmo shows |
| Child collider of a scaled rigidbody | The child's position ignores the scale of the body | Where you see it |
| Negative scale | Becomes 0.05: the collider is nearly flat | Mirrored |
| Smallest scale | 0.05 | 0.0001 |
| Uneven scale of round shapes | Exact ellipsoid or elliptic capsule | A convex hull that comes within 1 % |
| Cone | Exact | A hull with 16 sides |
| Convex Mesh Collider | All corners | More than 128 corners are simplified. A flat mesh gets 1 cm of thickness |
| Concave mesh, back side | Two-sided if the object is moved, turned or scaled. One-sided if it is at the origin | `DoubleSided`, on by default. Off is right for closed meshes |
| Concave mesh on a dynamic body | Tumbles and slides on a flat floor | Rests. See the [limits](index.md#8-limits-and-known-issues) for two such bodies |
| Sliding and rolling over the inner edges of a mesh | A hull trips and turns over, a ball loses speed | Even |
| Moving a static collider | Taken out and added again, which sends `Exit` and `Enter` | Moved. A contact that goes on sends nothing |
| Changing the layer of a body's collider at runtime | Ignored until the collider is enabled again | Counts from the next step |
| `Bounds`, `CreateShapes`, own colliders | Work | Work. Shapes are described with this package's classes |

## Contacts and events

| Topic | Built-in | This package |
|---|---|---|
| How deep a body rests in the ground | Up to 10 mm | 0.3 mm |
| Sliding down a slope of 35°, friction 0.5 | 23 % too slow | Within 1 % of the formula |
| `Collision.RelativeVelocity` | From after the step, so almost 0 at an impact **[doc]** | From before the impact |
| `Collision.Impulse` | Of the last substep | The same. Divide by the duration of a substep to get the force |
| `OnCollisionEnter` of a bouncing contact | Missing when the bodies part in the same step: about half of the impacts at bounciness 0.5, nearly all at 1 | Always sent |
| Events of a Mesh Collider | One `Enter`, `Stay` and `Exit` per triangle | One per pair of colliders |
| `Exit` when the other side is destroyed | Not sent, although `OnTriggerExit` promises it **[doc]** | Sent. The other collider may be destroyed already |
| Changing `IsTrigger` while something touches | The contact stays: a body goes on resting on a trigger **[doc]** | Counts at once |
| Changing the layer matrix or `IgnoreCollisionBetween` while something touches | The contact stays | Counts at once |
| Changing the values of a material, or `Friction` of a rigidbody | Contacts that exist keep the old values | Counts from the next step |
| Adding a script with callbacks at runtime | Not called until the collider is enabled again *(from the code)* | Called from the next step |
| `BeginCollide` | Raised before the contact is solved: `ImpulseMagnitude` is always 0. Once per triangle of a mesh. The normal is not turned towards the receiver | Raised after the step, once per pair of colliders, with impulse and normal for the receiver |
| `EndCollide` when a body is disabled or removed | Not raised | Raised |
| Collider switched off and on in one frame | `Enter`, `Stay`, then `Exit` | `Exit`, then `Enter` |
| Trigger and static collider, both without a rigidbody | One `Enter` if they overlap when the scene starts and are on different layers | Never reported |
| Receivers of callbacks | Every `MonoBehaviour` | Scripts that derive from `PhysicsBehaviour` |

## Queries

| Topic | Built-in | This package |
|---|---|---|
| `ComputePenetration` | Returns the direction that pushes A deeper into B **[doc]** | Returns the direction that separates A |
| Hits on a Mesh Collider in `RaycastAll`, `*CastAll`, `Overlap*` | One per triangle | One per collider |
| Overlap at the start of a cast | Also reported up to 0.1 mm away, and wrongly for flat casts over large floors: distances are off from 30 m on, and a 120 m floor is hit at once | Only when the shapes really overlap |
| Unlimited distance (`float.PositiveInfinity`) | Error and no hit | Works |
| NaN, zero direction | `RaycastAll`, `Overlap*` and `ClosestPoint` do not check | One error, no result |
| Radius or size of 0 or less | Throws | One error, no hit |
| Penetration depth in `Overlap*` | Not always the shortest way out | The shortest way out per collider |
| Back sides of concave meshes | Depends on whether the object is at the origin | Rays follow `DoubleSided`. Casts and overlaps see both sides |
| Terrain | See [terrain](#terrain) | Like any other collider |
| `hit.Shape` | The Jitter2 shape | The description that `CreateShapes` returned |
| Casting a shape that belongs to a collider | Skips itself | Does not |

## Joints

| Topic | Built-in | This package |
|---|---|---|
| Force and torque of motors | The value times `Substep`: twice as strong by default **[doc]** | N and N·m as entered. Multiply by `Substep` to get the old feel |
| `SpringSettings` (`SpringJoint`, `FixedJoint`, `ConfigurableJoint`) | Too stiff by the factor `Substep`: 2 Hz swings at 2.5 Hz **[doc]** | Frequency and damping as entered. With 2 substeps enter 1.4 times the frequency to get the old stiffness |
| `SpringJoint` with both distances at 0 | Settles at twice the start distance **[doc]** | Keeps the start distance |
| `SpringJoint` with `MinDistance`, `MaxDistance` | The limits are shifted by `MinDistance` **[doc]** | As entered |
| `CharacterJoint` with a swing limit (the default) | Throws, the joint does nothing | Works |
| `ConfigurableJoint` with `Limited` angular motion | Throws, the joint does nothing | Works. The cone opens around the Y axis of the owner |
| `Active` and *Enabled On Start* of hinge, slider, fixed and other composite joints | No effect **[doc]** | Work |
| Joint that is enabled before its connected body | Stays attached to the world | Waits and connects |
| Changing limits, spring or motor at runtime | Often makes the present angle the new zero | Keeps the zero. It changes with anchor, axis or connected body |
| Changing a motor of a sleeping joint | Nothing happens until something wakes it | Wakes it |
| Motor against a limit | Can push through | Stops at the limit, however strong it is |
| Hinge motor on a small body with a long arm | The body orbits too fast: 15 m/s instead of 3 in one test | Turns at the set speed |
| Minimum above maximum | Trembles or throws | The two are swapped |
| Infinite angle limit | Throws | No limit |
| `Impulse` of angle constraints | A number of the solver | N·m·s of the last substep on the connected body |
| Angle or distance outside of its range, for example after the limit was moved | Snaps back | Angles come back with at most 4 rad/s, distances with 4 m/s, or ten times the distance per second when that is more. A soft limit still holds with all of its force. Only a spring with a `Frequency` comes back as fast as it swings |
| Stiffest possible joint | Not limited. Stiff chains can gain energy | Limited to half the substep rate |
| 100 kg on the end of a light chain | Parts by 72 cm | Parts by 2.5 cm |
| Softness and bias of `PointOnLine`, `PointOnPlane` | Bias 0.01 as entered | A bias below 0.05 counts as 0.05 |
| Gizmos | Anchor and axis for some joints | Anchor, axis and limits for every joint. Limits and motor arrows show where the object that can move goes |

## Character controller

| Topic | Built-in | This package |
|---|---|---|
| Standing height | Sinks in by 2 to 4 cm | Exact |
| Walking on a very large collider | Gets stuck: 5 cm in 2 s at 3 m/s on a 120 m box | Walks |
| Walking speed | 1 to 2 % too fast | Exact |
| `TrySetHeight`, `TrySetRadius` | Fail once the controller has sunk in, and inside of triggers | Only solid colliders count |
| Standing on a walkable slope | Slides *(from the code)* | Stays |
| Steps | The result depends on speed and frame rate *(from the code)* | Every step up to `StepSize` is climbed, also narrow ones, up to 30 m/s at 30 to 144 fps |
| Jump at a high frame rate | Can still count as grounded *(from the code)* | Leaves the ground at once |
| Overlap at the start | Freezes | Is pushed out |
| Colliders on the same object or below it | Block the controller | Ignored |
| A platform that rises or sinks | A rising one passes through the controller, a sinking one loses it | Is followed, also while standing still. Downwards up to 5 cm per move |
| Gap or groove a little narrower than the controller | Traps it: it falls faster and faster without moving | Counts as ground, so it can jump out |
| `ControllerColliderHit.Point` | On the controller, where the move began | Where the two touch |
| `ControllerColliderHit.MoveDirection` | Of the whole move | Of the part that hit. For the ground it is straight down |
| Snapping to the ground | Sets no `Below` flag and sends no callback | Does both. A move shorter than `MinMoveDistance` follows the ground without them |
| Callback that moves or disables the controller | Its change is overwritten | The rest of the move is dropped |
| Script that throws in a callback | Ends the move | Logged. The move goes on |
| Disabled inside of a trigger | No `OnTriggerExit` | `OnTriggerExit` |

On both sides the body that moves is a capsule, also when `Shape` is `Cylinder`. The controller is not carried sideways by
platforms and does not push bodies.

## Wheels

| Topic | Built-in | This package |
|---|---|---|
| Braked car on a slope | Creeps: 3.4 m in 5 s at 15° | Holds, also with only the rear brakes |
| Sleeping | A car never falls asleep | Falls asleep. Wakes when a torque, the steering or something around a wheel changes, or a wheel is added or removed |
| Trailer as a child object of the car | Its wheels count as wheels of the car | Has its own wheels |
| Suspension that is too stiff for the step length | Some setups never settle | Softened until it settles |
| Wheel spin under heavy load | Can swing | Stable |
| Triggers under a wheel | Count as ground | Ignored |
| Terrain under a wheel | Missed | Works |
| Interpolated car | Rays start at the drawn position | Rays start at the simulated position |
| Dynamic body under a wheel | Pushed back at once and without limit | Pushed back in the next step, by each wheel with at most 500 m/s² |
| Grip of 0 on a slope | The pull of the slope is still cancelled | Slides |
| Negative or NaN torque | Spreads | Ignored |

## Trigger volume

| Topic | Built-in | This package |
|---|---|---|
| Volume disabled or destroyed in one of its events | Can throw | One `Exited` per `Entered` |
| Subscriber that throws | The rest is not told | Logged. The others are told |
| Mirrored object | Negative size | Works |

## Terrain

| Topic | Built-in | This package |
|---|---|---|
| Source of the heights | `TerrainComponent` of the terrain package | Any component that implements `ITerrainHeightProvider`. With several, the one with the largest grid |
| Rays straight down | Miss | Hit |
| Shape casts and layers | The layer mask is ignored | Respected |
| `Overlap*`, `Check*`, `ComputePenetration`, `ClosestPoint` | Do not know terrain | Include it |
| `OnCollision*`, `OnTrigger*` | Never sent | Sent |
| Layer matrix, ignored pairs | Ignored | Respected |
| Trigger collider of a body | Rests on the terrain **[doc]** | Falls through and reports |
| Friction and bounciness | Those of the rigidbody only | Materials of both sides |
| Ball of 0.5 m, `Continuous`, 100 m/s | 16 of 20 went through | None |
| Body whose center is below the surface | Mostly lost | Pushed out as long as a part of it reaches the surface |
| Rolling over cell edges at 8 m/s | A ball jumps with up to 0.5 m/s | Even |
| Heights changed at runtime | Seen at once | Call `Refresh`, or wait until the collider finds them |
| `GetWorldHeight` | Smoothed height of the terrain data, without the Y scale of the object | Height of the surface that things collide with |
| On a moving rigidbody | Collides | Not supported. Ignored with one error |
| No source of heights on the object | Error, disables itself | Error, but works as soon as one appears |

## Settings

| Topic | Built-in | This package |
|---|---|---|
| Where they come from | `Project Settings > Physics` | The same, or the values of the scene's built-in world if something uses it, until you assign a value on `Physics.World` |
| Fields or properties | Fields | Properties. `Gravity.Y` alone cannot be set |
| `ThreadModel`, `EnableAuxiliaryContactPoints`, `PersistentContactManifold`, `SpeculativeRelaxationFactor` | Used | No effect |
| `RelaxIterations` | In every step | Only in steps in which something overlaps noticeably |
| `SweepVelocityThreshold` | For all continuous modes | For `ContinuousSpeculative` only |
| Threads for few bodies | Used | One thread below 64 awake bodies |

## Editor

| Topic | Built-in | This package |
|---|---|---|
| Handles in the Scene view | Colliders | Colliders, joints, wheels, character controller and trigger volume |
| Edit button in the Scene tools | Below the transform tools | Above them. Missing when the object is also a light, a terrain, a sprite or UI |
| Clicking the transform tool that was already active | Ends editing | Does not. Its key does |
| Place of the panel with the numbers | Remembered | Default place in every session |
| *Fit to Mesh* with a turned collider | Fits the shape as if it was not turned | Encloses the mesh |
| Warnings in the Inspector | None | Joints and wheels that cannot work |
| Debug overlays and counters | *Rendering Debugger* | `Window > Analysis > Physics (Bepu2)`, with velocities as an extra |
| F key on an object without a renderer | Frames the collider | Default distance |
| Language of new labels | Translated | English |
