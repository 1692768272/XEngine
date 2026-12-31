# XEngine patches to bepuphysics2

Every local modification to `BepuUtilities/` and `BepuPhysics/` is recorded here so a version bump can be
replayed deliberately. Each change is marked in the source with an `XENGINE:` comment, and every modified
file says so in its first line (Apache-2.0, section 4b). `rg "XENGINE:" BepuUtilities BepuPhysics`
enumerates the live patch set and can be cross-checked against this file.

Baseline: commit `29ed4668` (`2.5.0-beta.24`). See `README.md` for the way to extract the patches as a diff.

## Conventions

- Patches are **additive** where possible and keep upstream call sites compiling.
- "Upstreamable" marks a patch that is generally useful and could be offered upstream; "XEngine specific"
  marks one that only makes sense for this engine's semantics.
- With patches 1 to 7, a scene of convex shapes, joints and a static mesh that uses neither the gear motor nor
  sleeping gives the same positions as upstream, bit for bit, with one and with eight threads (614 bodies, 600
  steps). Patch 8 changes how contacts slide, so positions differ from the first sliding contact on.

Patch 15 changes one method of `BepuUtilities/`. All other patches are in `BepuPhysics/`.

## Patch log

### 1. Gear motor applies the corrective impulse

- **Files**: `Constraints/AngularAxisGearMotor.cs`
- **Motive**: `AngularAxisGearMotor` did nothing useful. `Solve` applied `accumulatedImpulses` instead of
  `csi`, on top of the warm start that had already applied it, so the velocities swung around instead of
  reaching the ratio. The gear joint is built on this constraint.
- **Shape of change**: one argument.
- **Result**: `wB / wA` equals `VelocityScale` from the first step on, and both speeds match the exact
  solution of the one-row problem (error below 1e-6). With a torque limit the driven body gains exactly
  `limit * t / I`.
- **Upstreamable**: yes.

### 2. Argument order in the local bounds of a spinning body

- **Files**: `BoundingBoxHelpers.cs` (`ExpandLocalBoundingBoxes`)
- **Motive**: the call to `GetAngularBoundsExpansion(speed, dt, radius, maximumExpansion)` passed
  `(speed, radius, maximumExpansion, dt)`. The expansion was therefore clamped to `dt` meters, and children
  of a spinning compound or mesh were not found until the other body already touched them. Example: 5 m from
  the axis at 10 rad/s and 60 Hz the box grew by 0.017 m, the motion is 0.832 m.
- **Shape of change**: the arguments of one call.
- **Affects**: only pairs in which the compound or mesh (the B side) has an angular velocity. They get more
  child tests and earlier speculative contacts.
- **Upstreamable**: yes.

### 3. Tuple conversion of SolveDescription

- **Files**: `SolveDescription.cs`
- **Motive**: `(iterationsPerSubstep, substepCount)` was converted with both numbers swapped.
- **Shape of change**: the arguments of one call.
- **Affects**: code that passes a tuple. The package itself uses the constructor.
- **Upstreamable**: yes.

### 4. Separate sleep thresholds and longer sleep delays

- **Files**: `BodyDescription.cs`, `BodyProperties.cs`, `BodySet.cs`, `PoseIntegrator.cs`
- **Motive**: `Rigidbody3D` has one threshold for linear and one for angular speed, and a sleep delay in
  seconds. Upstream has one threshold for `|v|^2 + |w|^2` and counts time steps in a byte, which ends at
  4.25 s at 60 Hz.
- **Shape of change**: `BodyActivityDescription` and `BodyActivity` get `AngularSleepThreshold` (squared
  speed, like `SleepThreshold`). A body counts as slow when `|v|^2 <= SleepThreshold` and
  `|w|^2 <= AngularSleepThreshold`. `MinimumTimestepCountUnderThreshold`, `MinimumTimestepsUnderThreshold`
  and `TimestepsUnderThresholdCount` are `ushort` (18 minutes at 60 Hz). `BodyActivity` grows from 8 to 16
  bytes.
- **Source compatibility**: the constructor `(float, ushort = 32)` accepts every call of the old
  `(float, byte = 32)`, the conversion from `float` and `GetDefaultActivity` set both thresholds to the same
  value. The new constructor `(float, float, ushort)` has no default for the count: otherwise
  `(float, int)`, which does not compile, would compile and take a step count for an angular threshold. Code
  that reads one of the counters into a `byte` needs a cast. Code that only writes
  `body.Activity.SleepThreshold` leaves the angular threshold as it was; a negative value in either field
  still keeps the body awake.
- **Behaviour with the old constructor**: slightly more willing to sleep than upstream, because the two
  squared speeds are compared one by one and no longer as a sum.
- **Checked, not changed**: `BodyReference.Activity` (returns the struct by reference), `IslandAwakener` and
  `IslandSleeper` (copy the whole struct, the awakener resets the counter), `BodySet.RemoveAt` and
  `InternalResize` (copy the whole struct). No vectorized gather reads `BodyActivity`.
- **Upstreamable**: the wider counters yes; the second threshold is a matter of taste upstream.

### 5. Predicted motion of compound children

- **Files**: `Collidables/Compound.cs` (`AddChildBoundsToBatcher`, also used by `BigCompound`)
- **Motive**: the speed that a child gets from the rotation of its parent is limited, because a child cannot
  move further than its distance from the centre. Upstream compared the *speed* with that distance instead of
  the *motion in one step*. Every compound that turns faster than 1 rad/s therefore got bounds and a
  speculative margin that were too small, and pairs were missed before patch 2 could matter.
- **Shape of change**: the squared speed is multiplied by `dt^2` before the comparison. The scaling below it
  is unchanged; it now limits the motion in one step to the radius and acts from 1 rad per step on.
- **Evidence**: a kinematic compound with a 0.2 m box at the end of a 5 m arm, 10 rad/s, 60 Hz, sweeps past a
  resting sphere of 0.1 m radius; 200 different phases of the arm. Hits: upstream 52, patch 2 alone 74, patch
  5 alone 52, both 200.
- **Affects**: compounds that turn faster than 1 rad/s. 1000 tumbling compounds had 4 % more pairs and took about
  2 % longer per step (best run, 3.77 against 3.68 ms).
- **Upstreamable**: yes.

### 6. Double sided meshes

- **Files**: `Collidables/Mesh.cs`, `CollisionDetection/MeshReduction.cs`,
  `CollisionDetection/CompoundMeshReduction.cs`, `CollisionDetection/CollisionTasks/ConvexMeshContinuations.cs`,
  `CompoundMeshContinuations.cs`, `MeshPairContinuations.cs`
- **Motive**: upstream triangles only collide from the front. A placed mesh collider of the built-in physics
  collides from both sides, and scenes rely on it. Baking every triangle twice works, but doubles memory, costs
  about 10 to 40 % more time on mesh contacts, and the back facing twin of a triangle can create a contact when an
  edge slides over it.
- **Shape of change**: `Mesh.DoubleSided`, false by default. When set, the triangles collected for a pair are wound
  towards the centre of the other shape before they are tested and before the reduction looks at them. Ray tests try
  both windings. Between two meshes the triangles of A keep their winding.
- **Evidence**: resting, sliding and rolling bodies on a flat and on a hilly grid move bit for bit like on a one
  sided mesh. Sliding a 0.2 m box over the edges of a 0.5 m grid at 5 m/s: spin 0.002 rad/s with the flag and
  one sided, 0.14 rad/s with both windings baked. A body that comes from behind is stopped.
- **Affects**: nothing while the flag is off, except one comparison per pair and one per ray hit candidate.
- **Upstreamable**: as an option, yes.

### 7. Sweeps against meshes and compounds

- **Files**: `CollisionDetection/SweepTasks/ConvexCompoundSweepOverlapFinder.cs`,
  `CompoundPairSweepOverlapFinder.cs`, `ConvexHomogeneousCompoundSweepTask.cs`
- **Motive**: the children a sweep may hit are found by sweeping a box along `velocity * maximumT`, but the length of
  that sweep was passed as `maximumT` instead of 1. For durations below 1 most of the path was not looked at:
  continuous collision detection against meshes and compounds never found anything at 60 Hz, and shape casts shorter
  than 1 missed. Longer ones only looked too far. Next to it, the filter for a single triangle was asked with the
  two child indices swapped, so it always decided about triangle 0.
- **Shape of change**: one argument in two calls, and the order of two arguments in a third.
- **Evidence**: a sphere of 0.1 m radius at 40, 100 and 300 m/s against a 0.1 m thick mesh wall. Upstream passes
  through at every speed, patched it stops at the surface.
- **Upstreamable**: yes.

### 8. Friction of sliding contacts points against the motion

- **Files**: `Constraints/Contact/TangentFriction.cs`, `TangentFrictionOneBody.cs`
- **Motive**: contacts on meshes and compounds each carry their own friction. The impulse that would stop such a
  contact point is not parallel to its velocity, because the body also turns, and upstream only scales that impulse
  down to the friction limit. The contacts at the corners of a sliding box then push partly sideways against each
  other: a box on a mesh got 0.45 instead of 0.5, whatever the angle, speed, substep or iteration count.
- **Shape of change**: when the limit is exceeded, the step is taken along the velocity, scaled with the smaller
  eigenvalue of the effective mass, so the impulse converges to the full friction force straight against the motion.
  Contacts that hold are solved as before.
- **Evidence**: measured deceleration of a box sliding on a flat mesh, friction 0.5: 0.4495 before, 0.4994 after
  (4 iterations), 0.5000 (16 iterations or 8 substeps). A box on a box keeps 0.5000.
- **Upstreamable**: yes.

### 9. Triangle meshes that have just passed through each other

- **Files**: `CollisionDetection/CollisionTasks/TrianglePairTester.cs`, `MeshPairOverlapFinder.cs`,
  `MeshPairContinuations.cs`, `Collidables/Mesh.cs`
- **Motive**: triangles have no thickness. Once two of them have crossed by any amount, the tester took them for
  separated on the wrong side and the backface test dropped the contact; the search for candidates did not even find
  flat triangles that had passed each other. Neighbouring triangles usually still held the bodies apart, but two equal
  meshes stacked exactly on top of each other fell through.
- **Shape of change**: triangles that face each other count as overlapping up to 5 mm, or a hundredth of the size of
  the smaller one if that is less. The candidate search looks that much further. For double sided meshes the side of a
  triangle that close is taken from the winding of the other mesh instead of its position, except when the middle of
  the other mesh lies between the two triangles: that is the far face of a thin plate which has not passed.
- **Evidence**: one box made of triangles on another equal one, with 0, 0.1, 10 and 100 mm offset, free and with locked
  rotation, one and double sided: all 32 pairs rest at the right height, 16 of them fell through before. Plates of 2 to
  20 mm put on a double sided grid from 0 to 100 mm above it: 90 of 360 fall through, 72 of them from 100 mm; 101
  before. An open box put over a double sided plane: 0 of 240 fall through, 240 before.
- **Limits**: use convex shapes for moving bodies. The patch only covers what the speculative margin lets through, so
  the world gives pairs of triangle meshes a margin as long as their motion: of 294 tori that hit a double sided mesh
  at 8 m/s none passes then, 3 do with the margin of other pairs. Plates of 2 to 3 mm can fall through a double sided
  mesh from 1 cm on. Exactly aligned stacks of three or more boxes made of triangles still sink into each other.
- **Affects**: all pairs of two triangles, that is mesh against mesh and also mesh triangles inside compounds (bodies
  with a mesh collider and other colliders). The wider candidate search and the choice of the side apply only to mesh
  against mesh.
- **Upstreamable**: yes, with a configurable depth.

### 10. Leftover contacts on the inner edges of triangle surfaces

- **Files**: `CollisionDetection/MeshReduction.cs`
- **Motive**: a contact on an edge whose normal points into the face next to it is removed, unless its triangle was
  itself used to remove another one. Then only the normal is corrected, and the contact stays on the edge, beside the
  one below the shape. For a rolling ball the edge moves towards it, so the contact lifts it: 0.2 to 0.3 m/s at 8 m/s
  on a flat grid, at about every third edge.
- **Shape of change**: such a contact is removed as well if the triangle that blocks it is not blocked itself and has a
  contact; triangles that were only looked up in the mesh have none. Two triangles that block each other, the wedged case the correction is meant for, are treated as before.
- **Evidence**: ball with 0.5 m radius rolling over a flat grid of 0.5 m cells, fastest vertical speed in 200 steps:
  0.14 m/s at 2 m/s and 0.34 m/s at 8 m/s before, below 0.0001 m/s after. Boxes, capsules and cylinders move as before
  or more smoothly, and 3000 bodies dropped on a hilly mesh stay on it.
- **Affects**: contacts with meshes and height fields.
- **Upstreamable**: yes.

### 11. Rays at the edges of triangles

- **Files**: `Collidables/Triangle.cs` (`RayTest` for one ray)
- **Motive**: a ray aimed at an edge or corner that several triangles of a mesh share could miss all of them, because
  each triangle rounds the position of the edge in its own way. Ground checks and bullets fell through the mesh.
- **Shape of change**: the barycentric coordinates may be negative by a millionth of the distance to the ray's origin.
  That widens a triangle by less than what rounding moves its edges.
- **Evidence**: 160000 rays aimed at the inner edges and corners of flat and hilly grids, upright and turned. Upstream
  loses between 0 and 9 % of them depending on the case, patched none.
- **Affects**: rays against meshes and triangles, except the batched wide version. One square root per candidate that
  the ray passes in the right direction.
- **Upstreamable**: yes.

### 12. Meshes that go on beyond their border

- **Files**: `CollisionDetection/MeshReduction.cs`, `CompoundMeshReduction.cs`,
  `CollisionDetection/CollisionTasks/ConvexMeshContinuations.cs`, `CompoundMeshContinuations.cs`,
  `MeshPairContinuations.cs`
- **Motive**: contact reduction recognizes an inner edge by the triangle on its other side. Large worlds are made of
  several height fields side by side, and there that triangle belongs to another static. So the border was a free edge,
  and what slid or rolled across it from the next tile was stopped or thrown up.
- **Shape of change**: an optional function, null for meshes, that says whether a contact with a given normal is on a
  border behind which the surface continues. If no triangle blocks such a contact, its own triangle does: a contact that
  does not touch is removed, another one gets the normal of the triangle. Which borders these are is decided in
  `Runtime/Shapes/HeightfieldContacts.cs`.
- **Evidence**: boxes, balls, capsules, cylinders, hulls and compounds at 3 and 15 m/s across the border of two and the
  corner of four height fields, flat and on a slope: up to 6 m/s upwards and up to all of the speed lost before, at most
  0.01 m/s either way after, like on a single height field. A border that is a fifth of a body's height or more above
  the ground in front of it still stops the body.
- **Affects**: nothing but height fields.
- **Upstreamable**: yes, as an option.

### 13. Rays at long thin capsules and cylinders

- **Files**: `Collidables/Capsule.cs`, `Collidables/Cylinder.cs` (`RayTest` for one ray)
- **Motive**: the discriminant `b * b - a * c` is a small difference of numbers as large as the squared length. For a
  length of a thousand radii and more it has no digits left: rays at the middle missed, others that passed beside the
  shape hit, and the normal pointed anywhere.
- **Shape of change**: the distance to the axis is taken from the point of the ray that is nearest to it, and compared
  with the radius. The normal comes from the same numbers. The same for the round ends of the capsule.
- **Evidence**: 58000 rays at the side and the ends, compared with a solution in double precision, radius 1 to 10 cm,
  length 5 to 200 m: 51 wrong answers and a distance off by up to 15 mm before, none and 0.013 mm after.
- **Affects**: rays against capsules and cylinders, except the batched wide versions.
- **Upstreamable**: yes.

### 14. Bounds of a static that wakes bodies when it moves

- **Files**: `Statics.cs` (`ApplyDescription`)
- **Motive**: the index of the static in the broad phase was read before the sleeping bodies around it were woken. They
  leave the tree of the statics then, and its last leaf, which can be this static, takes a free place. The new bounds
  were written to a leaf that no longer existed, so rays and bodies went through the static until it moved again.
- **Shape of change**: the index is read again, as `SetShape` does.
- **Evidence**: a door that is moved against sleeping crates, 200 random layouts: no ray found it in 86 of them before,
  in none after.
- **Upstreamable**: yes.

### 15. Small angles of welds, servos and hinges

- **Files**: `../BepuUtilities/QuaternionWide.cs` (`GetAxisAngleFromQuaternion`), `Constraints/TwistServo.cs`
  (`ComputeCurrentAngle`)
- **Motive**: the angle was the arc cosine of a number close to 1. In single precision its smallest step there is
  7e-4 radians for a quaternion and 3.5e-4 for two axes. Welds, angular servos and twist servos turned that step into a
  speed, more with every substep: a beam of welded boxes shook at up to 0.5 m/s for ever and never fell asleep.
- **Shape of change**: where the sine is below 0.1, the angle comes from the sine, with one term of its series. The error
  of that is below 1e-6 radians.
- **Evidence**: two and three boxes of 2 m welded to the world, 1 to 8 substeps: awake after 25 s in 6 of 10 cases
  before, all asleep after 2 s now. A hinge held at 180 degrees is off by 0.003 instead of 0.04 degrees.
- **Affects**: `Weld`, `AngularServo`, `OneBodyAngularServo`, `TwistServo` and `TwistLimit` close to their target.
- **Upstreamable**: yes.
