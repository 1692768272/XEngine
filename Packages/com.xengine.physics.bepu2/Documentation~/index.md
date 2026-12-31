# Bepu Physics 2

A second 3D physics engine for XEngine, built on [bepuphysics2](https://github.com/bepu/bepuphysics2). Its
components have the same names, members and serialized fields as those of the built-in physics (Jitter2) and live in
the namespace `XEngine.Bepu2`. The built-in physics stays in the engine. A project can use either one, or both.

Contents: [1 Overview](#1-overview) · [2 Install and switch](#2-install-and-switch) · [3 Examples](#3-examples) ·
[4 Design](#4-why-parallel-components) · [5 Comparison](#5-comparison-with-the-built-in-physics) ·
[6 Settings](#6-settings) · [7 Performance](#7-performance) · [8 Limits](#8-limits-and-known-issues) ·
[9 Debugging](#9-debugging)

## 1. Overview

The package contains rigidbodies, colliders (box, sphere, capsule, cylinder, cone, mesh, terrain), 17 joints and
constraints, a character controller, wheels, trigger volumes, queries, collision callbacks, Scene view handles, a
debugger, and a converter for scenes, prefabs, assets and scripts.

Use it when

- many bodies are awake at the same time: stacks, debris, ragdolls;
- joints have to carry load, or a motor or spring has to act with the force and frequency you typed in;
- fast bodies have to be stopped by meshes and terrain;
- a mesh or terrain has to raise one event per collider, and terrain has to respect layers and materials;
- a character controller walks on large colliders.

Stay with the built-in physics when

- the scene has a few dozen bodies and already works;
- your scripts use Jitter2 types directly (see [members that are missing](#members-that-are-missing));
- you depend on a feature that looks for the built-in components by class (see [section 8](#8-limits-and-known-issues));
- you ship on a platform that nobody has tried yet:

| Platform | State |
|---|---|
| Windows x64 | Runs, in a CoreCLR (JIT) player and in a NativeAOT player |
| Android arm64, NativeAOT | Compiles. Not run on a device |
| Android CoreCLR, Linux, macOS, iOS, HarmonyOS | Not tried |
| Web | Not tried. The code runs single-threaded in a browser |

2D physics is not affected by this package.

## 2. Install and switch

### Install

Install the package from `Window / Package Management / Package Manager`, or add it to `Packages/manifest.json`:

```json
{ "dependencies": { "com.xengine.physics.bepu2": "0.1.0" } }
```

The new components are in the Add Component menu under `Physics (Bepu2)`. Their Inspector titles end in "(Bepu2)".

For terrain collision use `com.xengine.terrain` 0.1.1 or newer. For cameras that avoid colliders of this package use
`com.xengine.camerarig` 0.1.2 or newer.

### Convert

`Tools > Physics (Bepu2) > Convert...` opens the converter. Commit your project first.

1. Pick the direction, *Built-in to Bepu2*, and the scope.
2. Press **Check**. Nothing is written. The report lists what will change and what cannot.
3. Press **Convert to Bepu2**.

| Scope | What it converts | How to undo |
|---|---|---|
| Selection | The selected objects with their children. Objects that belong together are included: everything below a rigidbody, both ends of a joint, whole prefab instances | Ctrl+Z, one step |
| Open scene, or Open prefab | All objects of what is open | Ctrl+Z, one step |
| Whole project | Every scene, prefab and other asset in `Assets` and in embedded packages, and the scripts | **Put originals back** in the same window |

The other items of the menu (`Convert Selection to Bepu2`, `Convert Open Scene to Bepu2`, `Convert Project to Bepu2`, and
the same three *to Built-in*) open the window with that scope and run the check.

- Component order, values, the enabled state, references and prefab overrides stay. In files only class names change.
- *Also convert the prefab assets of converted instances* is an option of the first two scopes and on by default.
- The first two scopes do **not** switch scripts. A script field that is declared with a built-in class, such as
  `public Rigidbody3D Body;`, cannot hold the new component and loses its reference. The check lists these fields.
  Convert the whole project if your scripts have such fields.
- *Whole project* needs a saved scene, and neither Play mode nor prefab mode. When scripts change, the scene closes, the
  scripts are compiled, and the scene opens again.
- The originals of a project conversion are kept in `Library/PhysicsConversion` until you delete that folder.

The converter knows 27 component classes. It also changes their names in animation curves, presets and node graphs. It
does not convert

- **the Terrain Collider** of the terrain package. Replace it by hand with
  `Physics (Bepu2) / Colliders / Terrain Collider` on the same object;
- **colliders made by the model importer** (*Generate Colliders*). Turn that off and add Mesh Colliders to the instances;
- files of read-only packages;
- scripts that write a class name in full (`XEngine.Runtime.BoxCollider`) or use a Jitter2 type. The report gives the file
  and line.

### What happens to scripts

Scripts stay as they are. Each script assembly that uses physics classes gets one file, `Bepu2PhysicsAliases.cs`, that
makes the short names mean the classes of this package:

```csharp
global using MonoBehaviour = XEngine.Bepu2.PhysicsBehaviour;

global using BoxCollider = XEngine.Bepu2.BoxCollider;
global using Collision = XEngine.Bepu2.Collision;
global using Physics = XEngine.Bepu2.Physics;
global using RaycastHit = XEngine.Bepu2.RaycastHit;
global using Rigidbody3D = XEngine.Bepu2.Rigidbody3D;
// ... one line for every public class that exists on both sides: components, Collider, PhysicsWorld, PhysicsDebugger,
// hits, MotionType, SpringSettings and the shapes for custom colliders
```

- The window lists these assemblies. Untick one to leave it alone. Embedded `com.xengine.*` packages start unticked.
- The converter leaves out names that mean something else in your assembly.
- An assembly definition also gets a reference to `XEngine.Physics.Bepu2.Runtime`. Assemblies without a definition see
  the package by themselves.
- The first line is only there when a script of the assembly overrides `OnCollision*`, `OnTrigger*` or
  `OnControllerColliderHit`. In such an assembly `MonoBehaviour` no longer covers the engine's own components. Write
  `XEngine.Runtime.MonoBehaviour` for a field that may hold any component. The check lists these places.

To switch a single script, put `using XEngine.Bepu2;` *behind* the namespace line. There it wins over
`using XEngine.Runtime;` above it. All samples in [section 3](#3-examples) do that. A script without a namespace needs
one alias per class instead, for example `using Rigidbody3D = XEngine.Bepu2.Rigidbody3D;`.

### Callbacks: PhysicsBehaviour

The callbacks of `MonoBehaviour` take the built-in `Collider` and `Collision`, so this package cannot call them.
`PhysicsBehaviour` is a `MonoBehaviour` that has the same seven methods with the types of this package. Derive a script
from it to get `OnCollisionEnter/Stay/Exit`, `OnTriggerEnter/Stay/Exit` and `OnControllerColliderHit`. Everything else
works as in any other script.

### Physics.World instead of scene.Physics

`Scene.Physics` is always the built-in world. After the switch, `scene.Physics.Raycast(...)` still compiles but finds
nothing, because the converted colliders are not in that world. The check lists such places. Write

- `Physics.World` for the Bepu world of the current scene, or
- `PhysicsWorld.Of(scene)` for the Bepu world of any scene.

Both create the world on first use. The scene steps it and disposes it.

### Going back

Pick the direction *Bepu2 to built-in* and the same scopes. A project conversion then also deletes the alias files and
takes out the references it added. `MeshCollider.DoubleSided` has no counterpart and is dropped. **Put originals back**
undoes the last project conversion file by file. It leaves files alone that were changed since.

### Both at the same time

You can mix both in one scene. They do not see each other: no contacts, no triggers and no joints between them, and
queries of one do not find colliders of the other. Do not put a rigidbody of each on the same object, because both would
write its Transform.

Both use the same layers, the same layer collision matrix, the same `PhysicsMaterial` assets and the same project settings.
Particle collision and the Camera Rig ask both and take the nearest hit. Your own code can do that with
`SceneQueries.Raycast` and `SceneQueries.SphereCast`.

A script that needs the callbacks of both derives from `PhysicsBehaviour` and overrides both versions, for example
`OnTriggerEnter(XEngine.Runtime.Collider other)` and `OnTriggerEnter(XEngine.Bepu2.Collider other)`.

## 3. Examples

Every sample starts with these lines:

```csharp
using XEngine.Runtime;
using XEngine.Vector;

namespace MyGame;

using XEngine.Bepu2; // behind the namespace line, so that it wins over XEngine.Runtime
```

A body in code:

```csharp
public class CrateSpawner : MonoBehaviour
{
    public override void Start()
    {
        var crate = new GameObject("Crate");
        crate.Transform.Position = new Float3(0, 5, 0);
        crate.AddComponent<BoxCollider>().Size = new Float3(1, 1, 1);

        Rigidbody3D body = crate.AddComponent<Rigidbody3D>();
        body.Mass = 20;
        body.CollisionDetectionMode = CollisionDetectionMode.Continuous;

        GameObject.Scene!.Add(crate);
        body.AddForce(new Float3(0, 0, 60), ForceMode.Impulse); // 60 N·s on 20 kg: 3 m/s
    }
}
```

A raycast:

```csharp
public class Gun : MonoBehaviour
{
    public LayerMask Targets = LayerMask.Everything;

    public void Fire()
    {
        if (!Physics.Raycast(Transform.Position, Transform.Forward, out RaycastHit hit, 100f, Targets, QueryTriggerInteraction.Ignore))
            return;

        Debug.Log($"hit {hit.Transform.GameObject.Name} after {hit.Distance} m");
        hit.Rigidbody?.ApplyImpulse(Transform.Forward * 10f, hit.Point);
    }
}
```

A collision callback:

```csharp
public class ImpactSound : PhysicsBehaviour
{
    public override void OnCollisionEnter(Collision collision)
    {
        float speed = Float3.Length(collision.RelativeVelocity); // from before the impact
        if (speed > 2f && collision.ContactCount > 0)
            Debug.Log($"{collision.GameObject?.Name} at {collision.GetContact(0).Point} with {speed} m/s");
    }
}
```

A hinge with a motor:

```csharp
public class RevolvingDoor : MonoBehaviour
{
    public override void Start()
    {
        // The Rigidbody3D and the collider are on this object.
        HingeJoint hinge = GameObject.AddComponent<HingeJoint>();
        hinge.Anchor = Float3.Zero;
        hinge.Axis = Float3.UnitY;
        hinge.HasMotor = true;
        // Speed of the connected body relative to this one. Without a connected body that is the world,
        // so the door itself turns at +1 rad/s.
        hinge.MotorTargetVelocity = -1f;
        hinge.MotorMaxForce = 50f; // N·m
    }
}
```

A force that needs the velocity of every substep. While somebody listens to `PreStep`, `PostStep` or `PreSubStep`, the
world is stepped even when all bodies sleep, so unsubscribe in `OnDisable`:

```csharp
public class AirDrag : MonoBehaviour
{
    public float Coefficient = 0.5f; // N per (m/s)²

    private Rigidbody3D? _body;
    private PhysicsWorld? _world;

    public override void OnEnable()
    {
        _body = GetComponent<Rigidbody3D>();
        if (_body is null) return;
        _body.IntegrateInSubsteps = true; // otherwise a free body is moved after the last substep only
        _world = PhysicsWorld.Of(GameObject.Scene!);
        _world.PreSubStep += OnSubstep;
    }

    public override void OnDisable()
    {
        if (_world is not null) _world.PreSubStep -= OnSubstep;
        _world = null;
    }

    private void OnSubstep(float duration)
    {
        if (!_body!.IsActive) return;
        Float3 velocity = _body.LinearVelocity;
        _body.AddForce(velocity * (-Coefficient * Float3.Length(velocity) * duration), ForceMode.Impulse);
    }
}
```

The raw simulation. `PhysicsWorld.Simulation` and `PhysicsWorld.Pool` are the objects of bepuphysics2. Use them to read
values and to tune what exists. Do not add or remove bodies and statics: the package keeps its own records of them. This
sample also needs `using System;` and `using BepuPhysics;` at the top, and an assembly definition needs a reference to
`XEngine.Physics.Bepu2.BepuPhysics`.

```csharp
/// Disables the fixed joint on this object when it has to hold more than it can.
public class BreakableJoint : MonoBehaviour
{
    public float MaximumForce = 500f; // N

    public override void FixedUpdate()
    {
        if (GetComponent<FixedJoint>() is not { Enabled: true } joint) return;
        PhysicsWorld world = PhysicsWorld.Of(GameObject.Scene!);

        Span<ConstraintHandle> handles = stackalloc ConstraintHandle[8];
        int count = joint.GetConstraintHandles(handles);
        float impulse = 0f; // of the last substep
        for (int i = 0; i < count; i++)
            impulse += world.Simulation.Solver.GetAccumulatedImpulseMagnitude(handles[i]);

        if (impulse > MaximumForce * Time.FixedDeltaTime / world.Substep) joint.Enabled = false;
    }
}
```

`Rigidbody3D.TryGetBody` gives the body of a rigidbody in the same way. The handles of a joint change whenever the joint or one of its bodies changes. Ask for them each time.

## 4. Why parallel components

The alternative would be one set of components with an exchangeable engine behind it. It was not chosen, because Jitter2
types are part of the engine's public API: `Collider.CreateShapes` returns Jitter2 shapes, `PhysicsWorld.World` is the
Jitter2 world, `RaycastHit.Shape` is a Jitter2 shape, and every joint creates Jitter2 constraints. Hiding them behind an
abstraction would mean rewriting about 10,000 lines of the engine, and breaking scripts that use them, also in projects
that never install this package.

Parallel components leave the built-in physics alone. Equal class names, member names and serialized field names make the
switch mechanical, so a converter can do it, in both directions.

Where the built-in physics does something else than its documentation says, this package follows the documentation. Such
differences are marked in the [comparison](comparison.md).

The engine got a few small hooks. In a project without such a package a scene pays one null check per step for them:

- `ISceneSimulation`: a scene can own further simulations. It steps them right after its own worlds and before the
  `FixedUpdate` of components. `Scene.GetOrCreateSimulation<T>` and `Scene.GetSimulation<T>` give access.
- `SceneQueries`: nearest hit over the built-in world and all such simulations. Particle collision and the Camera Rig use it.
- `ITerrainHeightProvider` also tells where the grid starts and how large a cell is. `TerrainComponent` implements it.
- The editor draws the debug overlay of these simulations, and the undo step of a handle drag can have its own name.

## 5. Comparison with the built-in physics

The full tables are in [comparison.md](comparison.md): bodies, colliders, contacts and events, queries, joints, character
controller, wheels, triggers, terrain, settings and editor.

These differences are the most likely ones to change how a converted scene behaves:

- **Joint motors and springs are weaker.** The built-in physics multiplies motor forces and spring stiffness by the number
  of substeps, which is 2 by default. Here you get the value you typed in. Double motor forces to get the old feel.
- **A `SpringJoint` without distances keeps its start length**, as documented. The built-in one settles at twice that length.
- **Forces and gravity act one step earlier.** An `AddForce` counts in the next step.
- **Mesh and terrain send one event per collider**, not one per triangle. Terrain respects layers, materials and triggers.
- **`ComputePenetration` returns the direction that separates A**, as documented. The built-in one returns the opposite.
- **`Center` puts a collider where its gizmo is.** The built-in physics scales the `Center` of a static collider twice and
  does not turn it with `Rotation`.

### Members that are missing

These name Jitter2 types, or only make sense there:

| Built-in member | Here |
|---|---|
| `PhysicsWorld.World` | `PhysicsWorld.Simulation` and `PhysicsWorld.Pool` |
| `PhysicsWorld.GetOrCreateStaticRigidBody` | Not needed. A collider without a rigidbody is static by itself |
| `PhysicsWorld.RegisterTerrain`, `UnregisterTerrain` | A component that implements `ITerrainHeightProvider`, and the `TerrainCollider` of this package next to it |
| `Rigidbody3D.CreateBody` | None. The component creates its body |
| `PhysicsJoint.GetJoint`, `PhysicsConstraint.GetConstraint` | `PhysicsConstraint.GetConstraintHandles`, used with `Simulation.Solver` |
| `CreateConstraint`, `DestroyConstraint`, `AddPart`, `ApplySpring` for own joint classes | None. New kinds of joints cannot be derived from `PhysicsConstraint` outside of the package |
| `BakedPhysicsMesh.Triangles`, `TriangleMesh` | `BakedPhysicsMesh.TriangleCount` and `GetTriangle` |
| `BakedPhysicsMesh.PreBakeForModelImport` | None. What the model importer has baked is used |
| `SpringSettings.EffectiveMass`, `Compute` | None |
| `ColliderBinding`, `LayerFilter` | `Collider`, `Rigidbody` and `Transform` of a hit instead of `ColliderBinding`. None for `LayerFilter` |

These exist but are different to use:

- **World settings are properties, not fields.** `Physics.World.Gravity.Y = -3f;` does not compile. Write
  `Float3 g = Physics.World.Gravity; g.Y = -3f; Physics.World.Gravity = g;`, which works on both sides.
- **Shapes for custom colliders** (`BoxShape`, `SphereShape`, `CapsuleShape`, `CylinderShape`, `ConeShape`,
  `ConvexHullShape`, `PointCloudShape`, `TransformedShape`) have the same names, but take `Float3` and `Quaternion` instead
  of Jitter2 vectors and matrices. They are immutable: create a new one instead of setting `Radius`. A triangle mesh is
  `new TriangleMeshShape(PhysicsWorld.BakeMesh(mesh))`.
- `RaycastHit.Shape` and `ShapeCastHit.Shape` are these descriptions, not shapes of the simulation.
- The first parameter of `AddForce(Float3)` and `AddForceAtPosition` is called `force`, not `velocity`. This only matters
  for named arguments.

## 6. Settings

A Bepu world has the settings of the built-in world. Each one follows `Project Settings > Physics` until you assign it on
the Bepu world, for example with `Physics.World.Substep = 4`. An assigned value stays until the scene is gone. If the
scene also uses the built-in world, for example because a script writes `scene.Physics.Gravity`, the values of that world
are followed instead of the project settings. The layer collision matrix and `Project Settings > Time` apply to both engines.

| Setting | Here |
|---|---|
| `Gravity`, `AllowSleep`, `BounceThreshold`, `DefaultMaterial`, `QueriesHitTriggers`, `AutoSyncTransforms` | As in the built-in physics |
| `Substep`, `SolverIterations` | As in the built-in physics |
| `RelaxIterations` | Takes back the speed with which overlapping bodies are pushed apart. Only used in steps in which something overlaps noticeably. With 0 such bodies hop |
| `UseMultithreading` | See below |
| `EnhancedDeterminism` | Makes steps on several threads repeatable. A single thread always is |
| `SweepVelocityThreshold` | Only for `ContinuousSpeculative` bodies. The other continuous modes sweep at any speed |
| `ThreadModel`, `EnableAuxiliaryContactPoints`, `PersistentContactManifold`, `SpeculativeRelaxationFactor` | **No effect.** They are kept so that scripts compile |

**Substeps and iterations.** The solver divides each step into `Substep` parts and runs `SolverIterations` passes in each.
If a long chain or a heavy load on a light body is too soft, raise `Substep` first. It helps more than iterations. The
stiffest joint swings at half the substep rate: 60 Hz with a 60 Hz step and 2 substeps. Stiffer springs are limited to that.

**Threads.** A step uses worker threads when `UseMultithreading` is on, at least 64 bodies are awake and the device has 3 or
more logical processors. It never does in a browser. The number of threads is the number of logical processors minus 2, at
least 2 and at most 8, or at most 4 on Android, iOS and HarmonyOS. All worlds share these threads. All callbacks and events
run on the main thread. Call the API only from there.

**Determinism.** The same scene with the same changes in the same order gives the same result on the same machine if
`UseMultithreading` is off or `EnhancedDeterminism` is on. The results of these two cases differ from each other. Results on
different processors were not compared.

**Sleeping.** A body falls asleep when its speed and its angular speed stay below `LinearSleepThreshold` and
`AngularSleepThreshold` for `DeactivationTime` seconds. Bodies that are connected by contacts or joints sleep and wake
together. With a threshold of 0 a body never sleeps. `Sleep()` has no effect on a body that is faster than its thresholds. A
world in which everything sleeps only checks for moved transforms. It goes on stepping, at little cost, while a script
listens to its step events, while there is an enabled `WheelCollider`, and while a script with collision or trigger
callbacks touches something. A sleeping body does not notice a changed material, as in the built-in physics. Call `WakeUp()`
if it should react.

## 7. Performance

Milliseconds per step, 60 Hz, 2 substeps, 8 iterations, sleeping off unless noted, on a processor with 6 cores and 12
threads. CoreCLR, best of three runs:

| Scene | This package, 1 thread | Built-in, 1 thread | This package, threads | Built-in, threads |
|---|---|---|---|---|
| 1000 boxes, 10 x 10 x 10, touching on all sides | 5.2 | 12 | 2.4 | 2.2 |
| 5000 boxes, balls, capsules, cylinders and hulls in a heap | 21 | 49 | 6.3 | 9.8 |
| 500 such bodies on a mesh with 40,900 triangles | 4.6 | 10 | 1.6 | 2.1 |
| 100 swinging chains of 8 capsules, 700 joints | 0.35 | 0.63 | 0.22 | 0.20 |
| 500 boxes with a collision listener each | 1.0 | 2.1 | 0.52 | 0.65 |
| 1000 sleeping boxes | 0.01 | 0.03 | 0.01 | 0.06 |

The same in a Windows NativeAOT player with default build settings:

| Scene | This package, 1 thread | Built-in, 1 thread | This package, threads | Built-in, threads |
|---|---|---|---|---|
| 1000 boxes, 10 x 10 x 10, 5 cm apart | 1.8 | 4.8 | 0.8 | 1.1 |

Microseconds per call, CoreCLR, between 1000 bodies unless noted:

| Call | This package | Built-in |
|---|---|---|
| `Raycast` over 100 m | 1.3 | 14 |
| `SphereCast` over 100 m | 9 | 27 |
| `BoxCast` over 100 m | 19 | 16 |
| `OverlapSphere` | 19 | 245 |
| `CheckBox` | 1.4 | 22 |
| `CharacterController.Move`, walking | 1.6 | 7.2 |
| `CharacterController.Move`, against a wall | 2.8 | 25 |
| `WheelCollider`, per step | 7 | 13 |

- Stepping and queries do not allocate managed memory once the internal buffers have grown to the size of the scene.
- Use primitives and `Convex` mesh colliders for moving bodies. Concave meshes are meant for level geometry.
- Turn `DoubleSided` off for closed meshes.

**NativeAOT on x64.** The solver works with the widest vectors that the build allows. A NativeAOT build for x64 only uses
4 lanes, because it has to run on every x64 processor. With AVX2 it uses 8 and was about 1.6 times faster in a test of the
simulation alone. To allow that, create `Directory.Build.targets` in the project folder:

```xml
<Project>
  <PropertyGroup Condition="'$(PublishAot)' == 'true' and $(MSBuildProjectName.EndsWith('.Player'))">
    <IlcInstructionSet Condition="$(RuntimeIdentifier.EndsWith('-x64'))">x86-64-v3</IlcInstructionSet>
  </PropertyGroup>
</Project>
```

Such a player does not start on a processor without AVX2. A CoreCLR player needs no setting: it uses what the processor
has. On arm64 there are always 4 lanes.

## 8. Limits and known issues

Simulation:

- **Joints that contradict each other can gain energy.** Examples are a `PrismaticJoint` and a `FixedJoint` on the same two
  bodies, or several twist limits on one pair. Lock each motion only once. The built-in physics has the same problem and
  was worse in the scenes that were compared.
- **Very long lever arms fail.** The solver works in single precision. A joint anchored 5 km from its body blows up, and so
  does a thin, light body that hangs on a joint many meters away. The world then stops that body, puts it back to its last
  valid pose and logs one error. Keep anchors within a few meters of their bodies.
- **Concave meshes on moving bodies are the weak spot.** One of them on a mesh floor or a terrain rests well. Stacks of
  several exactly aligned ones sink into each other, and long or flat ones up to about 10 cm thick can fall through a mesh
  floor when one end slaps down. Use `Convex` or several primitives for moving bodies.
- **Thin bodies need `Continuous` on meshes and terrain.** A triangle has no thickness, so a `Discrete` body can pass it
  within a step: a plank of 4 cm that falls from 4 m, for example. Primitives and `Convex` meshes that are `Continuous`
  are held.
- **At most 400,000 pairs of bodies can touch at once.** Contacts beyond that are ignored, and one error is logged. Only a
  mistake gets there, such as a script that creates a thousand bodies at the same point.
- **A concave mesh has no inside.** A body that is completely behind the surface is not pushed out. Two such meshes overlap
  only where their surfaces cross. For `ComputePenetration` two cubes of triangles whose sides lie exactly in one plane do
  not overlap.
- **Hulls are simplified.** A convex mesh with more than 128 corners gets a simpler hull. A flat one gets a thickness of
  1 cm. Cones have 16 sides.
- **Seams between separate colliders are not smoothed**, unlike the inner edges of one mesh and the borders between
  terrains. A box or ball that crosses a floor of several static boxes at 15 m/s can be thrown up at a seam. Use one large
  collider or a mesh.
- **Balls in a heap calm down slowly**, because there is no rolling friction. Use `AngularDamping`.
- In `PreSubStep`, queries see bodies where they were before the current substep, and can miss one that was hit in this step.

Terrain:

- Call `TerrainCollider.Refresh` after changing heights or holes. Without the call the collider finds changes by itself
  within a second for up to 1025 x 1025 points and within half a minute for 4097 x 4097. Changes of single points can take
  longer.
- Creating the collider of a terrain takes a noticeable moment, up to about a second from 2049 x 2049 points on.
- A body so large that it covers more than about a thousand triangles moves over small bumps at their edges.
- The outer border of a terrain acts as if the ground went on behind it, so that bodies cross to the next terrain or floor
  without a bump. A ball or capsule without any friction that comes to rest on the edge of a lone terrain can stay there
  for seconds before it falls.
- `ComputePenetration` can push a shape down when its center is below the surface.

Features that look for the built-in components by class and do not see those of this package:

| Feature | What to do |
|---|---|
| NavMesh Agent next to a rigidbody | It moves the Transform but does not make the rigidbody kinematic. Do that yourself |
| NavMesh Surface that collects physics colliders | Bake from render meshes, or before converting |
| Model importer, *Generate Colliders* | Always makes built-in Mesh Colliders. Turn it off and add colliders to the instances |
| `GameObject > 3D Object > Terrain` | Adds the built-in Terrain Collider. Replace it |
| Voxel World, Voxel First Person | Need the built-in physics |
| Geometry Builder Mesh with *Add Collider* | Adds a built-in Mesh Collider |
| FairyGUI hit tests against colliders in the world | Ask the built-in world only |
| Command line and AI scene tools, scenes migrated from Unity | Short names such as `BoxCollider` mean the built-in components. Pass `XEngine.Bepu2.BoxCollider, XEngine.Physics.Bepu2.Runtime` where a tool takes a type, or convert the scene afterwards |
| Scripts with `[RequireComponent]` for a built-in class | Switch the script first. The scene scopes of the converter refuse such an object |

Editor:

- The F key frames an object by its renderers. An object that only has colliders of this package gets a default distance.
- New labels, such as those of joints and wheels in the *Edit Physics* panel, are English in every language.
- The *Edit Physics* panel opens at its default place in every session.
- When the object is also a light, a terrain, a sprite or UI, the edit button is only in the Inspector, not in the Scene
  tools.

## 9. Debugging

`Window > Analysis > Physics (Bepu2) > Physics Debugger` opens a panel with counters: bodies, awake and sleeping, shapes,
triggers, overlaps and contacts. The same menu, the panel and the class `PhysicsDebugger` switch four overlays in the Scene
view:

| Overlay | Shows |
|---|---|
| Draw Colliders | The shapes the simulation really uses, such as the hull of a stretched sphere. Terrain is drawn as its bounds |
| Draw Contacts | Contact points and normals, magenta |
| Draw Sleeping | Sleeping bodies, gray |
| Draw Velocities | Where each body would be in one second, yellow |

Dynamic bodies are green, kinematic ones blue, static colliders dark green and triggers cyan. `PhysicsDebugger.Capture()`
returns the counters in code. Outside of Play mode the world is empty, as in the built-in physics. The Scene view then only
shows the gizmos of the components.

**Scene handles.** Select one object and press the edit button of a collider, joint, wheel, character controller or
trigger volume in the Inspector, or the one in the Scene tools. Dots on the shape change its size. Joints also show dots
for anchors, axes and limits. A small white dot is a limit that is not set yet. The distance of a slider and the angle
of a hinge are those of the connected body relative to the object with the joint. When only that object can move, it
moves the other way, and lines, dots and motor arrows show where it goes: a slider along +Y with a limit of 3 ends 3 m
below. Ctrl snaps, Shift scales a shape evenly, Escape cancels a drag or ends editing. The *Edit Physics* panel in the
Scene view takes exact numbers. The second button of a collider fits it to the mesh of the object. The Inspector warns
about joints and wheels that cannot work, for example because there is no rigidbody.

**When something does not collide**, check in this order: both objects have components of the same engine; at least one has
a dynamic `Rigidbody3D`; the layer collision matrix lets them meet; no joint connects them (see `EnableCollision`); neither
is a trigger; *Draw Colliders* shows both shapes where you expect them. When a callback does not arrive, check that the
script derives from `PhysicsBehaviour`.
