// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;

using BepuUtilities;

using XEngine.Runtime;
using XEngine.Runtime.Resources;
using XEngine.Vector;

using KernelMesh = BepuPhysics.Collidables.Mesh;
using KernelTriangle = BepuPhysics.Collidables.Triangle;
using NVector3 = System.Numerics.Vector3;
using Sphere = BepuPhysics.Collidables.Sphere;

namespace XEngine.Bepu2;

/// <summary>
/// Scene-view overlay and snapshot of a Bepu world. Unlike the gizmos of the components it shows what the simulation
/// really uses: the hull of a scaled sphere, the pose of an interpolated body, a collider that got no shape at all.
/// </summary>
/// <remarks>
/// Colours: dynamic green, sleeping gray, kinematic blue, static dark green, triggers cyan, contacts magenta,
/// velocities yellow.
/// </remarks>
public static class PhysicsDebugger
{
    private static readonly Color s_static = new(0f, 0.45f, 0.1f, 1f);

    private const float ContactLength = 0.25f;

    /// <summary>Draw the simulation shape of every collider.</summary>
    public static bool DrawColliders { get; set; }

    /// <summary>Draw contact points and normals.</summary>
    public static bool DrawContacts { get; set; }

    /// <summary>Draw the shapes of sleeping bodies in gray, on their own or on top of <see cref="DrawColliders"/>.</summary>
    public static bool DrawSleeping { get; set; }

    /// <summary>Draw the linear velocity of every moving body: where it would be in a second.</summary>
    public static bool DrawVelocities { get; set; }

    /// <summary>True when the editor should record extra physics gizmos this frame.</summary>
    public static bool AnyOverlayEnabled => DrawColliders || DrawContacts || DrawSleeping || DrawVelocities;

    /// <summary>
    /// Counts what is in a world, by default that of the current scene: rigidbodies with a body in the simulation,
    /// simulation shapes, trigger overlaps with a listener and touching pairs of bodies.
    /// </summary>
    public static PhysicsDebugSnapshot Capture(PhysicsWorld? physics = null)
    {
        physics ??= Scene.Current?.GetSimulation<PhysicsWorld>();
        if (physics is not { IsAlive: true }) return PhysicsDebugSnapshot.Empty;
        physics.EnsureQueryReady();

        int bodies = 0, active = 0;
        for (int i = 0; i < physics.Bodies.Count; i++)
        {
            if (!physics.Bodies[i].HasBody) continue;
            bodies++;
            if (physics.Bodies[i].IsActive) active++;
        }

        int shapes = 0, triggers = 0;
        for (int i = 0; i < physics.Colliders.Count; i++)
        {
            ColliderBinding binding = physics.Colliders[i].Binding;
            for (int part = 0; physics.TryGetPart(binding, ref part, out _, out _); part++)
            {
                shapes++;
                if (binding.IsTrigger) triggers++;
            }
        }

        int contacts = 0;
        ContactVisitor visitor = new(physics.Simulation);
        while (visitor.MoveNext()) contacts++;

        return new PhysicsDebugSnapshot(bodies, active, bodies - active, shapes, triggers, physics.Events.OverlapCount, contacts);
    }

    /// <summary>
    /// Records overlay gizmos for a world, by default that of the current scene, into <see cref="Debug"/>.
    /// No-op when every toggle is off.
    /// </summary>
    public static void Draw(PhysicsWorld? physics = null)
    {
        if (!AnyOverlayEnabled) return;
        physics ??= Scene.Current?.GetSimulation<PhysicsWorld>();
        if (physics is not { IsAlive: true }) return;
        physics.EnsureQueryReady();

        if (DrawColliders || DrawSleeping) DrawShapes(physics);
        if (DrawVelocities) DrawMotion(physics);
        if (DrawContacts) DrawContactPoints(physics);
    }

    private static void DrawShapes(PhysicsWorld physics)
    {
        for (int i = 0; i < physics.Colliders.Count; i++)
        {
            ColliderBinding binding = physics.Colliders[i].Binding;
            Rigidbody3D? body = binding.Rigidbody;
            bool isStatic = body is not { HasBody: true };
            bool sleeping = !isStatic && !body!.IsActive;
            if (!DrawColliders && !sleeping) continue;

            Color color = sleeping && DrawSleeping ? Color.Gray
                : binding.IsTrigger ? Color.Cyan
                : isStatic ? s_static
                : body!.MotionType == MotionType.Kinematic ? Color.Blue
                : Color.Green;
            for (int part = 0; physics.TryGetPart(binding, ref part, out TypedIndex shape, out RigidPose pose); part++)
                DrawShape(physics, binding, shape, pose, color);
        }
    }

    private static void DrawShape(PhysicsWorld physics, ColliderBinding binding, TypedIndex index, in RigidPose pose, Color color)
    {
        Shapes shapes = physics.Simulation.Shapes;
        if (binding.StaticShape.Kernel != null)
        {
            shapes.UpdateBounds(pose, index, out BoundingBox bounds);
            Debug.DrawWireCube(((bounds.Min + bounds.Max) * 0.5f).ToEngine(), ((bounds.Max - bounds.Min) * 0.5f).ToEngine(), color);
            return;
        }

        Debug.PushMatrix(Float4x4.CreateTRS(pose.Position.ToEngine(), pose.Orientation.ToEngine(), Float3.One));
        switch (index.Type)
        {
            case Sphere.Id:
                Debug.DrawWireSphere(Float3.Zero, shapes.GetShape<Sphere>(index.Index).Radius, color);
                break;

            case Capsule.Id:
                ref Capsule capsule = ref shapes.GetShape<Capsule>(index.Index);
                Debug.DrawWireCapsule(new Float3(0f, -capsule.HalfLength, 0f), new Float3(0f, capsule.HalfLength, 0f), capsule.Radius, color);
                break;

            case Box.Id:
                ref Box box = ref shapes.GetShape<Box>(index.Index);
                Debug.DrawWireCube(Float3.Zero, new Float3(box.HalfWidth, box.HalfHeight, box.HalfLength), color);
                break;

            case Cylinder.Id:
                ref Cylinder cylinder = ref shapes.GetShape<Cylinder>(index.Index);
                Debug.DrawWireCylinder(Float3.Zero, Quaternion.Identity, cylinder.Radius, cylinder.HalfLength * 2f, color);
                break;

            case ConvexHull.Id:
                DrawHull(shapes.GetShape<ConvexHull>(index.Index), NVector3.Zero, color);
                break;

            case KernelTriangle.Id:
                DrawTriangle(shapes.GetShape<KernelTriangle>(index.Index), color);
                break;

            case KernelMesh.Id:
                ref KernelMesh mesh = ref shapes.GetShape<KernelMesh>(index.Index);
                for (int i = 0; i < mesh.Triangles.Length; i++)
                {
                    mesh.GetLocalChild(i, out KernelTriangle triangle);
                    DrawTriangle(triangle, color);
                }
                break;
        }
        Debug.PopMatrix();
    }

    private static void DrawTriangle(in KernelTriangle triangle, Color color)
    {
        Float3 a = triangle.A.ToEngine(), b = triangle.B.ToEngine(), c = triangle.C.ToEngine();
        Debug.DrawLine(a, b, color);
        Debug.DrawLine(b, c, color);
        Debug.DrawLine(c, a, color);
    }

    /// <summary>Draws the edges of a hull, moved by <paramref name="offset"/>.</summary>
    internal static void DrawHull(in ConvexHull hull, NVector3 offset, Color color)
    {
        for (int face = 0; face < hull.FaceToVertexIndicesStart.Length; face++)
        {
            hull.GetVertexIndicesForFace(face, out BepuUtilities.Memory.Buffer<HullVertexIndex> corners);
            hull.GetPoint(corners[corners.Length - 1], out NVector3 previous);
            for (int i = 0; i < corners.Length; i++)
            {
                hull.GetPoint(corners[i], out NVector3 current);
                Debug.DrawLine((previous + offset).ToEngine(), (current + offset).ToEngine(), color);
                previous = current;
            }
        }
    }

    private static void DrawMotion(PhysicsWorld physics)
    {
        for (int i = 0; i < physics.Bodies.Count; i++)
        {
            Rigidbody3D body = physics.Bodies[i];
            if (!body.HasBody || !body.IsActive) continue;
            NVector3 velocity = body.Body.Velocity.Linear;
            if (velocity.LengthSquared() < 1e-6f) continue;
            Debug.DrawArrow(body.Position, velocity.ToEngine(), Color.Yellow);
        }
    }

    private static void DrawContactPoints(PhysicsWorld physics)
    {
        ContactVisitor visitor = new(physics.Simulation);
        while (visitor.MoveNext())
        {
            SolverContactReader reader = default;
            if (!physics.Simulation.NarrowPhase.TryExtractSolverContactPrestepAndImpulses(visitor.Constraint, ref reader)) continue;
            NVector3 origin = visitor.PositionOfBodyA;
            for (int i = 0; i < reader.Count; i++)
            {
                NVector3 point = origin + reader.Offset(i);
                Debug.DrawLine(point.ToEngine(), (point + reader.Normal(i) * ContactLength).ToEngine(), Color.Magenta);
            }
        }
    }

    /// <summary>Walks all contact constraints of the solver, those of sleeping bodies included.</summary>
    private struct ContactVisitor(Simulation simulation)
    {
        private int _set, _batch, _type, _index = -1;

        public ConstraintHandle Constraint { get; private set; }
        public NVector3 PositionOfBodyA { get; private set; }

        public bool MoveNext()
        {
            _index++;
            for (; _set < simulation.Solver.Sets.Length; _set++, _batch = 0)
            {
                ref ConstraintSet set = ref simulation.Solver.Sets[_set];
                if (!set.Allocated) continue;
                for (; _batch < set.Batches.Count; _batch++, _type = 0)
                {
                    ref ConstraintBatch batch = ref set.Batches[_batch];
                    for (; _type < batch.TypeBatches.Count; _type++, _index = 0)
                    {
                        ref TypeBatch typeBatch = ref batch.TypeBatches[_type];
                        if (!NarrowPhase.IsContactConstraintType(typeBatch.TypeId)) continue;
                        // A body with very many contacts gets them into a batch that has gaps.
                        while (_index < typeBatch.ConstraintCount && typeBatch.IndexToHandle[_index].Value < 0) _index++;
                        if (_index >= typeBatch.ConstraintCount) continue;
                        Constraint = typeBatch.IndexToHandle[_index];
                        PositionOfBodyA = FindBodyA(ref typeBatch);
                        return true;
                    }
                }
            }
            return false;
        }

        private readonly NVector3 FindBodyA(ref TypeBatch typeBatch)
        {
            // References come in bundles: one lane per constraint, one vector per body.
            int lanes = System.Numerics.Vector<int>.Count;
            int bodies = simulation.Solver.TypeProcessors[typeBatch.TypeId].BodiesPerConstraint;
            int slot = _index / lanes * bodies * lanes + _index % lanes;
            int reference = Unsafe.Add(ref Unsafe.As<byte, int>(ref typeBatch.BodyReferences[0]), slot) & BepuPhysics.Bodies.BodyReferenceMask;
            // The awake set stores indices, sleeping ones store handles.
            return _set == 0
                ? simulation.Bodies.ActiveSet.DynamicsState[reference].Motion.Pose.Position
                : simulation.Bodies[new BodyHandle(reference)].Pose.Position;
        }
    }
}
