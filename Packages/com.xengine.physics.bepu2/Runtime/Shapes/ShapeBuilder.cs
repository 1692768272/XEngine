// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using BepuPhysics;
using BepuPhysics.Collidables;

using BepuUtilities;
using BepuUtilities.Memory;

using XEngine.Runtime;

using KernelMesh = BepuPhysics.Collidables.Mesh;
using KernelTriangle = BepuPhysics.Collidables.Triangle;
using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// The shape a body or static uses, and everything needed to take it out of the simulation again. Shapes are never
/// shared between bodies, only their baked memory is.
/// </summary>
internal struct BuiltShape
{
    /// <summary>What the body or static refers to. Does not exist for a body without colliders.</summary>
    public TypedIndex Root;

    /// <summary>Where the static that uses this goes. Identity for bodies, whose shape is relative to the body.</summary>
    public RigidPose Pose;

    /// <summary>The parts of a compound, or null when <see cref="Root"/> is a single convex shape or mesh.</summary>
    public ShapePart[]? Parts;

    /// <summary>The collider that owns the whole shape, or null when several do.</summary>
    public ColliderBinding? Owner;

    /// <summary>The collider of each part, when several colliders share the shape.</summary>
    public ColliderBinding[]? Bindings;

    /// <summary>Set when the memory of <see cref="Root"/> belongs to a bake. Also keeps that bake alive.</summary>
    public object? RootBake;

    public KernelShape? Kernel;

    /// <summary>The description <see cref="Root"/> came from, unless it has parts.</summary>
    public RigidBodyShape? Source;

    /// <summary>Half the smallest extent of the smallest part, which limits how far ahead contacts are predicted.</summary>
    public float SmallestHalfExtent;

    /// <summary>Whether a part is a surface of triangles, which has no inside.</summary>
    public bool HasTriangles;

    public readonly bool Exists => Root.Exists;
}

internal struct ShapePart
{
    public TypedIndex Index;

    /// <summary>Set when the part's memory belongs to a bake. Also keeps that bake alive.</summary>
    public object? Bake;

    /// <summary>The description the part came from. Query hits name it.</summary>
    public RigidBodyShape Source;
}

/// <summary>
/// Collects the shapes of one body or static and turns them into the cheapest shape the simulation offers for them:
/// a single primitive, hull or mesh where possible, a compound otherwise. One instance per world, reused.
/// </summary>
internal sealed class ShapeBuilder
{
    /// <summary>From this many parts on, a compound gets a tree instead of testing its parts one after another.</summary>
    private const int BigCompoundThreshold = 8;

    private struct PendingPart
    {
        public ShapePart Part;
        public RigidPose Pose;
        public ColliderBinding Binding;
    }

    private struct PendingMesh
    {
        public BakedPhysicsMesh Mesh;
        public ShapePlacement Placement;
        public ColliderBinding Binding;
        public RigidBodyShape Source;
        public bool DoubleSided;
    }

    private readonly PhysicsWorld _world;
    private readonly Simulation _simulation;
    private readonly BufferPool _pool;
    private readonly List<PendingPart> _parts = [];
    private readonly List<PendingMesh> _meshes = [];
    private ColliderBinding _binding = null!;
    private RigidBodyShape _source = null!;
    private KernelShape? _kernel;
    private ShapePlacement _kernelPlacement;
    private bool _isStatic;
    private float _smallestHalfExtent;

    public ShapeBuilder(PhysicsWorld world, Simulation simulation, BufferPool pool)
    {
        _world = world;
        _simulation = simulation;
        _pool = pool;
    }

    /// <summary>Volume and moments of everything added since <see cref="Begin"/>.</summary>
    public MassProperties Mass;

    public void Begin(bool isStatic)
    {
        _isStatic = isStatic;
        _parts.Clear();
        _meshes.Clear();
        _kernel = null;
        _smallestHalfExtent = float.MaxValue;
        Mass = default;
    }

    /// <summary>Adds all shapes of a collider. A collider whose shapes cannot be created takes no part.</summary>
    public void Add(ColliderBinding binding, in ShapePlacement placement)
    {
        RigidBodyShape[]? shapes;
        try
        {
            // User code: custom colliders override it.
            shapes = binding.Collider.CreateShapes();
        }
        catch (Exception ex)
        {
            Debug.LogError($"[Physics] {binding.Collider.GetType().Name}.CreateShapes on '{binding.Collider.GameObject?.Name}' threw, the collider has no shape: {ex.Message}\n{ex.StackTrace}");
            return;
        }
        if (shapes == null || !BepuMath.IsFinite(placement.Position) || !BepuMath.IsFinite(placement.Scale)) return;

        _binding = binding;
        foreach (RigidBodyShape shape in shapes)
        {
            if (shape == null) continue;
            _source = shape;
            shape.AppendTo(this, placement);
            if (!_isStatic) Mass.Add(shape.ComputeMass(), placement);
        }
    }

    public void AddConvex<TShape>(in TShape shape, in RigidPose pose) where TShape : unmanaged, IConvexShape
        => AddPart(_simulation.Shapes.Add(shape), null, pose);

    public void AddHull(HullBake bake, in ShapePlacement placement)
    {
        if (!PlaceHull(bake, placement, out HullBake source, out Matrix3x3 shapeTransform, out RigidPose pose))
        {
            AddPart(_simulation.Shapes.Add(source.Hull), source, pose);
            return;
        }

        ConvexHullHelper.CreateTransformedCopy(source.Hull, shapeTransform, _pool, out ConvexHull hull);
        AddPart(_simulation.Shapes.Add(hull), null, pose);
    }

    public void AddMesh(BakedPhysicsMesh mesh, bool doubleSided, in ShapePlacement placement)
        => _meshes.Add(new PendingMesh { Mesh = mesh, DoubleSided = doubleSided, Placement = placement, Binding = _binding, Source = _source });

    public void AddKernelShape(KernelShape shape, in ShapePlacement placement)
    {
        if (!_isStatic)
        {
            Debug.LogErrorOnce("Physics.KernelShapeOnBody",
                $"[Physics] {_binding.Collider.GetType().Name} on '{_binding.Collider.GameObject?.Name}' only works as static geometry and is ignored on a moving rigidbody.");
            return;
        }
        _kernel = shape;
        _kernelPlacement = placement;
    }

    /// <summary>
    /// Splits a placement into a transform that has to be baked into a hull and a pose for the result. Returns false
    /// when nothing has to be baked and <paramref name="source"/> can be used as it is.
    /// </summary>
    public static bool PlaceHull(HullBake bake, in ShapePlacement placement, out HullBake source, out Matrix3x3 shapeTransform, out RigidPose pose)
    {
        bool mirrored = placement.Determinant < 0f;
        source = mirrored ? bake.Mirrored : bake;
        // The mirrored hull already has X negated.
        float x = mirrored ? -1f : 1f;

        if (placement.Sheared)
        {
            shapeTransform = placement.Linear;
            shapeTransform.X *= x;
            pose = new RigidPose(placement.Position, NQuaternion.Identity);
        }
        else
        {
            shapeTransform.X = new NVector3(placement.Scale.X * x, 0f, 0f);
            shapeTransform.Y = new NVector3(0f, placement.Scale.Y, 0f);
            shapeTransform.Z = new NVector3(0f, 0f, placement.Scale.Z);
            pose = placement.Pose;
        }

        Matrix3x3.Transform(source.Center, shapeTransform, out NVector3 center);
        pose.Position += BepuMath.Rotate(pose.Orientation, center);

        return shapeTransform.X != NVector3.UnitX || shapeTransform.Y != NVector3.UnitY || shapeTransform.Z != NVector3.UnitZ;
    }

    private void AddPart(TypedIndex index, object? bake, in RigidPose pose)
    {
        _parts.Add(new PendingPart { Part = new ShapePart { Index = index, Bake = bake, Source = _source }, Pose = pose, Binding = _binding });
        TrackExtent(index);
    }

    private void TrackExtent(TypedIndex index)
    {
        _simulation.Shapes[index.Type].ComputeBounds(index.Index, NQuaternion.Identity, out NVector3 min, out NVector3 max);
        TrackExtent(max - min);
    }

    private void TrackExtent(NVector3 size)
        => _smallestHalfExtent = MathF.Min(_smallestHalfExtent, BepuMath.MinComponent(size) * 0.5f);

    /// <summary>Creates the final shape from everything added since <see cref="Begin"/>.</summary>
    public BuiltShape Finish()
    {
        BuiltShape result = default;
        result.Pose = RigidPose.Identity;

        if (_kernel != null)
        {
            result.Kernel = _kernel;
            result.Source = _kernel;
            result.Owner = _binding;
            result.Root = _kernel.Create(_world, _kernelPlacement, out result.Pose);
            result.HasTriangles = true;
            return result;
        }

        if (_parts.Count == 0 && _meshes.Count == 1)
        {
            FinishSingleMesh(ref result);
        }
        else
        {
            for (int i = 0; i < _meshes.Count; i++)
                AddTriangles(_meshes[i]);

            if (_parts.Count == 1 && (_isStatic || IsIdentity(_parts[0].Pose)))
            {
                result.Owner = _parts[0].Binding;
                result.Root = _parts[0].Part.Index;
                result.RootBake = _parts[0].Part.Bake;
                result.Source = _parts[0].Part.Source;
                if (_isStatic) result.Pose = _parts[0].Pose;
            }
            else if (_parts.Count > 0)
            {
                FinishCompound(ref result);
            }
        }

        result.SmallestHalfExtent = _smallestHalfExtent;
        result.HasTriangles = _meshes.Count > 0;
        return result;
    }

    private static bool IsIdentity(in RigidPose pose)
        => pose.Position.LengthSquared() < 1e-12f && BepuMath.IsIdentity(pose.Orientation);

    private void FinishSingleMesh(ref BuiltShape result)
    {
        PendingMesh pending = _meshes[0];
        ShapePlacement placement = pending.Placement;
        result.Owner = pending.Binding;
        result.Source = pending.Source;

        if (!placement.Sheared && (_isStatic || IsIdentity(placement.Pose)))
        {
            bool mirrored = placement.Determinant < 0f;
            NVector3 scale = placement.Scale;
            if (mirrored) scale.X = -scale.X;
            MeshVariant variant = pending.Mesh.GetMesh(mirrored);
            result.Root = _simulation.Shapes.Add(variant.WithScale(scale, pending.DoubleSided));
            result.RootBake = variant;
            if (_isStatic) result.Pose = placement.Pose;
            // The simulation would go through all triangles for it.
            TrackExtent(NVector3.Abs(scale) * (pending.Mesh.Max - pending.Mesh.Min));
        }
        else
        {
            // A body's mesh has no pose of its own, so the placement goes into the triangles.
            KernelMesh mesh = MeshVariant.Create(TransformCorners(pending), placement.Determinant < 0f, _pool);
            mesh.DoubleSided = pending.DoubleSided;
            result.Root = _simulation.Shapes.Add(mesh);
            TrackExtent(result.Root);
        }
    }

    /// <summary>
    /// The mesh's corners in the space of the body. For a mirroring placement X is negated once more, because
    /// <see cref="MeshVariant.Create"/> negates it back while it turns the triangles the right way round.
    /// </summary>
    private static NVector3[] TransformCorners(in PendingMesh pending)
    {
        ReadOnlySpan<NVector3> corners = pending.Mesh.Corners;
        bool mirrored = pending.Placement.Determinant < 0f;
        var result = new NVector3[corners.Length];
        for (int i = 0; i < corners.Length; i++)
        {
            NVector3 corner = pending.Placement.Transform(corners[i]);
            if (mirrored) corner.X = -corner.X;
            result[i] = corner;
        }
        return result;
    }

    /// <summary>Adds a mesh as single triangles, because a compound cannot contain a mesh.</summary>
    private void AddTriangles(in PendingMesh pending)
    {
        ReadOnlySpan<NVector3> corners = pending.Mesh.Corners;
        bool mirrored = pending.Placement.Determinant < 0f;
        _binding = pending.Binding;
        _source = pending.Source;
        for (int i = 0; i + 2 < corners.Length; i += 3)
        {
            NVector3 a = pending.Placement.Transform(corners[i]);
            NVector3 b = pending.Placement.Transform(corners[i + 1]);
            NVector3 c = pending.Placement.Transform(corners[i + 2]);
            if (mirrored) (b, c) = (c, b);

            NVector3 center = (a + b + c) * (1f / 3f);
            var pose = new RigidPose(center);
            // Clockwise is the front for the simulation, counter-clockwise for the engine.
            AddConvex(new KernelTriangle(a - center, c - center, b - center), pose);
            if (pending.DoubleSided) AddConvex(new KernelTriangle(a - center, b - center, c - center), pose);
        }
    }

    private void FinishCompound(ref BuiltShape result)
    {
        // The parts of a static carry world poses; a compound far from the origin would lose precision in them.
        RigidPose origin = _isStatic ? _parts[0].Pose : RigidPose.Identity;
        int count = _parts.Count;
        _pool.Take(count, out Buffer<CompoundChild> children);
        result.Parts = new ShapePart[count];
        result.Owner = _parts[0].Binding;
        for (int i = 1; i < count && result.Owner != null; i++)
            if (_parts[i].Binding != result.Owner)
                result.Owner = null;
        if (result.Owner == null) result.Bindings = new ColliderBinding[count];

        for (int i = 0; i < count; i++)
        {
            PendingPart part = _parts[i];
            RigidPose pose = part.Pose;
            if (_isStatic)
            {
                pose.Position = BepuMath.RotateInverse(origin.Orientation, pose.Position - origin.Position);
                pose.Orientation = BepuMath.Compose(NQuaternion.Conjugate(origin.Orientation), pose.Orientation);
            }
            children[i] = new CompoundChild(pose, part.Part.Index);
            result.Parts[i] = part.Part;
            if (result.Bindings != null) result.Bindings[i] = part.Binding;
        }

        result.Root = count >= BigCompoundThreshold
            ? _simulation.Shapes.Add(new BigCompound(children, _simulation.Shapes, _pool))
            : _simulation.Shapes.Add(new Compound(children));
        result.Pose = origin;
    }

    /// <summary>Takes a shape out of the simulation. Whatever used it must be gone or changed already.</summary>
    public void Release(in BuiltShape shape)
    {
        if (!shape.Exists) return;

        if (shape.Kernel != null)
        {
            shape.Kernel.Release(_world, shape.Root);
            return;
        }

        Release(shape.Root, shape.RootBake);
        if (shape.Parts == null) return;
        foreach (ShapePart part in shape.Parts)
            Release(part.Index, part.Bake);
    }

    private void Release(TypedIndex index, object? bake)
    {
        if (bake != null) _simulation.Shapes.Remove(index);
        else _simulation.Shapes.RemoveAndDispose(index, _pool);
    }
}
