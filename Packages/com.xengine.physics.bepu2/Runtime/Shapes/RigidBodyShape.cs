// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection.CollisionTasks;

using BepuUtilities;
using BepuUtilities.Memory;

using XEngine.Vector;

using KernelTriangle = BepuPhysics.Collidables.Triangle;
using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;
using Sphere = BepuPhysics.Collidables.Sphere;

namespace XEngine.Bepu2;

/// <summary>
/// Describes a collision shape before scale and placement are known. A <see cref="Collider"/> returns these from
/// <see cref="Collider.CreateShapes"/>, and queries take them as the shape to cast.
/// </summary>
/// <remarks>
/// Names and constructor arguments match the shapes of the built-in physics, except that <see cref="ConvexHullShape"/>
/// takes points and <see cref="TransformedShape"/> a rotation and scale. Descriptions are immutable and can be shared
/// and reused.
/// </remarks>
public abstract class RigidBodyShape
{
    internal RigidBodyShape() { }

    /// <summary>Adds the simulation shapes for this description to the shape under construction.</summary>
    internal abstract void AppendTo(ShapeBuilder builder, in ShapePlacement placement);

    /// <summary>Volume and moments in this description's own space.</summary>
    internal abstract MassProperties ComputeMass();

    /// <summary>
    /// Fills <paramref name="cast"/> with the single convex shape this description stands for. False when it is not
    /// one convex shape and therefore cannot be cast.
    /// </summary>
    internal virtual bool TryGetCastShape(CastShapeCache cache, in ShapePlacement placement, out CastShape cast)
    {
        cast = default;
        return false;
    }
}

/// <summary>A box given by its full edge lengths.</summary>
public sealed class BoxShape : RigidBodyShape
{
    private readonly NVector3 _size;

    public BoxShape(float width, float height, float length) => _size = new NVector3(width, height, length);
    public BoxShape(float size) : this(size, size, size) { }
    public BoxShape(Float3 size) : this(size.X, size.Y, size.Z) { }

    /// <summary>The full edge lengths.</summary>
    public Float3 Size => _size.ToEngine();

    internal override void AppendTo(ShapeBuilder builder, in ShapePlacement placement)
    {
        if (placement.Sheared)
        {
            builder.AddHull(HullTemplates.Box, placement.Nest(NVector3.Zero, NQuaternion.Identity, _size));
            return;
        }
        builder.AddConvex(ToKernel(placement), placement.Pose);
    }

    internal override MassProperties ComputeMass() => MassProperties.Box(_size);

    internal override bool TryGetCastShape(CastShapeCache cache, in ShapePlacement placement, out CastShape cast)
    {
        cast = placement.Sheared
            ? cache.Hull(HullTemplates.Box, placement.Nest(NVector3.Zero, NQuaternion.Identity, _size))
            : cache.Box(ToKernel(placement), placement.Pose);
        return true;
    }

    private Box ToKernel(in ShapePlacement placement)
    {
        NVector3 size = NVector3.Abs(_size * placement.Scale);
        return new Box(size.X, size.Y, size.Z);
    }
}

/// <summary>A sphere.</summary>
public sealed class SphereShape : RigidBodyShape
{
    public SphereShape(float radius = 1f) => Radius = radius;

    public float Radius { get; }

    internal override void AppendTo(ShapeBuilder builder, in ShapePlacement placement)
    {
        if (IsRound(placement)) builder.AddConvex(new Sphere(Radius * MathF.Abs(placement.Scale.X)), placement.Pose);
        else builder.AddHull(HullTemplates.Sphere, placement.Nest(NVector3.Zero, NQuaternion.Identity, new NVector3(Radius)));
    }

    internal override MassProperties ComputeMass() => MassProperties.Sphere(Radius);

    internal override bool TryGetCastShape(CastShapeCache cache, in ShapePlacement placement, out CastShape cast)
    {
        cast = IsRound(placement)
            ? cache.Sphere(new Sphere(Radius * MathF.Abs(placement.Scale.X)), placement.Pose)
            : cache.Hull(HullTemplates.Sphere, placement.Nest(NVector3.Zero, NQuaternion.Identity, new NVector3(Radius)));
        return true;
    }

    private static bool IsRound(in ShapePlacement placement)
        => !placement.Sheared && ShapePlacement.IsUniform(NVector3.Abs(placement.Scale));
}

/// <summary>A capsule along Y, given by the length of its cylindrical part.</summary>
public sealed class CapsuleShape : RigidBodyShape
{
    private HullBake? _hull;

    public CapsuleShape(float radius = 0.5f, float length = 1f)
    {
        Radius = radius;
        Length = length;
    }

    public float Radius { get; }

    /// <summary>Length of the cylinder between the two caps. The total height is this plus twice the radius.</summary>
    public float Length { get; }

    private HullBake Hull => _hull ??= HullTemplates.Capsule(Radius, Length);

    internal override void AppendTo(ShapeBuilder builder, in ShapePlacement placement)
    {
        if (IsRound(placement)) builder.AddConvex(ToKernel(placement), placement.Pose);
        else builder.AddHull(Hull, placement);
    }

    internal override MassProperties ComputeMass() => MassProperties.Capsule(Radius, Length);

    internal override bool TryGetCastShape(CastShapeCache cache, in ShapePlacement placement, out CastShape cast)
    {
        cast = IsRound(placement) ? cache.Capsule(ToKernel(placement), placement.Pose) : cache.Hull(Hull, placement);
        return true;
    }

    private Capsule ToKernel(in ShapePlacement placement)
    {
        float scale = MathF.Abs(placement.Scale.X);
        return new Capsule(Radius * scale, Length * scale);
    }

    private static bool IsRound(in ShapePlacement placement)
        => !placement.Sheared && ShapePlacement.IsUniform(NVector3.Abs(placement.Scale));
}

/// <summary>A cylinder along Y. Height comes first, like in the built-in physics.</summary>
public sealed class CylinderShape : RigidBodyShape
{
    public CylinderShape(float height, float radius)
    {
        Height = height;
        Radius = radius;
    }

    public float Radius { get; }
    public float Height { get; }

    internal override void AppendTo(ShapeBuilder builder, in ShapePlacement placement)
    {
        if (IsRound(placement)) builder.AddConvex(ToKernel(placement), placement.Pose);
        else builder.AddHull(HullTemplates.Cylinder, placement.Nest(NVector3.Zero, NQuaternion.Identity, new NVector3(Radius, Height, Radius)));
    }

    internal override MassProperties ComputeMass() => MassProperties.Cylinder(Radius, Height);

    internal override bool TryGetCastShape(CastShapeCache cache, in ShapePlacement placement, out CastShape cast)
    {
        cast = IsRound(placement)
            ? cache.Cylinder(ToKernel(placement), placement.Pose)
            : cache.Hull(HullTemplates.Cylinder, placement.Nest(NVector3.Zero, NQuaternion.Identity, new NVector3(Radius, Height, Radius)));
        return true;
    }

    private Cylinder ToKernel(in ShapePlacement placement)
        => new(Radius * MathF.Abs(placement.Scale.X), Height * MathF.Abs(placement.Scale.Y));

    private static bool IsRound(in ShapePlacement placement)
        => !placement.Sheared && ShapePlacement.NearlyEqual(MathF.Abs(placement.Scale.X), MathF.Abs(placement.Scale.Z));
}

/// <summary>
/// A cone along Y with its tip up. Its origin is the centre of mass, a quarter of the height above the base.
/// Simulated as a hull with 16 sides, with the exact mass and inertia of the cone.
/// </summary>
public sealed class ConeShape : RigidBodyShape
{
    public ConeShape(float radius = 0.5f, float height = 1f)
    {
        Radius = radius;
        Height = height;
    }

    public float Radius { get; }
    public float Height { get; }

    internal override void AppendTo(ShapeBuilder builder, in ShapePlacement placement)
        => builder.AddHull(HullTemplates.Cone, placement.Nest(NVector3.Zero, NQuaternion.Identity, new NVector3(Radius, Height, Radius)));

    internal override MassProperties ComputeMass() => MassProperties.Cone(Radius, Height);

    internal override bool TryGetCastShape(CastShapeCache cache, in ShapePlacement placement, out CastShape cast)
    {
        cast = cache.Hull(HullTemplates.Cone, placement.Nest(NVector3.Zero, NQuaternion.Identity, new NVector3(Radius, Height, Radius)));
        return true;
    }
}

/// <summary>The convex hull of a set of points.</summary>
/// <remarks>
/// The hull is computed on first use and kept with this object, so keep and reuse the object when casting it often.
/// Point sets without volume get a thickness of one centimetre; very detailed hulls are simplified to about 100 corners.
/// </remarks>
public class ConvexHullShape : RigidBodyShape
{
    private readonly NVector3[] _points;
    private HullBake? _hull;
    private bool _built;

    /// <exception cref="ArgumentException">If there are no points.</exception>
    public ConvexHullShape(ReadOnlySpan<Float3> points)
    {
        if (points.Length == 0) throw new ArgumentException("A convex hull needs at least one point.", nameof(points));
        _points = new NVector3[points.Length];
        for (int i = 0; i < points.Length; i++)
            _points[i] = points[i].ToNumerics();
    }

    internal ConvexHullShape(HullBake hull)
    {
        _points = [];
        _hull = hull;
        _built = true;
    }

    private HullBake? Hull
    {
        get
        {
            if (_built) return _hull;
            _hull = HullBake.Create(_points);
            _built = true;
            return _hull;
        }
    }

    internal override void AppendTo(ShapeBuilder builder, in ShapePlacement placement)
    {
        if (Hull is { } hull) builder.AddHull(hull, placement);
    }

    internal override MassProperties ComputeMass() => Hull?.Mass ?? default;

    internal override bool TryGetCastShape(CastShapeCache cache, in ShapePlacement placement, out CastShape cast)
    {
        cast = default;
        if (Hull is not { } hull) return false;
        cast = cache.Hull(hull, placement);
        return true;
    }
}

/// <summary>The convex hull of a set of points. Same as <see cref="ConvexHullShape"/>; both names exist in the built-in physics.</summary>
public sealed class PointCloudShape : ConvexHullShape
{
    /// <inheritdoc cref="ConvexHullShape(ReadOnlySpan{Float3})"/>
    public PointCloudShape(ReadOnlySpan<Float3> points) : base(points) { }
}

/// <summary>The triangles of a baked mesh. A surface without volume: it can be hit from the front, or from both sides.</summary>
public sealed class TriangleMeshShape : RigidBodyShape
{
    /// <param name="mesh">The bake to use, see <see cref="PhysicsWorld.BakeMesh"/>.</param>
    /// <param name="doubleSided">Whether the back sides of the triangles collide too.</param>
    public TriangleMeshShape(BakedPhysicsMesh mesh, bool doubleSided = true)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        Mesh = mesh;
        DoubleSided = doubleSided;
    }

    public BakedPhysicsMesh Mesh { get; }
    public bool DoubleSided { get; }

    internal override void AppendTo(ShapeBuilder builder, in ShapePlacement placement)
    {
        if (Mesh.TriangleCount > 0) builder.AddMesh(Mesh, DoubleSided, placement);
    }

    // Triangles enclose nothing, so a body made of them turns like a solid box of the same size.
    internal override MassProperties ComputeMass()
    {
        NVector3 size = NVector3.Max(Mesh.Max - Mesh.Min, new NVector3(1e-3f));
        MassProperties box = default;
        box.Add(MassProperties.Box(size), new ShapePlacement((Mesh.Min + Mesh.Max) * 0.5f, NQuaternion.Identity, NVector3.One));
        return box;
    }
}

/// <summary>Moves, turns and scales another shape, to place several shapes in one <see cref="Collider"/>.</summary>
public sealed class TransformedShape : RigidBodyShape
{
    private readonly NVector3 _translation;
    private readonly NQuaternion _rotation;
    private readonly NVector3 _scale;

    public TransformedShape(RigidBodyShape shape, Float3 translation) : this(shape, translation, XEngine.Vector.Quaternion.Identity, Float3.One) { }
    public TransformedShape(RigidBodyShape shape, Float3 translation, XEngine.Vector.Quaternion rotation) : this(shape, translation, rotation, Float3.One) { }

    /// <summary>Scale applies first, along the axes of <paramref name="shape"/>, then rotation, then translation.</summary>
    public TransformedShape(RigidBodyShape shape, Float3 translation, XEngine.Vector.Quaternion rotation, Float3 scale)
    {
        ArgumentNullException.ThrowIfNull(shape);
        OriginalShape = shape;
        _translation = translation.ToNumerics();
        _rotation = rotation.ToNumerics();
        _scale = scale.ToNumerics();
    }

    public RigidBodyShape OriginalShape { get; }
    public Float3 Translation => _translation.ToEngine();
    public XEngine.Vector.Quaternion Rotation => _rotation.ToEngine();
    public Float3 Scale => _scale.ToEngine();

    internal override void AppendTo(ShapeBuilder builder, in ShapePlacement placement)
        => OriginalShape.AppendTo(builder, placement.Nest(_translation, _rotation, _scale));

    internal override MassProperties ComputeMass()
    {
        MassProperties mass = default;
        mass.Add(OriginalShape.ComputeMass(), new ShapePlacement(_translation, _rotation, _scale));
        return mass;
    }

    internal override bool TryGetCastShape(CastShapeCache cache, in ShapePlacement placement, out CastShape cast)
        => OriginalShape.TryGetCastShape(cache, placement.Nest(_translation, _rotation, _scale), out cast);
}

/// <summary>
/// A shape of static geometry that is written directly against the simulation, for collision data none of the other
/// descriptions fit, such as a height field. Only works on a collider without a moving rigidbody, and only alone.
/// </summary>
internal abstract class KernelShape : RigidBodyShape
{
    /// <summary>Adds the shape to the simulation and says where the static that uses it goes.</summary>
    internal abstract TypedIndex Create(PhysicsWorld world, in ShapePlacement placement, out RigidPose pose);

    /// <summary>Removes what <see cref="Create"/> added. The static that used it is gone already.</summary>
    internal abstract void Release(PhysicsWorld world, TypedIndex index);

    /// <summary>
    /// Adds the indices of all triangles that a box touches on its way, for casts and overlaps. Everything is in the space of the
    /// static. Too many do no harm but cost time.
    /// </summary>
    /// <param name="world">The world of the shape.</param>
    /// <param name="index">The shape <see cref="Create"/> returned.</param>
    /// <param name="min">Lower corner of the box.</param>
    /// <param name="max">Upper corner of the box.</param>
    /// <param name="sweep">The way the box moves. Zero for a resting one.</param>
    /// <param name="found">Where to add them, with memory from the world's pool.</param>
    internal abstract void FindTriangles(PhysicsWorld world, TypedIndex index, NVector3 min, NVector3 max, NVector3 sweep, ref ChildOverlapsCollection found);

    /// <summary>One triangle in the space of the static.</summary>
    internal abstract void GetTriangle(PhysicsWorld world, TypedIndex index, int triangle, out KernelTriangle result);

    internal sealed override void AppendTo(ShapeBuilder builder, in ShapePlacement placement) => builder.AddKernelShape(this, placement);

    internal override MassProperties ComputeMass() => default;
}

/// <summary>A <see cref="KernelShape"/> whose simulation shape consists of triangles, which answers the questions of queries itself.</summary>
internal abstract unsafe class KernelShape<TShape> : KernelShape
    where TShape : unmanaged, IHomogeneousCompoundShape<KernelTriangle, TriangleWide>
{
    private readonly struct Collector(ChildOverlapsCollection* found, BufferPool pool) : IBreakableForEach<int>
    {
        public bool LoopBody(int index)
        {
            found->Allocate(pool) = index;
            return true;
        }
    }

    internal sealed override void FindTriangles(PhysicsWorld world, TypedIndex index, NVector3 min, NVector3 max, NVector3 sweep, ref ChildOverlapsCollection found)
    {
        ref TShape shape = ref world.Simulation.Shapes.GetShape<TShape>(index.Index);
        fixed (ChildOverlapsCollection* pointer = &found)
        {
            if (sweep != NVector3.Zero)
            {
                shape.FindLocalOverlaps<ChildOverlapsCollection>(min, max, sweep, 1f, world.Pool, world.Simulation.Shapes, pointer);
                return;
            }
            var collector = new Collector(pointer, world.Pool);
            shape.FindLocalOverlaps(min, max, world.Pool, world.Simulation.Shapes, ref collector);
        }
    }

    internal sealed override void GetTriangle(PhysicsWorld world, TypedIndex index, int triangle, out KernelTriangle result)
        => world.Simulation.Shapes.GetShape<TShape>(index.Index).GetLocalChild(triangle, out result);
}
