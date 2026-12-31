// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.CollisionDetection.CollisionTasks;
using BepuPhysics.CollisionDetection.SweepTasks;

using BepuUtilities;
using BepuUtilities.Memory;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Teaches the simulation to collide everything with a <see cref="Heightfield"/>. Finding triangles, testing convex
/// shapes against them and removing contacts on inner edges is the simulation's own code for meshes; this adds what is
/// special about a terrain.
/// </summary>
/// <remarks>
/// Triangles are thin and only push bodies away that are in front of them. A body that got deep into the ground, because
/// it was fast or was put there, would fall forever. So as long as such a shape still reaches the surface, it is tested
/// with one large triangle instead, a little above its lower end, which pushes it up and out. A shape that is below the
/// surface as a whole is left alone: there can be a cave.
/// </remarks>
internal static class HeightfieldContacts
{
    /// <summary>
    /// A shape that is below the surface by this part of its size still counts as reaching it. Keeps thin shapes that
    /// sink in a little.
    /// </summary>
    private const float Tolerance = 0.05f;

    /// <summary>
    /// From this part of its size on a shape counts as deep in the ground, and it is not tested with more. That is enough
    /// to push it out as fast as contacts may.
    /// </summary>
    private const float MaximumDepth = 0.15f;

    public static void Register(Simulation simulation)
    {
        CollisionTaskRegistry tasks = simulation.NarrowPhase.CollisionTaskRegistry;
        RegisterConvex<Sphere, SphereWide>(tasks);
        RegisterConvex<Capsule, CapsuleWide>(tasks);
        RegisterConvex<Box, BoxWide>(tasks);
        RegisterConvex<Triangle, TriangleWide>(tasks);
        RegisterConvex<Cylinder, CylinderWide>(tasks);
        RegisterConvex<ConvexHull, ConvexHullWide>(tasks);
        RegisterCompound<Compound>(tasks);
        RegisterCompound<BigCompound>(tasks);
        tasks.Register(new CompoundPairCollisionTask<Mesh, Heightfield, MeshPairOverlapFinder<Mesh, Heightfield>, HeightfieldMeshContinuations, CompoundMeshReduction>());
        tasks.Register(new HeightfieldTriangleTask());

        SweepTaskRegistry sweeps = simulation.NarrowPhase.SweepTaskRegistry;
        RegisterConvexSweep<Sphere, SphereWide>(sweeps);
        RegisterConvexSweep<Capsule, CapsuleWide>(sweeps);
        RegisterConvexSweep<Box, BoxWide>(sweeps);
        RegisterConvexSweep<Triangle, TriangleWide>(sweeps);
        RegisterConvexSweep<Cylinder, CylinderWide>(sweeps);
        RegisterConvexSweep<ConvexHull, ConvexHullWide>(sweeps);
        RegisterCompoundSweep<Compound>(sweeps);
        RegisterCompoundSweep<BigCompound>(sweeps);
    }

    private static void RegisterConvex<TConvex, TConvexWide>(CollisionTaskRegistry tasks)
        where TConvex : unmanaged, IConvexShape where TConvexWide : unmanaged, IShapeWide<TConvex>
        => tasks.Register(new ConvexCompoundCollisionTask<TConvex, Heightfield, ConvexCompoundOverlapFinder<TConvex, TConvexWide, Heightfield>, HeightfieldConvexContinuations<TConvex>, MeshReduction>());

    private static void RegisterCompound<TCompound>(CollisionTaskRegistry tasks) where TCompound : unmanaged, ICompoundShape
        => tasks.Register(new CompoundPairCollisionTask<TCompound, Heightfield, CompoundPairOverlapFinder<TCompound, Heightfield>, HeightfieldCompoundContinuations<TCompound>, CompoundMeshReduction>());

    private static void RegisterConvexSweep<TConvex, TConvexWide>(SweepTaskRegistry sweeps)
        where TConvex : unmanaged, IConvexShape where TConvexWide : unmanaged, IShapeWide<TConvex>
        => sweeps.Register(new ConvexHomogeneousCompoundSweepTask<TConvex, TConvexWide, Heightfield, Triangle, TriangleWide, ConvexCompoundSweepOverlapFinder<TConvex, Heightfield>>());

    private static void RegisterCompoundSweep<TCompound>(SweepTaskRegistry sweeps) where TCompound : unmanaged, ICompoundShape
        => sweeps.Register(new CompoundHomogeneousCompoundSweepTask<TCompound, Heightfield, Triangle, TriangleWide, CompoundPairSweepOverlapFinder<TCompound, Heightfield>>());

    /// <summary>Same as the generic version, for a part of a compound.</summary>
    public static bool IsDeep(in Heightfield terrain, NVector3 center, NQuaternion orientation, TypedIndex shape, Shapes shapes, out Triangle floor)
    {
        switch (shape.Type)
        {
            case Sphere.Id: return IsDeep(terrain, center, orientation, shapes.GetShape<Sphere>(shape.Index), out floor);
            case Capsule.Id: return IsDeep(terrain, center, orientation, shapes.GetShape<Capsule>(shape.Index), out floor);
            case Box.Id: return IsDeep(terrain, center, orientation, shapes.GetShape<Box>(shape.Index), out floor);
            case Cylinder.Id: return IsDeep(terrain, center, orientation, shapes.GetShape<Cylinder>(shape.Index), out floor);
            case ConvexHull.Id: return IsDeep(terrain, center, orientation, shapes.GetShape<ConvexHull>(shape.Index), out floor);
            default: floor = default; return false;
        }
    }

    /// <summary>
    /// Whether a shape is deep in the ground but still reaches the surface. <paramref name="floor"/> is the triangle to
    /// test it with then, in the space of the terrain.
    /// </summary>
    public static bool IsDeep<TConvex>(in Heightfield terrain, NVector3 center, NQuaternion orientation, in TConvex shape, out Triangle floor) where TConvex : unmanaged, IConvexShape
    {
        floor = default;
        if (!terrain.TryGetSurface(center.X, center.Z, out float surface, out NVector3 normal, out bool solid) || !solid) return false;

        shape.ComputeBounds(orientation, out NVector3 min, out NVector3 max);
        float surfaceAbove = surface - center.Y;
        if (surfaceAbove <= min.Y + MaximumDepth * (max.Y - min.Y)) return false;

        // On uneven ground a corner may well be lower than the surface at the center. What cannot be is that the surface
        // cuts the vertical line through the center: a shape at rest is above it there.
        float reach = 2f * (max.Y - min.Y);
        var pose = new RigidPose(default, orientation);
        if (!shape.RayTest(pose, new NVector3(0f, -reach, 0f), NVector3.UnitY, out float toBottom, out _)
            || !shape.RayTest(pose, new NVector3(0f, reach, 0f), -NVector3.UnitY, out float toTop, out _)) return false;
        float bottom = toBottom - reach, top = reach - toTop;
        float allowed = bottom + MaximumDepth * (top - bottom);
        if (surfaceAbove <= allowed) return false;

        // The size along the normal is the height of the bounds in a frame that has the normal as its Y axis.
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(normal, NVector3.UnitY, out NQuaternion toNormal);
        QuaternionEx.ConcatenateWithoutOverlap(orientation, toNormal, out NQuaternion turned);
        shape.ComputeBounds(turned, out min, out max);
        float size = BepuMath.MaxComponent(max - min);
        if (surfaceAbove * normal.Y > max.Y + Tolerance * size) return false;

        NVector3 tangent = NVector3.Normalize(NVector3.Cross(normal, NVector3.UnitZ)) * (4f * size);
        NVector3 bitangent = NVector3.Cross(tangent, normal);
        var middle = new NVector3(center.X, center.Y + allowed, center.Z);
        floor.A = middle + tangent;
        floor.B = middle - 0.5f * tangent + 0.8660254f * bitangent;
        floor.C = middle - 0.5f * tangent - 0.8660254f * bitangent;
        return true;
    }

    /// <summary>
    /// Whether the border next to a body acts as if the surface went on behind it. Large worlds are tiled, and a body
    /// that comes from the next tile is as high as this one and must not trip over its edge. For a body that stands
    /// lower the border is a wall.
    /// </summary>
    /// <param name="terrain">The terrain.</param>
    /// <param name="reachMin">Lower end of where the body may get during the step, in the space of the terrain.</param>
    /// <param name="reachMax">Upper end.</param>
    /// <param name="center">Position of the body in the same space.</param>
    /// <param name="orientation">Orientation of the body. Gets the one in which Y is the normal of the ground.</param>
    /// <param name="height">How high the center is above the ground.</param>
    /// <returns>False when the body is not near the border. Otherwise <see cref="IsLevel"/> decides.</returns>
    public static bool TryGetBorder(in Heightfield terrain, NVector3 reachMin, NVector3 reachMax, NVector3 center, ref NQuaternion orientation, out float height)
    {
        height = 0f;
        float sizeX = terrain.CellsX * terrain.CellSize, sizeZ = terrain.CellsZ * terrain.CellSize;
        if (reachMin.X > 0f && reachMin.Z > 0f && reachMax.X < sizeX && reachMax.Z < sizeZ) return false;

        var nearest = new NVector3(Math.Clamp(center.X, 0f, sizeX), 0f, Math.Clamp(center.Z, 0f, sizeZ));
        if (!terrain.TryGetSurface(nearest.X, nearest.Z, out nearest.Y, out NVector3 normal, out _)) return false;
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(normal, NVector3.UnitY, out NQuaternion toNormal);
        orientation = QuaternionEx.Concatenate(orientation, toNormal);
        height = NVector3.Dot(center - nearest, normal);
        return true;
    }

    /// <summary>Whether a body reaches no more than a tenth of its size below the ground, or less.</summary>
    /// <param name="height">From <see cref="TryGetBorder"/>.</param>
    /// <param name="min">Lower end of the bounds of the body in that orientation.</param>
    /// <param name="max">Upper end.</param>
    public static bool IsLevel(float height, NVector3 min, NVector3 max) => height + min.Y >= -0.1f * (max.Y - min.Y);

    /// <summary>Moves a triangle by the opposite of an offset.</summary>
    public static Triangle Relative(in Triangle triangle, NVector3 offset) => new(triangle.A - offset, triangle.B - offset, triangle.C - offset);

    /// <summary>
    /// Gives a triangle of a body its partner. A triangle has no inside, so the test between triangles cannot tell how
    /// deep it is in the ground; <see cref="HeightfieldTriangleTask"/> can.
    /// </summary>
    /// <param name="top">Highest point of the whole body, below which the ground may not be.</param>
    public static void PrepareForTriangle(ref Triangle ground, float top, out int type)
    {
        type = HeightfieldTriangleTask.GroundTriangleType;
        // Without an area it does not collide.
        if (MathF.Min(ground.A.Y, MathF.Min(ground.B.Y, ground.C.Y)) > top) ground = default;
    }

    public static float FindTop(NVector3 position, NVector3 min, NVector3 max)
        => position.Y + max.Y + Tolerance * BepuMath.MaxComponent(max - min);
}

/// <summary>
/// The place near a body that triangles are given relative to, and how contact reduction finds more of them. Kept
/// behind the triangles of the continuation, which outlives the pair.
/// </summary>
internal unsafe struct HeightfieldFrame
{
    private void* _terrain;
    private int _x, _z;
    private float _y;

    /// <summary>The frame in the space of the terrain.</summary>
    public NVector3 Position;

    /// <summary>Takes the triangle memory of a continuation, with room for the frame in the last place.</summary>
    public static ref HeightfieldFrame Create(void* terrain, NVector3 center, int triangleCount, BufferPool pool, out Buffer<Triangle> triangles)
    {
        pool.Take(triangleCount + 1, out triangles);
        ref HeightfieldFrame frame = ref Unsafe.As<Triangle, HeightfieldFrame>(ref triangles[triangleCount]);
        ref Heightfield heightfield = ref Unsafe.AsRef<Heightfield>(terrain);
        frame._terrain = terrain;
        heightfield.GetNearestPoint(center, out frame._x, out frame._z, out frame._y);
        frame.Position = new NVector3(frame._x * heightfield.CellSize, frame._y, frame._z * heightfield.CellSize);
        return ref frame;
    }

    public readonly void GetTriangle(int index, out Triangle triangle) => Unsafe.AsRef<Heightfield>(_terrain).GetTriangle(index, _x, _z, _y, out triangle);

    // Contact reduction knows the terrain only as a pointer and these functions.
    public static readonly delegate*<void*, NVector3, NVector3, BufferPool, Shapes, ref MeshReduction.ChildEnumerator, void> FindTrianglesFunction = &FindTriangles;
    public static readonly delegate*<void*, int, out Triangle, void> GetTriangleFunction = &GetTriangleOf;
    public static readonly delegate*<void*, NVector3, NVector3, bool> IsOpenBorderFunction = &IsOpenBorder;

    private static void FindTriangles(void* frame, NVector3 min, NVector3 max, BufferPool pool, Shapes shapes, ref MeshReduction.ChildEnumerator enumerator)
    {
        ref HeightfieldFrame self = ref Unsafe.AsRef<HeightfieldFrame>(frame);
        Unsafe.AsRef<Heightfield>(self._terrain).FindLocalOverlaps(min + self.Position, max + self.Position, pool, shapes, ref enumerator);
    }

    /// <summary>Whether something pushes against an outer edge of the terrain from outside.</summary>
    private static bool IsOpenBorder(void* frame, NVector3 contact, NVector3 normal)
    {
        ref HeightfieldFrame self = ref Unsafe.AsRef<HeightfieldFrame>(frame);
        ref Heightfield terrain = ref Unsafe.AsRef<Heightfield>(self._terrain);
        float cell = terrain.CellSize, near = 1e-3f * cell;
        return (normal.X > 0f && contact.X + self._x * cell <= near) || (normal.X < 0f && (terrain.CellsX - self._x) * cell - contact.X <= near)
               || (normal.Z > 0f && contact.Z + self._z * cell <= near) || (normal.Z < 0f && (terrain.CellsZ - self._z) * cell - contact.Z <= near);
    }

    private static void GetTriangleOf(void* frame, int index, out Triangle triangle) => Unsafe.AsRef<HeightfieldFrame>(frame).GetTriangle(index, out triangle);
}

/// <summary>One convex shape on a terrain.</summary>
internal unsafe struct HeightfieldConvexContinuations<TConvex> : IConvexCompoundContinuationHandler<MeshReduction> where TConvex : unmanaged, IConvexShape
{
    private NVector3 _origin;
    private Triangle _floor;
    private bool _isDeep;
    private float _top;

    public readonly CollisionContinuationType CollisionContinuationType => CollisionContinuationType.MeshReduction;

    public ref MeshReduction CreateContinuation<TCallbacks>(ref CollisionBatcher<TCallbacks> collisionBatcher, int childCount,
        in BoundsTestedPair pair, in OverlapQueryForPair pairQuery, out int continuationIndex) where TCallbacks : struct, ICollisionCallbacks
    {
        ref MeshReduction continuation = ref collisionBatcher.MeshReductions.CreateContinuation(childCount, collisionBatcher.Pool, out continuationIndex);
        NVector3 center = -pair.OffsetB;
        ref HeightfieldFrame frame = ref HeightfieldFrame.Create(pair.B, center, childCount, collisionBatcher.Pool, out continuation.Triangles);
        continuation.MeshOrientation = NQuaternion.Identity;
        continuation.RequiresFlip = pair.FlipMask == 0;
        continuation.IsOpenBorderThunk = null;
        NQuaternion turned = pair.OrientationA;
        if (HeightfieldContacts.TryGetBorder(Unsafe.AsRef<Heightfield>(pair.B), pairQuery.Min, pairQuery.Max, center, ref turned, out float height))
        {
            Unsafe.AsRef<TConvex>(pair.A).ComputeBounds(turned, out NVector3 low, out NVector3 high);
            if (HeightfieldContacts.IsLevel(height, low, high)) continuation.IsOpenBorderThunk = HeightfieldFrame.IsOpenBorderFunction;
        }
        continuation.QueryBounds.Min = pairQuery.Min - frame.Position;
        continuation.QueryBounds.Max = pairQuery.Max - frame.Position;
        continuation.Mesh = Unsafe.AsPointer(ref frame);
        continuation.FindLocalOverlapsThunk = HeightfieldFrame.FindTrianglesFunction;
        continuation.GetLocalChildThunk = HeightfieldFrame.GetTriangleFunction;
        continuation.DoubleSided = false;

        _origin = frame.Position;
        if (typeof(TConvex) == typeof(Triangle))
        {
            _isDeep = false;
            Unsafe.AsRef<TConvex>(pair.A).ComputeBounds(pair.OrientationA, out NVector3 min, out NVector3 max);
            _top = HeightfieldContacts.FindTop(center - _origin, min, max);
        }
        else
        {
            _isDeep = HeightfieldContacts.IsDeep(Unsafe.AsRef<Heightfield>(pair.B), center, pair.OrientationA, Unsafe.AsRef<TConvex>(pair.A), out _floor);
            _floor = HeightfieldContacts.Relative(_floor, _origin);
        }
        return ref continuation;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void ConfigureContinuationChild<TCallbacks>(ref CollisionBatcher<TCallbacks> collisionBatcher, ref MeshReduction continuation, int continuationChildIndex,
        in BoundsTestedPair pair, int shapeTypeA, int childIndex, out RigidPose childPoseB, out int childTypeB, out void* childShapeDataB) where TCallbacks : struct, ICollisionCallbacks
    {
        ref Triangle triangle = ref continuation.Triangles[continuationChildIndex];
        // One floor is enough. Triangles without an area do not collide.
        if (_isDeep) triangle = continuationChildIndex == 0 ? _floor : default;
        else Unsafe.AsRef<HeightfieldFrame>(continuation.Mesh).GetTriangle(childIndex, out triangle);
        childShapeDataB = Unsafe.AsPointer(ref triangle);
        childTypeB = Triangle.Id;
        if (typeof(TConvex) == typeof(Triangle)) HeightfieldContacts.PrepareForTriangle(ref triangle, _top, out childTypeB);
        childPoseB = new RigidPose(_origin);

        ref NonconvexReductionChild child = ref continuation.Inner.Children[continuationChildIndex];
        if (pair.FlipMask < 0)
        {
            child.ChildIndexA = childIndex;
            child.ChildIndexB = 0;
            child.OffsetA = _origin;
            child.OffsetB = default;
        }
        else
        {
            child.ChildIndexA = 0;
            child.ChildIndexB = childIndex;
            child.OffsetA = default;
            child.OffsetB = _origin;
        }
    }
}

/// <summary>A compound on a terrain.</summary>
internal unsafe struct HeightfieldCompoundContinuations<TCompound> : ICompoundPairContinuationHandler<CompoundMeshReduction> where TCompound : unmanaged, ICompoundShape
{
    private NVector3 _origin;
    private Triangle _floor; // of the current part, when it is deep in the ground
    private bool _isDeep, _hasFloor;
    private float _top;

    public readonly CollisionContinuationType CollisionContinuationType => CollisionContinuationType.CompoundMeshReduction;

    public ref CompoundMeshReduction CreateContinuation<TCallbacks>(ref CollisionBatcher<TCallbacks> collisionBatcher, int childCount,
        ref Buffer<ChildOverlapsCollection> pairOverlaps, ref Buffer<OverlapQueryForPair> pairQueries, in BoundsTestedPair pair, out int continuationIndex)
        where TCallbacks : struct, ICollisionCallbacks
    {
        _top = float.NaN;
        ref CompoundMeshReduction continuation = ref Create(ref collisionBatcher, childCount, 0, ref pairOverlaps, ref pairQueries, pair, out continuationIndex, out _origin);

        NVector3 reachMin = pairQueries[0].Min, reachMax = pairQueries[0].Max;
        for (int i = 1; i < pairQueries.Length; i++)
        {
            reachMin = NVector3.Min(reachMin, pairQueries[i].Min);
            reachMax = NVector3.Max(reachMax, pairQueries[i].Max);
        }
        NQuaternion turned = pair.OrientationA;
        if (HeightfieldContacts.TryGetBorder(Unsafe.AsRef<Heightfield>(pair.B), reachMin, reachMax, -pair.OffsetB, ref turned, out float height))
        {
            Unsafe.AsRef<TCompound>(pair.A).ComputeBounds(turned, collisionBatcher.Shapes, out NVector3 low, out NVector3 high);
            if (HeightfieldContacts.IsLevel(height, low, high)) continuation.IsOpenBorderThunk = HeightfieldFrame.IsOpenBorderFunction;
        }
        return ref continuation;
    }

    /// <summary>Prepares contact reduction for a body of several parts.</summary>
    /// <param name="extraTriangles">Room for triangles of the body, behind those of the terrain.</param>
    public static ref CompoundMeshReduction Create<TCallbacks>(ref CollisionBatcher<TCallbacks> batcher, int childCount, int extraTriangles,
        ref Buffer<ChildOverlapsCollection> pairOverlaps, ref Buffer<OverlapQueryForPair> pairQueries, in BoundsTestedPair pair, out int continuationIndex, out NVector3 origin)
        where TCallbacks : struct, ICollisionCallbacks
    {
        ref CompoundMeshReduction continuation = ref batcher.CompoundMeshReductions.CreateContinuation(childCount, batcher.Pool, out continuationIndex);
        ref HeightfieldFrame frame = ref HeightfieldFrame.Create(pair.B, -pair.OffsetB, childCount + extraTriangles, batcher.Pool, out continuation.Triangles);
        batcher.Pool.Take(pairOverlaps.Length, out continuation.ChildManifoldRegions);
        batcher.Pool.Take(pairOverlaps.Length, out continuation.QueryBounds);
        continuation.RegionCount = pairOverlaps.Length;
        continuation.MeshOrientation = NQuaternion.Identity;
        continuation.RequiresFlip = pair.FlipMask == 0;
        continuation.Mesh = Unsafe.AsPointer(ref frame);
        continuation.FindLocalOverlapsThunk = HeightfieldFrame.FindTrianglesFunction;
        continuation.GetLocalChildThunk = HeightfieldFrame.GetTriangleFunction;
        continuation.DoubleSided = false;
        continuation.IsOpenBorderThunk = null;
        origin = frame.Position;

        // For all parts now: the last ones may have no triangles, and then the pair is finished before their turn.
        int start = 0;
        for (int i = 0; i < pairOverlaps.Length; i++)
        {
            continuation.ChildManifoldRegions[i] = (start, pairOverlaps[i].Count);
            start += pairOverlaps[i].Count;
            continuation.QueryBounds[i].Min = pairQueries[i].Min - origin;
            continuation.QueryBounds[i].Max = pairQueries[i].Max - origin;
        }
        return ref continuation;
    }

    public void GetChildAData<TCallbacks>(ref CollisionBatcher<TCallbacks> collisionBatcher, ref CompoundMeshReduction continuation, in BoundsTestedPair pair, int childIndexA,
        out RigidPose childPoseA, out int childTypeA, out void* childShapeDataA) where TCallbacks : struct, ICollisionCallbacks
    {
        ref TCompound compound = ref Unsafe.AsRef<TCompound>(pair.A);
        ref CompoundChild child = ref compound.GetChild(childIndexA);
        Compound.GetRotatedChildPose(child.LocalPosition, child.LocalOrientation, pair.OrientationA, out childPoseA);
        childTypeA = child.ShapeIndex.Type;
        collisionBatcher.Shapes[childTypeA].GetShapeData(child.ShapeIndex.Index, out childShapeDataA, out _);

        _isDeep = _hasFloor = false;
        if (childTypeA != Triangle.Id)
        {
            _isDeep = HeightfieldContacts.IsDeep(Unsafe.AsRef<Heightfield>(pair.B), childPoseA.Position - pair.OffsetB, childPoseA.Orientation, child.ShapeIndex, collisionBatcher.Shapes, out _floor);
            _floor = HeightfieldContacts.Relative(_floor, _origin);
        }
        else if (float.IsNaN(_top))
        {
            compound.ComputeBounds(pair.OrientationA, collisionBatcher.Shapes, out NVector3 min, out NVector3 max);
            _top = HeightfieldContacts.FindTop(-pair.OffsetB - _origin, min, max);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void ConfigureContinuationChild<TCallbacks>(ref CollisionBatcher<TCallbacks> collisionBatcher, ref CompoundMeshReduction continuation, int continuationChildIndex,
        in BoundsTestedPair pair, int childIndexA, int childTypeA, int childIndexB, in RigidPose childPoseA, out RigidPose childPoseB, out int childTypeB, out void* childShapeDataB)
        where TCallbacks : struct, ICollisionCallbacks
    {
        childPoseB = new RigidPose(_origin);
        SetChild(ref continuation, continuationChildIndex, pair, childIndexA, childIndexB, childPoseA.Position, _origin, childTypeA, _top, out childTypeB, out childShapeDataB);
        if (!_isDeep) return;
        // One floor is enough. Triangles without an area do not collide.
        continuation.Triangles[continuationChildIndex] = _hasFloor ? default : _floor;
        _hasFloor = true;
    }

    public static void SetChild(ref CompoundMeshReduction continuation, int continuationChildIndex, in BoundsTestedPair pair, int childIndexA, int childIndexB,
        NVector3 offsetA, NVector3 offsetB, int childTypeA, float top, out int childTypeB, out void* childShapeDataB)
    {
        ref Triangle triangle = ref continuation.Triangles[continuationChildIndex];
        Unsafe.AsRef<HeightfieldFrame>(continuation.Mesh).GetTriangle(childIndexB, out triangle);
        childShapeDataB = Unsafe.AsPointer(ref triangle);
        childTypeB = Triangle.Id;
        if (childTypeA == Triangle.Id) HeightfieldContacts.PrepareForTriangle(ref triangle, top, out childTypeB);

        ref NonconvexReductionChild child = ref continuation.Inner.Children[continuationChildIndex];
        if (pair.FlipMask < 0)
        {
            child.ChildIndexA = childIndexB;
            child.ChildIndexB = childIndexA;
            child.OffsetA = offsetB;
            child.OffsetB = offsetA;
        }
        else
        {
            child.ChildIndexA = childIndexA;
            child.ChildIndexB = childIndexB;
            child.OffsetA = offsetA;
            child.OffsetB = offsetB;
        }
    }
}

/// <summary>A body with one concave mesh on a terrain.</summary>
internal unsafe struct HeightfieldMeshContinuations : ICompoundPairContinuationHandler<CompoundMeshReduction>
{
    private NVector3 _origin;
    private float _top;
    private int _nextTriangleOfBody;

    public readonly CollisionContinuationType CollisionContinuationType => CollisionContinuationType.CompoundMeshReduction;

    public ref CompoundMeshReduction CreateContinuation<TCallbacks>(ref CollisionBatcher<TCallbacks> collisionBatcher, int childCount,
        ref Buffer<ChildOverlapsCollection> pairOverlaps, ref Buffer<OverlapQueryForPair> pairQueries, in BoundsTestedPair pair, out int continuationIndex)
        where TCallbacks : struct, ICollisionCallbacks
    {
        _nextTriangleOfBody = childCount;
        ref CompoundMeshReduction continuation = ref HeightfieldCompoundContinuations<Compound>.Create(ref collisionBatcher, childCount, pairOverlaps.Length,
            ref pairOverlaps, ref pairQueries, pair, out continuationIndex, out _origin);
        Unsafe.AsRef<Mesh>(pair.A).ComputeBounds(pair.OrientationA, out NVector3 min, out NVector3 max);
        _top = HeightfieldContacts.FindTop(-pair.OffsetB - _origin, min, max);
        return ref continuation;
    }

    public void GetChildAData<TCallbacks>(ref CollisionBatcher<TCallbacks> collisionBatcher, ref CompoundMeshReduction continuation, in BoundsTestedPair pair, int childIndexA,
        out RigidPose childPoseA, out int childTypeA, out void* childShapeDataA) where TCallbacks : struct, ICollisionCallbacks
    {
        ref Triangle triangle = ref continuation.Triangles[_nextTriangleOfBody++];
        Unsafe.AsRef<Mesh>(pair.A).GetLocalChild(childIndexA, out triangle);
        childShapeDataA = Unsafe.AsPointer(ref triangle);
        childTypeA = Triangle.Id;
        childPoseA = new RigidPose(default, pair.OrientationA);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void ConfigureContinuationChild<TCallbacks>(ref CollisionBatcher<TCallbacks> collisionBatcher, ref CompoundMeshReduction continuation, int continuationChildIndex,
        in BoundsTestedPair pair, int childIndexA, int childTypeA, int childIndexB, in RigidPose childPoseA, out RigidPose childPoseB, out int childTypeB, out void* childShapeDataB)
        where TCallbacks : struct, ICollisionCallbacks
    {
        childPoseB = new RigidPose(_origin);
        HeightfieldCompoundContinuations<Compound>.SetChild(ref continuation, continuationChildIndex, pair, childIndexA, childIndexB, default, _origin, Triangle.Id, _top, out childTypeB, out childShapeDataB);
    }
}

/// <summary>
/// A triangle of a body against one of the ground. The contacts are the corners of the area where the two overlap seen
/// along the normal of the ground, and how deep the body's triangle is below the ground there.
/// </summary>
internal sealed class HeightfieldTriangleTask : CollisionTask
{
    /// <summary>Stands for a triangle of a terrain that meets a triangle of a body. No shape has this type.</summary>
    public const int GroundTriangleType = Heightfield.Id + 1;

    // Three corners, and at most one more for each edge that cuts something off.
    private const int MaximumCornerCount = 6;

    private struct Corner
    {
        public NVector3 Position;
        public float Side; // distance to the edge that is being cut along
        public int Id;
    }

    public HeightfieldTriangleTask()
    {
        BatchSize = 32;
        ShapeTypeIndexA = Triangle.Id;
        ShapeTypeIndexB = GroundTriangleType;
        PairType = CollisionTaskPairType.StandardPair;
    }

    public override unsafe void ExecuteBatch<TCallbacks>(ref UntypedList batch, ref CollisionBatcher<TCallbacks> batcher)
    {
        Buffer<CollisionPair> pairs = batch.Buffer.As<CollisionPair>();
        for (int i = 0; i < batch.Count; i++)
        {
            ref CollisionPair pair = ref pairs[i];
            Collide(Unsafe.AsRef<Triangle>(pair.A), pair.OrientationA, Unsafe.AsRef<Triangle>(pair.B), pair.OffsetB, pair.SpeculativeMargin, out ConvexContactManifold manifold);
            if (pair.FlipMask < 0)
            {
                // The caller named the terrain first.
                manifold.Normal = -manifold.Normal;
                manifold.OffsetB = -manifold.OffsetB;
                for (int j = 0; j < manifold.Count; j++)
                    Unsafe.Add(ref manifold.Contact0, j).Offset += manifold.OffsetB;
            }
            batcher.ProcessConvexResult(ref manifold, ref pair.Continuation);
        }
    }

    [SkipLocalsInit]
    private static unsafe void Collide(in Triangle body, NQuaternion orientation, in Triangle ground, NVector3 offset, float margin, out ConvexContactManifold manifold)
    {
        manifold = default;
        manifold.OffsetB = offset;
        NVector3 normal = NVector3.Cross(ground.C - ground.A, ground.B - ground.A);
        float length = normal.Length();
        if (length == 0f) return;
        normal /= length;

        NVector3 a = ground.A + offset, b = ground.B + offset, c = ground.C + offset;
        Corner* corners = stackalloc Corner[MaximumCornerCount], other = stackalloc Corner[MaximumCornerCount];
        corners[0] = new Corner { Position = BepuMath.Rotate(orientation, body.A), Id = 0 };
        corners[1] = new Corner { Position = BepuMath.Rotate(orientation, body.B), Id = 1 };
        corners[2] = new Corner { Position = BepuMath.Rotate(orientation, body.C), Id = 2 };
        int count = 3;
        Cut(corners, ref count, other, a, NVector3.Cross(normal, b - a), 1);
        Cut(other, ref count, corners, b, NVector3.Cross(normal, c - b), 2);
        Cut(corners, ref count, other, c, NVector3.Cross(normal, a - c), 3);
        if (count == 0) return;

        // From here on Side is the depth.
        int kept = 0;
        for (int i = 0; i < count; i++)
        {
            other[i].Side = NVector3.Dot(a - other[i].Position, normal);
            if (other[i].Side >= -margin) corners[kept++] = other[i];
        }
        if (kept > 4) kept = Reduce(corners, kept, normal);

        manifold.Normal = normal;
        manifold.Count = kept;
        for (int i = 0; i < kept; i++)
        {
            ref ConvexContact contact = ref Unsafe.Add(ref manifold.Contact0, i);
            contact.Offset = corners[i].Position + normal * corners[i].Side;
            contact.Depth = corners[i].Side;
            // The flag tells contact reduction that the normal is that of the surface.
            contact.FeatureId = corners[i].Id | MeshReduction.FaceCollisionFlag;
        }
    }

    /// <summary>Removes the part of a polygon that is outside of an edge.</summary>
    private static unsafe void Cut(Corner* source, ref int count, Corner* target, NVector3 edge, NVector3 outward, int edgeId)
    {
        for (int i = 0; i < count; i++) source[i].Side = NVector3.Dot(source[i].Position - edge, outward);
        int kept = 0;
        for (int i = 0; i < count; i++)
        {
            ref Corner current = ref source[i], next = ref source[i + 1 == count ? 0 : i + 1];
            if (current.Side <= 0f) target[kept++] = current;
            if (current.Side < 0f != next.Side < 0f && current.Side != 0f && next.Side != 0f)
                target[kept++] = new Corner
                {
                    Position = NVector3.Lerp(current.Position, next.Position, current.Side / (current.Side - next.Side)),
                    Id = current.Id * 4 + edgeId + 3,
                };
        }
        count = kept;
    }

    /// <summary>Keeps the deepest corner and three that span as much area as possible.</summary>
    private static unsafe int Reduce(Corner* corners, int count, NVector3 normal)
    {
        for (int slot = 0; slot < 4; slot++)
        {
            int best = slot;
            float bestScore = float.MinValue;
            for (int i = slot; i < count; i++)
            {
                NVector3 offset = corners[i].Position - corners[0].Position;
                float score = slot switch
                {
                    0 => corners[i].Side,
                    1 => offset.LengthSquared(),
                    2 => MathF.Abs(NVector3.Dot(NVector3.Cross(corners[1].Position - corners[0].Position, offset), normal)),
                    // On the other side of the line than the third.
                    _ => -NVector3.Dot(NVector3.Cross(corners[1].Position - corners[0].Position, offset), normal)
                         * NVector3.Dot(NVector3.Cross(corners[1].Position - corners[0].Position, corners[2].Position - corners[0].Position), normal),
                };
                if (score <= bestScore) continue;
                bestScore = score;
                best = i;
            }
            (corners[slot], corners[best]) = (corners[best], corners[slot]);
        }
        return 4;
    }
}
