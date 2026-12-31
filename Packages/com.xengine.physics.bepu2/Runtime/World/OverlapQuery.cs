// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection.CollisionTasks;

using BepuUtilities;
using BepuUtilities.Memory;

using XEngine.Vector;

using KernelMesh = BepuPhysics.Collidables.Mesh;
using KernelTriangle = BepuPhysics.Collidables.Triangle;
using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Finds what a convex shape overlaps, and how deep. One instance per world, reused, so nothing is allocated.
/// </summary>
internal sealed unsafe class OverlapQuery(PhysicsWorld world)
{
    private readonly ConvexPenetration _penetration = new();
    private CastShape _shape;
    private ConvexCore _core;
    private QueryFilter _filter;

    // Null when only the answer counts, which then stops at the first overlap.
    private List<ShapeCastHit>? _results;
    private bool _found;

    // The body or static under test, and where its overlaps start in the list.
    private ColliderBinding? _single;
    private ColliderBinding[]? _children;
    private int _firstOfCurrent;

    /// <summary>Adds the deepest overlap with every collider to <paramref name="results"/>, in no particular order.</summary>
    public void All(in CastShape shape, in QueryFilter filter, List<ShapeCastHit> results)
    {
        _results = results;
        Search(shape, filter);
        _results = null;
    }

    /// <summary>Whether the shape overlaps anything.</summary>
    public bool Any(in CastShape shape, in QueryFilter filter)
    {
        _results = null;
        Search(shape, filter);
        return _found;
    }

    private void Search(in CastShape shape, in QueryFilter filter)
    {
        _found = false;
        _filter = filter;
        _shape = shape;
        _core = new ConvexCore(shape.TypeId, shape.Data, shape.Pose);
        shape.ComputeBounds(shape.Pose.Orientation, out NVector3 min, out NVector3 max);
        var enumerator = new Enumerator(this);
        world.Simulation.BroadPhase.GetOverlaps(min + shape.Pose.Position, max + shape.Pose.Position, world.Pool, ref enumerator);
        _single = null;
        _children = null;
    }

    private readonly struct Enumerator(OverlapQuery query) : IBreakableForEach<CollidableReference>
    {
        public bool LoopBody(CollidableReference collidable)
        {
            query.TestCollidable(collidable);
            return !query.IsDone;
        }
    }

    private bool IsDone => _found && _results == null;

    private void TestCollidable(CollidableReference collidable)
    {
        if (!world.TryEnter(collidable, _filter, out _single, out _children)) return;

        world.Locate(collidable, out RigidPose pose, out TypedIndex target);
        _firstOfCurrent = _results?.Count ?? 0;
        switch (target.Type)
        {
            case Compound.Id:
                ref Compound compound = ref world.Simulation.Shapes.GetShape<Compound>(target.Index);
                for (int i = 0; i < compound.Children.Length && !IsDone; i++)
                    TestChild(compound.Children, i, pose);
                break;

            case BigCompound.Id:
                ref BigCompound bigCompound = ref world.Simulation.Shapes.GetShape<BigCompound>(target.Index);
                GetLocalBox(_shape, pose, out NVector3 min, out NVector3 max);
                ChildOverlapsCollection found = default;
                var collector = new IndexCollector(&found, world.Pool);
                bigCompound.Tree.GetOverlaps(min, max, world.Pool, ref collector);
                for (int i = 0; i < found.Count && !IsDone; i++)
                    TestChild(bigCompound.Children, found.Overlaps[i], pose);
                found.Dispose(world.Pool);
                break;

            case <= ConvexHull.Id:
                world.Simulation.Shapes[target.Type].GetShapeData(target.Index, out void* data, out _);
                TestPart(target.Type, data, pose, 0);
                break;

            default:
                GetLocalBox(_shape, pose, out min, out max);
                found = default;
                FindTriangles(target, _single!, min, max, ref found);
                for (int i = 0; i < found.Count && !IsDone; i++)
                {
                    KernelTriangle triangle = GetTriangle(target, _single!, found.Overlaps[i]);
                    TestPart(KernelTriangle.Id, &triangle, pose, found.Overlaps[i]);
                }
                found.Dispose(world.Pool);
                break;
        }
    }

    private void TestChild(in Buffer<CompoundChild> children, int index, in RigidPose compoundPose)
    {
        if (_single == null && !_filter.Allows(_children![index])) return;

        ref CompoundChild child = ref children[index];
        world.Simulation.Shapes[child.ShapeIndex.Type].GetShapeData(child.ShapeIndex.Index, out void* data, out _);
        Compound.GetWorldPose(child.AsPose(), compoundPose, out RigidPose pose);
        TestPart(child.ShapeIndex.Type, data, pose, index);
    }

    private void TestPart(int typeId, void* data, in RigidPose pose, int child)
    {
        var target = new ConvexCore(typeId, data, pose);
        if (_results == null)
        {
            _found = ConvexDistance.Overlaps(_core, target);
            return;
        }
        if (!_penetration.Find(_core, target, out double depth, out Double3 normal, out Double3 point)) return;

        ColliderBinding binding = _single ?? _children![child];
        Collider collider = binding.Collider;
        int index = _firstOfCurrent;
        while (index < _results.Count && !ReferenceEquals(_results[index].Collider, collider)) index++;
        if (index < _results.Count && depth <= _results[index].Penetration) return;

        var hit = new ShapeCastHit
        {
            Hit = true,
            Penetration = (float)depth,
            Normal = (Float3)normal,
            Point = (Float3)(point - normal * depth),
            HitPoint = (Float3)point,
            Rigidbody = binding.Rigidbody,
            Collider = collider,
            Shape = PhysicsWorld.DescriptionOf(binding, child),
            Transform = collider.Transform,
        };
        if (index < _results.Count) _results[index] = hit;
        else _results.Add(hit);
    }

    // ---- Two colliders ----------------------------------------------------------------------------

    /// <summary>
    /// The deepest overlap between two colliders. The normal points from the second to the first: moving the first along
    /// it by <paramref name="depth"/> takes the two apart.
    /// </summary>
    public bool Between(ColliderBinding a, ColliderBinding b, out NVector3 normal, out float depth)
    {
        double deepest = 0.0;
        Double3 direction = default;
        for (int i = 0; world.TryGetPart(a, ref i, out TypedIndex shapeA, out RigidPose poseA); i++)
            for (int j = 0; world.TryGetPart(b, ref j, out TypedIndex shapeB, out RigidPose poseB); j++)
                TestPair(shapeA, poseA, a, shapeB, poseB, b, ref deepest, ref direction);

        normal = new NVector3((float)direction.X, (float)direction.Y, (float)direction.Z);
        depth = (float)deepest;
        return depth > 0f;
    }

    private void TestPair(TypedIndex shapeA, in RigidPose poseA, ColliderBinding a, TypedIndex shapeB, in RigidPose poseB, ColliderBinding b,
        ref double deepest, ref Double3 direction)
    {
        if (shapeA.Type <= ConvexHull.Id)
        {
            world.Simulation.Shapes[shapeA.Type].GetShapeData(shapeA.Index, out void* data, out _);
            TestAgainst(new CastShape { TypeId = shapeA.Type, Data = data, Pose = poseA }, shapeB, poseB, b, 1.0, ref deepest, ref direction);
            return;
        }
        if (shapeB.Type <= ConvexHull.Id)
        {
            world.Simulation.Shapes[shapeB.Type].GetShapeData(shapeB.Index, out void* data, out _);
            TestAgainst(new CastShape { TypeId = shapeB.Type, Data = data, Pose = poseB }, shapeA, poseA, a, -1.0, ref deepest, ref direction);
            return;
        }

        // Two meshes: the triangles of one that are inside the bounds of the other, one after another.
        world.Simulation.Shapes.UpdateBounds(poseB, shapeB, out BoundingBox bounds);
        NVector3 size = bounds.Max - bounds.Min;
        CastShape box = world.CastShapes.Box(new Box(size.X, size.Y, size.Z), new RigidPose((bounds.Min + bounds.Max) * 0.5f));
        GetLocalBox(box, poseA, out NVector3 min, out NVector3 max);
        ChildOverlapsCollection found = default;
        FindTriangles(shapeA, a, min, max, ref found);
        for (int i = 0; i < found.Count; i++)
        {
            KernelTriangle triangle = GetTriangle(shapeA, a, found.Overlaps[i]);
            TestAgainst(new CastShape { TypeId = KernelTriangle.Id, Data = &triangle, Pose = poseA }, shapeB, poseB, b, 1.0, ref deepest, ref direction);
        }
        found.Dispose(world.Pool);
    }

    /// <summary>Tests a convex shape against a convex shape or against the triangles near it.</summary>
    private void TestAgainst(in CastShape shape, TypedIndex target, in RigidPose pose, ColliderBinding binding, double sign, ref double deepest, ref Double3 direction)
    {
        var core = new ConvexCore(shape.TypeId, shape.Data, shape.Pose);
        if (target.Type <= ConvexHull.Id)
        {
            world.Simulation.Shapes[target.Type].GetShapeData(target.Index, out void* data, out _);
            KeepDeepest(core, new ConvexCore(target.Type, data, pose), sign, ref deepest, ref direction);
            return;
        }

        GetLocalBox(shape, pose, out NVector3 min, out NVector3 max);
        ChildOverlapsCollection found = default;
        FindTriangles(target, binding, min, max, ref found);
        for (int i = 0; i < found.Count; i++)
        {
            KernelTriangle triangle = GetTriangle(target, binding, found.Overlaps[i]);
            KeepDeepest(core, new ConvexCore(KernelTriangle.Id, &triangle, pose), sign, ref deepest, ref direction);
        }
        found.Dispose(world.Pool);
    }

    private void KeepDeepest(in ConvexCore a, in ConvexCore b, double sign, ref double deepest, ref Double3 direction)
    {
        if (!_penetration.Find(a, b, out double depth, out Double3 normal, out _) || depth <= deepest) return;
        deepest = depth;
        direction = normal * sign;
    }

    // ---- Triangles --------------------------------------------------------------------------------

    private readonly struct IndexCollector(ChildOverlapsCollection* found, BufferPool pool) : IBreakableForEach<int>
    {
        public bool LoopBody(int index)
        {
            found->Allocate(pool) = index;
            return true;
        }
    }

    /// <summary>The bounds of a shape in the space of something else.</summary>
    private static void GetLocalBox(in CastShape shape, in RigidPose pose, out NVector3 min, out NVector3 max)
    {
        NQuaternion toLocal = NQuaternion.Conjugate(pose.Orientation);
        shape.ComputeBounds(toLocal * shape.Pose.Orientation, out min, out max);
        NVector3 position = QuaternionEx.Transform(shape.Pose.Position - pose.Position, toLocal);
        min += position;
        max += position;
    }

    private void FindTriangles(TypedIndex shape, ColliderBinding binding, NVector3 min, NVector3 max, ref ChildOverlapsCollection found)
    {
        if (shape.Type != KernelMesh.Id)
        {
            binding.StaticShape.Kernel!.FindTriangles(world, shape, min, max, NVector3.Zero, ref found);
            return;
        }

        fixed (ChildOverlapsCollection* pointer = &found)
        {
            var collector = new IndexCollector(pointer, world.Pool);
            world.Simulation.Shapes.GetShape<KernelMesh>(shape.Index).FindLocalOverlaps(min, max, world.Pool, world.Simulation.Shapes, ref collector);
        }
    }

    private KernelTriangle GetTriangle(TypedIndex shape, ColliderBinding binding, int index)
    {
        KernelTriangle triangle;
        if (shape.Type == KernelMesh.Id) world.Simulation.Shapes.GetShape<KernelMesh>(shape.Index).GetLocalChild(index, out triangle);
        else binding.StaticShape.Kernel!.GetTriangle(world, shape, index, out triangle);
        return triangle;
    }
}
