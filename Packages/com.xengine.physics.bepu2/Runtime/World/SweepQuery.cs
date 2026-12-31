// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.CollisionDetection.CollisionTasks;
using BepuPhysics.Trees;

using BepuUtilities;
using BepuUtilities.Memory;

using XEngine.Vector;

using KernelMesh = BepuPhysics.Collidables.Mesh;
using KernelTriangle = BepuPhysics.Collidables.Triangle;
using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Moves a convex shape through a world: for the first collider it touches, or for all of them with one hit each. One
/// instance per world, reused, so a cast allocates nothing.
/// </summary>
/// <remarks>
/// The simulation has a sweep of its own, but it does not say which part of a compound it hit, reports one collider per
/// body, and collects every triangle along the whole path of a mesh before it tests the first one. This one walks the
/// same trees from near to far and stops as soon as nothing nearer is left. <see cref="ConvexCast"/> tests the pairs.
/// </remarks>
internal sealed unsafe class SweepQuery(PhysicsWorld world)
{
    /// <summary>
    /// Nobody can tell a longer cast from this one: coordinates have a precision of 6 cm here. Unlimited distances
    /// would overflow while bounds are computed.
    /// </summary>
    private const float MaximumLength = 1e6f;

    private CastShape _shape;
    private ConvexCore _core;
    private Double3 _exactDirection;
    private QueryFilter _filter;
    private NVector3 _direction;
    private float _maxDistance;
    private List<ShapeCastHit>? _all;
    private QueryHit _nearest;

    // The body or static under test. The reach shrinks to the nearest hit so far, unless other colliders of the same
    // body still need their own.
    private ColliderBinding? _single;
    private ColliderBinding[]? _children;
    private int _firstOfCurrent;
    private float _reach;
    private RigidPose _pose;
    private TypedIndex _target;

    /// <param name="shape">The shape and where it starts.</param>
    /// <param name="direction">Unit direction.</param>
    /// <param name="maxDistance">How far the shape moves.</param>
    /// <param name="filter">Which colliders count.</param>
    /// <param name="hit">The first hit.</param>
    public bool First(in CastShape shape, NVector3 direction, float maxDistance, in QueryFilter filter, out QueryHit hit)
    {
        _all = null;
        Run(shape, direction, maxDistance, filter);
        hit = _nearest;
        _nearest.Binding = null;
        return hit.Binding != null;
    }

    /// <summary>Adds the first hit of every collider to <paramref name="results"/>, in no particular order.</summary>
    public void All(in CastShape shape, NVector3 direction, float maxDistance, in QueryFilter filter, List<ShapeCastHit> results)
    {
        _all = results;
        Run(shape, direction, maxDistance, filter);
        _all = null;
    }

    private void Run(in CastShape shape, NVector3 direction, float maxDistance, in QueryFilter filter)
    {
        _shape = shape;
        _filter = filter;
        _direction = direction;
        _maxDistance = maxDistance;
        _nearest = default;
        _nearest.Distance = float.MaxValue;

        _core = new ConvexCore(shape.TypeId, shape.Data, shape.Pose);
        _exactDirection = Double3.Normalize(new Double3(direction.X, direction.Y, direction.Z));

        shape.ComputeBounds(shape.Pose.Orientation, out NVector3 min, out NVector3 max);
        var tester = new BroadPhaseTester(this);
        world.Simulation.BroadPhase.Sweep(min + shape.Pose.Position, max + shape.Pose.Position, direction,
            MathF.Min(maxDistance, MaximumLength), world.Pool, ref tester);
        _single = null;
        _children = null;
    }

    private readonly struct BroadPhaseTester(SweepQuery query) : IBroadPhaseSweepTester
    {
        public void Test(CollidableReference collidable, ref float maximumT) => query.TestCollidable(collidable, ref maximumT);
    }

    /// <summary>For the tree of a mesh, whose leaves are triangles, and that of a compound.</summary>
    private readonly struct PartTester(SweepQuery query, bool isMesh) : ISweepLeafTester
    {
        public void TestLeaf(int leafIndex, ref float maximumT)
        {
            if (isMesh) query.TestTriangle(query.TargetShape<KernelMesh>(), leafIndex);
            else query.TestChild(query.TargetShape<BigCompound>().Children, leafIndex);
            maximumT = query._reach;
        }
    }

    private ref TShape TargetShape<TShape>() where TShape : unmanaged, IShape => ref world.Simulation.Shapes.GetShape<TShape>(_target.Index);

    private void TestCollidable(CollidableReference collidable, ref float maximumT)
    {
        if (!world.TryEnter(collidable, _filter, out _single, out _children)) return;

        world.Locate(collidable, out _pose, out _target);
        _firstOfCurrent = _all?.Count ?? 0;
        _reach = maximumT;

        switch (_target.Type)
        {
            case Compound.Id:
                ref Compound compound = ref TargetShape<Compound>();
                for (int i = 0; i < compound.Children.Length; i++)
                    TestChild(compound.Children, i);
                break;

            case BigCompound.Id:
                GetLocalSweep(out NVector3 min, out NVector3 max, out NVector3 direction);
                var children = new PartTester(this, isMesh: false);
                TargetShape<BigCompound>().Tree.Sweep(min, max, direction, _reach, world.Pool, ref children);
                break;

            case KernelMesh.Id:
                GetLocalSweep(out min, out max, out direction);
                ref KernelMesh mesh = ref TargetShape<KernelMesh>();
                // The tree of a mesh is not scaled. A negative scale swaps the ends of the box.
                NVector3 inverseScale = NVector3.One / mesh.Scale;
                min *= inverseScale;
                max *= inverseScale;
                var triangles = new PartTester(this, isMesh: true);
                mesh.Tree.Sweep(NVector3.Min(min, max), NVector3.Max(min, max), direction * inverseScale, _reach, world.Pool, ref triangles);
                break;

            case > ConvexHull.Id:
                TestKernelShape();
                break;

            default:
                world.Simulation.Shapes[_target.Type].GetShapeData(_target.Index, out void* data, out _);
                TestPart(_target.Type, data, _pose, 0);
                break;
        }

        if (_all == null) maximumT = MathF.Min(maximumT, _nearest.Distance);
    }

    /// <summary>The swept box in the space of the body or static under test.</summary>
    private void GetLocalSweep(out NVector3 min, out NVector3 max, out NVector3 direction)
    {
        NQuaternion toLocal = NQuaternion.Conjugate(_pose.Orientation);
        _shape.ComputeBounds(toLocal * _shape.Pose.Orientation, out min, out max);
        NVector3 position = QuaternionEx.Transform(_shape.Pose.Position - _pose.Position, toLocal);
        min += position;
        max += position;
        direction = QuaternionEx.Transform(_direction, toLocal);
    }

    private void TestChild(in Buffer<CompoundChild> children, int index)
    {
        if (_single == null && !_filter.Allows(_children![index])) return;

        ref CompoundChild child = ref children[index];
        world.Simulation.Shapes[child.ShapeIndex.Type].GetShapeData(child.ShapeIndex.Index, out void* data, out _);
        Compound.GetWorldPose(child.AsPose(), _pose, out RigidPose pose);
        TestPart(child.ShapeIndex.Type, data, pose, index);
    }

    private void TestTriangle(in KernelMesh mesh, int index)
    {
        mesh.GetLocalChild(index, out KernelTriangle triangle);
        TestPart(KernelTriangle.Id, &triangle, _pose, index);
    }

    private void TestKernelShape()
    {
        KernelShape shape = _single!.StaticShape.Kernel!;
        GetLocalSweep(out NVector3 min, out NVector3 max, out NVector3 direction);

        ChildOverlapsCollection found = default;
        shape.FindTriangles(world, _target, min, max, direction * _reach, ref found);
        for (int i = 0; i < found.Count; i++)
        {
            shape.GetTriangle(world, _target, found.Overlaps[i], out KernelTriangle triangle);
            TestPart(KernelTriangle.Id, &triangle, _pose, found.Overlaps[i]);
        }
        found.Dispose(world.Pool);
    }

    private void TestPart(int typeId, void* data, in RigidPose pose, int child)
    {
        var target = new ConvexCore(typeId, data, pose);
        if (!ConvexCast.Cast(_core, target, _exactDirection, _reach, out double distance, out Double3 normal, out Double3 point)) return;

        ColliderBinding binding = _single ?? _children![child];
        QueryHit hit;
        hit.Binding = binding;
        hit.Child = child;
        hit.Distance = (float)distance;
        hit.Normal = new NVector3((float)normal.X, (float)normal.Y, (float)normal.Z);
        // Shapes that overlap from the start have no point of first contact, only some common one.
        hit.Point = hit.Normal != NVector3.Zero
            ? new NVector3((float)point.X, (float)point.Y, (float)point.Z)
            : ClosestPoints.OnShape(typeId, data, pose, _shape.Pose.Position);

        if (_all == null)
        {
            if (hit.Distance >= _nearest.Distance) return;
            _nearest = hit;
            _reach = hit.Distance;
            return;
        }

        if (_single != null) _reach = hit.Distance;
        for (int i = _firstOfCurrent; i < _all.Count; i++)
        {
            if (!ReferenceEquals(_all[i].Collider, binding.Collider)) continue;
            if (hit.Distance < _all[i].Distance) _all[i] = hit.ToShapeCastHit(_direction, _maxDistance);
            return;
        }
        _all.Add(hit.ToShapeCastHit(_direction, _maxDistance));
    }
}
