// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection.CollisionTasks;
using BepuPhysics.Trees;

using BepuUtilities;
using BepuUtilities.Memory;

using KernelMesh = BepuPhysics.Collidables.Mesh;
using KernelTriangle = BepuPhysics.Collidables.Triangle;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Finds the point of a collider, or of all colliders of a world, that is closest to a given point. One instance per
/// world, reused, so nothing is allocated.
/// </summary>
internal sealed unsafe class NearestQuery(PhysicsWorld world)
{
    private enum Leaves { Bodies, Statics, Children, Triangles }

    private QueryFilter _filter;
    private NVector3 _point;
    private QueryHit _nearest;

    private ColliderBinding? _single;
    private ColliderBinding[]? _children;
    private RigidPose _pose;
    private TypedIndex _target;
    private NVector3 _localPoint;

    /// <param name="point">Where to search from.</param>
    /// <param name="maxDistance">The farthest a collider may be away. Exactly that far still counts.</param>
    /// <param name="filter">Which colliders count.</param>
    /// <param name="hit">The closest point. Its normal points from the query point to the collider.</param>
    public bool InWorld(NVector3 point, float maxDistance, in QueryFilter filter, out QueryHit hit)
    {
        Begin(point, maxDistance);
        _filter = filter;
        Walk(world.Simulation.BroadPhase.ActiveTree, Leaves.Bodies);
        Walk(world.Simulation.BroadPhase.StaticTree, Leaves.Statics);
        return End(out hit);
    }

    /// <summary>Same for one collider at any distance. False when it has no shape.</summary>
    public bool OnCollider(NVector3 point, ColliderBinding binding, out QueryHit hit)
    {
        Begin(point, float.MaxValue);
        _single = binding;
        for (int i = 0; world.TryGetPart(binding, ref i, out _target, out _pose); i++)
            VisitShape(i);
        return End(out hit);
    }

    private void Begin(NVector3 point, float maxDistance)
    {
        _point = point;
        _nearest = default;
        _nearest.Distance = maxDistance;
    }

    private bool End(out QueryHit hit)
    {
        hit = _nearest;
        _nearest.Binding = null;
        _single = null;
        _children = null;
        return hit.Binding != null;
    }

    // ---- Trees -----------------------------------------------------------------------------------

    private void Walk(in Tree tree, Leaves leaves)
    {
        if (tree.LeafCount == 0) return;
        // A tree with one leaf has a node of which only the first half is filled.
        if (tree.LeafCount == 1) Enter(tree, tree.Nodes[0].A.Index, DistanceTo(tree.Nodes[0].A, leaves), leaves);
        else WalkNode(tree, 0, leaves);
    }

    private void WalkNode(in Tree tree, int index, Leaves leaves)
    {
        ref Node node = ref tree.Nodes[index];
        float a = DistanceTo(node.A, leaves), b = DistanceTo(node.B, leaves);
        if (a <= b)
        {
            Enter(tree, node.A.Index, a, leaves);
            Enter(tree, node.B.Index, b, leaves);
        }
        else
        {
            Enter(tree, node.B.Index, b, leaves);
            Enter(tree, node.A.Index, a, leaves);
        }
    }

    private void Enter(in Tree tree, int index, float distance, Leaves leaves)
    {
        if (distance > _nearest.Distance) return;
        if (index >= 0)
        {
            WalkNode(tree, index, leaves);
            return;
        }

        int leaf = Tree.Encode(index);
        switch (leaves)
        {
            case Leaves.Bodies: VisitCollidable(world.Simulation.BroadPhase.ActiveLeaves[leaf]); break;
            case Leaves.Statics: VisitCollidable(world.Simulation.BroadPhase.StaticLeaves[leaf]); break;
            case Leaves.Children: VisitChild(world.Simulation.Shapes.GetShape<BigCompound>(_target.Index).Children, leaf); break;
            default: VisitTriangle(leaf); break;
        }
    }

    private float DistanceTo(in NodeChild box, Leaves leaves)
    {
        NVector3 min = box.Min, max = box.Max, point = _point;
        if (leaves >= Leaves.Children) point = _localPoint;
        if (leaves == Leaves.Triangles)
        {
            // The tree of a mesh is not scaled. A negative scale swaps the ends of the box.
            NVector3 scale = world.Simulation.Shapes.GetShape<KernelMesh>(_target.Index).Scale;
            (min, max) = (NVector3.Min(min * scale, max * scale), NVector3.Max(min * scale, max * scale));
        }
        return NVector3.Distance(NVector3.Min(NVector3.Max(point, min), max), point);
    }

    // ---- Shapes ----------------------------------------------------------------------------------

    private void VisitCollidable(CollidableReference collidable)
    {
        if (!world.TryEnter(collidable, _filter, out _single, out _children)) return;
        world.Locate(collidable, out _pose, out _target);
        VisitShape(0);
    }

    private void VisitShape(int child)
    {
        _localPoint = BepuMath.RotateInverse(_pose.Orientation, _point - _pose.Position);
        switch (_target.Type)
        {
            case Compound.Id:
                Buffer<CompoundChild> children = world.Simulation.Shapes.GetShape<Compound>(_target.Index).Children;
                for (int i = 0; i < children.Length; i++)
                    VisitChild(children, i);
                break;

            case BigCompound.Id:
                Walk(world.Simulation.Shapes.GetShape<BigCompound>(_target.Index).Tree, Leaves.Children);
                break;

            case KernelMesh.Id:
                Walk(world.Simulation.Shapes.GetShape<KernelMesh>(_target.Index).Tree, Leaves.Triangles);
                break;

            case > ConvexHull.Id:
                VisitKernelShape();
                break;

            default:
                world.Simulation.Shapes[_target.Type].GetShapeData(_target.Index, out void* data, out _);
                Record(ClosestPoints.OnShape(_target.Type, data, _pose, _point), child);
                break;
        }
    }

    private void VisitChild(in Buffer<CompoundChild> children, int index)
    {
        if (_single == null && !_filter.Allows(_children![index])) return;

        ref CompoundChild child = ref children[index];
        world.Simulation.Shapes[child.ShapeIndex.Type].GetShapeData(child.ShapeIndex.Index, out void* data, out _);
        Compound.GetWorldPose(child.AsPose(), _pose, out RigidPose pose);
        Record(ClosestPoints.OnShape(child.ShapeIndex.Type, data, pose, _point), index);
    }

    private void VisitTriangle(int index)
    {
        world.Simulation.Shapes.GetShape<KernelMesh>(_target.Index).GetLocalChild(index, out KernelTriangle triangle);
        VisitTriangle(triangle, index);
    }

    private void VisitTriangle(in KernelTriangle triangle, int index)
    {
        NVector3 closest = ClosestPoints.OnTriangle(triangle.A, triangle.B, triangle.C, _localPoint);
        Record(_pose.Position + BepuMath.Rotate(_pose.Orientation, closest), index);
    }

    /// <summary>
    /// Such a shape can only be asked for the triangles in a box, so the box grows until one is found.
    /// </summary>
    private void VisitKernelShape()
    {
        ColliderBinding binding = _single!;
        KernelShape shape = binding.StaticShape.Kernel!;
        BoundingBox bounds = world.Simulation.Statics[binding.Static].BoundingBox;
        float nearest = NVector3.Distance(NVector3.Min(NVector3.Max(_point, bounds.Min), bounds.Max), _point);
        float farthest = NVector3.Max(NVector3.Abs(_point - bounds.Min), NVector3.Abs(_point - bounds.Max)).Length();

        for (float reach = nearest + 1f; ; reach *= 4f)
        {
            float limit = MathF.Min(_nearest.Distance, farthest);
            bool isLast = reach >= limit;
            if (isLast) reach = limit;

            ChildOverlapsCollection found = default;
            var half = new NVector3(reach);
            shape.FindTriangles(world, _target, _localPoint - half, _localPoint + half, NVector3.Zero, ref found);
            for (int i = 0; i < found.Count; i++)
            {
                shape.GetTriangle(world, _target, found.Overlaps[i], out KernelTriangle triangle);
                VisitTriangle(triangle, found.Overlaps[i]);
            }
            found.Dispose(world.Pool);
            if (isLast || _nearest.Distance <= reach) return;
        }
    }

    private void Record(NVector3 closest, int child)
    {
        NVector3 offset = closest - _point;
        float distance = offset.Length();
        if (_nearest.Binding != null ? distance >= _nearest.Distance : distance > _nearest.Distance) return;

        _nearest.Distance = distance;
        _nearest.Normal = distance > 0f ? offset / distance : NVector3.Zero;
        _nearest.Point = closest;
        _nearest.Binding = _single ?? _children![child];
        _nearest.Child = child;
    }
}
