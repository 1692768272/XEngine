// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;

using BepuUtilities;
using BepuUtilities.Memory;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// A convex shape in the form the simulation's sweep and overlap tests take. <see cref="Data"/> points into the
/// world's <see cref="CastShapeCache"/> and is valid until the next request for the same kind of shape.
/// </summary>
internal unsafe struct CastShape
{
    public int TypeId;
    public void* Data;

    /// <summary>The shape's pose in the space the description was placed in.</summary>
    public RigidPose Pose;

    /// <summary>Bounds around the shape's own centre when it is turned by <paramref name="orientation"/>.</summary>
    public readonly void ComputeBounds(NQuaternion orientation, out NVector3 min, out NVector3 max)
    {
        switch (TypeId)
        {
            case Sphere.Id: ((Sphere*)Data)->ComputeBounds(orientation, out min, out max); return;
            case Capsule.Id: ((Capsule*)Data)->ComputeBounds(orientation, out min, out max); return;
            case Box.Id: ((Box*)Data)->ComputeBounds(orientation, out min, out max); return;
            case Cylinder.Id: ((Cylinder*)Data)->ComputeBounds(orientation, out min, out max); return;
            case Triangle.Id: ((Triangle*)Data)->ComputeBounds(orientation, out min, out max); return;
            default: ((ConvexHull*)Data)->ComputeBounds(orientation, out min, out max); return;
        }
    }

    /// <summary>Radius of a sphere around the shape's centre that holds all of it.</summary>
    public readonly float OuterRadius
    {
        get
        {
            float radius;
            switch (TypeId)
            {
                case Sphere.Id: radius = ((Sphere*)Data)->Radius; break;
                case Capsule.Id: radius = ((Capsule*)Data)->Radius + ((Capsule*)Data)->HalfLength; break;
                case Box.Id: ((Box*)Data)->ComputeAngularExpansionData(out radius, out _); break;
                case Cylinder.Id: ((Cylinder*)Data)->ComputeAngularExpansionData(out radius, out _); break;
                default: ((ConvexHull*)Data)->ComputeAngularExpansionData(out radius, out _); break;
            }
            return radius;
        }
    }
}

/// <summary>
/// Memory for the shapes a world's queries cast, reused from call to call so that a cast allocates nothing.
/// </summary>
internal sealed unsafe class CastShapeCache
{
    private readonly BufferPool _pool;
    private Buffer<byte> _primitives;
    private Buffer<Vector3Wide> _hullPoints;
    private Buffer<HullBoundingPlanes> _hullPlanes;

    // One slot per primitive type, spaced so that no two share a cache line.
    private const int SlotSize = 128;

    public CastShapeCache(BufferPool pool)
    {
        _pool = pool;
        pool.Take(SlotSize * 8, out _primitives);
    }

    public CastShape Sphere(in Sphere shape, in RigidPose pose) => Store(shape, BepuPhysics.Collidables.Sphere.Id, pose);
    public CastShape Capsule(in Capsule shape, in RigidPose pose) => Store(shape, BepuPhysics.Collidables.Capsule.Id, pose);
    public CastShape Box(in Box shape, in RigidPose pose) => Store(shape, BepuPhysics.Collidables.Box.Id, pose);
    public CastShape Cylinder(in Cylinder shape, in RigidPose pose) => Store(shape, BepuPhysics.Collidables.Cylinder.Id, pose);

    public CastShape Hull(HullBake bake, in ShapePlacement placement)
    {
        if (!ShapeBuilder.PlaceHull(bake, placement, out HullBake source, out Matrix3x3 shapeTransform, out RigidPose pose))
            return Store(source.Hull, ConvexHull.Id, pose);

        if (_hullPoints.Length < source.Hull.Points.Length)
            _pool.ResizeToAtLeast(ref _hullPoints, source.Hull.Points.Length, 0);
        if (_hullPlanes.Length < source.Hull.BoundingPlanes.Length)
            _pool.ResizeToAtLeast(ref _hullPlanes, source.Hull.BoundingPlanes.Length, 0);

        ConvexHull hull = source.Hull;
        hull.Points = _hullPoints.Slice(source.Hull.Points.Length);
        hull.BoundingPlanes = _hullPlanes.Slice(source.Hull.BoundingPlanes.Length);
        ConvexHullHelper.CreateTransformedCopy(source.Hull, shapeTransform, hull.Points, hull.BoundingPlanes);
        return Store(hull, ConvexHull.Id, pose);
    }

    private CastShape Store<TShape>(in TShape shape, int typeId, in RigidPose pose) where TShape : unmanaged, IConvexShape
    {
        var slot = (TShape*)(_primitives.Memory + SlotSize * typeId);
        *slot = shape;
        return new CastShape { TypeId = typeId, Data = slot, Pose = pose };
    }
}
