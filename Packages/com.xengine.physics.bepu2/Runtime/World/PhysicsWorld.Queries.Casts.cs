// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Collidables;

using BepuUtilities;

using XEngine.Runtime;
using XEngine.Vector;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;
using Sphere = BepuPhysics.Collidables.Sphere;

namespace XEngine.Bepu2;

public sealed partial class PhysicsWorld
{
    // ---- Shapes to cast ---------------------------------------------------------------------------

    // Each of these checks its numbers, brings the world up to date and returns an empty shape when there is nothing to
    // ask. The shape stays valid until the next one of the same kind.

    private CastShape PlaceSphere(Float3 center, float radius, [CallerMemberName] string query = "")
        => ValidatePosition(center, query) && ValidateSize(radius, radius, query) && BeginQuery(query)
            ? CastShapes.Sphere(new Sphere(radius), new RigidPose(center.ToNumerics()))
            : default;

    private CastShape PlaceBox(Float3 center, Float3 size, Quaternion orientation, [CallerMemberName] string query = "")
        => ValidatePosition(center, query)
           && ValidateSize(BepuMath.MinComponent(size.ToNumerics()), size.X + size.Y + size.Z, query) && BeginQuery(query)
            ? CastShapes.Box(new Box(size.X, size.Y, size.Z), new RigidPose(center.ToNumerics(), orientation.ToNumerics()))
            : default;

    private CastShape PlaceCapsule(Float3 point1, Float3 point2, float radius, [CallerMemberName] string query = "")
    {
        NVector3 start = point1.ToNumerics(), axis = point2.ToNumerics() - start;
        if (!ValidatePosition((start + axis).ToEngine(), query) || !ValidateSize(radius, radius, query) || !BeginQuery(query)) return default;

        float length = axis.Length();
        NQuaternion orientation = NQuaternion.Identity;
        if (length > 1e-6f) QuaternionEx.GetQuaternionBetweenNormalizedVectors(NVector3.UnitY, axis / length, out orientation);
        return CastShapes.Capsule(new Capsule(radius, length), new RigidPose(start + axis * 0.5f, orientation));
    }

    private CastShape PlaceCylinder(Float3 center, float radius, float height, Quaternion orientation, [CallerMemberName] string query = "")
        => ValidatePosition(center, query) && ValidateSize(MathF.Min(radius, height), radius + height, query) && BeginQuery(query)
            ? CastShapes.Cylinder(new Cylinder(radius, height), new RigidPose(center.ToNumerics(), orientation.ToNumerics()))
            : default;

    private CastShape PlaceCone(Float3 center, float radius, float height, Quaternion orientation, [CallerMemberName] string query = "")
        => ValidatePosition(center, query) && ValidateSize(MathF.Min(radius, height), radius + height, query) && BeginQuery(query)
            ? CastShapes.Hull(HullTemplates.Cone, new ShapePlacement(center.ToNumerics(), orientation.ToNumerics(), new NVector3(radius, height, radius)))
            : default;

    private CastShape Place(RigidBodyShape shape, Float3 position, Quaternion orientation, [CallerMemberName] string query = "")
    {
        ArgumentNullException.ThrowIfNull(shape);
        if (!ValidatePosition(position, query) || !BeginQuery(query)) return default;
        if (shape.TryGetCastShape(CastShapes, new ShapePlacement(position.ToNumerics(), orientation.ToNumerics(), NVector3.One), out CastShape cast))
            return ValidateSize(cast.OuterRadius, cast.OuterRadius, query) ? cast : default;

        Debug.LogErrorOnce($"Physics.NotConvex.{query}",
            $"[Physics] {query} was called with a {shape.GetType().Name}, which is not one convex shape, and was ignored.");
        return default;
    }

    // Also accepts the empty shape of a call that was rejected already.
    private unsafe bool CastFirst(in CastShape shape, Float3 direction, float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal, [CallerMemberName] string query = "")
    {
        hitInfo = default;
        if (shape.Data == null || maxDistance < 0f
            || !ValidateCast(shape.Pose.Position.ToEngine(), direction, maxDistance, query, out NVector3 unitDirection)) return false;
        if (!_sweepQuery.First(shape, unitDirection, maxDistance, CreateFilter(layerMask, queryTriggerInteraction), out QueryHit hit)) return false;

        hitInfo = hit.ToShapeCastHit(unitDirection, maxDistance);
        return true;
    }

    private unsafe int CastAll(in CastShape shape, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal, [CallerMemberName] string query = "")
    {
        ArgumentNullException.ThrowIfNull(hits);
        hits.Clear();
        if (shape.Data == null || maxDistance < 0f
            || !ValidateCast(shape.Pose.Position.ToEngine(), direction, maxDistance, query, out NVector3 unitDirection)) return 0;

        _sweepQuery.All(shape, unitDirection, maxDistance, CreateFilter(layerMask, queryTriggerInteraction), hits);
        return hits.Count;
    }

    // ---- Casts ------------------------------------------------------------------------------------

    /// <summary>
    /// Generic shape cast that returns all hits along the sweep path, one per collider and unsorted.
    /// </summary>
    /// <param name="shape">The shape to cast. Any description of one convex shape.</param>
    /// <param name="orientation">The orientation of the casting shape.</param>
    /// <param name="origin">Starting position of the shape.</param>
    /// <param name="direction">Direction to cast the shape.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hits">List to populate with all hits found.</param>
    /// <param name="layerMask">Layer mask for filtering.</param>
    /// <param name="queryTriggerInteraction">Whether triggers count.</param>
    /// <returns>Number of hits found.</returns>
    public int ShapeCastAll(RigidBodyShape shape, Quaternion orientation, Float3 origin, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => CastAll(Place(shape, origin, orientation), direction, maxDistance, hits, layerMask, queryTriggerInteraction);

    /// <summary>
    /// Generic shape cast that returns all hits with default layer mask.
    /// </summary>
    public int ShapeCastAll(RigidBodyShape shape, Quaternion orientation, Float3 origin, Float3 direction, float maxDistance, List<ShapeCastHit> hits)
        => CastAll(Place(shape, origin, orientation), direction, maxDistance, hits, LayerMask.Everything);

    /// <summary>
    /// Generic shape cast that returns only the closest hit.
    /// </summary>
    /// <param name="shape">The shape to cast. Any description of one convex shape.</param>
    /// <param name="orientation">The orientation of the casting shape.</param>
    /// <param name="origin">Starting position of the shape.</param>
    /// <param name="direction">Direction to cast the shape.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hitInfo">Information about the closest hit.</param>
    /// <param name="layerMask">Layer mask for filtering.</param>
    /// <param name="queryTriggerInteraction">Whether triggers count.</param>
    /// <returns>True if the shape hit something.</returns>
    public bool ShapeCast(RigidBodyShape shape, Quaternion orientation, Float3 origin, Float3 direction, float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => CastFirst(Place(shape, origin, orientation), direction, maxDistance, out hitInfo, layerMask, queryTriggerInteraction);

    /// <summary>
    /// Generic shape cast that returns only the closest hit with default orientation and layer mask.
    /// </summary>
    public bool ShapeCast(RigidBodyShape shape, Float3 origin, Float3 direction, float maxDistance, out ShapeCastHit hitInfo)
        => CastFirst(Place(shape, origin, Quaternion.Identity), direction, maxDistance, out hitInfo, LayerMask.Everything);

    /// <summary>
    /// Casts a sphere along a direction and returns the closest hit.
    /// </summary>
    /// <param name="origin">Starting position of the sphere center.</param>
    /// <param name="radius">Radius of the sphere.</param>
    /// <param name="direction">Direction to cast the sphere.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hitInfo">Information about what was hit.</param>
    /// <returns>True if the sphere hit something.</returns>
    public bool SphereCast(Float3 origin, float radius, Float3 direction, float maxDistance, out ShapeCastHit hitInfo)
        => CastFirst(PlaceSphere(origin, radius), direction, maxDistance, out hitInfo, LayerMask.Everything);

    /// <summary>
    /// Casts a sphere along a direction with layer filtering and returns the closest hit.
    /// </summary>
    public bool SphereCast(Float3 origin, float radius, Float3 direction, float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask)
        => CastFirst(PlaceSphere(origin, radius), direction, maxDistance, out hitInfo, layerMask);

    /// <summary>
    /// Casts a sphere along a direction and returns all hits, one per collider and unsorted.
    /// </summary>
    /// <param name="origin">Starting position of the sphere center.</param>
    /// <param name="radius">Radius of the sphere.</param>
    /// <param name="direction">Direction to cast the sphere.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hits">List to populate with all hits found.</param>
    /// <returns>Number of hits found.</returns>
    public int SphereCastAll(Float3 origin, float radius, Float3 direction, float maxDistance, List<ShapeCastHit> hits)
        => CastAll(PlaceSphere(origin, radius), direction, maxDistance, hits, LayerMask.Everything);

    /// <summary>
    /// Casts a sphere along a direction with layer filtering and returns all hits.
    /// </summary>
    public int SphereCastAll(Float3 origin, float radius, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask)
        => CastAll(PlaceSphere(origin, radius), direction, maxDistance, hits, layerMask);

    /// <summary>
    /// Casts a capsule along a direction and returns the closest hit.
    /// </summary>
    /// <param name="point1">Start point of the capsule's line segment.</param>
    /// <param name="point2">End point of the capsule's line segment.</param>
    /// <param name="radius">Radius of the capsule.</param>
    /// <param name="direction">Direction to cast the capsule.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hitInfo">Information about what was hit.</param>
    /// <returns>True if the capsule hit something.</returns>
    public bool CapsuleCast(Float3 point1, Float3 point2, float radius, Float3 direction, float maxDistance, out ShapeCastHit hitInfo)
        => CastFirst(PlaceCapsule(point1, point2, radius), direction, maxDistance, out hitInfo, LayerMask.Everything);

    /// <summary>
    /// Casts a capsule along a direction with layer filtering and returns the closest hit.
    /// </summary>
    public bool CapsuleCast(Float3 point1, Float3 point2, float radius, Float3 direction, float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => CastFirst(PlaceCapsule(point1, point2, radius), direction, maxDistance, out hitInfo, layerMask, queryTriggerInteraction);

    /// <summary>
    /// Casts a capsule along a direction and returns all hits, one per collider and unsorted.
    /// </summary>
    /// <param name="point1">Start point of the capsule's line segment.</param>
    /// <param name="point2">End point of the capsule's line segment.</param>
    /// <param name="radius">Radius of the capsule.</param>
    /// <param name="direction">Direction to cast the capsule.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hits">List to populate with all hits found.</param>
    /// <returns>Number of hits found.</returns>
    public int CapsuleCastAll(Float3 point1, Float3 point2, float radius, Float3 direction, float maxDistance, List<ShapeCastHit> hits)
        => CastAll(PlaceCapsule(point1, point2, radius), direction, maxDistance, hits, LayerMask.Everything);

    /// <summary>
    /// Casts a capsule along a direction with layer filtering and returns all hits.
    /// </summary>
    public int CapsuleCastAll(Float3 point1, Float3 point2, float radius, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask)
        => CastAll(PlaceCapsule(point1, point2, radius), direction, maxDistance, hits, layerMask);

    /// <summary>
    /// Casts a box along a direction and returns the closest hit.
    /// </summary>
    /// <param name="origin">Starting position of the box center.</param>
    /// <param name="size">Size of the box (width, height, depth).</param>
    /// <param name="orientation">Orientation of the box.</param>
    /// <param name="direction">Direction to cast the box.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hitInfo">Information about what was hit.</param>
    /// <returns>True if the box hit something.</returns>
    public bool BoxCast(Float3 origin, Float3 size, Quaternion orientation, Float3 direction, float maxDistance, out ShapeCastHit hitInfo)
        => CastFirst(PlaceBox(origin, size, orientation), direction, maxDistance, out hitInfo, LayerMask.Everything);

    /// <summary>
    /// Casts a box along a direction with layer filtering and returns the closest hit.
    /// </summary>
    public bool BoxCast(Float3 origin, Float3 size, Quaternion orientation, Float3 direction, float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask)
        => CastFirst(PlaceBox(origin, size, orientation), direction, maxDistance, out hitInfo, layerMask);

    /// <summary>
    /// Casts a box along a direction and returns all hits, one per collider and unsorted.
    /// </summary>
    /// <param name="origin">Starting position of the box center.</param>
    /// <param name="size">Size of the box (width, height, depth).</param>
    /// <param name="orientation">Orientation of the box.</param>
    /// <param name="direction">Direction to cast the box.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hits">List to populate with all hits found.</param>
    /// <returns>Number of hits found.</returns>
    public int BoxCastAll(Float3 origin, Float3 size, Quaternion orientation, Float3 direction, float maxDistance, List<ShapeCastHit> hits)
        => CastAll(PlaceBox(origin, size, orientation), direction, maxDistance, hits, LayerMask.Everything);

    /// <summary>
    /// Casts a box along a direction with layer filtering and returns all hits.
    /// </summary>
    public int BoxCastAll(Float3 origin, Float3 size, Quaternion orientation, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask)
        => CastAll(PlaceBox(origin, size, orientation), direction, maxDistance, hits, layerMask);

    /// <summary>
    /// Casts a cylinder along a direction and returns the closest hit.
    /// </summary>
    /// <param name="origin">Starting position of the cylinder center.</param>
    /// <param name="radius">Radius of the cylinder.</param>
    /// <param name="height">Height of the cylinder.</param>
    /// <param name="orientation">Orientation of the cylinder.</param>
    /// <param name="direction">Direction to cast the cylinder.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hitInfo">Information about what was hit.</param>
    /// <returns>True if the cylinder hit something.</returns>
    public bool CylinderCast(Float3 origin, float radius, float height, Quaternion orientation, Float3 direction, float maxDistance, out ShapeCastHit hitInfo)
        => CastFirst(PlaceCylinder(origin, radius, height, orientation), direction, maxDistance, out hitInfo, LayerMask.Everything);

    /// <summary>
    /// Casts a cylinder along a direction with layer filtering and returns the closest hit.
    /// </summary>
    public bool CylinderCast(Float3 origin, float radius, float height, Quaternion orientation, Float3 direction, float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => CastFirst(PlaceCylinder(origin, radius, height, orientation), direction, maxDistance, out hitInfo, layerMask, queryTriggerInteraction);

    /// <summary>
    /// Casts a cylinder along a direction and returns all hits, one per collider and unsorted.
    /// </summary>
    /// <param name="origin">Starting position of the cylinder center.</param>
    /// <param name="radius">Radius of the cylinder.</param>
    /// <param name="height">Height of the cylinder.</param>
    /// <param name="orientation">Orientation of the cylinder.</param>
    /// <param name="direction">Direction to cast the cylinder.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hits">List to populate with all hits found.</param>
    /// <returns>Number of hits found.</returns>
    public int CylinderCastAll(Float3 origin, float radius, float height, Quaternion orientation, Float3 direction, float maxDistance, List<ShapeCastHit> hits)
        => CastAll(PlaceCylinder(origin, radius, height, orientation), direction, maxDistance, hits, LayerMask.Everything);

    /// <summary>
    /// Casts a cylinder along a direction with layer filtering and returns all hits.
    /// </summary>
    public int CylinderCastAll(Float3 origin, float radius, float height, Quaternion orientation, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask)
        => CastAll(PlaceCylinder(origin, radius, height, orientation), direction, maxDistance, hits, layerMask);

    /// <summary>
    /// Casts a cone along a direction and returns the closest hit.
    /// </summary>
    /// <param name="origin">Starting position of the cone center, a quarter of the height above the base.</param>
    /// <param name="radius">Base radius of the cone.</param>
    /// <param name="height">Height of the cone.</param>
    /// <param name="orientation">Orientation of the cone.</param>
    /// <param name="direction">Direction to cast the cone.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hitInfo">Information about what was hit.</param>
    /// <returns>True if the cone hit something.</returns>
    public bool ConeCast(Float3 origin, float radius, float height, Quaternion orientation, Float3 direction, float maxDistance, out ShapeCastHit hitInfo)
        => CastFirst(PlaceCone(origin, radius, height, orientation), direction, maxDistance, out hitInfo, LayerMask.Everything);

    /// <summary>
    /// Casts a cone along a direction with layer filtering and returns the closest hit.
    /// </summary>
    public bool ConeCast(Float3 origin, float radius, float height, Quaternion orientation, Float3 direction, float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask)
        => CastFirst(PlaceCone(origin, radius, height, orientation), direction, maxDistance, out hitInfo, layerMask);

    /// <summary>
    /// Casts a cone along a direction and returns all hits, one per collider and unsorted.
    /// </summary>
    /// <param name="origin">Starting position of the cone center, a quarter of the height above the base.</param>
    /// <param name="radius">Base radius of the cone.</param>
    /// <param name="height">Height of the cone.</param>
    /// <param name="orientation">Orientation of the cone.</param>
    /// <param name="direction">Direction to cast the cone.</param>
    /// <param name="maxDistance">Maximum distance to cast.</param>
    /// <param name="hits">List to populate with all hits found.</param>
    /// <returns>Number of hits found.</returns>
    public int ConeCastAll(Float3 origin, float radius, float height, Quaternion orientation, Float3 direction, float maxDistance, List<ShapeCastHit> hits)
        => CastAll(PlaceCone(origin, radius, height, orientation), direction, maxDistance, hits, LayerMask.Everything);

    /// <summary>
    /// Casts a cone along a direction with layer filtering and returns all hits.
    /// </summary>
    public int ConeCastAll(Float3 origin, float radius, float height, Quaternion orientation, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask)
        => CastAll(PlaceCone(origin, radius, height, orientation), direction, maxDistance, hits, layerMask);
}
