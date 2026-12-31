// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

public sealed partial class PhysicsWorld
{
    private unsafe int OverlapAll(in CastShape shape, List<ShapeCastHit> hits, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        ArgumentNullException.ThrowIfNull(hits);
        hits.Clear();
        if (shape.Data != null) _overlapQuery.All(shape, CreateFilter(layerMask, queryTriggerInteraction), hits);
        return hits.Count;
    }

    private unsafe bool OverlapAny(in CastShape shape, LayerMask layerMask)
        => shape.Data != null && _overlapQuery.Any(shape, CreateFilter(layerMask, QueryTriggerInteraction.UseGlobal));

    // ---- Overlaps ---------------------------------------------------------------------------------

    /// <summary>
    /// Generic overlap query that returns all colliders overlapping the given shape, unsorted.
    /// </summary>
    /// <param name="shape">The shape to test for overlaps. Any description of one convex shape.</param>
    /// <param name="orientation">The orientation of the shape.</param>
    /// <param name="position">Position of the shape.</param>
    /// <param name="hits">List to populate with all overlapping colliders.</param>
    /// <param name="layerMask">Layer mask for filtering.</param>
    /// <param name="queryTriggerInteraction">Whether triggers count.</param>
    /// <returns>Number of overlapping colliders found.</returns>
    /// <remarks>
    /// <see cref="ShapeCastHit.Penetration"/> is how deep the two overlap and <see cref="ShapeCastHit.Normal"/> the direction in
    /// which moving the given shape by that much separates them. The triangles of a mesh have no inside: a shape between them
    /// that touches none does not overlap.
    /// </remarks>
    public int Overlap(RigidBodyShape shape, Quaternion orientation, Float3 position, List<ShapeCastHit> hits, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => OverlapAll(Place(shape, position, orientation), hits, layerMask, queryTriggerInteraction);

    /// <summary>
    /// Generic overlap query with default layer mask.
    /// </summary>
    public int Overlap(RigidBodyShape shape, Quaternion orientation, Float3 position, List<ShapeCastHit> hits)
        => OverlapAll(Place(shape, position, orientation), hits, LayerMask.Everything);

    /// <summary>
    /// Tests if a sphere overlaps with any colliders.
    /// </summary>
    /// <param name="position">Center position of the sphere.</param>
    /// <param name="radius">Radius of the sphere.</param>
    /// <param name="hits">List to populate with all overlapping colliders.</param>
    /// <returns>Number of overlapping colliders found.</returns>
    public int OverlapSphere(Float3 position, float radius, List<ShapeCastHit> hits)
        => OverlapAll(PlaceSphere(position, radius), hits, LayerMask.Everything);

    /// <summary>
    /// Tests if a sphere overlaps with any colliders with layer filtering.
    /// </summary>
    public int OverlapSphere(Float3 position, float radius, List<ShapeCastHit> hits, LayerMask layerMask)
        => OverlapAll(PlaceSphere(position, radius), hits, layerMask);

    /// <summary>
    /// Tests if a capsule overlaps with any colliders.
    /// </summary>
    /// <param name="point1">Start point of the capsule's line segment.</param>
    /// <param name="point2">End point of the capsule's line segment.</param>
    /// <param name="radius">Radius of the capsule.</param>
    /// <param name="hits">List to populate with all overlapping colliders.</param>
    /// <returns>Number of overlapping colliders found.</returns>
    public int OverlapCapsule(Float3 point1, Float3 point2, float radius, List<ShapeCastHit> hits)
        => OverlapAll(PlaceCapsule(point1, point2, radius), hits, LayerMask.Everything);

    /// <summary>
    /// Tests if a capsule overlaps with any colliders with layer filtering.
    /// </summary>
    public int OverlapCapsule(Float3 point1, Float3 point2, float radius, List<ShapeCastHit> hits, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => OverlapAll(PlaceCapsule(point1, point2, radius), hits, layerMask, queryTriggerInteraction);

    /// <summary>
    /// Tests if a box overlaps with any colliders.
    /// </summary>
    /// <param name="position">Center position of the box.</param>
    /// <param name="size">Size of the box (width, height, depth).</param>
    /// <param name="orientation">Orientation of the box.</param>
    /// <param name="hits">List to populate with all overlapping colliders.</param>
    /// <returns>Number of overlapping colliders found.</returns>
    public int OverlapBox(Float3 position, Float3 size, Quaternion orientation, List<ShapeCastHit> hits)
        => OverlapAll(PlaceBox(position, size, orientation), hits, LayerMask.Everything);

    /// <summary>
    /// Tests if a box overlaps with any colliders with layer filtering.
    /// </summary>
    public int OverlapBox(Float3 position, Float3 size, Quaternion orientation, List<ShapeCastHit> hits, LayerMask layerMask)
        => OverlapAll(PlaceBox(position, size, orientation), hits, layerMask);

    /// <summary>
    /// Tests if a cylinder overlaps with any colliders.
    /// </summary>
    /// <param name="position">Center position of the cylinder.</param>
    /// <param name="radius">Radius of the cylinder.</param>
    /// <param name="height">Height of the cylinder.</param>
    /// <param name="orientation">Orientation of the cylinder.</param>
    /// <param name="hits">List to populate with all overlapping colliders.</param>
    /// <returns>Number of overlapping colliders found.</returns>
    public int OverlapCylinder(Float3 position, float radius, float height, Quaternion orientation, List<ShapeCastHit> hits)
        => OverlapAll(PlaceCylinder(position, radius, height, orientation), hits, LayerMask.Everything);

    /// <summary>
    /// Tests if a cylinder overlaps with any colliders with layer filtering.
    /// </summary>
    public int OverlapCylinder(Float3 position, float radius, float height, Quaternion orientation, List<ShapeCastHit> hits, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => OverlapAll(PlaceCylinder(position, radius, height, orientation), hits, layerMask, queryTriggerInteraction);

    /// <summary>
    /// Tests if a cone overlaps with any colliders.
    /// </summary>
    /// <param name="position">Center position of the cone, a quarter of the height above the base.</param>
    /// <param name="radius">Base radius of the cone.</param>
    /// <param name="height">Height of the cone.</param>
    /// <param name="orientation">Orientation of the cone.</param>
    /// <param name="hits">List to populate with all overlapping colliders.</param>
    /// <returns>Number of overlapping colliders found.</returns>
    public int OverlapCone(Float3 position, float radius, float height, Quaternion orientation, List<ShapeCastHit> hits)
        => OverlapAll(PlaceCone(position, radius, height, orientation), hits, LayerMask.Everything);

    /// <summary>
    /// Tests if a cone overlaps with any colliders with layer filtering.
    /// </summary>
    public int OverlapCone(Float3 position, float radius, float height, Quaternion orientation, List<ShapeCastHit> hits, LayerMask layerMask)
        => OverlapAll(PlaceCone(position, radius, height, orientation), hits, layerMask);

    // ---- Checks -----------------------------------------------------------------------------------

    /// <summary>
    /// Checks if a sphere overlaps with any colliders.
    /// </summary>
    /// <param name="position">Center position of the sphere.</param>
    /// <param name="radius">Radius of the sphere.</param>
    /// <returns>True if the sphere overlaps with any collider.</returns>
    public bool CheckSphere(Float3 position, float radius)
        => OverlapAny(PlaceSphere(position, radius), LayerMask.Everything);

    /// <summary>
    /// Checks if a sphere overlaps with any colliders with layer filtering.
    /// </summary>
    public bool CheckSphere(Float3 position, float radius, LayerMask layerMask)
        => OverlapAny(PlaceSphere(position, radius), layerMask);

    /// <summary>
    /// Checks if a capsule overlaps with any colliders.
    /// </summary>
    /// <param name="point1">Start point of the capsule's line segment.</param>
    /// <param name="point2">End point of the capsule's line segment.</param>
    /// <param name="radius">Radius of the capsule.</param>
    /// <returns>True if the capsule overlaps with any collider.</returns>
    public bool CheckCapsule(Float3 point1, Float3 point2, float radius)
        => OverlapAny(PlaceCapsule(point1, point2, radius), LayerMask.Everything);

    /// <summary>
    /// Checks if a capsule overlaps with any colliders with layer filtering.
    /// </summary>
    public bool CheckCapsule(Float3 point1, Float3 point2, float radius, LayerMask layerMask)
        => OverlapAny(PlaceCapsule(point1, point2, radius), layerMask);

    /// <summary>
    /// Checks if a box overlaps with any colliders.
    /// </summary>
    /// <param name="position">Center position of the box.</param>
    /// <param name="size">Size of the box (width, height, depth).</param>
    /// <param name="orientation">Orientation of the box.</param>
    /// <returns>True if the box overlaps with any collider.</returns>
    public bool CheckBox(Float3 position, Float3 size, Quaternion orientation)
        => OverlapAny(PlaceBox(position, size, orientation), LayerMask.Everything);

    /// <summary>
    /// Checks if a box overlaps with any colliders with layer filtering.
    /// </summary>
    public bool CheckBox(Float3 position, Float3 size, Quaternion orientation, LayerMask layerMask)
        => OverlapAny(PlaceBox(position, size, orientation), layerMask);

    /// <summary>
    /// Checks if a cylinder overlaps with any colliders.
    /// </summary>
    /// <param name="position">Center position of the cylinder.</param>
    /// <param name="radius">Radius of the cylinder.</param>
    /// <param name="height">Height of the cylinder.</param>
    /// <param name="orientation">Orientation of the cylinder.</param>
    /// <returns>True if the cylinder overlaps with any collider.</returns>
    public bool CheckCylinder(Float3 position, float radius, float height, Quaternion orientation)
        => OverlapAny(PlaceCylinder(position, radius, height, orientation), LayerMask.Everything);

    /// <summary>
    /// Checks if a cylinder overlaps with any colliders with layer filtering.
    /// </summary>
    public bool CheckCylinder(Float3 position, float radius, float height, Quaternion orientation, LayerMask layerMask)
        => OverlapAny(PlaceCylinder(position, radius, height, orientation), layerMask);

    /// <summary>
    /// Checks if a cone overlaps with any colliders.
    /// </summary>
    /// <param name="position">Center position of the cone, a quarter of the height above the base.</param>
    /// <param name="radius">Base radius of the cone.</param>
    /// <param name="height">Height of the cone.</param>
    /// <param name="orientation">Orientation of the cone.</param>
    /// <returns>True if the cone overlaps with any collider.</returns>
    public bool CheckCone(Float3 position, float radius, float height, Quaternion orientation)
        => OverlapAny(PlaceCone(position, radius, height, orientation), LayerMask.Everything);

    /// <summary>
    /// Checks if a cone overlaps with any colliders with layer filtering.
    /// </summary>
    public bool CheckCone(Float3 position, float radius, float height, Quaternion orientation, LayerMask layerMask)
        => OverlapAny(PlaceCone(position, radius, height, orientation), layerMask);
}
