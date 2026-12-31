// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Contains information about a raycast hit.
/// </summary>
public struct RaycastHit
{
    /// <summary>
    /// If the ray hit something.
    /// </summary>
    public bool Hit;

    /// <summary>
    /// The distance from the ray's origin to the impact point. 0 when the ray starts inside.
    /// </summary>
    public float Distance;

    /// <summary>
    /// The normal of the surface the ray hit, towards the origin of the ray. Zero when the ray starts inside.
    /// </summary>
    public Float3 Normal;

    /// <summary>
    /// The point in world space where the ray hit the collider.
    /// </summary>
    public Float3 Point;

    /// <summary>
    /// The Rigidbody3D of the collider that was hit, or null when it is static geometry.
    /// </summary>
    public Rigidbody3D? Rigidbody;

    /// <summary>
    /// The description of the shape that was hit, one of those that <see cref="Collider.CreateShapes"/> returned.
    /// </summary>
    public RigidBodyShape Shape;

    /// <summary>
    /// The collider that was hit. Unlike <see cref="Rigidbody"/> this is also set for static geometry,
    /// so it is the reliable way to identify what a ray hit.
    /// </summary>
    public Collider Collider;

    /// <summary>
    /// The Transform of the collider that was hit.
    /// </summary>
    public Transform Transform;
}
