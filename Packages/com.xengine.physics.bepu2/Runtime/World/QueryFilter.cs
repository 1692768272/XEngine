// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Runtime.CompilerServices;

using XEngine.Runtime;
using XEngine.Vector;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>Which colliders a query sees.</summary>
internal struct QueryFilter
{
    public LayerMask Layers;
    public bool HitTriggers;

    /// <summary>
    /// Instance id of a rigidbody whose colliders the query passes through, or 0. Rays of a wheel start inside the
    /// vehicle they belong to.
    /// </summary>
    public int ExcludedBodyId;

    /// <summary>
    /// An object whose colliders, and those below it, the query passes through, or null. A character carries its own hit
    /// boxes around with it.
    /// </summary>
    public GameObject? ExcludedObject;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly bool Allows(ColliderBinding binding)
        => (HitTriggers || !binding.IsTrigger) && Layers.HasLayer(binding.Layer)
           && (ExcludedBodyId == 0 || binding.BodyId != ExcludedBodyId)
           && (ExcludedObject is null || !GameObject.IsChildOrSameTransform(binding.Collider.GameObject, ExcludedObject));
}

/// <summary>What a query found, before anything is looked up on components.</summary>
internal struct QueryHit
{
    /// <summary>Distance along the cast, or from the query point. 0 when the query starts inside.</summary>
    public float Distance;

    /// <summary>
    /// Unit normal of the surface, towards the caster. Zero when the query starts inside, where there is no such side.
    /// </summary>
    public NVector3 Normal;

    /// <summary>The point on the collider.</summary>
    public NVector3 Point;

    /// <summary>The collider. Only null when there is no hit.</summary>
    public ColliderBinding? Binding;

    /// <summary>The part of the simulation shape, see <see cref="PhysicsWorld.Resolve"/>.</summary>
    public int Child;

    public readonly RaycastHit ToRaycastHit()
    {
        Collider collider = Binding!.Collider;
        return new RaycastHit
        {
            Hit = true,
            Distance = Distance,
            Normal = Normal.ToEngine(),
            Point = Point.ToEngine(),
            Rigidbody = Binding.Rigidbody,
            Collider = collider,
            Shape = PhysicsWorld.DescriptionOf(Binding, Child),
            Transform = collider.Transform,
        };
    }

    /// <param name="direction">Unit direction of the cast.</param>
    /// <param name="maxDistance">Length of the cast, for the fraction.</param>
    public readonly ShapeCastHit ToShapeCastHit(NVector3 direction, float maxDistance)
    {
        Collider collider = Binding!.Collider;
        return new ShapeCastHit
        {
            Hit = true,
            Fraction = maxDistance > 0f ? Distance / maxDistance : 0f,
            Distance = Distance,
            Normal = Normal.ToEngine(),
            Point = (Point - direction * Distance).ToEngine(),
            HitPoint = Point.ToEngine(),
            Rigidbody = Binding.Rigidbody,
            Collider = collider,
            Shape = PhysicsWorld.DescriptionOf(Binding, Child),
            Transform = collider.Transform,
        };
    }
}
