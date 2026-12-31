// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using XEngine.Runtime;
using XEngine.Runtime.Resources;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Static facade over the current scene's <see cref="PhysicsWorld"/>.
/// </summary>
/// <remarks>
/// Forwards to the world of <c>Scene.Current</c>, which is created when the scene has none yet. Prefer the instance APIs
/// when you already have a scene in hand (tests, tools, multi-scene work); this is the gameplay convenience surface.
/// </remarks>
public static class Physics
{
    /// <summary>The physics world of <see cref="XEngine.Runtime.Resources.Scene.Current"/>.</summary>
    /// <exception cref="InvalidOperationException">No scene is current.</exception>
    public static PhysicsWorld World => Scene.Current is { } scene
        ? PhysicsWorld.Of(scene)
        : throw new InvalidOperationException("Physics queries need an active scene (Scene.Current).");

    /// <inheritdoc cref="PhysicsWorld.QueriesHitTriggers"/>
    public static bool QueriesHitTriggers
    {
        get => World.QueriesHitTriggers;
        set => World.QueriesHitTriggers = value;
    }

    /// <inheritdoc cref="PhysicsWorld.BounceThreshold"/>
    public static float BounceThreshold
    {
        get => World.BounceThreshold;
        set => World.BounceThreshold = value;
    }

    /// <inheritdoc cref="PhysicsWorld.DefaultMaterial"/>
    public static PhysicsMaterial? DefaultMaterial
    {
        get => World.DefaultMaterial;
        set => World.DefaultMaterial = value;
    }

    /// <inheritdoc cref="PhysicsWorld.IgnoreCollisionBetween(Rigidbody3D, Rigidbody3D)"/>
    public static void IgnoreCollisionBetween(Rigidbody3D bodyA, Rigidbody3D bodyB)
        => PhysicsWorld.IgnoreCollisionBetween(bodyA, bodyB);

    /// <inheritdoc cref="PhysicsWorld.EnableCollisionBetween(Rigidbody3D, Rigidbody3D)"/>
    public static void EnableCollisionBetween(Rigidbody3D bodyA, Rigidbody3D bodyB)
        => PhysicsWorld.EnableCollisionBetween(bodyA, bodyB);

    /// <inheritdoc cref="PhysicsWorld.Raycast(Float3, Float3)"/>
    public static bool Raycast(Float3 origin, Float3 direction)
        => World.Raycast(origin, direction);

    /// <inheritdoc cref="PhysicsWorld.Raycast(Float3, Float3, out RaycastHit)"/>
    public static bool Raycast(Float3 origin, Float3 direction, out RaycastHit hitInfo)
        => World.Raycast(origin, direction, out hitInfo);

    /// <inheritdoc cref="PhysicsWorld.Raycast(Float3, Float3, float)"/>
    public static bool Raycast(Float3 origin, Float3 direction, float maxDistance)
        => World.Raycast(origin, direction, maxDistance);

    /// <inheritdoc cref="PhysicsWorld.Raycast(Float3, Float3, float, out RaycastHit)"/>
    public static bool Raycast(Float3 origin, Float3 direction, float maxDistance, out RaycastHit hitInfo)
        => World.Raycast(origin, direction, maxDistance, out hitInfo);

    /// <inheritdoc cref="PhysicsWorld.Raycast(Float3, Float3, float, LayerMask, QueryTriggerInteraction)"/>
    public static bool Raycast(Float3 origin, Float3 direction, float maxDistance, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => World.Raycast(origin, direction, maxDistance, layerMask, queryTriggerInteraction);

    /// <inheritdoc cref="PhysicsWorld.Raycast(Float3, Float3, out RaycastHit, float, LayerMask, QueryTriggerInteraction)"/>
    public static bool Raycast(Float3 origin, Float3 direction, out RaycastHit hitInfo, float maxDistance, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => World.Raycast(origin, direction, out hitInfo, maxDistance, layerMask, queryTriggerInteraction);

    /// <inheritdoc cref="PhysicsWorld.Linecast(Float3, Float3)"/>
    public static bool Linecast(Float3 start, Float3 end)
        => World.Linecast(start, end);

    /// <inheritdoc cref="PhysicsWorld.Linecast(Float3, Float3, out RaycastHit)"/>
    public static bool Linecast(Float3 start, Float3 end, out RaycastHit hitInfo)
        => World.Linecast(start, end, out hitInfo);

    /// <inheritdoc cref="PhysicsWorld.Linecast(Float3, Float3, out RaycastHit, LayerMask, QueryTriggerInteraction)"/>
    public static bool Linecast(Float3 start, Float3 end, out RaycastHit hitInfo, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => World.Linecast(start, end, out hitInfo, layerMask, queryTriggerInteraction);

    /// <inheritdoc cref="PhysicsWorld.RaycastAll(Float3, Float3, float, Span{RaycastHit})"/>
    public static int RaycastAll(Float3 origin, Float3 direction, float maxDistance, Span<RaycastHit> results)
        => World.RaycastAll(origin, direction, maxDistance, results);

    /// <inheritdoc cref="PhysicsWorld.RaycastAll(Float3, Float3, float, Span{RaycastHit}, LayerMask, QueryTriggerInteraction)"/>
    public static int RaycastAll(Float3 origin, Float3 direction, float maxDistance, Span<RaycastHit> results,
        LayerMask layerMask, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => World.RaycastAll(origin, direction, maxDistance, results, layerMask, queryTriggerInteraction);

    /// <inheritdoc cref="PhysicsWorld.RaycastAll(Float3, Float3, float, List{RaycastHit})"/>
    public static int RaycastAll(Float3 origin, Float3 direction, float maxDistance, List<RaycastHit> results)
        => World.RaycastAll(origin, direction, maxDistance, results);

    /// <inheritdoc cref="PhysicsWorld.RaycastAll(Float3, Float3, float, List{RaycastHit}, LayerMask, QueryTriggerInteraction)"/>
    public static int RaycastAll(Float3 origin, Float3 direction, float maxDistance, List<RaycastHit> results,
        LayerMask layerMask, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => World.RaycastAll(origin, direction, maxDistance, results, layerMask, queryTriggerInteraction);

    /// <inheritdoc cref="PhysicsWorld.ShapeCast(RigidBodyShape, Quaternion, Float3, Float3, float, out ShapeCastHit, LayerMask)"/>
    public static bool ShapeCast(RigidBodyShape shape, Quaternion orientation, Float3 origin, Float3 direction,
        float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask)
        => World.ShapeCast(shape, orientation, origin, direction, maxDistance, out hitInfo, layerMask);

    /// <inheritdoc cref="PhysicsWorld.SphereCast(Float3, float, Float3, float, out ShapeCastHit)"/>
    public static bool SphereCast(Float3 origin, float radius, Float3 direction, float maxDistance, out ShapeCastHit hitInfo)
        => World.SphereCast(origin, radius, direction, maxDistance, out hitInfo);

    /// <inheritdoc cref="PhysicsWorld.SphereCast(Float3, float, Float3, float, out ShapeCastHit, LayerMask)"/>
    public static bool SphereCast(Float3 origin, float radius, Float3 direction, float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask)
        => World.SphereCast(origin, radius, direction, maxDistance, out hitInfo, layerMask);

    /// <inheritdoc cref="PhysicsWorld.SphereCastAll(Float3, float, Float3, float, List{ShapeCastHit})"/>
    public static int SphereCastAll(Float3 origin, float radius, Float3 direction, float maxDistance, List<ShapeCastHit> hits)
        => World.SphereCastAll(origin, radius, direction, maxDistance, hits);

    /// <inheritdoc cref="PhysicsWorld.SphereCastAll(Float3, float, Float3, float, List{ShapeCastHit}, LayerMask)"/>
    public static int SphereCastAll(Float3 origin, float radius, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask)
        => World.SphereCastAll(origin, radius, direction, maxDistance, hits, layerMask);

    /// <inheritdoc cref="PhysicsWorld.BoxCast(Float3, Float3, Quaternion, Float3, float, out ShapeCastHit)"/>
    public static bool BoxCast(Float3 origin, Float3 size, Quaternion orientation, Float3 direction, float maxDistance, out ShapeCastHit hitInfo)
        => World.BoxCast(origin, size, orientation, direction, maxDistance, out hitInfo);

    /// <inheritdoc cref="PhysicsWorld.BoxCast(Float3, Float3, Quaternion, Float3, float, out ShapeCastHit, LayerMask)"/>
    public static bool BoxCast(Float3 origin, Float3 size, Quaternion orientation, Float3 direction, float maxDistance, out ShapeCastHit hitInfo, LayerMask layerMask)
        => World.BoxCast(origin, size, orientation, direction, maxDistance, out hitInfo, layerMask);

    /// <inheritdoc cref="PhysicsWorld.BoxCastAll(Float3, Float3, Quaternion, Float3, float, List{ShapeCastHit})"/>
    public static int BoxCastAll(Float3 origin, Float3 size, Quaternion orientation, Float3 direction, float maxDistance, List<ShapeCastHit> hits)
        => World.BoxCastAll(origin, size, orientation, direction, maxDistance, hits);

    /// <inheritdoc cref="PhysicsWorld.BoxCastAll(Float3, Float3, Quaternion, Float3, float, List{ShapeCastHit}, LayerMask)"/>
    public static int BoxCastAll(Float3 origin, Float3 size, Quaternion orientation, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask)
        => World.BoxCastAll(origin, size, orientation, direction, maxDistance, hits, layerMask);

    /// <inheritdoc cref="PhysicsWorld.CapsuleCast(Float3, Float3, float, Float3, float, out ShapeCastHit)"/>
    public static bool CapsuleCast(Float3 point1, Float3 point2, float radius, Float3 direction, float maxDistance, out ShapeCastHit hitInfo)
        => World.CapsuleCast(point1, point2, radius, direction, maxDistance, out hitInfo);

    /// <inheritdoc cref="PhysicsWorld.CapsuleCast(Float3, Float3, float, Float3, float, out ShapeCastHit, LayerMask, QueryTriggerInteraction)"/>
    public static bool CapsuleCast(Float3 point1, Float3 point2, float radius, Float3 direction, float maxDistance, out ShapeCastHit hitInfo,
        LayerMask layerMask, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => World.CapsuleCast(point1, point2, radius, direction, maxDistance, out hitInfo, layerMask, queryTriggerInteraction);

    /// <inheritdoc cref="PhysicsWorld.CapsuleCastAll(Float3, Float3, float, Float3, float, List{ShapeCastHit})"/>
    public static int CapsuleCastAll(Float3 point1, Float3 point2, float radius, Float3 direction, float maxDistance, List<ShapeCastHit> hits)
        => World.CapsuleCastAll(point1, point2, radius, direction, maxDistance, hits);

    /// <inheritdoc cref="PhysicsWorld.CapsuleCastAll(Float3, Float3, float, Float3, float, List{ShapeCastHit}, LayerMask)"/>
    public static int CapsuleCastAll(Float3 point1, Float3 point2, float radius, Float3 direction, float maxDistance, List<ShapeCastHit> hits, LayerMask layerMask)
        => World.CapsuleCastAll(point1, point2, radius, direction, maxDistance, hits, layerMask);

    /// <inheritdoc cref="PhysicsWorld.OverlapSphere(Float3, float, List{ShapeCastHit})"/>
    public static int OverlapSphere(Float3 position, float radius, List<ShapeCastHit> hits)
        => World.OverlapSphere(position, radius, hits);

    /// <inheritdoc cref="PhysicsWorld.OverlapSphere(Float3, float, List{ShapeCastHit}, LayerMask)"/>
    public static int OverlapSphere(Float3 position, float radius, List<ShapeCastHit> hits, LayerMask layerMask)
        => World.OverlapSphere(position, radius, hits, layerMask);

    /// <inheritdoc cref="PhysicsWorld.OverlapBox(Float3, Float3, Quaternion, List{ShapeCastHit})"/>
    public static int OverlapBox(Float3 position, Float3 size, Quaternion orientation, List<ShapeCastHit> hits)
        => World.OverlapBox(position, size, orientation, hits);

    /// <inheritdoc cref="PhysicsWorld.OverlapBox(Float3, Float3, Quaternion, List{ShapeCastHit}, LayerMask)"/>
    public static int OverlapBox(Float3 position, Float3 size, Quaternion orientation, List<ShapeCastHit> hits, LayerMask layerMask)
        => World.OverlapBox(position, size, orientation, hits, layerMask);

    /// <inheritdoc cref="PhysicsWorld.OverlapCapsule(Float3, Float3, float, List{ShapeCastHit})"/>
    public static int OverlapCapsule(Float3 point1, Float3 point2, float radius, List<ShapeCastHit> hits)
        => World.OverlapCapsule(point1, point2, radius, hits);

    /// <inheritdoc cref="PhysicsWorld.OverlapCapsule(Float3, Float3, float, List{ShapeCastHit}, LayerMask, QueryTriggerInteraction)"/>
    public static int OverlapCapsule(Float3 point1, Float3 point2, float radius, List<ShapeCastHit> hits,
        LayerMask layerMask, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => World.OverlapCapsule(point1, point2, radius, hits, layerMask, queryTriggerInteraction);

    /// <inheritdoc cref="PhysicsWorld.CheckSphere(Float3, float)"/>
    public static bool CheckSphere(Float3 position, float radius)
        => World.CheckSphere(position, radius);

    /// <inheritdoc cref="PhysicsWorld.CheckSphere(Float3, float, LayerMask)"/>
    public static bool CheckSphere(Float3 position, float radius, LayerMask layerMask)
        => World.CheckSphere(position, radius, layerMask);

    /// <inheritdoc cref="PhysicsWorld.CheckBox(Float3, Float3, Quaternion)"/>
    public static bool CheckBox(Float3 position, Float3 size, Quaternion orientation)
        => World.CheckBox(position, size, orientation);

    /// <inheritdoc cref="PhysicsWorld.CheckBox(Float3, Float3, Quaternion, LayerMask)"/>
    public static bool CheckBox(Float3 position, Float3 size, Quaternion orientation, LayerMask layerMask)
        => World.CheckBox(position, size, orientation, layerMask);

    /// <inheritdoc cref="PhysicsWorld.CheckCapsule(Float3, Float3, float)"/>
    public static bool CheckCapsule(Float3 point1, Float3 point2, float radius)
        => World.CheckCapsule(point1, point2, radius);

    /// <inheritdoc cref="PhysicsWorld.CheckCapsule(Float3, Float3, float, LayerMask)"/>
    public static bool CheckCapsule(Float3 point1, Float3 point2, float radius, LayerMask layerMask)
        => World.CheckCapsule(point1, point2, radius, layerMask);

    /// <inheritdoc cref="PhysicsWorld.ComputePenetration(Collider, Collider, out Float3, out float)"/>
    public static bool ComputePenetration(Collider colliderA, Collider colliderB, out Float3 direction, out float distance)
        => World.ComputePenetration(colliderA, colliderB, out direction, out distance);

    /// <inheritdoc cref="PhysicsWorld.ClosestPoint(Float3, Collider)"/>
    public static Float3 ClosestPoint(Float3 point, Collider collider)
        => World.ClosestPoint(point, collider);

    /// <inheritdoc cref="PhysicsWorld.ClosestPoint(Float3, float, out RaycastHit)"/>
    public static bool ClosestPoint(Float3 point, float maxDistance, out RaycastHit hitInfo)
        => World.ClosestPoint(point, maxDistance, out hitInfo);
}
