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

using NVector3 = System.Numerics.Vector3;
using Sphere = BepuPhysics.Collidables.Sphere;

namespace XEngine.Bepu2;

// Rules that hold for every query: main thread only, one hit per collider no matter how many parts or triangles it has,
// a query that starts inside a collider hits it at distance 0 with a zero normal, and no garbage once the lists of the
// caller are large enough. Queries see bodies where they are simulated, not where interpolation draws them.
public sealed partial class PhysicsWorld
{
    private readonly List<RaycastHit> _scratchRayHits = [];
    private RayQuery _rayQuery = null!;
    private SweepQuery _sweepQuery = null!;
    private OverlapQuery _overlapQuery = null!;
    private NearestQuery _nearestQuery = null!;

    /// <summary>Called whenever the simulation is created, because all of these keep memory of its pool.</summary>
    private void CreateQueries()
    {
        CastShapes = new CastShapeCache(_pool);
        _rayQuery = new RayQuery(this);
        _sweepQuery = new SweepQuery(this);
        _overlapQuery = new OverlapQuery(this);
        _nearestQuery = new NearestQuery(this);
    }

    // ---- Bounds -----------------------------------------------------------------------------------

    private bool _boundsAreCurrent = true;

    /// <summary>
    /// The search trees hold the bounds that were predicted at the start of the step, from the velocities at that time. A
    /// body that a collision threw somewhere else is outside of them, and no query would find it until the next step. This
    /// runs once after each step that is followed by a query.
    /// </summary>
    private unsafe void RefreshBounds()
    {
        // Without one, rounding would have half of all moving bodies updated.
        const float Tolerance = 1e-4f;
        var tolerance = new NVector3(Tolerance);

        _boundsAreCurrent = true;
        float dt = StepDuration;
        ref BodySet active = ref _simulation.Bodies.ActiveSet;
        for (int i = 0; i < active.Count; i++)
        {
            ref Collidable collidable = ref active.Collidables[i];
            if (!collidable.Shape.Exists) continue;

            _simulation.BroadPhase.GetActiveBoundsPointers(collidable.BroadPhaseIndex, out NVector3* min, out NVector3* max);
            ref MotionState motion = ref active.DynamicsState[i].Motion;
            float farthest = (motion.Velocity.Linear.Length() + motion.Velocity.Angular.Length() * NVector3.Distance(*min, *max)) * dt;
            // A resting body is where it was, and the bounds of a mesh take a while. But one that contacts pushed out of
            // something moved without keeping its velocity, see ContactRelaxation; it has not begun to count towards sleep.
            if (farthest < Tolerance && active.Activity[i].TimestepsUnderThresholdCount > 0) continue;

            _simulation.Shapes.UpdateBounds(motion.Pose, collidable.Shape, out BoundingBox bounds);
            NVector3 low = *min - tolerance, high = *max + tolerance;
            if (NVector3.Min(bounds.Min, low) != low || NVector3.Max(bounds.Max, high) != high)
                _simulation.BroadPhase.UpdateActiveBounds(collidable.BroadPhaseIndex, bounds.Min, bounds.Max);
        }
    }

    // ---- For this package -------------------------------------------------------------------------

    /// <summary>
    /// Whether a query with this interaction should see trigger colliders.
    /// </summary>
    internal bool HitsTriggers(QueryTriggerInteraction interaction) => interaction switch
    {
        QueryTriggerInteraction.Ignore => false,
        QueryTriggerInteraction.Collide => true,
        _ => QueriesHitTriggers,
    };

    /// <param name="layerMask">The layers to look at.</param>
    /// <param name="interaction">Whether to look at triggers.</param>
    /// <param name="excluded">A rigidbody whose colliders do not count, static ones included.</param>
    internal QueryFilter CreateFilter(LayerMask layerMask, QueryTriggerInteraction interaction, Rigidbody3D? excluded = null)
        => new() { Layers = layerMask, HitTriggers = HitsTriggers(interaction), ExcludedBodyId = excluded?.InstanceID ?? 0 };

    /// <summary>
    /// Nearest hit of a ray, without checking the arguments and without looking anything up on components.
    /// </summary>
    /// <param name="origin">Start of the ray.</param>
    /// <param name="direction">Unit direction.</param>
    /// <param name="maxDistance">Hits must be nearer than this.</param>
    /// <param name="filter">See <see cref="CreateFilter"/>.</param>
    /// <param name="hit">The hit.</param>
    internal bool RaycastFast(NVector3 origin, NVector3 direction, float maxDistance, in QueryFilter filter, out QueryHit hit)
    {
        hit = default;
        return EnsureQueryReady() && _rayQuery.Nearest(origin, direction, maxDistance, filter, out hit);
    }

    /// <summary>First hit of a moving shape. Same terms as <see cref="RaycastFast"/>.</summary>
    internal bool ShapeCastFast(in CastShape shape, NVector3 direction, float maxDistance, in QueryFilter filter, out QueryHit hit)
    {
        hit = default;
        return EnsureQueryReady() && _sweepQuery.First(shape, direction, maxDistance, filter, out hit);
    }

    /// <summary>Whether a shape overlaps anything. Same terms as <see cref="RaycastFast"/>.</summary>
    internal bool CheckFast(in CastShape shape, in QueryFilter filter) => EnsureQueryReady() && _overlapQuery.Any(shape, filter);

    /// <summary>Everything a shape overlaps. <paramref name="hits"/> is cleared first.</summary>
    internal int OverlapFast(in CastShape shape, in QueryFilter filter, List<ShapeCastHit> hits)
    {
        hits.Clear();
        if (EnsureQueryReady()) _overlapQuery.All(shape, filter, hits);
        return hits.Count;
    }

    /// <summary>
    /// First step of a query for a body or static: whether any of its colliders can count, and which they are. Either
    /// one collider owns the whole shape, or there is one for each part and the parts have to be filtered one by one.
    /// </summary>
    internal bool TryEnter(CollidableReference collidable, in QueryFilter filter, out ColliderBinding? single, out ColliderBinding[]? children)
    {
        single = null;
        children = null;
        CollidableEntry[] entries = collidable.Mobility == CollidableMobility.Static ? _staticEntries : _bodyEntries;
        int handle = collidable.RawHandleValue;
        // Bodies that a game adds to the simulation itself have no entry.
        if ((uint)handle >= (uint)entries.Length) return false;

        ref CollidableEntry entry = ref entries[handle];
        single = entry.Single;
        if (single != null) return filter.Allows(single);

        children = entry.Children;
        return children != null && (filter.HitTriggers || entry.HasSolids)
                                && (filter.ExcludedBodyId == 0 || entry.BodyId != filter.ExcludedBodyId);
    }

    /// <summary>Where a body or static is, asleep or not, and what shape it has.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void Locate(CollidableReference collidable, out RigidPose pose, out TypedIndex shape)
    {
        if (collidable.Mobility == CollidableMobility.Static)
        {
            ref Static target = ref _simulation.Statics.GetDirectReference(collidable.StaticHandle);
            pose = target.Pose;
            shape = target.Shape;
            return;
        }

        ref BodyMemoryLocation location = ref _simulation.Bodies.HandleToLocation[collidable.BodyHandle.Value];
        ref BodySet set = ref _simulation.Bodies.Sets[location.SetIndex];
        pose = set.DynamicsState[location.Index].Motion.Pose;
        shape = set.Collidables[location.Index].Shape;
    }

    /// <summary>The description behind a part of a collider's simulation shape.</summary>
    internal static RigidBodyShape DescriptionOf(ColliderBinding binding, int childIndex)
    {
        ref readonly BuiltShape shape = ref binding.Static.Value >= 0 ? ref binding.StaticShape : ref binding.Rigidbody!.Shape;
        return shape.Parts != null ? shape.Parts[childIndex].Source : shape.Source!;
    }

    // ---- Input ------------------------------------------------------------------------------------

    /// <summary>
    /// Rejects input that no query can answer: NaN or infinity in a position or direction, a zero direction. Naming the
    /// query once gives the caller something to act on. An unlimited distance is fine.
    /// </summary>
    private static bool ValidateCast(Float3 origin, Float3 direction, float maxDistance, string query, out NVector3 unitDirection)
    {
        if (!float.IsNaN(maxDistance) && BepuMath.IsFinite(origin.ToNumerics()) && TryNormalize(direction, out unitDirection)) return true;

        unitDirection = default;
        LogInvalid(query, "a NaN or infinite origin or direction, a zero direction or a NaN distance");
        return false;
    }

    private static bool ValidatePosition(Float3 position, string query)
    {
        if (BepuMath.IsFinite(position.ToNumerics())) return true;
        LogInvalid(query, "a NaN or infinite position");
        return false;
    }

    private static bool ValidateSize(float smallest, float largest, string query)
    {
        if (smallest > 0f && float.IsFinite(largest)) return true;
        LogInvalid(query, "a radius, height or size that is not a positive number");
        return false;
    }

    private static void LogInvalid(string query, string what)
        => Debug.LogErrorOnce($"Physics.InvalidQuery.{query}", $"[Physics] {query} was called with {what}, and was ignored.");

    private static bool TryNormalize(Float3 direction, out NVector3 unit)
    {
        // Divided by its largest component first: squares of very small or very large numbers do not fit into a float.
        NVector3 v = direction.ToNumerics();
        float largest = BepuMath.MaxComponent(NVector3.Abs(v));
        unit = default;
        if (!(largest > 0f) || !BepuMath.IsFinite(v)) return false;
        unit = NVector3.Normalize(v / largest);
        return BepuMath.IsFinite(unit);
    }

    private bool BeginQuery(string query)
    {
        // The queries keep their state between calls, and so does the memory pool.
        Debug.EnsureMainThread(query);
        return EnsureQueryReady();
    }

    // ---- Rays -------------------------------------------------------------------------------------

    private bool RaycastInternal(Float3 origin, Float3 direction, float maxDistance, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction, out RaycastHit hitInfo, [CallerMemberName] string query = "")
    {
        hitInfo = default;
        if (maxDistance < 0f) return false;
        if (!ValidateCast(origin, direction, maxDistance, query, out NVector3 unitDirection) || !BeginQuery(query)) return false;
        if (!_rayQuery.Nearest(origin.ToNumerics(), unitDirection, maxDistance, CreateFilter(layerMask, queryTriggerInteraction), out QueryHit hit)) return false;

        hitInfo = hit.ToRaycastHit();
        return true;
    }

    /// <summary>
    /// Casts a ray against all colliders in this physics world.
    /// </summary>
    public bool Raycast(Float3 origin, Float3 direction)
        => RaycastInternal(origin, direction, float.MaxValue, LayerMask.Everything, QueryTriggerInteraction.UseGlobal, out _);

    /// <summary>
    /// Casts a ray against all colliders and returns detailed information about the hit.
    /// </summary>
    public bool Raycast(Float3 origin, Float3 direction, out RaycastHit hitInfo)
        => RaycastInternal(origin, direction, float.MaxValue, LayerMask.Everything, QueryTriggerInteraction.UseGlobal, out hitInfo);

    /// <summary>
    /// Casts a ray within a maximum distance.
    /// </summary>
    public bool Raycast(Float3 origin, Float3 direction, float maxDistance)
        => RaycastInternal(origin, direction, maxDistance, LayerMask.Everything, QueryTriggerInteraction.UseGlobal, out _);

    /// <summary>
    /// Casts a ray within a maximum distance and returns detailed information.
    /// </summary>
    public bool Raycast(Float3 origin, Float3 direction, float maxDistance, out RaycastHit hitInfo)
        => RaycastInternal(origin, direction, maxDistance, LayerMask.Everything, QueryTriggerInteraction.UseGlobal, out hitInfo);

    /// <summary>
    /// Casts a ray with layer mask filtering.
    /// </summary>
    public bool Raycast(Float3 origin, Float3 direction, float maxDistance, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => RaycastInternal(origin, direction, maxDistance, layerMask, queryTriggerInteraction, out _);

    /// <summary>
    /// Casts a ray with layer mask filtering and returns detailed information.
    /// </summary>
    public bool Raycast(Float3 origin, Float3 direction, out RaycastHit hitInfo, float maxDistance, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
        => RaycastInternal(origin, direction, maxDistance, layerMask, queryTriggerInteraction, out hitInfo);

    /// <summary>
    /// Casts a ray from <paramref name="start"/> to <paramref name="end"/>.
    /// </summary>
    public bool Linecast(Float3 start, Float3 end)
        => Linecast(start, end, out _, LayerMask.Everything);

    /// <summary>
    /// Casts a ray from <paramref name="start"/> to <paramref name="end"/> and returns the closest hit.
    /// </summary>
    public bool Linecast(Float3 start, Float3 end, out RaycastHit hitInfo)
        => Linecast(start, end, out hitInfo, LayerMask.Everything);

    /// <summary>
    /// Casts a ray from <paramref name="start"/> to <paramref name="end"/> with layer filtering.
    /// </summary>
    public bool Linecast(Float3 start, Float3 end, out RaycastHit hitInfo, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        Float3 delta = end - start;
        float distance = Float3.Length(delta);
        if (distance <= 1e-8f)
        {
            hitInfo = default;
            return false;
        }
        return RaycastInternal(start, delta, distance, layerMask, queryTriggerInteraction, out hitInfo);
    }

    /// <summary>
    /// Collects every ray hit out to <paramref name="maxDistance"/> into <paramref name="results"/>, sorted near-to-far, one per
    /// collider. Returns the number written, which is at most the length of <paramref name="results"/>.
    /// </summary>
    public int RaycastAll(Float3 origin, Float3 direction, float maxDistance, Span<RaycastHit> results)
        => RaycastAll(origin, direction, maxDistance, results, LayerMask.Everything);

    /// <summary>
    /// Collects every ray hit out to <paramref name="maxDistance"/> into <paramref name="results"/>, sorted near-to-far, one per
    /// collider. Returns the number written. When there are more hits than fit, the nearest are kept.
    /// </summary>
    public int RaycastAll(Float3 origin, Float3 direction, float maxDistance, Span<RaycastHit> results,
        LayerMask layerMask, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        int written = Math.Min(RaycastAll(origin, direction, maxDistance, _scratchRayHits, layerMask, queryTriggerInteraction), results.Length);
        for (int i = 0; i < written; i++)
            results[i] = _scratchRayHits[i];
        // The hits would keep objects of the scene alive.
        _scratchRayHits.Clear();
        return written;
    }

    /// <summary>
    /// Collects every ray hit into <paramref name="results"/>, which is cleared first, sorted near-to-far, one per collider.
    /// </summary>
    public int RaycastAll(Float3 origin, Float3 direction, float maxDistance, List<RaycastHit> results)
        => RaycastAll(origin, direction, maxDistance, results, LayerMask.Everything);

    /// <summary>
    /// Collects every ray hit into <paramref name="results"/>, which is cleared first, sorted near-to-far, one per collider.
    /// </summary>
    public int RaycastAll(Float3 origin, Float3 direction, float maxDistance, List<RaycastHit> results,
        LayerMask layerMask, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        ArgumentNullException.ThrowIfNull(results);
        results.Clear();
        if (maxDistance < 0f) return 0;
        if (!ValidateCast(origin, direction, maxDistance, nameof(RaycastAll), out NVector3 unitDirection) || !BeginQuery(nameof(RaycastAll))) return 0;

        _rayQuery.All(origin.ToNumerics(), unitDirection, maxDistance, CreateFilter(layerMask, queryTriggerInteraction), results);
        if (results.Count > 1) results.Sort(s_nearestFirst);
        return results.Count;
    }

    // Kept, because the sort would create a new delegate every time.
    private static readonly Comparison<RaycastHit> s_nearestFirst = static (x, y) =>
    {
        int byDistance = x.Distance.CompareTo(y.Distance);
        // Hits at the same distance would otherwise come in any order.
        return byDistance != 0 ? byDistance : x.Collider.InstanceID.CompareTo(y.Collider.InstanceID);
    };

    // ---- Distances --------------------------------------------------------------------------------

    /// <summary>
    /// Computes the minimum translation that would separate <paramref name="colliderA"/> from
    /// <paramref name="colliderB"/>.
    /// </summary>
    /// <param name="colliderA">The collider to move.</param>
    /// <param name="colliderB">The collider that stays.</param>
    /// <param name="direction">World-space direction to move A so it no longer overlaps B.</param>
    /// <param name="distance">Distance to move A along <paramref name="direction"/>.</param>
    /// <returns><c>false</c> when the colliders are not overlapping or have no registered shapes.</returns>
    /// <remarks>
    /// For colliders with several parts or triangles this is what separates the deepest pair, which may leave a smaller
    /// overlap elsewhere. Layers, triggers and ignored pairs do not matter.
    /// </remarks>
    public bool ComputePenetration(Collider colliderA, Collider colliderB, out Float3 direction, out float distance)
    {
        direction = default;
        distance = 0f;
        if (colliderA is null || colliderB is null || ReferenceEquals(colliderA, colliderB)) return false;
        if (!BeginQuery(nameof(ComputePenetration)) || colliderA.World != this || colliderB.World != this) return false;
        if (!_overlapQuery.Between(colliderA.Binding, colliderB.Binding, out NVector3 normal, out distance)) return false;

        direction = normal.ToEngine();
        return true;
    }

    /// <summary>
    /// Closest point on <paramref name="collider"/> to <paramref name="point"/>. If the point is
    /// inside the collider, <paramref name="point"/> itself is returned.
    /// </summary>
    /// <remarks>The triangles of a mesh have no inside: the closest point is always on one of them.</remarks>
    public Float3 ClosestPoint(Float3 point, Collider collider)
    {
        if (collider is null || !ValidatePosition(point, nameof(ClosestPoint))) return point;
        if (!BeginQuery(nameof(ClosestPoint)) || collider.World != this) return point;
        return ClosestPointOn(collider.Binding, point.ToNumerics()).ToEngine();
    }

    /// <summary>Same without bringing the simulation up to date first. The point itself for a collider without a shape.</summary>
    internal NVector3 ClosestPointOn(ColliderBinding binding, NVector3 point)
        => _nearestQuery.OnCollider(point, binding, out QueryHit hit) ? hit.Point : point;

    /// <summary>
    /// Closest point on any collider to <paramref name="point"/>, within <paramref name="maxDistance"/>.
    /// </summary>
    public bool ClosestPoint(Float3 point, float maxDistance, out RaycastHit hitInfo)
        => ClosestPoint(point, maxDistance, LayerMask.Everything, QueryTriggerInteraction.UseGlobal, out hitInfo);

    /// <summary>
    /// Closest point on any collider matching <paramref name="layerMask"/> to <paramref name="point"/>.
    /// </summary>
    /// <remarks>
    /// <see cref="RaycastHit.Normal"/> points from <paramref name="point"/> to the collider, against the direction a ray
    /// hit would have. Inside a collider the distance is 0 and the normal zero.
    /// </remarks>
    public bool ClosestPoint(Float3 point, float maxDistance, LayerMask layerMask,
        QueryTriggerInteraction queryTriggerInteraction, out RaycastHit hitInfo)
    {
        hitInfo = default;
        if (!(maxDistance >= 0f) || !ValidatePosition(point, nameof(ClosestPoint)) || !BeginQuery(nameof(ClosestPoint))) return false;
        if (!_nearestQuery.InWorld(point.ToNumerics(), maxDistance, CreateFilter(layerMask, queryTriggerInteraction), out QueryHit hit)) return false;

        hitInfo = hit.ToRaycastHit();
        return true;
    }

    // ---- For features of the engine that work with any physics -------------------------------------

    bool ISceneSimulation.Raycast(Float3 origin, Float3 direction, float maxDistance, LayerMask layerMask, out SceneSimulationHit hit)
    {
        hit = default;
        return BepuMath.IsFinite(origin.ToNumerics()) && TryNormalize(direction, out NVector3 unitDirection)
               && RaycastFast(origin.ToNumerics(), unitDirection, maxDistance, CreateFilter(layerMask, QueryTriggerInteraction.UseGlobal), out QueryHit found)
               && ToSceneHit(found, out hit);
    }

    bool ISceneSimulation.SphereCast(Float3 origin, float radius, Float3 direction, float maxDistance, LayerMask layerMask, out SceneSimulationHit hit)
    {
        hit = default;
        return BepuMath.IsFinite(origin.ToNumerics()) && TryNormalize(direction, out NVector3 unitDirection)
               && radius > 0f && float.IsFinite(radius) && maxDistance >= 0f && IsAlive
               && ShapeCastFast(CastShapes.Sphere(new Sphere(radius), new RigidPose(origin.ToNumerics())), unitDirection, maxDistance,
                   CreateFilter(layerMask, QueryTriggerInteraction.UseGlobal), out QueryHit found)
               && ToSceneHit(found, out hit);
    }

    private static bool ToSceneHit(in QueryHit found, out SceneSimulationHit hit)
    {
        hit = new SceneSimulationHit
        {
            Distance = found.Distance,
            Point = found.Point.ToEngine(),
            Normal = found.Normal.ToEngine(),
            GameObject = found.Binding!.Collider.GameObject,
        };
        return true;
    }
}
