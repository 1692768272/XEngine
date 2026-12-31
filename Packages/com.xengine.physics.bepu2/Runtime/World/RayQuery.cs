// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Trees;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Casts rays through a world: for the nearest collider, or for all of them with one hit each. One instance per world,
/// reused, so a ray allocates nothing.
/// </summary>
internal sealed class RayQuery(PhysicsWorld world)
{
    private QueryFilter _filter;
    private List<RaycastHit>? _all;
    private QueryHit _nearest;
    private NVector3 _origin, _direction;
    private float _maxDistance;

    // The body or static the simulation looks at right now, and where its hits start in the list.
    private ColliderBinding? _single;
    private ColliderBinding[]? _children;
    private int _firstOfCurrent;

    /// <param name="origin">Start of the ray.</param>
    /// <param name="direction">Unit direction.</param>
    /// <param name="maxDistance">Hits must be nearer than this.</param>
    /// <param name="filter">Which colliders count.</param>
    /// <param name="hit">The nearest hit.</param>
    public bool Nearest(NVector3 origin, NVector3 direction, float maxDistance, in QueryFilter filter, out QueryHit hit)
    {
        _all = null;
        Run(origin, direction, maxDistance, filter);
        hit = _nearest;
        _nearest.Binding = null;
        return hit.Binding != null;
    }

    /// <summary>Adds the nearest hit of every collider to <paramref name="results"/>, in no particular order.</summary>
    public void All(NVector3 origin, NVector3 direction, float maxDistance, in QueryFilter filter, List<RaycastHit> results)
    {
        _all = results;
        Run(origin, direction, maxDistance, filter);
        _all = null;
    }

    private void Run(NVector3 origin, NVector3 direction, float maxDistance, in QueryFilter filter)
    {
        _filter = filter;
        _origin = origin;
        _direction = direction;
        _maxDistance = maxDistance;
        _nearest = default;
        _nearest.Distance = maxDistance;

        var handler = new Handler(this);
        world.Simulation.RayCast(origin, direction, maxDistance, world.Pool, ref handler);
        _single = null;
        _children = null;
    }

    // The simulation copies its handlers around, so this one only carries a reference.
    private readonly struct Handler(RayQuery query) : IRayHitHandler
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool AllowTest(CollidableReference collidable) => query.Enter(collidable);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool AllowTest(CollidableReference collidable, int childIndex)
            => query._single != null || query._filter.Allows(query._children![childIndex]);

        public void OnRayHit(in RayData ray, ref float maximumT, float t, NVector3 normal, CollidableReference collidable, int childIndex)
            => query.Record(ref maximumT, t, normal, childIndex);
    }

    private bool Enter(CollidableReference collidable)
    {
        _firstOfCurrent = _all?.Count ?? 0;
        return world.TryEnter(collidable, _filter, out _single, out _children);
    }

    private void Record(ref float maximumT, float t, NVector3 normal, int childIndex)
    {
        // A solid shape reports where the ray starts with some face's normal when the start is inside.
        if (t <= 0f)
        {
            t = 0f;
            normal = NVector3.Zero;
        }

        QueryHit hit;
        hit.Distance = t;
        hit.Normal = normal;
        hit.Point = _origin + _direction * t;
        hit.Binding = _single ?? _children![childIndex];
        hit.Child = childIndex;

        if (_all == null)
        {
            // The simulation also reports hits at exactly the limit.
            if (t >= _nearest.Distance) return;
            _nearest = hit;
            maximumT = t;
            return;
        }

        if (t >= _maxDistance) return;
        for (int i = _firstOfCurrent; i < _all.Count; i++)
        {
            if (!ReferenceEquals(_all[i].Collider, hit.Binding.Collider)) continue;
            if (t < _all[i].Distance) _all[i] = hit.ToRaycastHit();
            return;
        }
        _all.Add(hit.ToRaycastHit());
    }
}
