// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;

using XEngine.Runtime;
using XEngine.Runtime.Resources;

namespace XEngine.Bepu2;

public sealed partial class PhysicsWorld
{
    /// <summary>Pairs of rigidbodies that game code told to ignore each other.</summary>
    internal PairSet IgnoredPairs { get; } = new();

    // The bodies behind these pairs, to find those that are gone.
    private readonly List<(Rigidbody3D A, Rigidbody3D B)> _ignoredBodies = [];
    private int _nextIgnoredCleanup = 64;

    // Pairs a joint connects, and those among them that still collide. Counted, two bodies can share several joints.
    private readonly PairSet _joinedPairs = new();
    private readonly PairSet _joinedPairsThatCollide = new();

    private readonly Dictionary<PhysicsMaterial, SurfaceEntry> _surfaces = [];
    private readonly List<SurfaceEntry> _surfaceList = [];

    /// <summary>The coefficients of a material, shared by all colliders that use it so they are read once per step.</summary>
    private sealed class SurfaceEntry
    {
        public PhysicsMaterial Material = null!;
        public readonly SurfaceValues Values = new();
        public int Users;
    }

    /// <summary>Resolves the world a rigidbody lives in, or null when it is in no scene.</summary>
    private static PhysicsWorld? WorldOf(Rigidbody3D? body)
    {
        Scene? scene = body is { IsDisposed: false, GameObject: { IsDisposed: false } go } ? go.Scene : null;
        return scene is { IsDisposed: false } ? Of(scene) : null;
    }

    /// <summary>
    /// Makes two rigidbodies pass through each other, triggers included. Holds for the scene the bodies are in and for
    /// as long as both exist, also while they are disabled.
    /// </summary>
    public static void IgnoreCollisionBetween(Rigidbody3D bodyA, Rigidbody3D bodyB)
    {
        PhysicsWorld? world = WorldOf(bodyA) ?? WorldOf(bodyB);
        if (world == null || bodyA.IsNotValid() || bodyB.IsNotValid() || bodyA == bodyB) return;
        if (world.IgnoredPairs.Contains(bodyA.InstanceID, bodyB.InstanceID)) return;
        if (world._ignoredBodies.Count >= world._nextIgnoredCleanup) world.DropIgnoredPairsOfDestroyedBodies();
        world.IgnoredPairs.Add(bodyA.InstanceID, bodyB.InstanceID);
        world._ignoredBodies.Add((bodyA, bodyB));
        WakePair(bodyA, bodyB);
    }

    /// <summary>
    /// A game that has every bullet ignore its shooter would collect pairs for as long as it runs. Called each time their
    /// number has doubled, so a pair costs the same however many there are.
    /// </summary>
    private void DropIgnoredPairsOfDestroyedBodies()
    {
        int kept = 0;
        for (int i = 0; i < _ignoredBodies.Count; i++)
        {
            (Rigidbody3D a, Rigidbody3D b) = _ignoredBodies[i];
            // Not in the set: collides again since, or is listed twice.
            if (IgnoredPairs.Remove(a.InstanceID, b.InstanceID) && !a.IsDisposed && !b.IsDisposed) _ignoredBodies[kept++] = (a, b);
        }
        _ignoredBodies.RemoveRange(kept, _ignoredBodies.Count - kept);
        foreach ((Rigidbody3D a, Rigidbody3D b) in _ignoredBodies) IgnoredPairs.Add(a.InstanceID, b.InstanceID);
        _nextIgnoredCleanup = System.Math.Max(64, 2 * kept);
    }

    /// <summary>Re-enables collision for a pair previously ignored via <see cref="IgnoreCollisionBetween"/>.</summary>
    public static void EnableCollisionBetween(Rigidbody3D bodyA, Rigidbody3D bodyB)
    {
        PhysicsWorld? world = WorldOf(bodyA) ?? WorldOf(bodyB);
        if (world == null || bodyA.IsNotValid() || bodyB.IsNotValid() || bodyA == bodyB) return;
        if (world.IgnoredPairs.Remove(bodyA.InstanceID, bodyB.InstanceID)) WakePair(bodyA, bodyB);
    }

    /// <summary>
    /// Tells the filter that a joint connects two bodies, which keeps their solid colliders from colliding. Every call
    /// needs one <see cref="RemoveJoinedPair"/> with the same arguments.
    /// </summary>
    /// <param name="collide">Whether they collide all the same. One such joint is enough for the pair.</param>
    internal void AddJoinedPair(Rigidbody3D bodyA, Rigidbody3D bodyB, bool collide)
    {
        if (bodyA == bodyB) return;
        _joinedPairs.Add(bodyA.InstanceID, bodyB.InstanceID);
        if (collide) _joinedPairsThatCollide.Add(bodyA.InstanceID, bodyB.InstanceID);
        WakePair(bodyA, bodyB);
    }

    internal void RemoveJoinedPair(Rigidbody3D bodyA, Rigidbody3D bodyB, bool collide)
    {
        if (bodyA == bodyB) return;
        _joinedPairs.Remove(bodyA.InstanceID, bodyB.InstanceID);
        if (collide) _joinedPairsThatCollide.Remove(bodyA.InstanceID, bodyB.InstanceID);
        WakePair(bodyA, bodyB);
    }

    /// <summary>Whether a joint keeps two bodies from colliding. Safe on worker threads during a step.</summary>
    internal bool IsJoined(int bodyIdA, int bodyIdB)
        => _joinedPairs.Contains(bodyIdA, bodyIdB) && !_joinedPairsThatCollide.Contains(bodyIdA, bodyIdB);

    // The filter only sees pairs with an awake body, so a change has to wake them to take effect.
    private static void WakePair(Rigidbody3D bodyA, Rigidbody3D bodyB)
    {
        bodyA.WakeUp();
        bodyB.WakeUp();
    }

    // ---- Materials -------------------------------------------------------------------------------

    /// <summary>
    /// Points a collider at the coefficients it uses: its own material, else the world's default one, else the values
    /// of its rigidbody.
    /// </summary>
    internal void AssignSurface(ColliderBinding binding, PhysicsMaterial? own)
    {
        PhysicsMaterial? material = own is { IsDisposed: false } ? own : DefaultMaterial;
        ReleaseSurface(binding);
        if (material is not { IsDisposed: false })
        {
            binding.Surface = binding.Rigidbody?.Surface ?? SurfaceValues.Bare;
            return;
        }

        if (!_surfaces.TryGetValue(material, out SurfaceEntry? entry))
        {
            entry = new SurfaceEntry { Material = material };
            entry.Values.Read(material);
            _surfaces.Add(material, entry);
            _surfaceList.Add(entry);
        }
        entry.Users++;
        binding.Surface = entry.Values;
        binding.SurfaceUser = entry;
    }

    private static void ReleaseSurface(ColliderBinding binding)
    {
        if (binding.SurfaceUser is SurfaceEntry entry) entry.Users--;
        binding.SurfaceUser = null;
        binding.Surface = SurfaceValues.Bare;
    }

    /// <summary>
    /// Reads all materials in use, so an edited coefficient counts from the next step, and drops those out of use.
    /// </summary>
    private void RefreshSurfaces()
    {
        PhysicsMaterial? defaultMaterial = DefaultMaterial;
        if (!ReferenceEquals(defaultMaterial, _appliedDefaultMaterial))
        {
            _appliedDefaultMaterial = defaultMaterial;
            for (int i = 0; i < _colliders.Count; i++)
                _colliders[i].AssignSurface();
        }

        for (int i = _surfaceList.Count - 1; i >= 0; i--)
        {
            SurfaceEntry entry = _surfaceList[i];
            if (entry.Users > 0)
            {
                if (entry.Material.IsValid()) entry.Values.Read(entry.Material);
                continue;
            }
            _surfaces.Remove(entry.Material);
            _surfaceList.RemoveAt(i);
        }
    }
}
