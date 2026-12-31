// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics.CollisionDetection;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>Two colliders whose contacts somebody listens to, as seen by the narrow phase of one step.</summary>
internal struct TouchRecord
{
    public ulong Key;

    /// <summary>The colliders in the order the simulation tested them, which decides the direction of the normals.</summary>
    public ColliderBinding A, B;

    /// <summary>The simulation's pair, to look the solved impulses up.</summary>
    public CollidablePair Pair;

    /// <summary>Where the body of A was when the contacts were found.</summary>
    public NVector3 PositionA;

    /// <summary>Velocity of B relative to A before the solver ran.</summary>
    public NVector3 RelativeVelocity;

    public float Depth;
    public int FirstContact, ContactCount;

    /// <summary>The bouncing contacts of the whole simulation pair; their impulses are not part of the solver's.</summary>
    public int FirstBounce, BounceCount;
}

internal struct ContactRecord
{
    public NVector3 Point;
    public float Depth;

    /// <summary>Points from B to A.</summary>
    public NVector3 Normal;

    /// <summary>Index of the contact in the solver's constraint, or -1 when the pair has better contacts than this one.</summary>
    public int SolverIndex;

    /// <summary>Impulse on A. Filled in after the step.</summary>
    public NVector3 Impulse;
}

/// <summary>A trigger overlap somebody listens to.</summary>
internal struct OverlapRecord
{
    public ulong Key;
    public ColliderBinding A, B;
    public float Depth;
}

/// <summary>A contact that has to bounce.</summary>
internal struct BounceRecord
{
    public CollidablePair Pair;
    public int ContactIndex;
    public NVector3 OffsetA, OffsetB, Normal, AngularA, AngularB;
    public float InverseEffectiveMass;
    public float TargetVelocity;

    /// <summary>What the bounce added to the impulse of the solver.</summary>
    public float Impulse;

    /// <summary>Whether the contact pushed in any substep.</summary>
    public bool Active;
}

/// <summary>
/// The contacts between one pair of parts, kept until the simulation reports the pair of bodies they belong to. Only
/// needed when a body carries several colliders, because the final contacts do not say which part they came from.
/// </summary>
internal struct PartRecord
{
    public CollidablePair Pair;
    public ColliderBinding A, B;
    public NVector3 OffsetA;
    public ConvexContactManifold Manifold;
    public float Depth;
}

/// <summary>Everything one worker thread records during a step.</summary>
internal sealed class WorkerContacts
{
    public RecordList<TouchRecord> Touches;
    public RecordList<ContactRecord> Contacts;
    public RecordList<OverlapRecord> Overlaps;
    public RecordList<BounceRecord> Bounces;
    public RecordList<SurfaceRecord> Surfaces;

    /// <summary>The parts of the pair the worker is busy with. Few, and gone before it takes the next pair.</summary>
    public PartRecord[] Parts = [];
    public int PartCount;

    /// <summary>Pairs of bodies that touch, and how many this worker may still count up to without asking.</summary>
    private int _pairCount, _pairLimit;

    /// <summary>Whether anything overlaps so far that <see cref="ContactRelaxation"/> has something to take back.</summary>
    public bool HasDeepContact;

    private WorkerContacts() { }

    /// <summary>Creates the records of all workers of a world.</summary>
    public static WorkerContacts[] CreateAll(int count)
    {
        var touches = new RecordPool<TouchRecord>();
        var contacts = new RecordPool<ContactRecord>();
        var overlaps = new RecordPool<OverlapRecord>();
        var bounces = new RecordPool<BounceRecord>();
        var surfaces = new RecordPool<SurfaceRecord>();
        var workers = new WorkerContacts[count];
        for (int i = 0; i < count; i++)
            workers[i] = new WorkerContacts { Touches = new(touches), Contacts = new(contacts), Overlaps = new(overlaps), Bounces = new(bounces), Surfaces = new(surfaces) };
        return workers;
    }

    /// <summary>
    /// Empties the records of all workers and makes room for as many as in the last step, for the workers that take
    /// part in the next one.
    /// </summary>
    public static void Prepare(WorkerContacts[] workers, int workerCount)
    {
        int touches = 0, contacts = 0, overlaps = 0, bounces = 0, surfaces = 0;
        foreach (WorkerContacts worker in workers)
        {
            touches += worker.Touches.Count;
            contacts += worker.Contacts.Count;
            overlaps += worker.Overlaps.Count;
            bounces += worker.Bounces.Count;
            surfaces += worker.Surfaces.Count;
            worker.Reset();
        }

        workers[0].Touches.Pool.Reserve(touches, workerCount);
        workers[0].Contacts.Pool.Reserve(contacts, workerCount);
        workers[0].Overlaps.Pool.Reserve(overlaps, workerCount);
        workers[0].Bounces.Pool.Reserve(bounces, workerCount);
        workers[0].Surfaces.Pool.Reserve(surfaces, workerCount);
        for (int i = 0; i < workerCount; i++)
        {
            workers[i].Touches.ReserveTable();
            workers[i].Contacts.ReserveTable();
            workers[i].Overlaps.ReserveTable();
            workers[i].Bounces.ReserveTable();
            workers[i].Surfaces.ReserveTable();
        }
    }

    public void Reset()
    {
        Touches.Clear();
        Contacts.Clear();
        Overlaps.Clear();
        Bounces.Clear();
        Surfaces.Clear();
        Array.Clear(Parts, 0, PartCount);
        PartCount = 0;
        _pairCount = _pairLimit = 0;
        HasDeepContact = false;
    }

    /// <summary>False when all workers together have reached <see cref="ContactTuning.MaximumContactPairs"/>.</summary>
    public bool TryCountPair(PhysicsWorld world)
    {
        if (_pairCount == _pairLimit)
        {
            if (!world.TryGrantPairs(PhysicsWorld.PairBlock)) return false;
            _pairLimit += PhysicsWorld.PairBlock;
        }
        _pairCount++;
        return true;
    }

    public ref PartRecord AddPart()
    {
        if (PartCount == Parts.Length) Array.Resize(ref Parts, Math.Max(16, PartCount * 2));
        return ref Parts[PartCount++];
    }

    public void AddOverlap(ColliderBinding a, ColliderBinding b, float depth)
    {
        ref OverlapRecord record = ref Overlaps.Add();
        record.Key = PairSet.Key(a.Id, b.Id);
        record.A = a;
        record.B = b;
        record.Depth = depth;
    }

    public void RemovePart(int index)
    {
        int last = --PartCount;
        if (index != last) Parts[index] = Parts[last];
        Parts[last] = default;
    }
}
