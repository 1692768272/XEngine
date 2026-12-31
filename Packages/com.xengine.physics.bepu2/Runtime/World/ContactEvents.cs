// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;

using XEngine.Runtime;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Turns what the narrow phase recorded into <c>OnTrigger*</c>, <c>OnCollision*</c>,
/// <see cref="Rigidbody3D.BeginCollide"/> and <see cref="Rigidbody3D.EndCollide"/>. Runs on the main thread after the step.
/// </summary>
/// <remarks>
/// A pair is two colliders, never two triangles or parts. Pairs are kept sorted by the instance ids of their colliders,
/// so the previous and the current step can be compared in one pass and events always come in the same order.
/// </remarks>
internal sealed class ContactEvents
{
    private struct Slot : IComparable<Slot>
    {
        public ulong Key;
        public int Worker, Index;
        public readonly int CompareTo(Slot other) => Key.CompareTo(other.Key);
    }

    /// <summary>The part overlaps and touches have in common. A is the collider with the lower instance id.</summary>
    private struct Pair
    {
        public ulong Key;
        public ColliderBinding A, B;
        public Rigidbody3D? BodyA, BodyB;
        public int RegistrationA, RegistrationB;

        /// <summary>Whether the narrow phase looked at the pair in this step, so that its silence means separation.</summary>
        public bool Tested;
        public bool IsNew;

        /// <summary>A callback removed one side before the pair was announced, so its end is not announced either.</summary>
        public bool Unannounced;

        /// <summary>Whether listeners heard about the end already.</summary>
        public bool EndIsSent;

        public Pair(ColliderBinding x, ColliderBinding y, ulong key)
        {
            Key = key;
            (A, B) = x.Id < y.Id ? (x, y) : (y, x);
            BodyA = A.Rigidbody;
            BodyB = B.Rigidbody;
            RegistrationA = A.Registration;
            RegistrationB = B.Registration;
        }

        /// <summary>Whether both colliders are still the ones that met.</summary>
        public readonly bool IsValid
            => A.Registered && B.Registered && A.Registration == RegistrationA && B.Registration == RegistrationB;
    }

    private struct Touch
    {
        public Pair Pair;
        public NVector3 RelativeVelocity; // of B relative to A
        public NVector3 Impulse;          // on A
        public int FirstContact, ContactCount;
    }

    private readonly PhysicsWorld _world;
    private readonly Collision _collision = new();

    private Slot[] _slots = new Slot[32];
    private Pair[] _overlaps = new Pair[16], _nextOverlaps = new Pair[16], _endedOverlaps = new Pair[16];
    private Touch[] _touches = new Touch[16], _nextTouches = new Touch[16], _endedTouches = new Touch[16];
    private ContactRecord[] _contacts = new ContactRecord[32], _nextContacts = new ContactRecord[32];
    private int _overlapCount, _endedOverlapCount, _touchCount, _endedTouchCount, _contactCount;

    public ContactEvents(PhysicsWorld world) => _world = world;

    /// <summary>Whether any pair still has to be told that it stays or ends.</summary>
    public bool HasPairs => _overlapCount > 0 || _touchCount > 0;

    /// <summary>Trigger overlaps somebody listens to.</summary>
    public int OverlapCount => _overlapCount;

    public void Clear()
    {
        Array.Clear(_overlaps, 0, _overlapCount);
        Array.Clear(_touches, 0, _touchCount);
        ClearEnded();
        _overlapCount = _touchCount = _contactCount = 0;
        _collision.Reset(null!, null!, default, default);
    }

    /// <summary>
    /// Called right before pairs are tested. Pairs of sleeping bodies are not, so they stay as they are.
    /// </summary>
    public void MarkTestedPairs(Simulation simulation)
    {
        for (int i = 0; i < _overlapCount; i++) MarkTested(simulation, ref _overlaps[i]);
        for (int i = 0; i < _touchCount; i++) MarkTested(simulation, ref _touches[i].Pair);
    }

    private void MarkTested(Simulation simulation, ref Pair pair)
    {
        // Over. A body that moved to another scene even has a handle that means nothing here.
        if (!pair.IsValid)
        {
            pair.Tested = true;
            return;
        }

        int bodyA = pair.BodyA?.HandleValue ?? -1, bodyB = pair.BodyB?.HandleValue ?? -1;
        if (IsAwake(simulation, bodyA)) GrowBounds(simulation, bodyA);
        else if (IsAwake(simulation, bodyB)) GrowBounds(simulation, bodyB);
        else if (bodyA >= 0 || bodyB >= 0)
        {
            pair.Tested = false;
            return;
        }
        // Also for two pieces of static geometry: nothing will ever test them, so such a pair is over.
        pair.Tested = true;
    }

    /// <summary>
    /// Wakes what overlaps a trigger of a body or is a trigger that the body overlaps. Has to be called when the body
    /// becomes static geometry: a sleeping partner would never be tested with that, wherever it goes.
    /// </summary>
    public void WakeOverlapping(Rigidbody3D body)
    {
        for (int i = 0; i < _overlapCount; i++)
        {
            ref Pair pair = ref _overlaps[i];
            Rigidbody3D? partner = ReferenceEquals(pair.BodyA, body) ? pair.BodyB : ReferenceEquals(pair.BodyB, body) ? pair.BodyA : null;
            if (partner is not null && partner.World == _world) _world.Wake(partner);
        }
    }

    /// <summary>
    /// The simulation does not look for contacts behind a body, seen from its motion. One that lifts off by a hair
    /// would lose its pair at once and get it back in the next step.
    /// </summary>
    private unsafe void GrowBounds(Simulation simulation, int body)
    {
        ref CollidableEntry entry = ref _world.BodyEntry(new BodyHandle(body));
        if (entry.GrownInStep == _world.StepIndex) return;
        entry.GrownInStep = _world.StepIndex;

        ref Collidable collidable = ref simulation.Bodies.ActiveSet.Collidables[simulation.Bodies.HandleToLocation[body].Index];
        if (!collidable.Shape.Exists) return;
        simulation.BroadPhase.GetActiveBoundsPointers(collidable.BroadPhaseIndex, out NVector3* min, out NVector3* max);
        *min -= new NVector3(ContactTuning.SeparationTolerance);
        *max += new NVector3(ContactTuning.SeparationTolerance);
    }

    private static bool IsAwake(Simulation simulation, int body) => body >= 0 && simulation.Bodies.HandleToLocation[body].SetIndex == 0;

    // ---- After the step --------------------------------------------------------------------------

    /// <summary>
    /// Compares the records of the step with the pairs of the previous one. Everything callbacks report is read here,
    /// because the first callback may already change the world.
    /// </summary>
    public void Collect(Simulation simulation, WorkerContacts[] workers, int workerCount)
    {
        CollectOverlaps(workers, workerCount);
        CollectTouches(simulation, workers, workerCount);
    }

    private void CollectOverlaps(WorkerContacts[] workers, int workerCount)
    {
        int count = 0;
        for (int i = 0; i < workerCount; i++)
        {
            WorkerContacts worker = workers[i];
            for (int j = 0; j < worker.Overlaps.Count; j++)
                AddSlot(ref count, worker.Overlaps[j].Key, i, j);
        }
        _slots.AsSpan(0, count).Sort();

        int next = 0, current = 0, previous = 0;
        while (current < count || previous < _overlapCount)
        {
            ulong currentKey = current < count ? _slots[current].Key : ulong.MaxValue;
            ulong previousKey = previous < _overlapCount ? _overlaps[previous].Key : ulong.MaxValue;

            float depth = float.MinValue;
            OverlapRecord record = default;
            if (currentKey <= previousKey)
                // Several parts of a compound report the same two colliders.
                for (; current < count && _slots[current].Key == currentKey; current++)
                {
                    record = workers[_slots[current].Worker].Overlaps[_slots[current].Index];
                    depth = MathF.Max(depth, record.Depth);
                }

            bool wasTracked = previousKey <= currentKey;
            bool stays = false;
            if (wasTracked)
            {
                ref Pair pair = ref _overlaps[previous++];
                stays = pair.IsValid && (currentKey == previousKey ? depth >= -ContactTuning.SeparationTolerance : !pair.Tested);
                if (stays)
                {
                    pair.IsNew = false;
                    Append(ref _nextOverlaps, ref next, pair);
                }
                else if (!pair.Unannounced)
                {
                    Append(ref _endedOverlaps, ref _endedOverlapCount, pair);
                }
            }

            if (!stays && depth >= 0f && record.A!.Registered && record.B!.Registered)
                Append(ref _nextOverlaps, ref next, new Pair(record.A, record.B, currentKey) { IsNew = true });
        }

        Array.Clear(_overlaps, 0, _overlapCount);
        (_overlaps, _nextOverlaps) = (_nextOverlaps, _overlaps);
        _overlapCount = next;
    }

    private void CollectTouches(Simulation simulation, WorkerContacts[] workers, int workerCount)
    {
        int count = 0;
        for (int i = 0; i < workerCount; i++)
        {
            WorkerContacts worker = workers[i];
            for (int j = 0; j < worker.Touches.Count; j++)
                AddSlot(ref count, worker.Touches[j].Key, i, j);
        }
        _slots.AsSpan(0, count).Sort();

        int next = 0, nextContact = 0, current = 0, previous = 0;
        while (current < count || previous < _touchCount)
        {
            ulong currentKey = current < count ? _slots[current].Key : ulong.MaxValue;
            ulong previousKey = previous < _touchCount ? _touches[previous].Pair.Key : ulong.MaxValue;

            bool recorded = currentKey <= previousKey;
            bool pushes = false;
            float depth = float.MinValue;
            WorkerContacts? worker = null;
            ref TouchRecord record = ref System.Runtime.CompilerServices.Unsafe.NullRef<TouchRecord>();
            if (recorded)
            {
                worker = workers[_slots[current].Worker];
                record = ref worker.Touches[_slots[current].Index];
                depth = record.Depth;
                pushes = ReadImpulses(simulation, worker, ref record);
                current++;
            }

            bool stays = false;
            if (previousKey <= currentKey)
            {
                ref Touch touch = ref _touches[previous++];
                stays = touch.Pair.IsValid && (recorded ? pushes || depth >= -ContactTuning.SeparationTolerance : !touch.Pair.Tested);
                if (stays && !recorded)
                {
                    touch.Pair.IsNew = false;
                    touch.RelativeVelocity = NVector3.Zero;
                    CopyContacts(ref touch, ref nextContact);
                    Append(ref _nextTouches, ref next, touch);
                }
                else if (!stays && !touch.Pair.Unannounced)
                {
                    Append(ref _endedTouches, ref _endedTouchCount, touch);
                }
            }

            if (recorded && (stays || pushes || depth >= 0f) && record.A.Registered && record.B.Registered)
            {
                var touch = new Touch { Pair = new Pair(record.A, record.B, currentKey) { IsNew = !stays } };
                TakeContacts(worker!, ref record, ref touch, ref nextContact);
                Append(ref _nextTouches, ref next, touch);
            }
        }

        Array.Clear(_touches, 0, _touchCount);
        (_touches, _nextTouches) = (_nextTouches, _touches);
        (_contacts, _nextContacts) = (_nextContacts, _contacts);
        _touchCount = next;
        _contactCount = nextContact;
    }

    /// <summary>
    /// Looks up what the solver did with the contacts of a record. Returns whether they pushed: a fast body can bounce
    /// off without ever overlapping, and that is a collision too.
    /// </summary>
    private static bool ReadImpulses(Simulation simulation, WorkerContacts worker, ref TouchRecord record)
    {
        int pairIndex = simulation.NarrowPhase.PairCache.IndexOf(record.Pair);
        if (pairIndex < 0) return false;

        SolverContactReader reader = default;
        ConstraintHandle constraint = simulation.NarrowPhase.PairCache.GetCache(pairIndex).ConstraintHandle;
        if (!simulation.NarrowPhase.TryExtractSolverContactPrestepAndImpulses(constraint, ref reader)) return false;

        bool pushes = false;
        for (int i = 0; i < record.ContactCount; i++)
        {
            ref ContactRecord contact = ref worker.Contacts[record.FirstContact + i];
            if ((uint)contact.SolverIndex >= (uint)reader.Count) continue;

            contact.Impulse = reader.Impulse(contact.SolverIndex);
            pushes |= reader.Push(contact.SolverIndex) > ContactTuning.MinimumTouchImpulse;
            for (int j = 0; j < record.BounceCount; j++)
            {
                ref BounceRecord bounce = ref worker.Bounces[record.FirstBounce + j];
                if (bounce.Active && bounce.ContactIndex == contact.SolverIndex)
                    contact.Impulse += bounce.Normal * bounce.Impulse;
            }
        }
        return pushes;
    }

    private void TakeContacts(WorkerContacts worker, ref TouchRecord record, ref Touch touch, ref int nextContact)
    {
        // The simulation orders a pair by handles, callbacks see it ordered by collider.
        float sign = touch.Pair.A == record.A ? 1f : -1f;
        touch.RelativeVelocity = record.RelativeVelocity * sign;
        touch.FirstContact = nextContact;
        for (int i = 0; i < record.ContactCount; i++)
        {
            ContactRecord contact = worker.Contacts[record.FirstContact + i];
            touch.Impulse += contact.Impulse * sign;
            if (contact.Depth < -ContactTuning.SeparationTolerance && contact.Impulse == NVector3.Zero) continue; // only predicted
            if (contact.Depth < -ContactTuning.SeparationTolerance) MoveToEndOfStep(record, ref contact);

            contact.Normal *= sign;
            contact.Impulse *= sign;
            Append(ref _nextContacts, ref nextContact, contact);
        }
        touch.ContactCount = nextContact - touch.FirstContact;
    }

    /// <summary>
    /// A contact that stopped a fast body was found when the body was still far away, and lies somewhere on that way. How
    /// far in front of the surface depends on the shapes and on the mode. Takes it to where the two touch now.
    /// </summary>
    private void MoveToEndOfStep(in TouchRecord record, ref ContactRecord contact)
    {
        contact.Point += _world.Simulation.Bodies[record.Pair.A.BodyHandle].Pose.Position - record.PositionA;
        contact.Point = _world.ClosestPointOn(record.A, contact.Point);
        contact.Depth = NVector3.Dot(contact.Normal, _world.ClosestPointOn(record.B, contact.Point) - contact.Point);
    }

    private void CopyContacts(ref Touch touch, ref int nextContact)
    {
        int first = nextContact;
        for (int i = 0; i < touch.ContactCount; i++)
            Append(ref _nextContacts, ref nextContact, _contacts[touch.FirstContact + i]);
        touch.FirstContact = first;
    }

    private void AddSlot(ref int count, ulong key, int worker, int index)
    {
        if (count == _slots.Length) Array.Resize(ref _slots, count * 2);
        _slots[count++] = new Slot { Key = key, Worker = worker, Index = index };
    }

    private static void Append<T>(ref T[] items, ref int count, in T item)
    {
        if (count == items.Length) Array.Resize(ref items, count * 2);
        items[count++] = item;
    }

    // ---- Callbacks -------------------------------------------------------------------------------

    /// <summary>
    /// Raises the callbacks: triggers that ended, began and stay, then each touching pair, then separations. A pair that
    /// ended and began anew, because a collider was switched off and on, hears of the end first. Any callback may destroy
    /// objects or the whole scene, so nothing is assumed to still be there.
    /// </summary>
    public void Dispatch()
    {
        for (int i = 0; i < _endedOverlapCount && _world.IsAlive; i++)
            SendTrigger(PhysicsEventPhase.Exit, _endedOverlaps[i]);

        for (int i = 0; i < _overlapCount && _world.IsAlive; i++)
        {
            if (!_overlaps[i].IsNew) continue;
            if (_overlaps[i].IsValid) SendTrigger(PhysicsEventPhase.Enter, _overlaps[i]);
            else _overlaps[i].Unannounced = true;
        }

        // Stay is raised on the entering step too, so this deliberately includes pairs that just began.
        for (int i = 0; i < _overlapCount && _world.IsAlive; i++)
            if (_overlaps[i].IsValid)
                SendTrigger(PhysicsEventPhase.Stay, _overlaps[i]);

        int ended = 0; // both lists are sorted by key
        for (int i = 0; i < _touchCount && _world.IsAlive; i++)
        {
            if (_touches[i].Pair.IsNew)
            {
                ulong key = _touches[i].Pair.Key;
                while (ended < _endedTouchCount && _endedTouches[ended].Pair.Key < key) ended++;
                if (ended < _endedTouchCount && _endedTouches[ended].Pair.Key == key) SendEnd(ref _endedTouches[ended]);
                if (!_world.IsAlive) break;
            }
            if (!_touches[i].Pair.IsValid)
            {
                _touches[i].Pair.Unannounced |= _touches[i].Pair.IsNew;
                continue;
            }
            if (_touches[i].Pair.IsNew)
            {
                SendCollision(PhysicsEventPhase.Enter, _touches[i]);
                RaiseBeginCollide(_touches[i]);
            }
            if (_world.IsAlive && _touches[i].Pair.IsValid) SendCollision(PhysicsEventPhase.Stay, _touches[i]);
        }

        for (int i = 0; i < _endedTouchCount && _world.IsAlive; i++)
            if (!_endedTouches[i].Pair.EndIsSent)
                SendEnd(ref _endedTouches[i]);

        ClearEnded();
        _collision.Reset(null!, null!, default, default);
    }

    private void SendEnd(ref Touch touch)
    {
        touch.Pair.EndIsSent = true;
        SendCollision(PhysicsEventPhase.Exit, touch);
        RaiseEndCollide(touch.Pair);
    }

    private void ClearEnded()
    {
        Array.Clear(_endedOverlaps, 0, _endedOverlapCount);
        Array.Clear(_endedTouches, 0, _endedTouchCount);
        _endedOverlapCount = _endedTouchCount = 0;
    }

    private static void SendTrigger(PhysicsEventPhase phase, in Pair pair)
    {
        PhysicsCallbacks wanted = phase switch
        {
            PhysicsEventPhase.Enter => PhysicsCallbacks.TriggerEnter,
            PhysicsEventPhase.Stay => PhysicsCallbacks.TriggerStay,
            _ => PhysicsCallbacks.TriggerExit,
        };

        // Both sides hear about it: a script can sit on the trigger or on what passes through it.
        if ((pair.A.Listeners & wanted) != 0) Deliver(pair.A.Collider, pair.BodyA, wanted, phase, pair.B.Collider, null);
        if ((pair.B.Listeners & wanted) != 0) Deliver(pair.B.Collider, pair.BodyB, wanted, phase, pair.A.Collider, null);
    }

    private void SendCollision(PhysicsEventPhase phase, in Touch touch)
    {
        PhysicsCallbacks wanted = phase switch
        {
            PhysicsEventPhase.Enter => PhysicsCallbacks.CollisionEnter,
            PhysicsEventPhase.Stay => PhysicsCallbacks.CollisionStay,
            _ => PhysicsCallbacks.CollisionExit,
        };

        ref readonly Pair pair = ref touch.Pair;
        if ((pair.A.Listeners & wanted) != 0)
        {
            FillCollision(phase, touch, pair.A.Collider, pair.B.Collider, pair.BodyB, 1f);
            Deliver(pair.A.Collider, pair.BodyA, wanted, phase, null, _collision);
        }
        if (_world.IsAlive && (pair.B.Listeners & wanted) != 0)
        {
            FillCollision(phase, touch, pair.B.Collider, pair.A.Collider, pair.BodyA, -1f);
            Deliver(pair.B.Collider, pair.BodyB, wanted, phase, null, _collision);
        }
    }

    /// <summary>Describes a touch from the receiver's side. <paramref name="sign"/> is 1 when the receiver is A.</summary>
    private void FillCollision(PhysicsEventPhase phase, in Touch touch, Collider receiver, Collider other, Rigidbody3D? otherBody, float sign)
    {
        if (phase == PhysicsEventPhase.Exit)
        {
            _collision.Reset(other, otherBody, default, default);
            return;
        }

        _collision.Reset(other, otherBody, (touch.RelativeVelocity * sign).ToEngine(), (touch.Impulse * sign).ToEngine());
        for (int i = 0; i < touch.ContactCount; i++)
        {
            ref ContactRecord contact = ref _contacts[touch.FirstContact + i];
            _collision.AddContact(new ContactPoint(contact.Point.ToEngine(), (contact.Normal * sign).ToEngine(), -contact.Depth, receiver, other));
        }
    }

    private static void Deliver(Collider receiver, Rigidbody3D? body, PhysicsCallbacks wanted, PhysicsEventPhase phase, Collider? other, Collision? collision)
    {
        GameObject? target = receiver.IsDisposed ? null : receiver.GameObject;
        if (target is { IsDisposed: false }) Invoke(target, wanted, phase, other, collision);

        // A collider on a child belongs to its rigidbody, whose scripts usually sit on the rigidbody's object.
        GameObject? owner = body is { IsDisposed: false } ? body.GameObject : null;
        if (owner is { IsDisposed: false } && !ReferenceEquals(owner, target)) Invoke(owner, wanted, phase, other, collision);
    }

    private static void Invoke(GameObject target, PhysicsCallbacks wanted, PhysicsEventPhase phase, Collider? other, Collision? collision)
    {
        // Snapshot the count: a callback may add a component, and the loop must not see it this step.
        List<MonoBehaviour> components = target._components;
        int count = components.Count;
        for (int i = 0; i < count && i < components.Count; i++)
        {
            if (components[i] is not PhysicsBehaviour listener || listener.IsDisposed || !listener.EnabledInHierarchy) continue;
            if ((listener.Callbacks & wanted) == 0) continue;

            if (collision != null) listener.RaiseCollision(phase, collision);
            else listener.RaiseTrigger(phase, other!);
        }
    }

    private void RaiseBeginCollide(in Touch touch)
    {
        ref readonly Pair pair = ref touch.Pair;
        if (pair.BodyA is null || pair.BodyB is null) return;

        var info = new Rigidbody3D.ContactInfo { ImpulseMagnitude = touch.Impulse.Length() };
        if (touch.ContactCount > 0)
        {
            ref ContactRecord contact = ref _contacts[touch.FirstContact];
            info.Point = contact.Point.ToEngine();
            info.Normal = contact.Normal.ToEngine();
        }
        pair.BodyA.RaiseBeginCollide(pair.BodyB, info);
        info.Normal = -info.Normal;
        pair.BodyB.RaiseBeginCollide(pair.BodyA, info);
    }

    private static void RaiseEndCollide(in Pair pair)
    {
        if (pair.BodyA is null || pair.BodyB is null) return;
        pair.BodyA.RaiseEndCollide(pair.BodyB);
        pair.BodyB.RaiseEndCollide(pair.BodyA);
    }
}
