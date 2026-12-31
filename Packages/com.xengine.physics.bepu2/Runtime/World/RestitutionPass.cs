// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;

using BepuUtilities;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Makes contacts bounce. The simulation has no coefficient of restitution, so contacts are solved without one and
/// afterwards pushed until they separate at the wanted fraction of the speed at which they met. This gives the
/// authored bounce at any mass, speed and time step.
/// </summary>
internal sealed class RestitutionPass
{
    private struct Slot : IComparable<Slot>
    {
        public ulong Pair;
        public int Worker, Index;

        // A pair is recorded by one worker in contact order, so the index settles ties the same way every time.
        public readonly int CompareTo(Slot other) => Pair != other.Pair ? Pair.CompareTo(other.Pair) : Index.CompareTo(other.Index);
    }

    private Slot[] _slots = [];

    /// <summary>
    /// Finds out which contacts push, after each substep. Contacts are also predicted for bodies that then pass each
    /// other, and those must not bounce.
    /// </summary>
    public static void MarkPushing(Simulation simulation, WorkerContacts[] workers, int workerCount)
    {
        for (int i = 0; i < workerCount; i++)
        {
            WorkerContacts worker = workers[i];
            for (int j = 0; j < worker.Bounces.Count; j++)
                if (!worker.Bounces[j].Active)
                    worker.Bounces[j].Active = IsPushing(simulation, worker.Bounces[j]);
        }
    }

    /// <summary>Adds the bounce to the velocities the solver left.</summary>
    public void Apply(Simulation simulation, WorkerContacts[] workers, int workerCount, bool deterministic)
    {
        int count = 0;
        for (int i = 0; i < workerCount; i++)
        {
            WorkerContacts worker = workers[i];
            for (int j = 0; j < worker.Bounces.Count; j++)
            {
                ref BounceRecord bounce = ref worker.Bounces[j];
                if (!bounce.Active) continue;
                Prepare(simulation, ref bounce);
                if (count == _slots.Length) Array.Resize(ref _slots, Math.Max(16, count * 2));
                _slots[count++] = new Slot { Pair = ((ulong)bounce.Pair.A.Packed << 32) | bounce.Pair.B.Packed, Worker = i, Index = j };
            }
        }
        if (count == 0) return;

        // Sequential impulses depend on their order, and which worker finds a pair is up to the scheduler.
        if (deterministic) _slots.AsSpan(0, count).Sort();

        for (int iteration = 0; iteration < ContactTuning.RestitutionIterations; iteration++)
            for (int i = 0; i < count; i++)
                Solve(simulation, ref workers[_slots[i].Worker].Bounces[_slots[i].Index]);
    }

    private static bool IsPushing(Simulation simulation, in BounceRecord bounce)
    {
        int pairIndex = simulation.NarrowPhase.PairCache.IndexOf(bounce.Pair);
        if (pairIndex < 0) return false;

        SolverContactReader reader = default;
        ConstraintHandle constraint = simulation.NarrowPhase.PairCache.GetCache(pairIndex).ConstraintHandle;
        return simulation.NarrowPhase.TryExtractSolverContactPrestepAndImpulses(constraint, ref reader)
               && bounce.ContactIndex < reader.Count && reader.Push(bounce.ContactIndex) > 0f;
    }

    private static void Prepare(Simulation simulation, ref BounceRecord bounce)
    {
        bounce.Impulse = 0f;
        bounce.InverseEffectiveMass = PrepareBody(simulation.Bodies[bounce.Pair.A.BodyHandle], NVector3.Cross(bounce.OffsetA, bounce.Normal), out bounce.AngularA);
        if (bounce.Pair.B.Mobility != CollidableMobility.Static)
            bounce.InverseEffectiveMass += PrepareBody(simulation.Bodies[bounce.Pair.B.BodyHandle], NVector3.Cross(bounce.OffsetB, bounce.Normal), out bounce.AngularB);
    }

    private static float PrepareBody(BodyReference body, NVector3 angularJacobian, out NVector3 angularChange)
    {
        body.ComputeInverseInertia(out Symmetric3x3 inverseInertia);
        Symmetric3x3.TransformWithoutOverlap(angularJacobian, inverseInertia, out angularChange);
        return body.LocalInertia.InverseMass + NVector3.Dot(angularJacobian, angularChange);
    }

    private static void Solve(Simulation simulation, ref BounceRecord bounce)
    {
        BodyReference a = simulation.Bodies[bounce.Pair.A.BodyHandle];
        ref BodyVelocity velocityA = ref a.Velocity;
        float separation = NVector3.Dot(velocityA.Linear + NVector3.Cross(velocityA.Angular, bounce.OffsetA), bounce.Normal);

        if (bounce.Pair.B.Mobility == CollidableMobility.Static)
        {
            float change = Accumulate(ref bounce, separation);
            velocityA.Linear += bounce.Normal * (change * a.LocalInertia.InverseMass);
            velocityA.Angular += bounce.AngularA * change;
        }
        else
        {
            BodyReference b = simulation.Bodies[bounce.Pair.B.BodyHandle];
            ref BodyVelocity velocityB = ref b.Velocity;
            separation -= NVector3.Dot(velocityB.Linear + NVector3.Cross(velocityB.Angular, bounce.OffsetB), bounce.Normal);
            float change = Accumulate(ref bounce, separation);
            velocityA.Linear += bounce.Normal * (change * a.LocalInertia.InverseMass);
            velocityA.Angular += bounce.AngularA * change;
            velocityB.Linear -= bounce.Normal * (change * b.LocalInertia.InverseMass);
            velocityB.Angular -= bounce.AngularB * change;
        }
    }

    private static float Accumulate(ref BounceRecord bounce, float separation)
    {
        float impulse = MathF.Max(0f, bounce.Impulse + (bounce.TargetVelocity - separation) / bounce.InverseEffectiveMass);
        float change = impulse - bounce.Impulse;
        bounce.Impulse = impulse;
        return change;
    }
}
