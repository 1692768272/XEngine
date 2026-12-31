// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Numerics;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuPhysics.Constraints.Contact;

using BepuUtilities.Memory;

namespace XEngine.Bepu2;

/// <summary>
/// Takes back the speed with which the solver pushed overlapping bodies apart.
/// </summary>
/// <remarks>
/// The solver corrects an overlap by giving the bodies a velocity, and that velocity is still there when they no longer
/// overlap: a box dropped from two metres sinks in, is pushed out and hops 13 cm high. So after the poses have moved,
/// the contacts are solved a few more times as if nothing overlapped. A contact may take back no more than it gave in
/// the whole step, which is why the impulses of all substeps are added up: a body that really moves away got no push
/// and keeps its speed.
/// </remarks>
internal sealed class ContactRelaxation
{
    /// <summary>
    /// Overlap from which it is worth it. Below, the push is too slow to see, and bodies resting side by side skip the
    /// work. Any impact makes bodies overlap that far.
    /// </summary>
    public const float MinimumDepth = 0.0005f;

    private enum Phase { Accumulate, Begin, End }

    private readonly Simulation _simulation;
    private readonly BufferPool _pool;
    private Buffer<Vector<float>> _pushes; // one per contact and bundle, in the order of the solver's batches
    private Buffer<byte> _impulses;
    private int _nextPush, _nextImpulse;

    public ContactRelaxation(Simulation simulation, BufferPool pool)
    {
        _simulation = simulation;
        _pool = pool;
    }

    /// <summary>Adds up what the contacts pushed. Called after every substep.</summary>
    public void Accumulate(int substep)
    {
        if (substep == 0) Allocate();
        VisitAll(Phase.Accumulate);
    }

    /// <summary>Corrects the velocities. Called after the bodies have moved for the last time.</summary>
    public void Apply(int iterations, float substepDuration)
    {
        KeepPushedBodiesAwake();
        VisitAll(Phase.Begin);

        Solver solver = _simulation.Solver;
        ref ConstraintSet active = ref solver.ActiveSet;
        for (int iteration = 0; iteration < iterations; iteration++)
            for (int i = 0; i < active.Batches.Count; i++)
            {
                ref ConstraintBatch batch = ref active.Batches[i];
                for (int j = 0; j < batch.TypeBatches.Count; j++)
                {
                    ref TypeBatch contacts = ref batch.TypeBatches[j];
                    if (NarrowPhase.IsContactConstraintType(contacts.TypeId))
                        solver.TypeProcessors[contacts.TypeId].Solve(ref contacts, _simulation.Bodies, substepDuration, 1f / substepDuration, 0, contacts.BundleCount);
                }
            }

        VisitAll(Phase.End);
    }

    /// <summary>
    /// Once relaxed, a body that is still being pushed out of another looks as if it rested, and would fall asleep
    /// inside it.
    /// </summary>
    private void KeepPushedBodiesAwake()
    {
        ref BodySet active = ref _simulation.Bodies.ActiveSet;
        for (int i = 0; i < active.Count; i++)
        {
            ref BodyVelocity velocity = ref active.DynamicsState[i].Motion.Velocity;
            ref BodyActivity activity = ref active.Activity[i];
            if (velocity.Linear.LengthSquared() <= activity.SleepThreshold && velocity.Angular.LengthSquared() <= activity.AngularSleepThreshold) continue;
            activity.TimestepsUnderThresholdCount = 0;
            activity.SleepCandidate = false;
        }
    }

    private void Allocate()
    {
        int bundles = 0;
        ref ConstraintSet active = ref _simulation.Solver.ActiveSet;
        for (int i = 0; i < active.Batches.Count; i++)
        {
            ref ConstraintBatch batch = ref active.Batches[i];
            for (int j = 0; j < batch.TypeBatches.Count; j++)
                if (NarrowPhase.IsContactConstraintType(batch.TypeBatches[j].TypeId))
                    bundles += batch.TypeBatches[j].BundleCount;
        }

        int pushes = bundles * SolverContactReader.MaximumContactCount;
        int bytes = bundles * Unsafe.SizeOf<Contact4NonconvexAccumulatedImpulses>();
        if (_pushes.Length < pushes) _pool.ResizeToAtLeast(ref _pushes, pushes, 0);
        if (_impulses.Length < bytes) _pool.ResizeToAtLeast(ref _impulses, bytes, 0);
        _pushes.Clear(0, pushes);
    }

    private void VisitAll(Phase phase)
    {
        _nextPush = _nextImpulse = 0;
        ref ConstraintSet active = ref _simulation.Solver.ActiveSet;
        for (int i = 0; i < active.Batches.Count; i++)
        {
            ref ConstraintBatch batch = ref active.Batches[i];
            for (int j = 0; j < batch.TypeBatches.Count; j++)
                Visit(ref batch.TypeBatches[j], phase);
        }
    }

    private void Visit(ref TypeBatch contacts, Phase phase)
    {
        switch (contacts.TypeId)
        {
            case Contact1OneBodyTypeProcessor.BatchTypeId: Convex<Contact1OneBodyPrestepData, Contact1AccumulatedImpulses>(ref contacts, phase); break;
            case Contact2OneBodyTypeProcessor.BatchTypeId: Convex<Contact2OneBodyPrestepData, Contact2AccumulatedImpulses>(ref contacts, phase); break;
            case Contact3OneBodyTypeProcessor.BatchTypeId: Convex<Contact3OneBodyPrestepData, Contact3AccumulatedImpulses>(ref contacts, phase); break;
            case Contact4OneBodyTypeProcessor.BatchTypeId: Convex<Contact4OneBodyPrestepData, Contact4AccumulatedImpulses>(ref contacts, phase); break;
            case Contact1TypeProcessor.BatchTypeId: Convex<Contact1PrestepData, Contact1AccumulatedImpulses>(ref contacts, phase); break;
            case Contact2TypeProcessor.BatchTypeId: Convex<Contact2PrestepData, Contact2AccumulatedImpulses>(ref contacts, phase); break;
            case Contact3TypeProcessor.BatchTypeId: Convex<Contact3PrestepData, Contact3AccumulatedImpulses>(ref contacts, phase); break;
            case Contact4TypeProcessor.BatchTypeId: Convex<Contact4PrestepData, Contact4AccumulatedImpulses>(ref contacts, phase); break;
            case Contact2NonconvexOneBodyTypeProcessor.BatchTypeId: Nonconvex<Contact2NonconvexOneBodyPrestepData, Contact2NonconvexAccumulatedImpulses>(ref contacts, phase); break;
            case Contact3NonconvexOneBodyTypeProcessor.BatchTypeId: Nonconvex<Contact3NonconvexOneBodyPrestepData, Contact3NonconvexAccumulatedImpulses>(ref contacts, phase); break;
            case Contact4NonconvexOneBodyTypeProcessor.BatchTypeId: Nonconvex<Contact4NonconvexOneBodyPrestepData, Contact4NonconvexAccumulatedImpulses>(ref contacts, phase); break;
            case Contact2NonconvexTypeProcessor.BatchTypeId: Nonconvex<Contact2NonconvexPrestepData, Contact2NonconvexAccumulatedImpulses>(ref contacts, phase); break;
            case Contact3NonconvexTypeProcessor.BatchTypeId: Nonconvex<Contact3NonconvexPrestepData, Contact3NonconvexAccumulatedImpulses>(ref contacts, phase); break;
            case Contact4NonconvexTypeProcessor.BatchTypeId: Nonconvex<Contact4NonconvexPrestepData, Contact4NonconvexAccumulatedImpulses>(ref contacts, phase); break;
        }
    }

    private void Convex<TPrestep, TImpulses>(ref TypeBatch contacts, Phase phase)
        where TPrestep : unmanaged, IContactPrestep<TPrestep>
        where TImpulses : unmanaged, IConvexContactAccumulatedImpulses<TImpulses>
    {
        int count = TPrestep.ContactCount;
        for (int bundle = 0; bundle < contacts.BundleCount; bundle++, _nextPush += count)
        {
            ref TImpulses impulses = ref Buffer<TImpulses>.Get(ref contacts.AccumulatedImpulses, bundle);
            if (phase == Phase.Accumulate)
            {
                for (int i = 0; i < count; i++)
                    _pushes[_nextPush + i] += TImpulses.GetPenetrationImpulseForContact(ref impulses, i);
                continue;
            }

            ref TImpulses solved = ref NextSaved<TImpulses>();
            if (phase == Phase.Begin)
            {
                solved = impulses;
                impulses = default;
                for (int i = 0; i < count; i++)
                    TImpulses.GetPenetrationImpulseForContact(ref impulses, i) = _pushes[_nextPush + i];
                MakeRigid<TPrestep>(ref contacts, bundle);
            }
            else
            {
                for (int i = 0; i < count; i++)
                    TakeBack(ref TImpulses.GetPenetrationImpulseForContact(ref solved, i), _pushes[_nextPush + i], TImpulses.GetPenetrationImpulseForContact(ref impulses, i));
                impulses = solved;
            }
        }
    }

    private void Nonconvex<TPrestep, TImpulses>(ref TypeBatch contacts, Phase phase)
        where TPrestep : unmanaged, IContactPrestep<TPrestep>
        where TImpulses : unmanaged, INonconvexContactAccumulatedImpulses<TImpulses>
    {
        int count = TPrestep.ContactCount;
        for (int bundle = 0; bundle < contacts.BundleCount; bundle++, _nextPush += count)
        {
            ref TImpulses impulses = ref Buffer<TImpulses>.Get(ref contacts.AccumulatedImpulses, bundle);
            if (phase == Phase.Accumulate)
            {
                for (int i = 0; i < count; i++)
                    _pushes[_nextPush + i] += TImpulses.GetImpulsesForContact(ref impulses, i).Penetration;
                continue;
            }

            ref TImpulses solved = ref NextSaved<TImpulses>();
            if (phase == Phase.Begin)
            {
                solved = impulses;
                impulses = default;
                for (int i = 0; i < count; i++)
                    TImpulses.GetImpulsesForContact(ref impulses, i).Penetration = _pushes[_nextPush + i];
                MakeRigid<TPrestep>(ref contacts, bundle);
            }
            else
            {
                for (int i = 0; i < count; i++)
                    TakeBack(ref TImpulses.GetImpulsesForContact(ref solved, i).Penetration, _pushes[_nextPush + i], TImpulses.GetImpulsesForContact(ref impulses, i).Penetration);
                impulses = solved;
            }
        }
    }

    private ref TImpulses NextSaved<TImpulses>() where TImpulses : unmanaged
    {
        ref TImpulses saved = ref Unsafe.As<byte, TImpulses>(ref _impulses[_nextImpulse]);
        _nextImpulse += Unsafe.SizeOf<TImpulses>();
        return ref saved;
    }

    /// <summary>
    /// The solver starts the next step from the impulses of the last substep, which must not contain a push any more
    /// that is not needed again.
    /// </summary>
    private static void TakeBack(ref Vector<float> lastSubstep, Vector<float> before, Vector<float> after)
        => lastSubstep = System.Numerics.Vector.Max(Vector<float>.Zero, lastSubstep - (before - after));

    /// <summary>
    /// Changes the material of the contacts in place. The narrow phase writes it again before the solver runs next.
    /// </summary>
    private static void MakeRigid<TPrestep>(ref TypeBatch contacts, int bundle) where TPrestep : unmanaged, IContactPrestep<TPrestep>
    {
        ref MaterialPropertiesWide material = ref TPrestep.GetMaterialProperties(ref Buffer<TPrestep>.Get(ref contacts.PrestepData, bundle));
        material.MaximumRecoveryVelocity = Vector<float>.Zero;
        // So stiff that no softness is left, or a resting contact would give way a little.
        material.SpringSettings.AngularFrequency = new Vector<float>(1e6f);
        material.SpringSettings.TwiceDampingRatio = new Vector<float>(2f);
        // Friction has done its work, and its limits would be wrong for impulses of several substeps.
        material.FrictionCoefficient = Vector<float>.Zero;
    }
}
