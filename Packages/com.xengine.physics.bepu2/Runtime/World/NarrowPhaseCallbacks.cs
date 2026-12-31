// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;

using XEngine.Runtime;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Decides which pairs collide, gives contacts their material and records what the event dispatcher needs. Runs on
/// worker threads: it reads the world's entries and pair sets and writes only to the records of its own worker.
/// </summary>
internal struct NarrowPhaseCallbacks : INarrowPhaseCallbacks
{
    private readonly PhysicsWorld _world;
    private Simulation _simulation;

    public NarrowPhaseCallbacks(PhysicsWorld world)
    {
        _world = world;
        _simulation = null!;
    }

    public void Initialize(Simulation simulation) => _simulation = simulation;

    public readonly void Dispose() { }

    /// <summary>First question for every pair whose bounds overlap.</summary>
    public readonly bool AllowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, ref float speculativeMargin)
    {
        ref CollidableEntry entryA = ref _world.EntryOf(a);
        ref CollidableEntry entryB = ref _world.EntryOf(b);
        if (!entryA.Exists || !entryB.Exists) return false;

        // Ignored pairs do not even trigger; jointed ones still do, a trigger has no contacts for the joint to fight.
        if (_world.IgnoredPairs.Contains(entryA.BodyId, entryB.BodyId)) return false;

        bool solid = entryA.HasSolids && entryB.HasSolids
                     && (a.Mobility == CollidableMobility.Dynamic || b.Mobility == CollidableMobility.Dynamic)
                     && !_world.IsJoined(entryA.BodyId, entryB.BodyId);
        bool trigger = entryA.HasTriggers || entryB.HasTriggers;
        if (!solid && !trigger) return false;

        if (entryA.Single != null && entryB.Single != null)
        {
            if (!CollidersMayMeet(entryA.Single, entryB.Single)) return false;
            if (trigger)
            {
                speculativeMargin = ContactTuning.TriggerMargin;
                return true;
            }
        }

        // Two surfaces of triangles have to meet before they touch: once one is through the other, nothing holds them.
        // Which of the predicted contacts really happen is asked later, triangle by triangle.
        bool predictsMotion = (entryA.HasTriangles && entryB.HasTriangles)
                              || ((entryA.Speculative || entryB.Speculative) && IsFast(a, b, entryA, entryB));
        if (!predictsMotion)
            speculativeMargin = System.MathF.Min(speculativeMargin, entryA.ContactMargin + entryB.ContactMargin);
        speculativeMargin = System.MathF.Max(speculativeMargin, ContactTuning.SeparationTolerance);
        if (solid && entryA.HasTriangles != entryB.HasTriangles)
        {
            if (entryB.HasTriangles) RecordSurface(workerIndex, a, b);
            else RecordSurface(workerIndex, b, a);
        }
        return true;
    }

    /// <summary>Remembers a pair for <see cref="SurfaceGuard"/>. A surface that can be pushed is not held against.</summary>
    private readonly void RecordSurface(int workerIndex, CollidableReference body, CollidableReference surface)
    {
        if (body.Mobility != CollidableMobility.Dynamic || surface.Mobility == CollidableMobility.Dynamic) return;
        ref SurfaceRecord record = ref _world.Workers[workerIndex].Surfaces.Add();
        record.Body = body;
        record.Surface = surface;
        record.BodyPose = _simulation.Bodies[body.BodyHandle].Pose;
        record.SurfacePose = surface.Mobility == CollidableMobility.Static
            ? _simulation.Statics.GetDirectReference(surface.StaticHandle).Pose
            : _simulation.Bodies[surface.BodyHandle].Pose;
    }

    /// <summary>Second question, for each pair of parts of compounds and meshes.</summary>
    public readonly bool AllowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB)
    {
        ref CollidableEntry entryA = ref _world.EntryOf(pair.A);
        ref CollidableEntry entryB = ref _world.EntryOf(pair.B);
        if (entryA.Single != null && entryB.Single != null) return true;

        ColliderBinding a = entryA.Resolve(childIndexA);
        ColliderBinding b = entryB.Resolve(childIndexB);
        if (!CollidersMayMeet(a, b)) return false;
        return a.IsTrigger || b.IsTrigger || (AnyDynamic(pair) && !_world.IsJoined(a.BodyId, b.BodyId));
    }

    /// <summary>
    /// The part of the filter that depends on the colliders: layers, and for triggers whether anybody listens.
    /// </summary>
    private static bool CollidersMayMeet(ColliderBinding a, ColliderBinding b)
    {
        if ((a.IsTrigger || b.IsTrigger) && !a.ReportsTriggers && !b.ReportsTriggers) return false;
        return CollisionMatrix.GetLayerCollision(a.Layer, b.Layer);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool AnyDynamic(in CollidablePair pair)
        => pair.A.Mobility == CollidableMobility.Dynamic || pair.B.Mobility == CollidableMobility.Dynamic;

    private readonly bool IsFast(CollidableReference a, CollidableReference b, in CollidableEntry entryA, in CollidableEntry entryB)
    {
        float world = _world.StepSweepVelocityThreshold;
        float thresholdA = entryA.SweepVelocityThreshold > 0f ? entryA.SweepVelocityThreshold : world;
        float thresholdB = entryB.SweepVelocityThreshold > 0f ? entryB.SweepVelocityThreshold : world;
        float threshold = System.MathF.Min(thresholdA, thresholdB);
        return (LinearVelocity(b) - LinearVelocity(a)).LengthSquared() >= threshold * threshold;
    }

    private readonly NVector3 LinearVelocity(CollidableReference collidable)
        => collidable.Mobility == CollidableMobility.Static ? NVector3.Zero : _simulation.Bodies[collidable.BodyHandle].Velocity.Linear;

    /// <summary>Contacts between two parts, before they are merged into those of the bodies.</summary>
    public readonly bool ConfigureContactManifold(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB, ref ConvexContactManifold manifold)
    {
        ref CollidableEntry entryA = ref _world.EntryOf(pair.A);
        ref CollidableEntry entryB = ref _world.EntryOf(pair.B);
        if (manifold.Count == 0) return true;

        float depth = MaximumDepth(ref manifold);
        if (entryA.HasTriangles && entryB.HasTriangles && depth < -(entryA.ContactMargin + entryB.ContactMargin)
            && !((entryA.Speculative || entryB.Speculative) && IsFast(pair.A, pair.B, entryA, entryB))
            && !PredictedContacts.Meet(_simulation, pair, childIndexA, childIndexB, _world.StepDuration))
            return false;

        if (entryA.Single != null && entryB.Single != null) return true;

        ColliderBinding a = entryA.Resolve(childIndexA);
        ColliderBinding b = entryB.Resolve(childIndexB);
        WorkerContacts worker = _world.Workers[workerIndex];

        if (a.IsTrigger || b.IsTrigger)
        {
            worker.AddOverlap(a, b, depth);
            return false;
        }

        ref PartRecord part = ref worker.AddPart();
        part.Pair = pair;
        part.A = a;
        part.B = b;
        part.Depth = depth;
        part.Manifold = manifold;
        part.OffsetA = entryA.Children != null ? ChildOffset(pair.A, childIndexA) : NVector3.Zero;
        return true;
    }

    /// <summary>The final contacts between two bodies. False keeps them out of the solver.</summary>
    public readonly bool ConfigureContactManifold<TManifold>(int workerIndex, CollidablePair pair, ref TManifold manifold, out PairMaterialProperties material)
        where TManifold : unmanaged, IContactManifold<TManifold>
    {
        material = default;
        ref CollidableEntry entryA = ref _world.EntryOf(pair.A);
        ref CollidableEntry entryB = ref _world.EntryOf(pair.B);
        WorkerContacts worker = _world.Workers[workerIndex];

        ColliderBinding? a = entryA.Single, b = entryB.Single;
        bool severalColliders = a == null || b == null;
        if (severalColliders)
        {
            // The deepest pair of colliders decides for all contacts, because the solver takes one material per pair.
            FindDeepestPart(worker, pair, out a, out b);
            if (a == null || manifold.Count == 0)
            {
                DropParts(worker, pair);
                return false;
            }
        }
        else
        {
            if (manifold.Count == 0) return false;
            if (a!.IsTrigger || b!.IsTrigger)
            {
                worker.AddOverlap(a, b!, MaximumDepth(ref manifold));
                return false;
            }
        }

        if (!worker.TryCountPair(_world))
        {
            if (severalColliders) DropParts(worker, pair);
            return false;
        }

        SurfaceValues surfaceA = a.Surface, surfaceB = b!.Surface;
        float friction = SurfaceValues.Combine(surfaceA.Friction, surfaceB.Friction, surfaceA.FrictionCombine, surfaceB.FrictionCombine);
        float restitution = SurfaceValues.Combine(surfaceA.Restitution, surfaceB.Restitution, surfaceA.RestitutionCombine, surfaceB.RestitutionCombine);
        float deepest = MaximumDepth(ref manifold);
        bool isImpact = IsImpact(pair, ref manifold);
        // A stiff contact pushes so hard that it closes the whole overlap in the first substep and overshoots in the
        // next, so it may only be as fast as it takes to close it within the step.
        material = isImpact
            ? new PairMaterialProperties(friction, System.Math.Clamp(deepest / _world.StepDuration, 0f, ContactTuning.MaximumRecoveryVelocity), ContactTuning.ImpactSpring)
            : new PairMaterialProperties(friction, ContactTuning.MaximumRecoveryVelocity, ContactTuning.Spring);

        worker.HasDeepContact |= isImpact || deepest > ContactRelaxation.MinimumDepth;
        int firstBounce = worker.Bounces.Count;
        if (restitution > 0f) RecordBounces(worker, pair, ref manifold, restitution);

        if (entryA.ReportsCollisions || entryB.ReportsCollisions)
        {
            if (severalColliders) RecordTouchesOfParts(worker, pair, ref manifold, firstBounce);
            else RecordTouch(worker, pair, ref manifold, a, b, firstBounce);
        }
        if (severalColliders) DropParts(worker, pair);
        return true;
    }

    /// <summary>Whether the bodies meet so fast that <see cref="ContactTuning.ImpactSpring"/> has to stop them.</summary>
    private readonly bool IsImpact<TManifold>(in CollidablePair pair, ref TManifold manifold) where TManifold : unmanaged, IContactManifold<TManifold>
    {
        const float Threshold = ContactTuning.ImpactSpeed;
        ReadMotion(pair, out BodyVelocity velocityA, out BodyVelocity velocityB, out NVector3 offsetB);
        // Nearly all contacts rest or slide slowly, and need no look at their points.
        if ((velocityB.Linear - velocityA.Linear).LengthSquared() + velocityA.Angular.LengthSquared() + velocityB.Angular.LengthSquared() < Threshold * Threshold) return false;

        for (int i = 0; i < manifold.Count; i++)
        {
            manifold.GetContact(i, out NVector3 offset, out NVector3 normal, out _, out _);
            if (SeparationSpeed(velocityA, velocityB, offset, offset - offsetB, normal) < -Threshold) return true;
        }
        return false;
    }

    private readonly void ReadMotion(in CollidablePair pair, out BodyVelocity velocityA, out BodyVelocity velocityB, out NVector3 offsetB)
    {
        BodyReference a = _simulation.Bodies[pair.A.BodyHandle];
        velocityA = a.Velocity;
        velocityB = default;
        offsetB = NVector3.Zero;
        if (pair.B.Mobility == CollidableMobility.Static) return;

        BodyReference b = _simulation.Bodies[pair.B.BodyHandle];
        velocityB = b.Velocity;
        offsetB = b.Pose.Position - a.Pose.Position;
    }

    /// <summary>How fast two bodies move apart at a contact. Negative while they close in.</summary>
    private static float SeparationSpeed(in BodyVelocity velocityA, in BodyVelocity velocityB, NVector3 offsetFromA, NVector3 offsetFromB, NVector3 normal)
        => NVector3.Dot(velocityA.Linear + NVector3.Cross(velocityA.Angular, offsetFromA)
                        - velocityB.Linear - NVector3.Cross(velocityB.Angular, offsetFromB), normal);

    private static float MaximumDepth<TManifold>(ref TManifold manifold) where TManifold : unmanaged, IContactManifold<TManifold>
    {
        float depth = float.MinValue;
        for (int i = 0; i < manifold.Count; i++)
            depth = System.MathF.Max(depth, manifold.GetDepth(i));
        return depth;
    }

    /// <summary>Position of a compound's part relative to the body, in world orientation.</summary>
    private readonly NVector3 ChildOffset(CollidableReference collidable, int childIndex)
    {
        RigidPose pose;
        TypedIndex shape;
        if (collidable.Mobility == CollidableMobility.Static)
        {
            ref Static target = ref _simulation.Statics.GetDirectReference(collidable.StaticHandle);
            pose = target.Pose;
            shape = target.Shape;
        }
        else
        {
            BodyReference body = _simulation.Bodies[collidable.BodyHandle];
            pose = body.Pose;
            shape = body.Collidable.Shape;
        }

        NVector3 local = shape.Type == BigCompound.Id
            ? _simulation.Shapes.GetShape<BigCompound>(shape.Index).Children[childIndex].LocalPosition
            : _simulation.Shapes.GetShape<Compound>(shape.Index).Children[childIndex].LocalPosition;
        return BepuMath.Rotate(pose.Orientation, local);
    }

    private static void FindDeepestPart(WorkerContacts worker, in CollidablePair pair, out ColliderBinding? a, out ColliderBinding? b)
    {
        a = b = null;
        float deepest = float.MinValue;
        for (int i = 0; i < worker.PartCount; i++)
        {
            ref PartRecord part = ref worker.Parts[i];
            if (!SamePair(part.Pair, pair) || part.Depth <= deepest) continue;
            deepest = part.Depth;
            a = part.A;
            b = part.B;
        }
    }

    private static void DropParts(WorkerContacts worker, in CollidablePair pair)
    {
        for (int i = worker.PartCount - 1; i >= 0; i--)
            if (SamePair(worker.Parts[i].Pair, pair))
                worker.RemovePart(i);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool SamePair(in CollidablePair x, in CollidablePair y) => x.A.Packed == y.A.Packed && x.B.Packed == y.B.Packed;

    private readonly void RecordTouch<TManifold>(WorkerContacts worker, in CollidablePair pair, ref TManifold manifold,
        ColliderBinding a, ColliderBinding b, int firstBounce) where TManifold : unmanaged, IContactManifold<TManifold>
    {
        NVector3 origin = PositionOf(pair.A);
        ref TouchRecord touch = ref BeginTouch(worker, pair, a, b, firstBounce);
        for (int i = 0; i < manifold.Count; i++)
        {
            manifold.GetContact(i, out NVector3 offset, out NVector3 normal, out float depth, out _);
            AddContact(worker, ref touch, origin + offset, normal, depth, i);
        }
    }

    /// <summary>Splits the final contacts of a pair of bodies by the pairs of colliders they belong to.</summary>
    private readonly void RecordTouchesOfParts<TManifold>(WorkerContacts worker, in CollidablePair pair, ref TManifold manifold, int firstBounce)
        where TManifold : unmanaged, IContactManifold<TManifold>
    {
        NVector3 origin = PositionOf(pair.A);
        for (int i = 0; i < worker.PartCount; i++)
        {
            ref PartRecord first = ref worker.Parts[i];
            if (!SamePair(first.Pair, pair) || !IsFirstOfItsColliders(worker, i)) continue;
            if (!first.A.ReportsCollisions && !first.B.ReportsCollisions) continue;

            ref TouchRecord touch = ref BeginTouch(worker, pair, first.A, first.B, firstBounce);
            for (int contact = 0; contact < manifold.Count; contact++)
            {
                manifold.GetContact(contact, out NVector3 offset, out NVector3 normal, out float depth, out _);
                ref PartRecord owner = ref worker.Parts[FindOwner(worker, pair, offset, normal)];
                if (owner.A == first.A && owner.B == first.B)
                    AddContact(worker, ref touch, origin + offset, normal, depth, contact);
            }

            // The merge keeps few contacts. A pair that lost all of its own still touches.
            if (touch.ContactCount == 0) AddDeepestPartContact(worker, ref touch, pair, origin);
        }
    }

    private static bool IsFirstOfItsColliders(WorkerContacts worker, int index)
    {
        ref PartRecord part = ref worker.Parts[index];
        for (int i = 0; i < index; i++)
        {
            ref PartRecord other = ref worker.Parts[i];
            if (other.A == part.A && other.B == part.B && SamePair(other.Pair, part.Pair)) return false;
        }
        return true;
    }

    /// <summary>The part whose contact ended up at the given place. The merge only moves contacts, so the nearest is it.</summary>
    private static int FindOwner(WorkerContacts worker, in CollidablePair pair, NVector3 offset, NVector3 normal)
    {
        int best = 0;
        float bestScore = float.MaxValue;
        for (int i = 0; i < worker.PartCount; i++)
        {
            ref PartRecord part = ref worker.Parts[i];
            if (!SamePair(part.Pair, pair)) continue;
            // Two parts can share a point, for example along a common edge; then the normal tells them apart.
            float turned = (1f - NVector3.Dot(normal, part.Manifold.Normal)) * 1e-3f;
            for (int j = 0; j < part.Manifold.Count; j++)
            {
                float score = (part.OffsetA + part.Manifold.GetOffset(j) - offset).LengthSquared() + turned;
                if (score >= bestScore) continue;
                bestScore = score;
                best = i;
            }
        }
        return best;
    }

    private static void AddDeepestPartContact(WorkerContacts worker, ref TouchRecord touch, in CollidablePair pair, NVector3 origin)
    {
        int bestPart = -1, bestContact = 0;
        float deepest = float.MinValue;
        for (int i = 0; i < worker.PartCount; i++)
        {
            ref PartRecord part = ref worker.Parts[i];
            if (part.A != touch.A || part.B != touch.B || !SamePair(part.Pair, pair)) continue;
            for (int j = 0; j < part.Manifold.Count; j++)
            {
                float depth = part.Manifold.GetDepth(j);
                if (depth <= deepest) continue;
                deepest = depth;
                bestPart = i;
                bestContact = j;
            }
        }

        ref PartRecord best = ref worker.Parts[bestPart];
        AddContact(worker, ref touch, origin + best.OffsetA + best.Manifold.GetOffset(bestContact), best.Manifold.Normal, deepest, -1);
    }

    private readonly ref TouchRecord BeginTouch(WorkerContacts worker, in CollidablePair pair, ColliderBinding a, ColliderBinding b, int firstBounce)
    {
        ref TouchRecord touch = ref worker.Touches.Add();
        touch.Key = PairSet.Key(a.Id, b.Id);
        touch.A = a;
        touch.B = b;
        touch.Pair = pair;
        touch.PositionA = PositionOf(pair.A);
        touch.RelativeVelocity = LinearVelocity(pair.B) - LinearVelocity(pair.A);
        touch.Depth = float.MinValue;
        touch.FirstContact = worker.Contacts.Count;
        touch.ContactCount = 0;
        touch.FirstBounce = firstBounce;
        touch.BounceCount = worker.Bounces.Count - firstBounce;
        return ref touch;
    }

    private static void AddContact(WorkerContacts worker, ref TouchRecord touch, NVector3 point, NVector3 normal, float depth, int solverIndex)
    {
        ref ContactRecord contact = ref worker.Contacts.Add();
        contact.Point = point;
        contact.Normal = normal;
        contact.Depth = depth;
        contact.SolverIndex = solverIndex;
        contact.Impulse = NVector3.Zero;
        touch.ContactCount++;
        touch.Depth = System.MathF.Max(touch.Depth, depth);
    }

    // The narrow phase keeps bodies in slot A, a static is always B.
    private readonly NVector3 PositionOf(CollidableReference body) => _simulation.Bodies[body.BodyHandle].Pose.Position;

    /// <summary>
    /// Remembers how fast each contact closes. The solver stops the bodies as usual, and <see cref="RestitutionPass"/>
    /// then sends them back at a fraction of this speed.
    /// </summary>
    private readonly void RecordBounces<TManifold>(WorkerContacts worker, in CollidablePair pair, ref TManifold manifold, float restitution)
        where TManifold : unmanaged, IContactManifold<TManifold>
    {
        ReadMotion(pair, out BodyVelocity velocityA, out BodyVelocity velocityB, out NVector3 offsetB);
        float threshold = _world.StepBounceThreshold;
        for (int i = 0; i < manifold.Count; i++)
        {
            manifold.GetContact(i, out NVector3 offset, out NVector3 normal, out _, out _);
            float separation = SeparationSpeed(velocityA, velocityB, offset, offset - offsetB, normal);
            if (separation >= -threshold) continue;

            ref BounceRecord bounce = ref worker.Bounces.Add();
            bounce = default;
            bounce.Pair = pair;
            bounce.ContactIndex = i;
            bounce.OffsetA = offset;
            bounce.OffsetB = offset - offsetB;
            bounce.Normal = normal;
            bounce.TargetVelocity = -restitution * separation;
        }
    }
}
