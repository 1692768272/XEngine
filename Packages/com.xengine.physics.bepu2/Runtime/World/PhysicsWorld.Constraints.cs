// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;

using BepuUtilities;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>What happened to a rigidbody's simulation body, for whoever is attached to it.</summary>
[Flags]
internal enum BodyChange
{
    None = 0,

    /// <summary>
    /// The body exists now, so its constraints have to be created. A static rigidbody has no body; it raises this when
    /// it becomes static and whenever it moves, and joints to it have to anchor where it is now.
    /// </summary>
    Created = 1,

    /// <summary>The body is gone and its constraints with it. Drop their handles, do not remove them.</summary>
    Removed = 2,

    /// <summary>
    /// The body switched between dynamic and kinematic. The simulation removed constraints that have no dynamic body
    /// left. Check yours with <see cref="PhysicsWorld.ConstraintExists"/> right in the call: later the same handle may
    /// belong to somebody else.
    /// </summary>
    MotionType = 4,

    /// <summary>Mass or inertia changed. Constraints stay, but springs tuned to the old mass are off.</summary>
    Mass = 8,

    /// <summary>The rigidbody joined the world. It knows its pose now, but its body is still to be created.</summary>
    Registered = 16,
}

/// <summary>Attaches to a <see cref="Rigidbody3D"/> with <see cref="Rigidbody3D.AddListener"/>.</summary>
internal interface IBodyListener
{
    /// <summary>
    /// Called on the main thread when the body changes. The simulation may be in the middle of a step or flush: only
    /// take notes and call <see cref="PhysicsWorld.Defer"/>.
    /// </summary>
    void OnBodyChanged(Rigidbody3D body, BodyChange change);
}

// What joints and other users of constraints build on. Constraints connect two bodies of the simulation and nothing
// else: static geometry is not a body, so a joint to the world gets an anchor of its own.
public sealed partial class PhysicsWorld
{
    /// <summary>
    /// Creates an invisible body that never moves, for the end of a joint that has no moving body. One per joint: a
    /// shared one would connect all its joints into one island that only sleeps as a whole. Between steps only.
    /// </summary>
    internal BodyHandle CreateAnchor(NVector3 position, NQuaternion orientation)
    {
        // Asleep as soon as whatever hangs on it is.
        var activity = new BodyActivityDescription(1f, 1f, 1);
        return AddBody(BodyDescription.CreateKinematic(new RigidPose(position, orientation), default(TypedIndex), activity));
    }

    /// <summary>Removes an anchor and every constraint on it. Invalidates the handle.</summary>
    internal void RemoveAnchor(ref BodyHandle anchor)
    {
        if (anchor.Value >= 0 && IsAlive)
        {
            _retiredAnchors.Add(anchor);
            if (!_inTimestep) RemoveRetired();
        }
        anchor = new BodyHandle(-1);
    }

    /// <summary>Moves an anchor. Wakes what hangs on it.</summary>
    internal void MoveAnchor(BodyHandle anchor, NVector3 position, NQuaternion orientation)
    {
        BodyReference body = _simulation.Bodies[anchor];
        if (!_inTimestep) body.Awake = true;
        body.Pose = new RigidPose(position, orientation);
    }

    /// <summary>Adds a constraint between two bodies and wakes them. Between steps only.</summary>
    internal ConstraintHandle AddConstraint<T>(BodyHandle bodyA, BodyHandle bodyB, in T description)
        where T : unmanaged, ITwoBodyConstraintDescription<T>
    {
        RestartActivity(bodyA);
        RestartActivity(bodyB);
        return _simulation.Solver.Add(bodyA, bodyB, description);
    }

    /// <summary>Adds a constraint that acts on one body and wakes it. Between steps only.</summary>
    internal ConstraintHandle AddConstraint<T>(BodyHandle body, in T description)
        where T : unmanaged, IOneBodyConstraintDescription<T>
    {
        RestartActivity(body);
        return _simulation.Solver.Add(body, description);
    }

    /// <summary>
    /// Changes the numbers of a constraint and keeps what it accumulated. Allowed during a substep, but then it cannot
    /// wake a sleeping body.
    /// </summary>
    internal void UpdateConstraint<T>(ConstraintHandle constraint, in T description, bool wake) where T : unmanaged, IConstraintDescription<T>
    {
        if (wake && !_inTimestep) _simulation.Solver.ApplyDescription(constraint, description);
        else _simulation.Solver.ApplyDescriptionWithoutWaking(constraint, description);
    }

    /// <summary>
    /// Removes a constraint and wakes its bodies, at once or after the step. Invalidates the handle. Fine to call for a
    /// constraint that a removed body took with it, as long as nothing was added in between.
    /// </summary>
    internal void RemoveConstraint(ref ConstraintHandle constraint)
    {
        if (constraint.Value >= 0 && IsAlive)
        {
            _retiredConstraints.Add(constraint);
            if (!_inTimestep) RemoveRetired();
        }
        constraint = new ConstraintHandle(-1);
    }

    internal bool ConstraintExists(ConstraintHandle constraint)
        => constraint.Value >= 0 && IsAlive && _simulation.Solver.ConstraintExists(constraint);

    private struct ImpulseCollector : IForEach<float>
    {
        public System.Runtime.CompilerServices.InlineArray8<float> Values;
        public int Count;

        public void LoopBody(float value)
        {
            if (Count < 8) Values[Count] = value;
            Count++;
        }
    }

    /// <summary>
    /// Copies what a constraint applied in the last substep, in the order of its rows, and returns the number of rows.
    /// Divide by <see cref="SubstepDuration"/> to get newtons or newton metres.
    /// </summary>
    internal int GetAccumulatedImpulses(ConstraintHandle constraint, Span<float> impulses)
    {
        if (!ConstraintExists(constraint)) return 0;
        ImpulseCollector collector = default;
        _simulation.Solver.EnumerateAccumulatedImpulses(constraint, ref collector);
        int count = Math.Min(Math.Min(collector.Count, 8), impulses.Length);
        for (int i = 0; i < count; i++)
            impulses[i] = collector.Values[i];
        return count;
    }
}
