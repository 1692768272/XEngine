// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;

using BepuPhysics;
using BepuPhysics.Collidables;

using BepuUtilities;

using XEngine.Runtime;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Something that has to act on the simulation but may only do so between steps, for example a joint that waits for
/// its bodies. Register it with <see cref="PhysicsWorld.Defer"/>.
/// </summary>
internal interface IDeferredPhysicsObject
{
    /// <summary>Called at the next flush, after all bodies and statics are up to date.</summary>
    void FlushDeferred(PhysicsWorld world);
}

// Components never change the simulation directly. They mark what is out of date, and Flush carries it out in one go:
// before a step, before a query, and when somebody asks for a value that depends on it. That way enabling a hundred
// colliders builds one shape, the order in which components are enabled does not matter, and callbacks in the middle
// of a step can change anything.
public sealed partial class PhysicsWorld
{
    private struct RetiredBody
    {
        public BodyHandle Handle;
        public BuiltShape Shape;
    }

    private readonly List<Rigidbody3D> _bodies = [];
    private readonly List<Collider> _colliders = [];
    private readonly List<Rigidbody3D> _changedBodies = [];
    private readonly List<ColliderBinding> _changedStatics = [];
    private readonly List<RetiredBody> _retiredBodies = [];
    private readonly List<ConstraintHandle> _retiredConstraints = [];
    private readonly List<BodyHandle> _retiredAnchors = [];
    private readonly List<Rigidbody3D> _wakeRequests = [];
    private List<IDeferredPhysicsObject> _deferred = [], _deferredSwap = [];

    // Subsets of _bodies that need work every step. Rebuilt when a body joins, leaves or changes such a property.
    private readonly List<Rigidbody3D> _lockedBodies = [], _dampedBodies = [], _interpolatedBodies = [];
    private List<Rigidbody3D> _forcedBodies = [], _forcedBodiesSwap = [];
    private bool _rolesChanged;
    private bool _anyUnusualBody;

    private CollidableEntry[] _bodyEntries = [], _staticEntries = [];

    private bool _flushing;
    private long _syncedTransformsVersion = long.MinValue;
    private PhysicsMaterial? _appliedDefaultMaterial;

    internal IReadOnlyList<Rigidbody3D> Bodies => _bodies;
    internal IReadOnlyList<Collider> Colliders => _colliders;

    // ---- Lookup ----------------------------------------------------------------------------------

    /// <summary>What a body or static of the simulation stands for. Safe on worker threads during a step.</summary>
    internal ref CollidableEntry EntryOf(CollidableReference collidable)
        => ref collidable.Mobility == CollidableMobility.Static
            ? ref _staticEntries[collidable.StaticHandle.Value]
            : ref _bodyEntries[collidable.BodyHandle.Value];

    /// <summary>
    /// The collider behind a query hit or contact. <paramref name="childIndex"/> is the one the simulation reports
    /// next to the collidable; 0 for shapes without parts. Null for bodies this package did not create a shape for.
    /// </summary>
    internal ColliderBinding? Resolve(CollidableReference collidable, int childIndex)
    {
        CollidableEntry[] entries = collidable.Mobility == CollidableMobility.Static ? _staticEntries : _bodyEntries;
        int handle = collidable.RawHandleValue;
        if ((uint)handle >= (uint)entries.Length || !entries[handle].Exists) return null;
        return entries[handle].Resolve(childIndex);
    }

    // ---- Registration ----------------------------------------------------------------------------

    internal void RegisterBody(Rigidbody3D body)
    {
        body.WorldIndex = _bodies.Count;
        _bodies.Add(body);
        _rolesChanged = true;
        OfferToJoints(body);
    }

    internal void UnregisterBody(Rigidbody3D body)
    {
        RemoveAt(_bodies, body.WorldIndex, static (moved, index) => moved.WorldIndex = index);
        body.WorldIndex = -1;
        _rolesChanged = true;
    }

    internal void RegisterCollider(Collider collider)
    {
        collider.WorldIndex = _colliders.Count;
        _colliders.Add(collider);
    }

    internal void UnregisterCollider(Collider collider)
    {
        RemoveAt(_colliders, collider.WorldIndex, static (moved, index) => moved.WorldIndex = index);
        collider.WorldIndex = -1;
        ReleaseSurface(collider.Binding);
    }

    private static void RemoveAt<T>(List<T> items, int index, Action<T, int> reindex)
    {
        int last = items.Count - 1;
        if (index != last)
        {
            items[index] = items[last];
            reindex(items[index], index);
        }
        items.RemoveAt(last);
    }

    internal void MarkBodyChanged(Rigidbody3D body) => _changedBodies.Add(body);

    internal void MarkRolesChanged() => _rolesChanged = true;

    internal void MarkForced(Rigidbody3D body) => _forcedBodies.Add(body);

    /// <summary>Asks for a static to be redone at the next flush. The larger of two requests wins.</summary>
    internal void MarkStaticChanged(ColliderBinding binding, StaticChange change)
    {
        if (binding.PendingStaticChange == StaticChange.None)
        {
            if (change == StaticChange.Remove && binding.Static.Value < 0) return;
            _changedStatics.Add(binding);
        }
        // A collider that comes back before the flush is not removed after all.
        if (change > binding.PendingStaticChange || binding.PendingStaticChange == StaticChange.Remove)
            binding.PendingStaticChange = change;
    }

    /// <summary>Has <see cref="IDeferredPhysicsObject.FlushDeferred"/> called at the next flush. Asking twice calls it twice.</summary>
    internal void Defer(IDeferredPhysicsObject item) => _deferred.Add(item);

    // ---- Transforms ------------------------------------------------------------------------------

    /// <summary>
    /// Pushes changed Transforms of rigidbodies into the simulation. Runs automatically before each step and, when
    /// <see cref="AutoSyncTransforms"/> is on, before queries. Costs one comparison while nothing in the scene moved.
    /// </summary>
    public void SyncTransforms()
    {
        if (!IsAlive || _scene.IsDisposed) return;
        // Any edit of any transform in the scene advances this counter.
        long version = _scene.RenderStateVersion;
        if (version == _syncedTransformsVersion) return;

        for (int i = 0; i < _bodies.Count; i++)
            _bodies[i].SyncTransformToBody();
        _syncedTransformsVersion = version;
    }

    /// <summary>
    /// Brings the simulation up to date for a query. Every query calls this first and gives up when it returns false,
    /// which means the world is gone.
    /// </summary>
    internal bool EnsureQueryReady()
    {
        if (!IsAlive) return false;
        if (_inTimestep) return true; // only from PreSubStep; the simulation is consistent then but cannot change
        if (AutoSyncTransforms) SyncTransforms();
        Flush();
        if (!_boundsAreCurrent) RefreshBounds();
        return true;
    }

    // ---- Flush -----------------------------------------------------------------------------------

    /// <summary>
    /// Carries out everything components asked for since the last flush. Does nothing during a step.
    /// </summary>
    internal void Flush()
    {
        if (_inTimestep || _flushing || !IsAlive) return;
        if (_changedBodies.Count + _changedStatics.Count + _retiredBodies.Count + _retiredConstraints.Count
            + _retiredAnchors.Count + _deferred.Count + _wakeRequests.Count == 0) return;

        _flushing = true;
        try
        {
            RemoveRetired();
            for (int i = 0; i < _changedBodies.Count; i++)
                _changedBodies[i].FlushBody(this, _builder);
            _changedBodies.Clear();
            for (int i = 0; i < _changedStatics.Count; i++)
                FlushStatic(_changedStatics[i]);
            _changedStatics.Clear();

            while (_deferred.Count > 0)
            {
                (_deferred, _deferredSwap) = (_deferredSwap, _deferred);
                for (int i = 0; i < _deferredSwap.Count; i++)
                    _deferredSwap[i].FlushDeferred(this);
                _deferredSwap.Clear();
                RemoveRetired();
            }

            for (int i = 0; i < _wakeRequests.Count; i++)
                _wakeRequests[i].WakeNow();
            _wakeRequests.Clear();
        }
        finally
        {
            _flushing = false;
        }
    }

    private void RemoveRetired()
    {
        // Constraints before bodies: a body takes its constraints with it, and their handles are used again.
        ActivityRestarter restarter = new(_simulation);
        for (int i = 0; i < _retiredConstraints.Count; i++)
        {
            if (!_simulation.Solver.ConstraintExists(_retiredConstraints[i])) continue;
            if (_simulation.Solver.HandleToConstraint[_retiredConstraints[i].Value].SetIndex == 0)
                _simulation.Solver.EnumerateConnectedDynamicBodies(_retiredConstraints[i], ref restarter);
            _simulation.Solver.Remove(_retiredConstraints[i]);
        }
        _retiredConstraints.Clear();

        for (int i = 0; i < _retiredBodies.Count; i++)
        {
            restarter.VisitNeighbours(_retiredBodies[i].Handle);
            _simulation.Bodies.Remove(_retiredBodies[i].Handle);
            _builder.Release(_retiredBodies[i].Shape);
        }
        _retiredBodies.Clear();

        for (int i = 0; i < _retiredAnchors.Count; i++)
        {
            restarter.VisitNeighbours(_retiredAnchors[i]);
            _simulation.Bodies.Remove(_retiredAnchors[i]);
        }
        _retiredAnchors.Clear();
    }

    /// <summary>Adds a body to the simulation and prepares everything that is indexed by its handle.</summary>
    internal BodyHandle AddBody(in BodyDescription description)
    {
        BodyHandle handle = _simulation.Bodies.Add(description);
        if (handle.Value >= _bodyEntries.Length)
            Array.Resize(ref _bodyEntries, Math.Max(64, Math.Max(handle.Value + 1, _bodyEntries.Length * 2)));
        if (handle.Value >= _poseData.Forces.Length)
            _pool.ResizeToAtLeast(ref _poseData.Forces, Math.Max(64, handle.Value + 1), _poseData.Forces.Length);
        _bodyEntries[handle.Value] = default;
        _poseData.Forces[handle.Value] = new BodyForces { GravityScale = 1f };
        return handle;
    }

    internal ref CollidableEntry BodyEntry(BodyHandle handle) => ref _bodyEntries[handle.Value];

    internal ref BodyForces ForcesOf(BodyHandle handle) => ref _poseData.Forces[handle.Value];

    /// <summary>
    /// Takes a body out of the simulation, at once or after the step. Its constraints go with it and everything it
    /// touched wakes up.
    /// </summary>
    internal void RetireBody(BodyHandle handle, in BuiltShape shape)
    {
        if (!IsAlive) return;
        _bodyEntries[handle.Value] = default;
        _retiredBodies.Add(new RetiredBody { Handle = handle, Shape = shape });
        if (!_inTimestep) RemoveRetired();
    }

    /// <summary>Releases the shape a body used before it got a new one.</summary>
    internal void ReleaseShape(in BuiltShape shape) => _builder.Release(shape);

    // ---- Statics ---------------------------------------------------------------------------------

    private void FlushStatic(ColliderBinding binding)
    {
        StaticChange change = binding.PendingStaticChange;
        binding.PendingStaticChange = StaticChange.None;

        bool wanted = binding.Registered && binding.Rigidbody is not { MotionType: not MotionType.Static };
        if (!wanted || change == StaticChange.Remove)
        {
            RemoveStatic(binding);
            if (!wanted) return;
            change = StaticChange.Shape;
        }

        bool exists = binding.Static.Value >= 0;
        if (exists && change == StaticChange.WakeNeighbours)
        {
            _staticEntries[binding.Static.Value].Summarize();
            _simulation.Statics.GetDescription(binding.Static, out StaticDescription unchanged);
            ApplyStatic(binding, unchanged);
            return;
        }

        ShapePlacement placement = binding.Collider.GetStaticPlacement();
        if (exists && change == StaticChange.Pose && binding.StaticShape.Kernel == null && placement.Scale == binding.StaticScale)
        {
            // Moving geometry keeps its shape, and with it its contacts and trigger overlaps.
            binding.StaticShape.Pose = binding.StaticPoseAt(placement);
            ApplyStatic(binding, new StaticDescription(binding.StaticShape.Pose, binding.StaticShape.Root, ContinuousDetection.Discrete));
            return;
        }

        BuiltShape old = binding.StaticShape;
        _builder.Begin(isStatic: true);
        _builder.Add(binding, placement);
        BuiltShape shape = _builder.Finish();

        if (!shape.Exists)
        {
            RemoveStatic(binding);
            return;
        }

        binding.StaticShape = shape;
        binding.RememberStaticPlacement(placement);
        var description = new StaticDescription(shape.Pose, shape.Root, ContinuousDetection.Discrete);
        if (exists)
        {
            ApplyStatic(binding, description);
            _builder.Release(old);
        }
        else
        {
            WakeForTrigger filter = default;
            binding.Static = binding.IsTrigger
                ? _simulation.Statics.Add(description, ref filter)
                : _simulation.Statics.Add(description);
            RestartActivityAt(binding.Static);
            if (binding.Static.Value >= _staticEntries.Length)
                Array.Resize(ref _staticEntries, Math.Max(64, Math.Max(binding.Static.Value + 1, _staticEntries.Length * 2)));
        }

        ref CollidableEntry entry = ref _staticEntries[binding.Static.Value];
        entry = default;
        entry.Single = binding;
        entry.BodyId = binding.BodyId;
        entry.HasTriangles = shape.HasTriangles;
        entry.Summarize();
    }

    /// <summary>
    /// A trigger that appears on a sleeping kinematic body has to report it, which needs the body awake for a step.
    /// Solid geometry has nothing to say to a kinematic body.
    /// </summary>
    private struct WakeForTrigger : IStaticChangeAwakeningFilter
    {
        public readonly bool AllowAwakening => true;
        public readonly bool ShouldAwaken(BodyReference body) => true;
    }

    /// <summary>Changes a static and wakes the bodies at its old and its new place.</summary>
    private void ApplyStatic(ColliderBinding binding, in StaticDescription description)
    {
        RestartActivityAt(binding.Static);
        if (binding.IsTrigger)
        {
            WakeForTrigger filter = default;
            _simulation.Statics.ApplyDescription(binding.Static, description, ref filter);
        }
        else
        {
            _simulation.Statics.ApplyDescription(binding.Static, description);
        }
        RestartActivityAt(binding.Static);
    }

    private void RemoveStatic(ColliderBinding binding)
    {
        if (binding.Static.Value < 0) return;
        RestartActivityAt(binding.Static);
        _simulation.Statics.Remove(binding.Static);
        _staticEntries[binding.Static.Value] = default;
        binding.Static = new StaticHandle(-1);
        _builder.Release(binding.StaticShape);
        binding.StaticShape = default;
    }

    /// <summary>Refreshes what contact callbacks know about a static after a property of its collider changed.</summary>
    internal void SummarizeStatic(ColliderBinding binding)
    {
        if (binding.Static.Value >= 0) _staticEntries[binding.Static.Value].Summarize();
    }

    /// <summary>
    /// Walks the simulation shapes a collider consists of: start with 0 and add 1 after each. Finds the next one from
    /// <paramref name="index"/> on, with its pose in the world. A mesh or a terrain is one part. Call
    /// <see cref="EnsureQueryReady"/> first.
    /// </summary>
    internal bool TryGetPart(ColliderBinding binding, ref int index, out TypedIndex shape, out RigidPose pose)
    {
        shape = default;
        pose = RigidPose.Identity;

        TypedIndex root;
        ColliderBinding[]? owners = null;
        if (binding.Static.Value >= 0)
        {
            root = binding.StaticShape.Root;
            pose = binding.StaticShape.Pose;
        }
        else if (binding.Rigidbody is { HasBody: true } body)
        {
            root = body.Body.Collidable.Shape;
            pose = body.Body.Pose;
            ref CollidableEntry entry = ref BodyEntry(body.Handle);
            if (entry.Single != null && entry.Single != binding) return false;
            owners = entry.Children;
        }
        else
        {
            return false;
        }

        if (!root.Exists) return false;
        if (root.Type != Compound.Id && root.Type != BigCompound.Id)
        {
            shape = root;
            return index == 0;
        }

        ref BepuUtilities.Memory.Buffer<CompoundChild> children = ref root.Type == Compound.Id
            ? ref _simulation.Shapes.GetShape<Compound>(root.Index).Children
            : ref _simulation.Shapes.GetShape<BigCompound>(root.Index).Children;
        for (; index < children.Length; index++)
        {
            if (owners != null && owners[index] != binding) continue;
            shape = children[index].ShapeIndex;
            // Not into pose directly: the kernel reads the parent's pose again after it wrote the result.
            Compound.GetWorldPose(children[index].AsPose(), pose, out RigidPose partPose);
            pose = partPose;
            return true;
        }
        return false;
    }

    // ---- Waking ----------------------------------------------------------------------------------

    /// <summary>Wakes a body and everything it is connected to, at once or after the step.</summary>
    internal void Wake(Rigidbody3D body)
    {
        if (_inTimestep) _wakeRequests.Add(body);
        else body.WakeNow();
    }

    /// <summary>
    /// Gives awake bodies their full time until sleep again. The simulation wakes sleeping bodies when something around
    /// them changes, but forgets those that are about to fall asleep: they would do so in the next step, before
    /// anybody notices that they hang in the air or overlap something.
    /// </summary>
    private readonly struct ActivityRestarter(Simulation simulation) : IForEach<BodyHandle>, IForEach<int>, IBreakableForEach<CollidableReference>
    {
        /// <summary>
        /// Visits what a body touches or is jointed to. Nothing to do when it sleeps: its neighbours then sleep too, and
        /// wake with a full time.
        /// </summary>
        public void VisitNeighbours(BodyHandle body)
        {
            if (simulation.Bodies.HandleToLocation[body.Value].SetIndex != 0) return;
            ActivityRestarter self = this;
            simulation.Bodies.EnumerateConnectedBodies(body, ref self);
        }

        public void LoopBody(BodyHandle body)
        {
            BodyMemoryLocation location = simulation.Bodies.HandleToLocation[body.Value];
            if (location.SetIndex == 0) LoopBody(location.Index);
        }

        public void LoopBody(int activeIndex)
        {
            ref BodyActivity activity = ref simulation.Bodies.ActiveSet.Activity[activeIndex];
            activity.TimestepsUnderThresholdCount = 0;
            activity.SleepCandidate = false;
        }

        public bool LoopBody(CollidableReference collidable)
        {
            if (collidable.Mobility != CollidableMobility.Static) LoopBody(collidable.BodyHandle);
            return true;
        }
    }

    internal void RestartActivity(BodyHandle body) => new ActivityRestarter(_simulation).LoopBody(body);

    /// <summary>Same for everything a body touches or is jointed to.</summary>
    internal void RestartActivityAround(BodyHandle body)
    {
        ActivityRestarter restarter = new(_simulation);
        restarter.LoopBody(body);
        restarter.VisitNeighbours(body);
    }

    private void RestartActivityAt(StaticHandle handle)
    {
        ActivityRestarter restarter = new(_simulation);
        _simulation.BroadPhase.GetOverlaps(_simulation.Statics[handle].BoundingBox, _pool, ref restarter);
    }

    private readonly uint[] _knownMatrix = new uint[CollisionMatrix.LayerCount];
    private bool _matrixKnown;

    /// <summary>
    /// Sleeping bodies are not tested, so without this a body resting on a layer it no longer collides with would hang
    /// in the air until something bumps into it. The matrix has no change event; reading it takes about a microsecond.
    /// </summary>
    private void WakeAfterMatrixChange()
    {
        bool changed = false;
        for (int i = 0; i < CollisionMatrix.LayerCount; i++)
        {
            uint row = 0;
            for (int j = i; j < CollisionMatrix.LayerCount; j++)
                if (CollisionMatrix.GetLayerCollision(i, j))
                    row |= 1u << j;
            changed |= row != _knownMatrix[i];
            _knownMatrix[i] = row;
        }
        if (changed && _matrixKnown) WakeAll();
        _matrixKnown = true;
    }

    // Kinematic ones as well: they have trigger overlaps with static geometry and with each other.
    private void WakeAll()
    {
        for (int i = 0; i < _bodies.Count; i++)
            _bodies[i].WakeNow();
    }

    // ---- Before and after the simulation runs ------------------------------------------------------

    private void PrepareBodies()
    {
        RefreshSurfaces();
        if (_rolesChanged) RebuildRoles();

        _poseData.AnySpecialBody = _anyUnusualBody || _forcedBodies.Count > 0;
        for (int i = 0; i < _forcedBodies.Count; i++)
            _forcedBodies[i].WriteForces();
        for (int i = 0; i < _lockedBodies.Count; i++)
            _lockedBodies[i].ClearLockedVelocity();
    }

    private void RebuildRoles()
    {
        _rolesChanged = false;
        _lockedBodies.Clear();
        _dampedBodies.Clear();
        _interpolatedBodies.Clear();
        _anyUnusualBody = false;
        for (int i = 0; i < _bodies.Count; i++)
        {
            Rigidbody3D body = _bodies[i];
            if (body.MotionType == MotionType.Static) continue;
            if (body.Constraints != RigidbodyConstraints.None) _lockedBodies.Add(body);
            if (body.Interpolation == RigidbodyInterpolation.Interpolate) _interpolatedBodies.Add(body);
            if (body.MotionType != MotionType.Dynamic) continue;
            if (body.LinearDamping > 0f || body.AngularDamping > 0f) _dampedBodies.Add(body);
            _anyUnusualBody |= !body.AffectedByGravity || body.EnableGyroscopicForces;
        }
    }

    private void ClearLockedVelocities()
    {
        for (int i = 0; i < _lockedBodies.Count; i++)
            _lockedBodies[i].ClearLockedVelocity();
    }

    private void FinishBodies()
    {
        // Forces added by callbacks during the step stay for the next one, so bodies may list themselves again.
        (_forcedBodies, _forcedBodiesSwap) = (_forcedBodiesSwap, _forcedBodies);
        for (int i = 0; i < _forcedBodiesSwap.Count; i++)
            _forcedBodiesSwap[i].ClearForces();
        _forcedBodiesSwap.Clear();

        ContainInvalidBodies();
        for (int i = 0; i < _dampedBodies.Count; i++)
            _dampedBodies[i].ApplyDamping();
        // Several steps can run before a frame is drawn, so the poses to blend between are taken after each of them.
        for (int i = 0; i < _interpolatedBodies.Count; i++)
            _interpolatedBodies[i].CapturePose();
    }

    /// <summary>
    /// Stops bodies whose state became infinite or NaN, for example from absurd forces. Left alone, one such body
    /// spreads to everything it touches and in the end corrupts the search trees, which takes the process down.
    /// </summary>
    private void ContainInvalidBodies()
    {
        bool found = false;
        ref BodySet active = ref _simulation.Bodies.ActiveSet;
        for (int i = 0; i < active.Count; i++)
        {
            ref MotionState motion = ref active.DynamicsState[i].Motion;
            NVector3 sum = motion.Pose.Position + motion.Velocity.Linear + motion.Velocity.Angular;
            if (float.IsFinite(sum.X + sum.Y + sum.Z + motion.Pose.Orientation.X + motion.Pose.Orientation.W)) continue;

            found = true;
            Rigidbody3D? body = FindBody(active.IndexToHandle[i]);
            Debug.LogErrorOnce($"Physics.InvalidBody.{body?.InstanceID ?? 0}",
                $"[Physics] The motion of '{body?.GameObject?.Name ?? "a joint anchor"}' became infinite or not a number. It was stopped and put back to its last valid pose.");
            motion.Velocity = default;
            if (body is not null) body.RestoreValidPose();
            else motion.Pose = RigidPose.Identity;
        }
        if (found) ForgetInvalidImpulses();
    }

    /// <summary>
    /// The solver starts each step with the impulses of the last one. Those of the joints and contacts of an invalid body
    /// would make it invalid again in every step.
    /// </summary>
    private void ForgetInvalidImpulses()
    {
        const float Absurd = 1e12f; // N·s in a substep
        ref ConstraintSet active = ref _simulation.Solver.ActiveSet;
        for (int i = 0; i < active.Batches.Count; i++)
        {
            ref ConstraintBatch batch = ref active.Batches[i];
            for (int j = 0; j < batch.TypeBatches.Count; j++)
                foreach (ref float impulse in MemoryMarshal.Cast<byte, float>((Span<byte>)batch.TypeBatches[j].AccumulatedImpulses))
                    if (!(MathF.Abs(impulse) < Absurd)) impulse = 0f;
        }
    }

    private Rigidbody3D? FindBody(BodyHandle handle)
    {
        for (int i = 0; i < _bodies.Count; i++)
            if (_bodies[i].HandleValue == handle.Value)
                return _bodies[i];
        return null;
    }

    /// <summary>Makes all components forget the world. The simulation is about to be thrown away as a whole.</summary>
    private void DropObjects()
    {
        DropJoints();
        for (int i = 0; i < _bodies.Count; i++) _bodies[i].OnWorldGone();
        for (int i = 0; i < _colliders.Count; i++) _colliders[i].OnWorldGone();
        _bodies.Clear();
        _colliders.Clear();
        _changedBodies.Clear();
        _changedStatics.Clear();
        _retiredBodies.Clear();
        _retiredConstraints.Clear();
        _retiredAnchors.Clear();
        _wakeRequests.Clear();
        _deferred.Clear();
        _deferredSwap.Clear();
        _forcedBodies.Clear();
        _lockedBodies.Clear();
        _dampedBodies.Clear();
        _interpolatedBodies.Clear();
        _surfaces.Clear();
        _surfaceList.Clear();
        _bodyEntries = [];
        _staticEntries = [];
        _rolesChanged = true;
        _syncedTransformsVersion = long.MinValue;
    }
}
