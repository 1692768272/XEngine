// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using BepuPhysics;
using BepuPhysics.Collidables;

using BepuUtilities;

using XEngine.Runtime;
using XEngine.Vector;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

// The link between the component and its body in the simulation. A registered rigidbody may have no body: before the
// first flush, and always while it is static, because static geometry is not made of bodies. Values then live in
// _state, and a body that is created takes them from there.
public sealed partial class Rigidbody3D
{
    [Flags]
    private enum BodyParts
    {
        None = 0,
        Shape = 1,
        Mass = 2,
        Collidable = 4,
        Activity = 8,
        Locks = 16,
        MotionType = 32,
        All = Shape | Mass | Collidable | Activity | Locks,
    }

    private struct BodyState
    {
        public RigidPose Pose;
        public NVector3 LinearVelocity, AngularVelocity;

        // Collected for the next step. Always kept here; the simulation gets them right before it runs.
        public NVector3 Force, Torque;
    }

    /// <summary>
    /// How precisely a sweep finds the time of impact, in seconds. With the simulation's default of a millisecond a
    /// body at 300 m/s is found up to 30 cm inside of what it hit.
    /// </summary>
    private const float MinimumSweepStep = 1e-5f;

    private static readonly BodyHandle s_noBody = new(-1);
    private static readonly ConstraintHandle s_noConstraint = new(-1);

    private PhysicsWorld? _world;
    private BodyHandle _handle = s_noBody;
    private ConstraintHandle _axisLock = s_noConstraint;
    private BodyState _state = new() { Pose = RigidPose.Identity };
    private BuiltShape _shape;
    private MassProperties _massProperties;
    private BodyParts _changes;
    private bool _isQueued, _isForced, _integrateInSubsteps;
    private MotionType _appliedMotionType;

    private readonly List<Collider> _colliders = [];
    private readonly List<IBodyListener> _listeners = [];

    /// <summary>The surface of colliders without a material. One object for the lifetime of the component.</summary>
    internal SurfaceValues Surface { get; } = new();

    /// <summary>Position in the world's list of bodies.</summary>
    internal int WorldIndex { get; set; } = -1;

    /// <summary>Whether the component is enabled and part of a living world.</summary>
    internal bool IsRegistered => _world is { IsAlive: true };

    /// <summary>Whether there is a body in the simulation right now. Never true for a static rigidbody.</summary>
    internal bool HasBody => _handle.Value >= 0 && IsRegistered;

    /// <summary>The world the component is registered with, or null.</summary>
    internal PhysicsWorld? World => IsRegistered ? _world : null;

    /// <summary>
    /// Gets this rigidbody's body in the <see cref="PhysicsWorld.Simulation"/> of its world, for features this package
    /// does not wrap. False while it has none: disabled, static, or outside of a scene.
    /// </summary>
    /// <param name="body">
    /// Stays valid until the rigidbody is disabled, destroyed or made static. Changes through it do not wake the body.
    /// </param>
    public bool TryGetBody(out BodyReference body)
    {
        World?.Flush();
        body = HasBody ? Body : default;
        return HasBody;
    }

    /// <summary>
    /// The body in the simulation. Only valid while <see cref="HasBody"/>; stays the same until the body is removed,
    /// also when its shape, mass or motion type change.
    /// </summary>
    internal BodyHandle Handle => _handle;

    /// <summary>The value of <see cref="Handle"/>, or -1 without a body.</summary>
    internal int HandleValue => _handle.Value;

    /// <summary>Direct access to the body. Writes through it neither wake nor update bounds.</summary>
    internal BodyReference Body => _world!.Simulation.Bodies[_handle];

    internal IReadOnlyList<Collider> AttachedColliders => _colliders;

    /// <summary>The shape all colliders of the body form together.</summary>
    internal ref readonly BuiltShape Shape => ref _shape;

    /// <summary>The simulated pose, also of a body that is static or not created yet.</summary>
    internal RigidPose PoseNow => HasBody ? Body.Pose : _state.Pose;

    private NVector3 LinearVelocityNow => HasBody ? Body.Velocity.Linear : _state.LinearVelocity;
    private NVector3 AngularVelocityNow => HasBody ? Body.Velocity.Angular : _state.AngularVelocity;

    /// <summary>The mass the simulation uses. The inspector can write any number into the field.</summary>
    private float SafeMass => mass > 1e-6f && float.IsFinite(mass) ? mass : 1e-6f;

    private static bool AllRotationFrozen(RigidbodyConstraints value)
        => (value & RigidbodyConstraints.FreezeRotation) == RigidbodyConstraints.FreezeRotation;

    // ---- Registration ----------------------------------------------------------------------------

    private void Register(PhysicsWorld world)
    {
        if (IsRegistered) return;

        _world = world;
        AdoptTransform();
        _appliedMotionType = motionType;
        if (motionType == MotionType.Static) DropMotion();

        world.RegisterBody(this);
        if (motionType == MotionType.Static) Notify(BodyChange.Created);
        else MarkChanged(BodyParts.All);
        Notify(BodyChange.Registered);
        if (_state.Force != NVector3.Zero || _state.Torque != NVector3.Zero) QueueForces(wake: false);
    }

    private void Unregister()
    {
        RemoveBody();
        _world!.UnregisterBody(this);
        Forget();
    }

    /// <summary>The world ended or was cleared: everything that pointed into it is gone.</summary>
    internal void OnWorldGone()
    {
        Notify(BodyChange.Removed);
        _colliders.Clear();
        Forget();
    }

    private void Forget()
    {
        _world = null;
        _syncedParent = null;
        _handle = s_noBody;
        _axisLock = s_noConstraint;
        _shape = default;
        _changes = BodyParts.None;
        _isQueued = _isForced = false;
        WorldIndex = -1;
        DropMotion();
    }

    private void DropMotion() => _state.LinearVelocity = _state.AngularVelocity = _state.Force = _state.Torque = NVector3.Zero;

    /// <summary>
    /// Takes over the colliders below this object that have no body in between, wherever they are attached now.
    /// </summary>
    private void ClaimChildColliders()
    {
        foreach (Collider collider in GetComponentsInChildren<Collider>())
            if (collider.IsRegistered)
                collider.Attach();
    }

    internal void AddCollider(Collider collider)
    {
        _colliders.Add(collider);
        if (motionType != MotionType.Static) MarkChanged(BodyParts.Shape);
    }

    internal void RemoveCollider(Collider collider)
    {
        _colliders.Remove(collider);
        if (motionType != MotionType.Static) MarkChanged(BodyParts.Shape);
    }

    /// <summary>Has the body's shape and mass rebuilt from its colliders.</summary>
    internal void MarkShapeChanged() => MarkChanged(BodyParts.Shape);

    /// <summary>
    /// Attaches something that has to follow the body's lifetime, such as a joint. It gets no call for a body that
    /// exists already, so check <see cref="HasBody"/>.
    /// </summary>
    internal void AddListener(IBodyListener listener) => _listeners.Add(listener);

    internal void RemoveListener(IBodyListener listener) => _listeners.Remove(listener);

    private void Notify(BodyChange change)
    {
        for (int i = 0; i < _listeners.Count; i++)
            _listeners[i].OnBodyChanged(this, change);
    }

    // ---- Changes ---------------------------------------------------------------------------------

    private void MarkChanged(BodyParts parts)
    {
        if (!IsRegistered) return;
        _changes |= parts;
        if (_isQueued) return;
        _isQueued = true;
        _world!.MarkBodyChanged(this);
    }

    private void ApplyMotionType(MotionType old)
    {
        _appliedMotionType = motionType;
        _state.Force = _state.Torque = NVector3.Zero;
        _world!.MarkRolesChanged();

        if (motionType == MotionType.Static || old == MotionType.Static)
        {
            // What was written until now still counts by the rules of the old type.
            SyncTransformToBody(old);
            if (motionType == MotionType.Static)
            {
                _world.Events.WakeOverlapping(this);
                RemoveBody();
                DropMotion();
                // From now on it is where the Transform is, which may show an older or a smoothed pose.
                Show(_state.Pose);
            }
            else
            {
                MarkChanged(BodyParts.All);
            }
            for (int i = 0; i < _colliders.Count; i++)
                _colliders[i].MarkStaticChanged(motionType == MotionType.Static ? StaticChange.Shape : StaticChange.Remove);
            // Joints move between the body and an anchor. A body that is still to be created reports itself.
            if (motionType == MotionType.Static) Notify(BodyChange.Created);
        }
        else
        {
            MarkChanged(BodyParts.MotionType | BodyParts.Mass | BodyParts.Locks);
        }
    }

    /// <summary>Takes the body out of the simulation and keeps its state.</summary>
    private void RemoveBody()
    {
        if (HasBody)
        {
            BodyReference body = Body;
            _state.Pose = body.Pose;
            _state.LinearVelocity = body.Velocity.Linear;
            _state.AngularVelocity = body.Velocity.Angular;
            Notify(BodyChange.Removed);
            _world!.RetireBody(_handle, _shape);
        }
        else
        {
            Notify(BodyChange.Removed);
        }
        _handle = s_noBody;
        _axisLock = s_noConstraint;
        _shape = default;
        _changes = BodyParts.None;
    }

    /// <summary>Carries out the collected changes. Called by the world between steps.</summary>
    internal void FlushBody(PhysicsWorld world, ShapeBuilder builder)
    {
        // The object moved to another scene since it asked for this.
        if (!ReferenceEquals(world, _world)) return;
        _isQueued = false;
        BodyParts changes = _changes;
        _changes = BodyParts.None;
        if (!IsRegistered || motionType == MotionType.Static) return;

        bool isNew = !HasBody;
        if (isNew) changes = BodyParts.All;

        BuiltShape oldShape = _shape;
        if ((changes & BodyParts.Shape) != 0)
        {
            builder.Begin(isStatic: false);
            for (int i = 0; i < _colliders.Count; i++)
                builder.Add(_colliders[i].Binding, _colliders[i].GetPlacementInBody(this));
            _shape = builder.Finish();
            _massProperties = builder.Mass;
            changes |= BodyParts.Mass | BodyParts.Collidable;
        }

        BodyChange notice = BodyChange.None;
        if (isNew)
        {
            CreateBody();
            notice = BodyChange.Created;
        }
        else
        {
            if ((changes & BodyParts.MotionType) != 0)
            {
                // The simulation drops constraints of a body that turns kinematic by itself, this one included.
                _world!.RemoveConstraint(ref _axisLock);
                notice |= BodyChange.MotionType;
            }
            if ((changes & BodyParts.Shape) != 0)
            {
                Body.SetShape(_shape.Root);
                _world!.RestartActivityAround(_handle);
            }
            if ((changes & BodyParts.Collidable) != 0) WriteCollidable();
            if ((changes & BodyParts.Mass) != 0)
            {
                if ((changes & BodyParts.MotionType) != 0) Body.SetLocalInertia(ComputeLocalInertia());
                else SetInertia(ComputeLocalInertia());
                notice |= BodyChange.Mass;
            }
            if ((changes & BodyParts.Activity) != 0) WriteActivity();
            if ((changes & BodyParts.Shape) != 0) _world!.ReleaseShape(oldShape);
        }

        if ((changes & BodyParts.Shape) != 0 || isNew) WriteEntry();
        if ((changes & BodyParts.Locks) != 0) WriteAxisLock();
        if (notice != BodyChange.None) Notify(notice);
    }

    private void CreateBody()
    {
        CollidableDescription collidable = default;
        collidable.Shape = _shape.Root;
        var description = new BodyDescription
        {
            Pose = _state.Pose,
            Velocity = new BodyVelocity(_state.LinearVelocity, _state.AngularVelocity),
            LocalInertia = ComputeLocalInertia(),
            Collidable = collidable,
            Activity = DescribeActivity(),
        };
        _handle = _world!.AddBody(description);
        WriteCollidable();
        WriteForceSettings();
    }

    /// <summary>
    /// Inertia about the origin of the object, which is where the body turns around: like in the built-in physics the
    /// centre of mass is always there, wherever the colliders are.
    /// </summary>
    private BodyInertia ComputeLocalInertia()
    {
        if (motionType != MotionType.Dynamic) return default;

        BodyInertia inertia;
        inertia.InverseMass = 1f / SafeMass;
        // The solver treats a zero tensor as infinite, which locks the rotation without a constraint.
        inertia.InverseInertiaTensor = AllRotationFrozen(constraints) ? default : _massProperties.InverseInertia(SafeMass);
        return inertia;
    }

    // Written directly, which unlike a switch between dynamic and kinematic does not wake the body.
    private void SetInertia(in BodyInertia inertia)
    {
        BodyReference body = Body;
        body.LocalInertia = inertia;
    }

    private void WriteCollidable()
    {
        ref Collidable collidable = ref Body.Collidable;
        float margin = ContactTuning.ContactMargin(_shape.SmallestHalfExtent);
        // The narrow phase shortens it again, except against other triangles.
        float reach = _shape.HasTriangles ? float.MaxValue : margin;
        collidable.MinimumSpeculativeMargin = 0f;
        switch (collisionDetection)
        {
            case CollisionDetectionMode.Continuous:
            case CollisionDetectionMode.ContinuousDynamic:
                collidable.MaximumSpeculativeMargin = reach;
                collidable.Continuity = ContinuousDetection.Continuous(MinimumSweepStep, MinimumSweepStep);
                break;

            case CollisionDetectionMode.ContinuousSpeculative:
                collidable.MaximumSpeculativeMargin = float.MaxValue;
                collidable.Continuity = ContinuousDetection.Passive;
                break;

            default:
                collidable.MaximumSpeculativeMargin = reach;
                collidable.Continuity = ContinuousDetection.Discrete;
                break;
        }

        ref CollidableEntry entry = ref _world!.BodyEntry(_handle);
        entry.ContactMargin = margin;
        entry.HasTriangles = _shape.HasTriangles;
        entry.Speculative = collisionDetection == CollisionDetectionMode.ContinuousSpeculative;
    }

    private void WriteEntry()
    {
        ref CollidableEntry entry = ref _world!.BodyEntry(_handle);
        entry.BodyId = InstanceID;
        entry.Single = _shape.Owner;
        entry.Children = _shape.Bindings;
        entry.Summarize();
    }

    /// <summary>Refreshes what contact callbacks know about the body after a collider's property changed.</summary>
    internal void SummarizeEntry()
    {
        if (HasBody) _world!.BodyEntry(_handle).Summarize();
    }

    private BodyActivityDescription DescribeActivity()
    {
        // The simulation compares squared speeds. Nothing is slower than a negative threshold, so 0 means never.
        static float Squared(float threshold) => threshold > 0f ? threshold * threshold : -1f;

        float steps = MathF.Ceiling(deactivationTime / Time.FixedDeltaTime);
        ushort count = steps >= 1f ? (ushort)MathF.Min(steps, ushort.MaxValue) : (ushort)1;
        return new BodyActivityDescription(Squared(linearSleepThreshold), Squared(angularSleepThreshold), count);
    }

    private void WriteActivity()
    {
        BodyActivityDescription description = DescribeActivity();
        ref BodyActivity activity = ref Body.Activity;
        activity.SleepThreshold = description.SleepThreshold;
        activity.AngularSleepThreshold = description.AngularSleepThreshold;
        activity.MinimumTimestepsUnderThreshold = description.MinimumTimestepCountUnderThreshold;
    }

    /// <summary>
    /// The time until sleep is counted in steps, whose length just changed by <paramref name="factor"/>. The part of the
    /// time that has passed stays the same.
    /// </summary>
    internal void RescaleActivity(float factor)
    {
        if (!HasBody) return;
        WriteActivity();
        ref BodyActivity activity = ref Body.Activity;
        activity.TimestepsUnderThresholdCount = (ushort)MathF.Min(activity.TimestepsUnderThresholdCount / factor, activity.MinimumTimestepsUnderThreshold);
    }

    private void WriteForceSettings()
    {
        ref BodyForces forces = ref _world!.ForcesOf(_handle);
        forces.GravityScale = useGravity ? 1f : 0f;
        forces.Gyroscopic = enableGyroscopicForces ? 1f : 0f;
    }

    private void WriteAxisLock()
    {
        // A fully frozen rotation is in the inertia already, and there a constraint would divide by zero.
        AxisLock description = LockedAxes(constraints);
        if (AllRotationFrozen(constraints)) description.Angular = NVector3.Zero;

        bool wanted = motionType == MotionType.Dynamic
                      && (_integrateInSubsteps || description.Linear != NVector3.Zero || description.Angular != NVector3.Zero);
        if (!wanted)
        {
            if (_axisLock.Value >= 0) _world!.RemoveConstraint(ref _axisLock);
            // Without the constraint nothing else would wake a body that just lost a lock.
            WakeNow();
        }
        else if (_axisLock.Value >= 0)
        {
            _world!.UpdateConstraint(_axisLock, description, wake: true);
        }
        else
        {
            _axisLock = _world!.AddConstraint(_handle, description);
        }
    }

    private static AxisLock LockedAxes(RigidbodyConstraints value)
    {
        static float Has(RigidbodyConstraints value, RigidbodyConstraints flag) => (value & flag) != 0 ? 1f : 0f;
        return new AxisLock
        {
            Linear = new NVector3(
                Has(value, RigidbodyConstraints.FreezePositionX), Has(value, RigidbodyConstraints.FreezePositionY), Has(value, RigidbodyConstraints.FreezePositionZ)),
            Angular = new NVector3(
                Has(value, RigidbodyConstraints.FreezeRotationX), Has(value, RigidbodyConstraints.FreezeRotationY), Has(value, RigidbodyConstraints.FreezeRotationZ)),
        };
    }

    private void ReadSurface()
    {
        Surface.Friction = MathF.Max(0f, friction);
        Surface.Restitution = Math.Clamp(restitution, 0f, 1f);
    }

    // ---- Mass ------------------------------------------------------------------------------------

    /// <summary>Mass and inertia as of now, without waiting for the next step.</summary>
    private BodyInertia LocalInertiaNow
    {
        get
        {
            if (_changes != BodyParts.None) _world?.Flush();
            return HasBody ? Body.LocalInertia : default;
        }
    }

    /// <summary>
    /// The inverse inertia tensor in world space. Zero for bodies that do not turn, including kinematic and static ones.
    /// </summary>
    internal void GetWorldInverseInertia(out Symmetric3x3 inverseInertia)
    {
        Symmetric3x3 local = LocalInertiaNow.InverseInertiaTensor;
        PoseIntegration.RotateInverseInertia(local, PoseNow.Orientation, out inverseInertia);
    }

    /// <summary>1 / mass, or 0 for a body that cannot be pushed.</summary>
    internal float InverseMass => IsRegistered && motionType == MotionType.Dynamic ? 1f / SafeMass : 0f;

    // ---- Motion ----------------------------------------------------------------------------------

    private void WriteVelocity(NVector3 linear, NVector3 angular, bool wake)
    {
        if (motionType == MotionType.Static) return;
        if (!HasBody)
        {
            _state.LinearVelocity = linear;
            _state.AngularVelocity = angular;
            return;
        }

        if (wake) _world!.Wake(this);
        Body.Velocity = new BodyVelocity(linear, angular);
    }

    private void ChangeVelocity(NVector3 linear, NVector3 angular)
    {
        WriteVelocity(LinearVelocityNow + linear, AngularVelocityNow + angular, wake: true);
    }

    /// <summary>Puts the collected force and torque on the list for the next step.</summary>
    private void QueueForces(bool wake)
    {
        if (!IsRegistered) return;
        if (!_isForced)
        {
            _isForced = true;
            _world!.MarkForced(this);
        }
        if (wake && HasBody) _world!.Wake(this);
    }

    /// <summary>
    /// Adds a force and a torque about the origin that act through the next step, like <see cref="AddForceAtPosition"/>.
    /// For forces that are there as long as the body rests, such as those of a suspension: they do not wake it or keep it
    /// awake.
    /// </summary>
    internal void AddRestingForce(NVector3 force, NVector3 torque)
    {
        if (motionType != MotionType.Dynamic) return;
        _state.Force += force;
        _state.Torque += torque;
        QueueForces(wake: false);
    }

    /// <summary>Hands the collected forces to the simulation. Called right before it runs.</summary>
    internal void WriteForces()
    {
        if (!HasBody) return;
        ref BodyForces forces = ref _world!.ForcesOf(_handle);
        forces.Force = _state.Force;
        forces.Torque = _state.Torque;
    }

    /// <summary>Called after the step the forces acted in.</summary>
    internal void ClearForces()
    {
        // A force that arrived while the simulation ran belongs to the next step.
        if (HasBody)
        {
            ref BodyForces forces = ref _world!.ForcesOf(_handle);
            _state.Force -= forces.Force;
            _state.Torque -= forces.Torque;
            forces.Force = forces.Torque = NVector3.Zero;
        }
        else
        {
            _state.Force = _state.Torque = NVector3.Zero;
        }

        _isForced = false;
        if (_state.Force != NVector3.Zero || _state.Torque != NVector3.Zero) QueueForces(wake: false);
    }

    internal void WakeNow()
    {
        if (!HasBody) return;
        BodyReference body = Body;
        if (body.Awake) _world!.RestartActivity(_handle);
        else body.Awake = true;
    }

    /// <summary>Zeroes the frozen parts of the velocity.</summary>
    internal void ClearLockedVelocity()
    {
        if (!HasBody) return;
        AxisLock locked = LockedAxes(constraints);
        ref BodyVelocity velocity = ref Body.Velocity;
        velocity.Linear *= NVector3.One - locked.Linear;
        velocity.Angular *= NVector3.One - locked.Angular;
    }

    /// <summary>Damping counts once per step, however many substeps there are, and after the pose has moved.</summary>
    internal void ApplyDamping()
    {
        if (!HasBody) return;
        BodyReference body = Body;
        if (!body.Awake) return;
        body.Velocity.Linear *= 1f - linearDamping;
        body.Velocity.Angular *= 1f - angularDamping;
    }

    /// <summary>
    /// The pose at the point the solver has reached. Inside <see cref="PhysicsWorld.PreSubStep"/> the simulation's own
    /// pose lags one substep behind the velocity, because it moves bodies at the start of the next substep.
    /// </summary>
    internal RigidPose SubstepPose
    {
        get
        {
            if (!HasBody || _world!.CurrentSubstep <= 0) return PoseNow;
            BodyReference body = Body;
            // Bodies without constraints are moved after the solver, for all substeps at once.
            bool isInSolver = body.Constraints.Count > 0;
            float elapsed = _world.SubstepDuration * (isInSolver ? 1 : _world.CurrentSubstep);
            PoseIntegration.Integrate(body.Pose, body.Velocity, elapsed, out RigidPose predicted);
            return predicted;
        }
    }

    // ---- Collision events -------------------------------------------------------------------------

    /// <summary>Whether game code listens to <see cref="BeginCollide"/> or <see cref="EndCollide"/>.</summary>
    internal bool HasCollideSubscribers => _beginCollide != null || _endCollide != null;

    private void RefreshListeners()
    {
        for (int i = 0; i < _colliders.Count; i++)
            _colliders[i].RefreshListeners();
    }

    internal void RaiseBeginCollide(Rigidbody3D other, in ContactInfo info)
    {
        if (_beginCollide == null || IsDisposed) return;
        try { _beginCollide(other, info); }
        catch (Exception ex) { Debug.LogError($"[{Name}/{nameof(Rigidbody3D)}] {nameof(BeginCollide)} threw: {ex.Message}\n{ex.StackTrace}"); }
    }

    internal void RaiseEndCollide(Rigidbody3D other)
    {
        if (_endCollide == null || IsDisposed) return;
        try { _endCollide(other); }
        catch (Exception ex) { Debug.LogError($"[{Name}/{nameof(Rigidbody3D)}] {nameof(EndCollide)} threw: {ex.Message}\n{ex.StackTrace}"); }
    }
}
