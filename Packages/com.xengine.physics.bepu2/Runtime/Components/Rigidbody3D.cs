// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using BepuPhysics;
using BepuPhysics.Collidables;

using BepuUtilities;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Puts a GameObject, and the colliders on it and below it, under the control of the Bepu simulation.
/// </summary>
/// <remarks>
/// Values can be set at any time, also before the component is enabled and from physics callbacks. The simulation
/// takes them over before its next step.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Rigidbody")]
[LabelText("Rigidbody (Bepu2)")]
[ComponentIcon("\uf1b2")] // Cube
public sealed partial class Rigidbody3D : MonoBehaviour
{
    [SerializeField] private MotionType motionType = MotionType.Dynamic;

    // Only so that data converted from very old scenes keeps its setting: MigrateSpeculativeFlag folds it into
    // collisionDetection and clears it.
    [SerializeField] private bool isSpeculative;
    [SerializeField] private CollisionDetectionMode collisionDetection = CollisionDetectionMode.Discrete;
    [SerializeField] private bool useGravity = true;
    [SerializeField] private bool enableGyroscopicForces = false;
    [SerializeField] private float mass = 1;
    [SerializeField] private float linearDamping = 0.0f;
    [SerializeField] private float angularDamping = 0.0f;
    [SerializeField] private float friction = 0.2f;
    [SerializeField] private float restitution = 0;
    [SerializeField] private float deactivationTime = 1.0f;
    [SerializeField] private float linearSleepThreshold = 0.1f;
    [SerializeField] private float angularSleepThreshold = 0.1f;
    [SerializeField] private RigidbodyConstraints constraints = RigidbodyConstraints.None;
    [SerializeField] private RigidbodyInterpolation interpolation = RigidbodyInterpolation.None;

    /// <summary>
    /// How this body participates in the simulation: <see cref="MotionType.Dynamic"/>,
    /// <see cref="MotionType.Kinematic"/>, or <see cref="MotionType.Static"/>.
    /// </summary>
    /// <remarks>
    /// Changing it drops queued forces. A body that becomes static also loses its velocity and its joints hold on to
    /// the place where it stands.
    /// </remarks>
    public MotionType MotionType
    {
        get => motionType;
        set
        {
            if (motionType == value) return;
            MotionType old = motionType;
            motionType = value;
            if (IsRegistered) ApplyMotionType(old);
        }
    }

    /// <summary>
    /// Gets or sets how hard this body works to avoid passing through obstacles within one step.
    /// </summary>
    /// <remarks>
    /// <see cref="CollisionDetectionMode.Continuous"/> and <see cref="CollisionDetectionMode.ContinuousDynamic"/> sweep
    /// the body against everything it meets. <see cref="CollisionDetectionMode.ContinuousSpeculative"/> is cheaper: it
    /// predicts contacts as far ahead as the body moves once it is faster than
    /// <see cref="PhysicsWorld.SweepVelocityThreshold"/>.
    /// </remarks>
    public CollisionDetectionMode CollisionDetectionMode
    {
        get => collisionDetection;
        set
        {
            collisionDetection = value;
            MarkChanged(BodyParts.Collidable);
        }
    }

    /// <summary>
    /// Gets or sets a value indicating whether speculative contacts are enabled.
    /// </summary>
    /// <remarks>
    /// A view over <see cref="CollisionDetectionMode"/>: true for every mode but
    /// <see cref="CollisionDetectionMode.Discrete"/>, and setting it selects
    /// <see cref="CollisionDetectionMode.ContinuousSpeculative"/>.
    /// </remarks>
    public bool EnableSpeculativeContacts
    {
        get => collisionDetection != CollisionDetectionMode.Discrete;
        set => CollisionDetectionMode = value
            ? CollisionDetectionMode.ContinuousSpeculative
            : CollisionDetectionMode.Discrete;
    }

    private void MigrateSpeculativeFlag()
    {
        if (!isSpeculative) return;

        // Only when the mode is still at its default, so an explicit mode is not overwritten by the legacy flag.
        if (collisionDetection == CollisionDetectionMode.Discrete)
            collisionDetection = CollisionDetectionMode.ContinuousSpeculative;

        isSpeculative = false;
    }

    /// <summary>
    /// Gets or sets a value indicating whether this Rigidbody3D is affected by gravity.
    /// </summary>
    public bool AffectedByGravity
    {
        get => useGravity;
        set
        {
            if (useGravity == value) return;
            useGravity = value;
            if (!IsRegistered) return;
            _world!.MarkRolesChanged();
            if (HasBody) WriteForceSettings();
            // A sleeping body without gravity would keep hanging where it is.
            if (value) WakeUp();
        }
    }

    /// <inheritdoc cref="AffectedByGravity"/>
    /// <remarks>Alias for <see cref="AffectedByGravity"/>.</remarks>
    public bool UseGravity
    {
        get => AffectedByGravity;
        set => AffectedByGravity = value;
    }

    /// <summary>
    /// Gets or sets whether this body is moved by scripts rather than by the simulation.
    /// </summary>
    /// <remarks>
    /// A boolean spelling of <see cref="MotionType"/>, which has a third state this boolean cannot
    /// express. Clearing it returns the body to <see cref="MotionType.Dynamic"/>, so it will not turn a
    /// <see cref="MotionType.Static"/> body kinematic and back again — read <see cref="MotionType"/>
    /// directly if the distinction matters.
    /// </remarks>
    public bool IsKinematic
    {
        get => motionType == MotionType.Kinematic;
        set => MotionType = value ? MotionType.Kinematic : MotionType.Dynamic;
    }

    /// <summary>
    /// Gets or sets the mass of this Rigidbody3D.
    /// </summary>
    /// <exception cref="ArgumentException">If the value is zero, negative or not finite.</exception>
    public float Mass
    {
        get => mass;
        set
        {
            if (!(value > 0f) || !float.IsFinite(value))
                throw new ArgumentException("Mass can not be zero or negative.", nameof(value));

            mass = value;
            MarkChanged(BodyParts.Mass);
        }
    }

    /// <summary>
    /// Gets or sets the friction of this Rigidbody3D. Used by its colliders that have no material.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">If the value is outside 0 to 1.</exception>
    public float Friction
    {
        get => friction;
        set
        {
            if (!(value >= 0f && value <= 1f))
                throw new ArgumentOutOfRangeException(nameof(value), "Friction must be between 0 and 1.");

            friction = value;
            Surface.Friction = value;
        }
    }

    /// <summary>
    /// Gets or sets the restitution of this Rigidbody3D. Used by its colliders that have no material.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">If the value is outside 0 to 1.</exception>
    public float Restitution
    {
        get => restitution;
        set
        {
            if (!(value >= 0f && value <= 1f))
                throw new ArgumentOutOfRangeException(nameof(value), "Restitution must be between 0 and 1.");

            restitution = value;
            Surface.Restitution = value;
        }
    }

    /// <summary>
    /// Gets or sets the linear damping of this Rigidbody3D: the part of the velocity it loses in every fixed step,
    /// from 0 to 1.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">If the value is outside 0 to 1.</exception>
    public float LinearDamping
    {
        get => linearDamping;
        set
        {
            if (!(value >= 0f && value <= 1f))
                throw new ArgumentOutOfRangeException(nameof(value), "Linear damping must be between 0 and 1.");

            linearDamping = value;
            if (IsRegistered) _world!.MarkRolesChanged();
        }
    }

    /// <summary>
    /// Gets or sets the angular damping of this Rigidbody3D: the part of the angular velocity it loses in every fixed
    /// step, from 0 to 1.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">If the value is outside 0 to 1.</exception>
    public float AngularDamping
    {
        get => angularDamping;
        set
        {
            if (!(value >= 0f && value <= 1f))
                throw new ArgumentOutOfRangeException(nameof(value), "Angular damping must be between 0 and 1.");

            angularDamping = value;
            if (IsRegistered) _world!.MarkRolesChanged();
        }
    }

    /// <inheritdoc cref="LinearDamping"/>
    /// <remarks>Alias for <see cref="LinearDamping"/>.</remarks>
    public float Drag
    {
        get => LinearDamping;
        set => LinearDamping = value;
    }

    /// <inheritdoc cref="AngularDamping"/>
    /// <remarks>Alias for <see cref="AngularDamping"/>.</remarks>
    public float AngularDrag
    {
        get => AngularDamping;
        set => AngularDamping = value;
    }

    /// <summary>
    /// Gets or sets whether gyroscopic forces are enabled for this Rigidbody3D.
    /// Useful for spinning objects with high inertia anisotropy (like propellers).
    /// </summary>
    public bool EnableGyroscopicForces
    {
        get => enableGyroscopicForces;
        set
        {
            enableGyroscopicForces = value;
            if (!IsRegistered) return;
            _world!.MarkRolesChanged();
            if (HasBody) WriteForceSettings();
        }
    }

    /// <summary>
    /// Gets or sets the deactivation time in seconds.
    /// The body sleeps if velocity stays below threshold for this duration.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Thrown if the value is negative.</exception>
    public float DeactivationTime
    {
        get => deactivationTime;
        set
        {
            if (!(value >= 0f))
                throw new ArgumentOutOfRangeException(nameof(value), "Deactivation time can not be negative.");

            deactivationTime = value;
            MarkChanged(BodyParts.Activity);
        }
    }

    /// <summary>
    /// Gets or sets the linear velocity threshold for sleeping. At 0 the body never falls asleep.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Thrown if the value is negative.</exception>
    public float LinearSleepThreshold
    {
        get => linearSleepThreshold;
        set
        {
            if (!(value >= 0f))
                throw new ArgumentOutOfRangeException(nameof(value), "Sleep threshold can not be negative.");

            linearSleepThreshold = value;
            MarkChanged(BodyParts.Activity);
        }
    }

    /// <summary>
    /// Gets or sets the angular velocity threshold for sleeping (radians/second). At 0 the body never falls asleep.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Thrown if the value is negative.</exception>
    public float AngularSleepThreshold
    {
        get => angularSleepThreshold;
        set
        {
            if (!(value >= 0f))
                throw new ArgumentOutOfRangeException(nameof(value), "Sleep threshold can not be negative.");

            angularSleepThreshold = value;
            MarkChanged(BodyParts.Activity);
        }
    }

    /// <summary>
    /// Gets or sets the world-space axes this body may not move along.
    /// </summary>
    /// <remarks>
    /// A frozen axis holds against every source of motion — gravity, forces, contacts, joints, and
    /// velocity assigned directly — rather than being a force that competes with them.
    /// </remarks>
    public RigidbodyConstraints Constraints
    {
        get => constraints;
        set
        {
            if (constraints == value) return;
            constraints = value;
            if (!IsRegistered) return;
            _world!.MarkRolesChanged();
            MarkChanged(BodyParts.Mass | BodyParts.Locks);
        }
    }

    /// <summary>
    /// Gets or sets how the Transform is smoothed between fixed physics steps.
    /// </summary>
    public RigidbodyInterpolation Interpolation
    {
        get => interpolation;
        set
        {
            if (interpolation == value) return;
            interpolation = value;
            // Whatever history was collected belongs to the old mode, and interpolating out of a stale
            // pair would slide the body backwards for one frame.
            DropPoseHistory();
            if (IsRegistered) _world!.MarkRolesChanged();
        }
    }

    /// <summary>
    /// Whether the solver moves this body once per substep even when nothing touches it. Off by default: a free body
    /// is integrated after the solver, in the same number of parts but without seeing what
    /// <see cref="PhysicsWorld.PreSubStep"/> does to its velocity in between. Turn it on for bodies whose forces are
    /// computed there. Not serialized.
    /// </summary>
    public bool IntegrateInSubsteps
    {
        get => _integrateInSubsteps;
        set
        {
            if (_integrateInSubsteps == value) return;
            _integrateInSubsteps = value;
            MarkChanged(BodyParts.Locks);
        }
    }

    /// <summary>
    /// Gets whether this Rigidbody3D is currently active (not sleeping).
    /// </summary>
    public bool IsActive => HasBody ? Body.Awake : IsRegistered && motionType != MotionType.Static;

    /// <summary>
    /// Gets or sets the Linear Velocity of this Rigidbody3D. A velocity other than zero wakes the body; static bodies
    /// have none.
    /// </summary>
    public Float3 LinearVelocity
    {
        get => (HasBody ? Body.Velocity.Linear : _state.LinearVelocity).ToEngine();
        set
        {
            if (CheckInput(value, nameof(LinearVelocity))) WriteVelocity(value.ToNumerics(), AngularVelocityNow, wake: !value.Equals(Float3.Zero));
        }
    }

    /// <inheritdoc cref="LinearVelocity"/>
    /// <remarks>Alias for <see cref="LinearVelocity"/>.</remarks>
    public Float3 Velocity
    {
        get => LinearVelocity;
        set => LinearVelocity = value;
    }

    /// <summary>
    /// Gets or sets the Angular Velocity of this Rigidbody3D, in radians per second around the world axes.
    /// </summary>
    public Float3 AngularVelocity
    {
        get => AngularVelocityNow.ToEngine();
        set
        {
            if (CheckInput(value, nameof(AngularVelocity))) WriteVelocity(LinearVelocityNow, value.ToNumerics(), wake: !value.Equals(Float3.Zero));
        }
    }

    /// <summary>
    /// Gets or sets the torque that acts on this Rigidbody3D during the next step. It starts at zero again after it.
    /// </summary>
    public Float3 Torque
    {
        get => _state.Torque.ToEngine();
        set
        {
            if (!CheckInput(value, nameof(Torque)) || motionType != MotionType.Dynamic) return;
            _state.Torque = value.ToNumerics();
            QueueForces(_state.Torque != NVector3.Zero);
        }
    }

    /// <summary>
    /// Information about a collision contact.
    /// </summary>
    public struct ContactInfo
    {
        /// <summary>The first contact point, in world space.</summary>
        public Float3 Point;

        /// <summary>Surface normal at <see cref="Point"/>, from the other rigidbody towards this one.</summary>
        public Float3 Normal;

        /// <summary>Size of the impulse that acted in the last substep.</summary>
        public float ImpulseMagnitude;
    }

    private Action<Rigidbody3D, ContactInfo>? _beginCollide;
    private Action<Rigidbody3D>? _endCollide;

    /// <summary>
    /// Event triggered when a collider of this rigidbody begins touching one of another rigidbody, once per pair of
    /// colliders and after the step.
    /// </summary>
    public event Action<Rigidbody3D, ContactInfo>? BeginCollide
    {
        add
        {
            _beginCollide += value;
            RefreshListeners();
        }
        remove
        {
            _beginCollide -= value;
            RefreshListeners();
        }
    }

    /// <summary>
    /// Event triggered when a collider of this rigidbody stops touching one of another rigidbody, also because either
    /// was disabled.
    /// </summary>
    public event Action<Rigidbody3D>? EndCollide
    {
        add
        {
            _endCollide += value;
            RefreshListeners();
        }
        remove
        {
            _endCollide -= value;
            RefreshListeners();
        }
    }

    public override void OnValidate()
    {
        MigrateSpeculativeFlag();
        ReadSurface();
        if (!IsRegistered) return;

        // The inspector writes fields, not properties, so anything may have changed.
        if (motionType != _appliedMotionType) ApplyMotionType(_appliedMotionType);
        DropPoseHistory();
        _world!.MarkRolesChanged();
        MarkChanged(BodyParts.All);
        for (int i = 0; i < _colliders.Count; i++)
            _colliders[i].MarkStaticChanged(StaticChange.Shape);
    }

    public override void OnEnable()
    {
        MigrateSpeculativeFlag();
        ReadSurface();
        Register(PhysicsWorld.Of(GameObject.Scene!));
        ClaimChildColliders();
    }

    public override void OnDisable()
    {
        if (!IsRegistered) return;

        // Without this body the colliders are geometry of a body further up, or static.
        while (_colliders.Count > 0)
            _colliders[^1].Attach(except: this);
        Unregister();
    }

    /// <summary>
    /// Copies the simulated pose to the Transform. Runs before scripts see the frame only if this component was enabled
    /// before theirs.
    /// </summary>
    public override void Update()
    {
        // First, or what a script wrote since the last step would be overwritten.
        SyncTransformToBody();
        if (HasBody) Show(ResolvePresentationPose());
        // A new body gets its place from a script, but is simulated only from the next step on.
        else if (IsRegistered && motionType != MotionType.Static) Show(_state.Pose);
    }

    public override void DrawGizmos() { }

    /// <summary>Applies a force that acts through the whole next step. Same as <see cref="ForceMode.Force"/>.</summary>
    public void AddForce(Float3 force) => AddForce(force, ForceMode.Force);

    /// <summary>
    /// Applies a linear effect to the body, interpreted according to <paramref name="mode"/>.
    /// </summary>
    /// <remarks>
    /// The instant modes change velocity here and now, the continuous ones are collected and act during the next step.
    /// All of them wake the body. Ignored for non-dynamic bodies, which the simulation moves rather than pushes.
    /// </remarks>
    public void AddForce(Float3 force, ForceMode mode)
    {
        if (motionType != MotionType.Dynamic || !CheckInput(force, nameof(AddForce))) return;

        NVector3 value = force.ToNumerics();
        switch (mode)
        {
            case ForceMode.Force:
                _state.Force += value;
                QueueForces(wake: value != NVector3.Zero);
                break;

            case ForceMode.Acceleration:
                _state.Force += value * SafeMass;
                QueueForces(wake: value != NVector3.Zero);
                break;

            case ForceMode.Impulse:
                ChangeVelocity(value / SafeMass, NVector3.Zero);
                break;

            case ForceMode.VelocityChange:
                ChangeVelocity(value, NVector3.Zero);
                break;
        }
    }

    /// <summary>Applies a force at a point in world space through the whole next step.</summary>
    public void AddForceAtPosition(Float3 force, Float3 worldPosition)
    {
        if (motionType != MotionType.Dynamic || !CheckInput(force, nameof(AddForceAtPosition)) || !CheckInput(worldPosition, nameof(AddForceAtPosition))) return;

        NVector3 value = force.ToNumerics();
        _state.Force += value;
        _state.Torque += NVector3.Cross(worldPosition.ToNumerics() - PoseNow.Position, value);
        QueueForces(wake: value != NVector3.Zero);
    }

    /// <summary>
    /// Applies a force in this body's local space.
    /// </summary>
    public void AddRelativeForce(Float3 force, ForceMode mode = ForceMode.Force)
        => AddForce(Rotation * force, mode);

    /// <summary>Applies a torque that acts through the whole next step. Same as <see cref="ForceMode.Force"/>.</summary>
    public void AddTorque(Float3 torque) => AddTorque(torque, ForceMode.Force);

    /// <summary>
    /// Applies an angular effect to the body, interpreted according to <paramref name="mode"/>.
    /// </summary>
    /// <remarks>
    /// The angular counterpart of <see cref="AddForce(Float3, ForceMode)"/>, with the inertia tensor
    /// playing the part mass plays there. Has no effect on a body whose rotation is fully frozen by
    /// <see cref="Constraints"/>.
    /// </remarks>
    public void AddTorque(Float3 torque, ForceMode mode)
    {
        if (motionType != MotionType.Dynamic || !CheckInput(torque, nameof(AddTorque))) return;

        NVector3 value = torque.ToNumerics();
        switch (mode)
        {
            case ForceMode.Force:
                _state.Torque += value;
                QueueForces(wake: value != NVector3.Zero);
                break;

            case ForceMode.Acceleration:
                GetWorldInverseInertia(out Symmetric3x3 inverse);
                Symmetric3x3.Invert(inverse, out Symmetric3x3 inertia);
                Symmetric3x3.TransformWithoutOverlap(value, inertia, out NVector3 needed);
                if (!BepuMath.IsFinite(needed)) return; // rotation is frozen
                _state.Torque += needed;
                QueueForces(wake: value != NVector3.Zero);
                break;

            case ForceMode.Impulse:
                ApplyAngularImpulse(torque);
                break;

            case ForceMode.VelocityChange:
                ChangeVelocity(NVector3.Zero, value);
                break;
        }
    }

    /// <summary>
    /// Applies a torque in this body's local space.
    /// </summary>
    public void AddRelativeTorque(Float3 torque, ForceMode mode = ForceMode.Force)
        => AddTorque(Rotation * torque, mode);

    /// <summary>
    /// Sets the activation state of this rigidbody (awake or sleeping).
    /// </summary>
    /// <remarks>
    /// Activation runs per simulation island: a body cannot be woken without waking whatever it is resting on, and it
    /// only falls asleep together with it. Waking takes effect at once. Putting to sleep takes effect in the next step,
    /// and only for a body that is slower than its sleep thresholds, so that a moving body does not freeze in the air.
    /// </remarks>
    public void SetActive(bool active)
    {
        if (!HasBody) return;
        if (active)
        {
            _world!.Wake(this);
            return;
        }

        BodyReference body = Body;
        if (!body.Awake) return;
        ref BodyActivity activity = ref body.Activity;
        if (body.Velocity.Linear.LengthSquared() > activity.SleepThreshold
            || body.Velocity.Angular.LengthSquared() > activity.AngularSleepThreshold) return;
        activity.TimestepsUnderThresholdCount = activity.MinimumTimestepsUnderThreshold;
        activity.SleepCandidate = true;
    }

    /// <summary>
    /// Asks the simulation to stop tracking this body until something disturbs it.
    /// </summary>
    /// <remarks>Convenience name for <c>SetActive(false)</c>, see <see cref="SetActive"/>.</remarks>
    public void Sleep() => SetActive(false);

    /// <summary>
    /// Asks the simulation to resume tracking this body.
    /// </summary>
    /// <remarks>Convenience name for <c>SetActive(true)</c>, see <see cref="SetActive"/>.</remarks>
    public void WakeUp() => SetActive(true);

    /// <summary>
    /// Whether this body is currently asleep.
    /// </summary>
    /// <remarks>
    /// The inverse of <see cref="IsActive"/>. A disabled or static body reads as sleeping,
    /// which is the safer answer of the two for code deciding whether to nudge it.
    /// </remarks>
    public bool IsSleeping() => !IsActive;

    /// <summary>
    /// Gets the velocity at a world space point on this rigidbody.
    /// </summary>
    public Float3 GetPointVelocity(Float3 worldPoint)
        => (LinearVelocityNow + NVector3.Cross(AngularVelocityNow, worldPoint.ToNumerics() - PoseNow.Position)).ToEngine();

    /// <summary>
    /// Gets the center of mass in world space, which is the position of the body.
    /// </summary>
    public Float3 CenterOfMass => Position;

    /// <summary>
    /// Gets the inertia of this rigidbody about its own axes. 0 stands for an axis it cannot turn around.
    /// </summary>
    public Float3 InertiaTensor
    {
        get
        {
            if (!IsRegistered) return Float3.One;
            Symmetric3x3 inverse = LocalInertiaNow.InverseInertiaTensor;
            return new Float3(
                inverse.XX != 0f ? 1f / inverse.XX : 0f,
                inverse.YY != 0f ? 1f / inverse.YY : 0f,
                inverse.ZZ != 0f ? 1f / inverse.ZZ : 0f);
        }
    }

    /// <summary>
    /// Applies an impulse at a position, immediately affecting velocity.
    /// </summary>
    public void ApplyImpulse(Float3 impulse, Float3 worldPosition)
    {
        if (motionType != MotionType.Dynamic || !CheckInput(impulse, nameof(ApplyImpulse)) || !CheckInput(worldPosition, nameof(ApplyImpulse))) return;

        NVector3 value = impulse.ToNumerics();
        GetWorldInverseInertia(out Symmetric3x3 inverseInertia);
        Symmetric3x3.TransformWithoutOverlap(NVector3.Cross(worldPosition.ToNumerics() - PoseNow.Position, value), inverseInertia, out NVector3 angular);
        ChangeVelocity(value / SafeMass, angular);
    }

    /// <summary>
    /// Applies an impulse to the rigidbody, immediately affecting velocity.
    /// </summary>
    public void ApplyImpulse(Float3 impulse) => AddForce(impulse, ForceMode.Impulse);

    /// <summary>
    /// Applies an angular impulse to the rigidbody, immediately affecting angular velocity.
    /// </summary>
    public void ApplyAngularImpulse(Float3 angularImpulse)
    {
        if (motionType != MotionType.Dynamic || !CheckInput(angularImpulse, nameof(ApplyAngularImpulse))) return;

        GetWorldInverseInertia(out Symmetric3x3 inverseInertia);
        Symmetric3x3.TransformWithoutOverlap(angularImpulse.ToNumerics(), inverseInertia, out NVector3 angular);
        ChangeVelocity(NVector3.Zero, angular);
    }

    /// <summary>
    /// Gets or sets the simulated position, bypassing the Transform.
    /// </summary>
    /// <remarks>
    /// Reading it gives the pose the solver last produced, which is
    /// not the same as <c>Transform.Position</c> while <see cref="Interpolation"/> is smoothing. Writing
    /// it is a teleport, so it discards interpolation history rather than drawing the body sliding along
    /// a path it never took.
    /// </remarks>
    public Float3 Position
    {
        get => IsRegistered ? PoseNow.Position.ToEngine() : Transform.Position;
        set => MovePosition(value);
    }

    /// <summary>
    /// Gets or sets the simulated rotation, bypassing the Transform.
    /// </summary>
    /// <remarks>See <see cref="Position"/> for why this is not the
    /// same as reading the Transform.</remarks>
    public Quaternion Rotation
    {
        get => IsRegistered ? PoseNow.Orientation.ToEngine() : Transform.Rotation;
        set => MoveRotation(value);
    }

    /// <summary>
    /// Moves the rigidbody to a new position (teleport).
    /// </summary>
    public void MovePosition(Float3 position)
    {
        if (!IsRegistered || !CheckInput(position, nameof(Position))) return;
        // What the Transform still asks for is older than this call.
        SyncTransformToBody();
        _blendsPosition = false;
        MoveTo(new RigidPose(position.ToNumerics(), PoseNow.Orientation));
    }

    /// <summary>
    /// Rotates the rigidbody to a new rotation (teleport).
    /// </summary>
    public void MoveRotation(Quaternion rotation)
    {
        if (!IsRegistered) return;
        SyncTransformToBody();
        _blendsRotation = false;
        MoveTo(new RigidPose(PoseNow.Position, rotation.ToNumerics()));
    }

    private void MoveTo(in RigidPose pose)
    {
        // Nothing else would show it: Update leaves the Transform of a static rigidbody alone.
        if (motionType == MotionType.Static) Show(pose);
        Place(pose);
    }

    /// <summary>
    /// Values that are not finite would spread through the whole simulation and cannot be taken back, so they are
    /// reported and dropped at the door.
    /// </summary>
    private bool CheckInput(Float3 value, string member)
    {
        if (float.IsFinite(value.X + value.Y + value.Z)) return true;
        Debug.LogErrorOnce($"Physics.InvalidInput.{member}",
            $"[Physics] Rigidbody3D.{member} on '{GameObject?.Name}' was given {value}, which is not a finite value. The call is ignored.");
        return false;
    }
}
