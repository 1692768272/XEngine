// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using BepuPhysics;

using BepuUtilities;

using XEngine.Runtime;
using XEngine.Vector;

using KernelBallSocket = BepuPhysics.Constraints.BallSocket;
using KernelDistanceLimit = BepuPhysics.Constraints.DistanceLimit;
using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

// The link between the component and its constraints in the simulation. Whatever changes, the joint only asks for a
// visit at the next flush and then describes itself anew. Constraints that are still right are changed in place, which
// keeps the forces they carry.
public abstract partial class PhysicsConstraint : IBodyListener, IDeferredPhysicsObject
{
    private static readonly BodyHandle s_noBody = new(-1);

    private PhysicsWorld? _world;
    private Rigidbody3D? _owner, _other;

    // What ConnectedBody was when the bodies were looked up. The inspector writes the field behind our back.
    private Rigidbody3D? _attachedTo;

    // The ends that have no moving body hang on an anchor, a body that never moves.
    private BodyHandle _anchorA = s_noBody, _anchorB = s_noBody;
    private JointParts _parts;

    private JointGeometry _geometry;
    private JointFrames _frames;
    private float _tunedFor;
    private bool _isCaptured, _isInUse, _isQueued, _wakes, _active, _appliedEnabledOnStart, _isPaired, _pairCollides;

    /// <summary>Position in the world's list of joints.</summary>
    internal int WorldIndex { get; set; } = -1;

    /// <summary>Whether the component is enabled and part of a living world.</summary>
    internal bool IsRegistered => _world is { IsAlive: true };

    internal bool HasOwner => _owner is not null;

    // ---- What the kinds of joints say about themselves ---------------------------------------------

    /// <summary>Anchors and axes from the serialized fields.</summary>
    internal abstract JointGeometry Geometry { get; }

    /// <summary>
    /// Describes the constraints that make up this joint. Called again after every change. Returns false, after a
    /// message, when a field has a value that makes no sense; the joint then does nothing.
    /// </summary>
    private protected abstract bool Build(ref JointBuilder joint);

    /// <summary>Whether a changed anchor is pulled to the place of the old one instead of starting where it is.</summary>
    private protected virtual bool AnchorPullsOwner => false;

    // ---- Registration ------------------------------------------------------------------------------

    private void Register()
    {
        if (IsRegistered) return;
        PhysicsWorld world = PhysicsWorld.Of(GameObject.Scene!);
        if (!world.IsAlive) return;

        _world = world;
        _active = _appliedEnabledOnStart = enabledOnStart;
        _isCaptured = _isInUse = _isQueued = false;
        world.RegisterJoint(this);
        world.JointsWithoutBody++;
        AttachBodies();
        Refresh();
    }

    private void Unregister()
    {
        if (!IsRegistered)
        {
            _world = null;
            return;
        }

        RemoveParts();
        DetachBodies();
        _world!.JointsWithoutBody--;
        _world.UnregisterJoint(this);
        _world = null;
    }

    /// <summary>The world ended or was cleared: everything that pointed into it is gone.</summary>
    internal void OnWorldGone()
    {
        _parts = default;
        _anchorA = _anchorB = s_noBody;
        DetachBodies();
        WorldIndex = -1;
        _world = null;
    }

    /// <summary>
    /// The nearest enabled rigidbody. One that is enabled but has not run its OnEnable yet counts, so it does not
    /// matter in which order a scene enables its components. Whether the object is active does not count either: gizmos
    /// are also drawn for inactive ones.
    /// </summary>
    private Rigidbody3D? FindOwner()
    {
        for (GameObject? current = GameObject; current is { IsDisposed: false }; current = current.Parent)
        {
            // Not GetComponent, which allocates: scripts may move an anchor every step.
            List<MonoBehaviour> components = current._components;
            for (int i = 0; i < components.Count; i++)
                if (components[i] is Rigidbody3D { IsDisposed: false, Enabled: true } body)
                    return body;
        }
        return null;
    }

    /// <summary>Looks again for the owner after a rigidbody came to the object or above it.</summary>
    internal void FindBodies()
    {
        if (IsRegistered && !ReferenceEquals(FindOwner(), _owner)) RecreateConstraint();
    }

    private void AttachBodies()
    {
        Rigidbody3D? owner = FindOwner();
        Rigidbody3D? other = connectedBody is { IsDisposed: false } ? connectedBody : null;
        _attachedTo = connectedBody;
        if (!ReferenceEquals(owner, _owner) || !ReferenceEquals(other, _other))
        {
            RemoveParts();
            DetachBodies();
            _owner = owner;
            _other = other;
            _owner?.AddListener(this);
            _other?.AddListener(this);
            if (_owner is not null) _world!.JointsWithoutBody--;
        }
        UpdateJoinedPair();
    }

    private void DetachBodies()
    {
        RemoveJoinedPair();
        if (_owner is not null) _world!.JointsWithoutBody++;
        _owner?.RemoveListener(this);
        _other?.RemoveListener(this);
        _owner = _other = null;
    }

    /// <summary>Tells the collision filter which two bodies are joined, and whether they collide all the same.</summary>
    private void UpdateJoinedPair()
    {
        if (_isPaired && _pairCollides == enableCollision) return;
        RemoveJoinedPair();
        if (_owner is null || _other is null || ReferenceEquals(_owner, _other)) return;
        _isPaired = true;
        _pairCollides = enableCollision;
        _world!.AddJoinedPair(_owner, _other, enableCollision);
    }

    private void RemoveJoinedPair()
    {
        if (!_isPaired) return;
        _isPaired = false;
        _world!.RemoveJoinedPair(_owner!, _other!, _pairCollides);
    }

    // ---- Changes -------------------------------------------------------------------------------------

    /// <summary>Sets a field and has the joint follow. Free while the simulation does not run.</summary>
    private protected void Change<T>(ref T field, T value)
    {
        if (EqualityComparer<T>.Default.Equals(field, value)) return;
        field = value;
        Refresh();
    }

    /// <inheritdoc cref="Change{T}(ref T, T)"/>
    private protected void Change(ref SpringSettings field, SpringSettings value)
    {
        if (field.Frequency.Equals(value.Frequency) && field.DampingRatio.Equals(value.DampingRatio)) return;
        field = value;
        Refresh();
    }

    /// <summary>Has the constraints follow the fields, and wakes the bodies because they may have to move now.</summary>
    private protected void Refresh()
    {
        if (!IsRegistered) return;
        _wakes = true;
        CaptureNow();
        // A script that steers a motor from PreSubStep wants to see it in the same substep.
        if (_world!.IsInTimestep) ChangeInPlace();
        Enqueue();
    }

    /// <summary>
    /// Takes the anchors as soon as both bodies are there, not at the next flush: a script may move them before that. What
    /// makes no sense yet is left to the flush, because the fields are often set one after the other.
    /// </summary>
    private void CaptureNow()
    {
        if (_world!.IsInTimestep || !ReferenceEquals(_owner?.World, _world) || _other is not null && !ReferenceEquals(_other.World, _world)) return;
        if (!ReferenceEquals(_owner, _other) && IsUsable(Geometry)) TryCapture();
    }

    private static bool IsUsable(in JointGeometry geometry)
        => IsFinite(geometry.Anchor) && (geometry.ConnectedAnchor is not { } anchor || IsFinite(anchor))
           && (geometry.Axis is not { } axis || IsDirection(axis)) && (geometry.ConnectedAxis is not { } connected || IsDirection(connected));

    private void Enqueue()
    {
        if (_isQueued) return;
        _isQueued = true;
        _world!.Defer(this);
    }

    /// <summary>Called when the duration of a substep changes.</summary>
    internal void Retune(float substepDuration)
    {
        if (_tunedFor != substepDuration) Enqueue();
    }

    void IBodyListener.OnBodyChanged(Rigidbody3D body, BodyChange change)
    {
        if (!IsRegistered) return;
        if ((change & BodyChange.Removed) != 0)
        {
            _parts = default;
            RemoveAnchors();
            return;
        }

        if ((change & BodyChange.Registered) != 0) CaptureNow();
        if ((change & BodyChange.MotionType) != 0)
            for (int i = 0; i < JointParts.Capacity; i++)
                if (_parts[i].Exists && !_world!.ConstraintExists(_parts[i].Handle))
                    _parts[i] = default;
        Enqueue();
    }

    // ---- Constraints in the simulation ---------------------------------------------------------------

    void IDeferredPhysicsObject.FlushDeferred(PhysicsWorld world)
    {
        // A joint that was disabled, or enabled in another scene, since it asked for this visit.
        if (!ReferenceEquals(world, _world)) return;
        _isQueued = false;
        bool wakes = _wakes;
        _wakes = false;

        if (!AreBodiesReady() || !TryCapture() || !_active || !CanAct)
        {
            RemoveParts();
            return;
        }

        _isInUse = true;
        PlaceAnchors();
        _tunedFor = world.SubstepDuration;
        var builder = new JointBuilder(world, SideOf(_owner!, _anchorA), SideOf(_other, _anchorB), _frames, ref _parts, wakes, onlyChanges: false);
        if (Build(ref builder)) builder.Finish();
        else RemoveParts();
    }

    private void ChangeInPlace()
    {
        if (!_isCaptured || !AreBodiesReady() || !Geometry.Equals(_geometry) || !HasParts) return;
        var builder = new JointBuilder(_world!, SideOf(_owner!, _anchorA), SideOf(_other, _anchorB), _frames, ref _parts, wakes: false, onlyChanges: true);
        Build(ref builder);
    }

    private bool HasParts
    {
        get
        {
            for (int i = 0; i < JointParts.Capacity; i++)
                if (_parts[i].Exists)
                    return true;
            return false;
        }
    }

    /// <summary>Whether both bodies are part of the same world as the joint.</summary>
    private bool AreBodiesReady()
    {
        if (_owner is null || !ReferenceEquals(_owner.World, _world)) return false;
        if (_other is null) return true;
        if (ReferenceEquals(_owner, _other)) return Report("It is connected to its own body instead of another one, or none for the world");
        return ReferenceEquals(_other.World, _world);
    }

    /// <summary>Whether there is anything to move. The simulation has no constraints between two immovable bodies.</summary>
    private bool CanAct => _owner!.MotionType == MotionType.Dynamic || _other is { MotionType: MotionType.Dynamic };

    private void PlaceAnchors()
    {
        // A constraint cannot change its bodies.
        if (_owner!.HasBody != _anchorA.Value < 0 || (_other is { HasBody: true }) != _anchorB.Value < 0) RemoveParts();

        if (!_owner.HasBody) PlaceAnchor(ref _anchorA, _owner.PoseNow);
        if (_other is not { HasBody: true }) PlaceAnchor(ref _anchorB, _other?.PoseNow ?? _frames.World);
    }

    private void PlaceAnchor(ref BodyHandle anchor, in RigidPose pose)
    {
        if (anchor.Value < 0)
        {
            anchor = _world!.CreateAnchor(pose.Position, pose.Orientation);
            return;
        }

        RigidPose current = _world!.Simulation.Bodies[anchor].Pose;
        if (current.Position != pose.Position || current.Orientation != pose.Orientation)
            _world.MoveAnchor(anchor, pose.Position, pose.Orientation);
    }

    private void RemoveAnchors()
    {
        _world!.RemoveAnchor(ref _anchorA);
        _world.RemoveAnchor(ref _anchorB);
    }

    private void RemoveParts()
    {
        for (int i = 0; i < JointParts.Capacity; i++)
        {
            if (!_parts[i].Exists) continue;
            ConstraintHandle handle = _parts[i].Handle;
            _world!.RemoveConstraint(ref handle);
            _parts[i] = default;
        }
        RemoveAnchors();
    }

    private JointSide SideOf(Rigidbody3D? body, BodyHandle anchor)
    {
        JointSide side = default;
        if (body is not { HasBody: true })
        {
            side.Handle = anchor;
            side.Pose = _world!.Simulation.Bodies[anchor].Pose;
            return side;
        }

        side.Handle = body.Handle;
        side.Pose = body.Body.Pose;
        side.InverseMass = body.InverseMass;
        body.GetWorldInverseInertia(out side.InverseInertia);
        return side;
    }

    // ---- Anchors and axes ----------------------------------------------------------------------------

    /// <summary>
    /// Works out where the joint holds the bodies, unless that is known and still what the fields say. False, after a
    /// message, when the fields make no sense.
    /// </summary>
    private bool TryCapture()
    {
        JointGeometry geometry = Geometry;
        if (_isCaptured && geometry.Equals(_geometry)) return true;

        if (!IsFinite(geometry.Anchor)) return Report("The anchor is not a finite position");
        if (geometry.ConnectedAnchor is { } anchor && !IsFinite(anchor)) return Report("The anchor on the connected body is not a finite position");
        if (geometry.Axis is { } axis && !IsDirection(axis)) return Report("The axis has no direction");
        if (geometry.ConnectedAxis is { } connected && !IsDirection(connected)) return Report("The axis on the connected body has no direction");

        // The object may have another parent now, and scripts may have moved the bodies since the last step.
        if (!ReferenceEquals(FindOwner(), _owner))
        {
            RecreateConstraint();
            return false;
        }
        _owner!.SyncTransformToBody();
        _other?.SyncTransformToBody();

        if (_isCaptured && _isInUse && AnchorPullsOwner) _frames.A.Position = OffsetIn(_owner, geometry.Anchor);
        else Capture(geometry);
        _geometry = geometry;
        _isCaptured = true;
        return true;
    }

    private void Capture(in JointGeometry geometry)
    {
        RigidPose a = _owner!.PoseNow;
        _frames.A.Position = OffsetIn(_owner, geometry.Anchor);
        NVector3 anchorA = a.Position + BepuMath.Rotate(a.Orientation, _frames.A.Position);

        RigidPose b;
        NVector3 anchorB = anchorA;
        if (_other is not null)
        {
            b = _other.PoseNow;
            if (geometry.ConnectedAnchor is { } local)
                anchorB = b.Position + BepuMath.Rotate(b.Orientation, OffsetIn(_other, local));
        }
        else
        {
            if (geometry.ConnectedAnchor is { } world) anchorB = world.ToNumerics();
            b = new RigidPose(anchorB, NQuaternion.Identity);
        }

        _frames.A.Axis = geometry.Axis is { } ownerAxis ? NVector3.Normalize(ownerAxis.ToNumerics()) : NVector3.UnitZ;
        NVector3 axisA = BepuMath.Rotate(a.Orientation, _frames.A.Axis);
        _frames.B.Axis = geometry.ConnectedAxis is { } otherAxis ? NVector3.Normalize(otherAxis.ToNumerics()) : BepuMath.RotateInverse(b.Orientation, axisA);
        NVector3 axisB = BepuMath.Rotate(b.Orientation, _frames.B.Axis);

        NQuaternion basisA = RotationBetween(NVector3.UnitZ, axisA);
        NQuaternion basisB = BepuMath.Compose(RotationBetween(axisA, axisB), basisA);

        _frames.A.Basis = BepuMath.Compose(NQuaternion.Conjugate(a.Orientation), basisA);
        _frames.B.Basis = BepuMath.Compose(NQuaternion.Conjugate(b.Orientation), basisB);
        _frames.B.Position = BepuMath.RotateInverse(b.Orientation, anchorB - b.Position);
        _frames.World = b;
        _frames.Distance = NVector3.Distance(anchorA, anchorB);
    }

    /// <summary>
    /// From the centre of a body to a point in the space of its object, along the axes of the body. Uses the scale of
    /// the Transform but not its position, because an interpolated body is shown somewhere else than it is simulated.
    /// </summary>
    private static NVector3 OffsetIn(Rigidbody3D body, Float3 point)
        => body.Transform.InverseTransformDirection(body.Transform.TransformVector(point)).ToNumerics();

    /// <summary>The shortest rotation from one unit vector to another.</summary>
    private static NQuaternion RotationBetween(NVector3 from, NVector3 to)
    {
        // The first is off by up to a degree when the vectors are nearly opposite. The second puts that right.
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(from, to, out NQuaternion rough);
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(BepuMath.Rotate(rough, from), to, out NQuaternion rest);
        return BepuMath.Compose(rest, rough);
    }

    private static bool IsFinite(Float3 value) => float.IsFinite(value.X + value.Y + value.Z);

    private static bool IsDirection(Float3 value) => Float3.LengthSquared(value) is > 1e-12f and <= float.MaxValue;

    // ---- Measuring -------------------------------------------------------------------------------------

    /// <summary>
    /// Whether the joint knows its anchors and has both bodies, so there is something to measure. Carries out pending
    /// changes first, which makes the values right immediately after the joint was created or changed.
    /// </summary>
    private protected bool IsReadable
    {
        get
        {
            if (!IsRegistered) return false;
            if (_isQueued) _world!.Flush();
            return IsRegistered && _isCaptured && AreBodiesReady();
        }
    }

    private RigidPose PoseB => _other?.PoseNow ?? _frames.World;

    /// <summary>From the anchor on the owner to the one on the connected body, in world space. Zero while idle.</summary>
    private protected NVector3 AnchorOffset
    {
        get
        {
            if (!IsReadable) return NVector3.Zero;
            RigidPose a = _owner!.PoseNow, b = PoseB;
            return b.Position + BepuMath.Rotate(b.Orientation, _frames.B.Position) - a.Position - BepuMath.Rotate(a.Orientation, _frames.A.Position);
        }
    }

    /// <summary>The part of <see cref="AnchorOffset"/> along the joint's axis.</summary>
    private protected float AxialOffset
    {
        get
        {
            NVector3 offset = AnchorOffset;
            return offset == NVector3.Zero ? 0f : NVector3.Dot(offset, BepuMath.Rotate(_owner!.PoseNow.Orientation, _frames.A.Axis));
        }
    }

    /// <summary>
    /// How far the connected body has turned around the joint's axis relative to the owner, in degrees from -180 to
    /// 180. Tilt between the bodies does not count.
    /// </summary>
    private protected float TwistDegrees
    {
        get
        {
            if (!IsReadable) return 0f;
            NQuaternion relative = RelativeRotation;
            return 2f * MathF.Atan2(relative.Z, relative.W) * (180f / MathF.PI);
        }
    }

    /// <summary>
    /// The same for joints that let the bodies tilt. Measured like <see cref="TwistRange"/> does it, so that it can be
    /// compared with the limits.
    /// </summary>
    private protected float TiltedTwistDegrees
    {
        get
        {
            if (!IsReadable) return 0f;
            float z = RelativeRotation.Z;
            return 2f * MathF.Atan2(z, MathF.Sqrt(MathF.Max(0f, 1f - z * z))) * (180f / MathF.PI);
        }
    }

    /// <summary>From the basis on the owner to the one on the connected body.</summary>
    private NQuaternion RelativeRotation
    {
        get
        {
            NQuaternion a = _owner!.PoseNow.Orientation * _frames.A.Basis;
            NQuaternion relative = NQuaternion.Conjugate(a) * (PoseB.Orientation * _frames.B.Basis);
            return relative.W < 0f ? -relative : relative;
        }
    }

    /// <summary>Angle between the axes of both bodies in degrees.</summary>
    private protected float TiltDegrees
    {
        get
        {
            if (!IsReadable) return 0f;
            NVector3 a = BepuMath.Rotate(_owner!.PoseNow.Orientation, _frames.A.Axis), b = BepuMath.Rotate(PoseB.Orientation, _frames.B.Axis);
            return MathF.Atan2(NVector3.Cross(a, b).Length(), NVector3.Dot(a, b)) * (180f / MathF.PI);
        }
    }

    /// <summary>The anchor on the side of the connected body in world space, and the axis there. Only while <see cref="IsReadable"/>.</summary>
    private (Float3 Anchor, Float3 Axis) CapturedConnectedSide
    {
        get
        {
            RigidPose b = PoseB;
            return ((b.Position + BepuMath.Rotate(b.Orientation, _frames.B.Position)).ToEngine(), BepuMath.Rotate(b.Orientation, _frames.B.Axis).ToEngine());
        }
    }

    /// <summary>
    /// The direction of 0 degrees around the axis, and the axis, in world space and tied to the side that stands still:
    /// there the middle of the other one was when the anchors were taken. Only while <see cref="IsReadable"/>.
    /// </summary>
    /// <param name="ownerMoves">Which side moves.</param>
    /// <param name="across">Used instead for a body whose middle is on the axis, in the space of the owner.</param>
    /// <param name="shortest">How far away from the axis the middle has to be.</param>
    private (Float3 Zero, Float3 Axis) GetCapturedTurn(bool ownerMoves, Float3 across, float shortest)
    {
        JointFrame mover = ownerMoves ? _frames.A : _frames.B;
        // At that moment both bases were the same, apart from the angle between the axes.
        NVector3 arm = BepuMath.RotateInverse(mover.Basis, -mover.Position);
        arm.Z = 0f;
        if (arm.Length() <= shortest) arm = BepuMath.RotateInverse(_frames.A.Basis, across.ToNumerics());
        arm.Z = 0f;
        NQuaternion still = ownerMoves ? PoseB.Orientation * _frames.B.Basis : _owner!.PoseNow.Orientation * _frames.A.Basis;
        return (BepuMath.Rotate(still, NVector3.Normalize(arm)).ToEngine(), BepuMath.Rotate(still, NVector3.UnitZ).ToEngine());
    }

    /// <summary>Distance of the anchors when they were taken.</summary>
    private protected float CapturedDistance => _frames.Distance;

    /// <summary>
    /// What one of the constraints applied to the connected body in the last substep, up to three rows. Zero when it is
    /// not there.
    /// </summary>
    private protected NVector3 ImpulseOf(int slot, out int constraintType)
    {
        constraintType = -1;
        if (!IsReadable || !_parts[slot].Exists) return NVector3.Zero;
        constraintType = _parts[slot].TypeId;
        Span<float> rows = stackalloc float[8];
        rows.Clear();
        _world!.GetAccumulatedImpulses(_parts[slot].Handle, rows);
        var impulse = new NVector3(rows[0], rows[1], rows[2]);
        // The constraints of the simulation count what the first body gets, ours what the second gets.
        return constraintType >= AxisLock.ConstraintTypeId ? impulse : -impulse;
    }

    /// <summary>
    /// The impulse of a range on the connected body, in the direction in which the measured value grows.
    /// </summary>
    private protected float RangeImpulseOf(int slot, float measured, float minimum, float maximum)
    {
        NVector3 rows = ImpulseOf(slot, out int type);
        // The anchors are held at one point: the rows are world axes, and all they can do is pull the anchors together.
        if (type == KernelBallSocket.ConstraintTypeId) return -rows.Length();

        float impulse = rows.X;
        if (type != KernelDistanceLimit.ConstraintTypeId) return impulse;

        // The simulation counts the push of the end that is nearer, so the sign depends on which one that is.
        JointBuilder.IsRange(ref minimum, ref maximum);
        return MathF.Abs(measured - minimum) < MathF.Abs(measured - maximum) ? -impulse : impulse;
    }

    // ---- Messages ----------------------------------------------------------------------------------------

    /// <summary>Reports once why the joint does nothing. Returns false.</summary>
    private bool Report(string problem)
    {
        Debug.LogErrorOnce($"Physics.Joint.{InstanceID}.{problem}", $"[Physics] {GetType().Name} on '{GameObject?.Name}' has no effect: {problem}.");
        return false;
    }

    /// <summary>Checks a setting that makes no sense as NaN. Reports it once and returns false then.</summary>
    private protected bool Check(float value, string name) => !float.IsNaN(value) || Report($"{name} is not a number");

    private protected bool Check(in SpringSettings spring, string name) => Check(spring.Frequency, name) && Check(spring.DampingRatio, name);
}
