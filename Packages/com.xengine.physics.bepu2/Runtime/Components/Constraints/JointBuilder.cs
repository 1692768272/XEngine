// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;
using BepuPhysics.Constraints;

using BepuUtilities;

using KernelSpring = BepuPhysics.Constraints.SpringSettings;
using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>One of the two bodies of a joint, as the simulation sees it now.</summary>
internal struct JointSide
{
    public BodyHandle Handle;
    public RigidPose Pose;

    /// <summary>0 for a body that cannot be pushed.</summary>
    public float InverseMass;

    public Symmetric3x3 InverseInertia;

    public readonly float InverseInertiaAround(NVector3 axis)
    {
        Symmetric3x3.TransformWithoutOverlap(axis, InverseInertia, out NVector3 turned);
        return NVector3.Dot(axis, turned);
    }
}

/// <summary>
/// Creates the constraints of a joint, or changes those it has. Every joint describes itself completely each time;
/// what it no longer mentions is removed.
/// </summary>
/// <remarks>
/// Body A is the owner and body B the connected one. Impulses of the simulation act on A as they are and on B
/// reversed. Its angular motors drive A relative to B, everything else measures B relative to A.
/// </remarks>
internal ref struct JointBuilder
{
    /// <summary>Limits closer together than this are one position to hold. In units and radians.</summary>
    private const float ExactRange = 1e-3f;

    /// <summary>
    /// A cone narrower than this, in degrees, holds the axis itself. The direction in which a tilt has to be corrected
    /// is undefined at tilt 0, which leaves a very narrow cone trembling.
    /// </summary>
    private const float ExactCone = 0.5f;

    private readonly PhysicsWorld _world;
    private readonly bool _wakes, _onlyChanges;
    private readonly JointTuning _tuning;
    private ref JointParts _parts;
    private int _usedSlots;

    public readonly JointSide A, B;
    public readonly JointFrames Frames;

    /// <param name="onlyChanges">
    /// Whether to change existing constraints only, which is all that is allowed while the simulation runs.
    /// </param>
    public JointBuilder(PhysicsWorld world, in JointSide a, in JointSide b, in JointFrames frames, ref JointParts parts, bool wakes, bool onlyChanges)
    {
        _world = world;
        A = a;
        B = b;
        Frames = frames;
        _parts = ref parts;
        _wakes = wakes;
        _onlyChanges = onlyChanges;
        _tuning = new JointTuning(world.SubstepDuration * world.SubstepCount, world.SubstepCount);
    }

    // ---- Constraints in the simulation -------------------------------------------------------------

    private void Set<T>(int slot, in T description) where T : unmanaged, ITwoBodyConstraintDescription<T>
    {
        ref JointPart part = ref _parts[slot];
        _usedSlots |= 1 << slot;
        if (part.Exists && part.TypeId == T.ConstraintTypeId)
        {
            _world.UpdateConstraint(part.Handle, description, _wakes);
            return;
        }
        if (_onlyChanges) return;

        Remove(ref part);
        part.Handle = _world.AddConstraint(A.Handle, B.Handle, description);
        part.TypeId = T.ConstraintTypeId;
    }

    private readonly void Remove(ref JointPart part)
    {
        if (!part.Exists) return;
        ConstraintHandle handle = part.Handle;
        _world.RemoveConstraint(ref handle);
        part = default;
    }

    /// <summary>Removes the constraints that were not mentioned.</summary>
    public void Finish()
    {
        if (_onlyChanges) return;
        for (int i = 0; i < JointParts.Capacity; i++)
            if ((_usedSlots & 1 << i) == 0)
                Remove(ref _parts[i]);
        if (!_wakes) return;
        _world.RestartActivity(A.Handle);
        _world.RestartActivity(B.Handle);
    }

    // ---- Stiffness ---------------------------------------------------------------------------------

    /// <summary>
    /// Whether at least one of the bodies can turn. If not, everything about angles is settled, and the solver would
    /// divide by zero.
    /// </summary>
    public readonly bool CanTurn => MeanInverseInertia > 0f;

    private readonly float MeanInverseInertia
        => (A.InverseInertia.XX + A.InverseInertia.YY + A.InverseInertia.ZZ
            + B.InverseInertia.XX + B.InverseInertia.YY + B.InverseInertia.ZZ) / 3f;

    private readonly float InverseInertiaAround(NVector3 axis) => A.InverseInertiaAround(axis) + B.InverseInertiaAround(axis);

    private readonly NVector3 WorldAxis => BepuMath.Rotate(A.Pose.Orientation, Frames.A.Axis);

    /// <summary>1 / mass that a pull at both anchors has to move.</summary>
    private readonly float InverseMassAlong(NVector3 direction)
        => A.InverseMass + B.InverseMass
           + A.InverseInertiaAround(NVector3.Cross(BepuMath.Rotate(A.Pose.Orientation, Frames.A.Position), direction))
           + B.InverseInertiaAround(NVector3.Cross(BepuMath.Rotate(B.Pose.Orientation, Frames.B.Position), direction));

    private readonly float MeanInverseMass
        => (InverseMassAlong(NVector3.UnitX) + InverseMassAlong(NVector3.UnitY) + InverseMassAlong(NVector3.UnitZ)) / 3f;

    public readonly KernelSpring Rigid => _tuning.Rigid;

    public readonly KernelSpring Spring(in SpringSettings spring) => spring.IsRigid ? _tuning.Rigid : _tuning.FromSpring(spring);

    /// <summary>Softness against moving the anchors apart in any direction.</summary>
    public readonly KernelSpring PointSoftness(float softness, float bias) => _tuning.FromSoftness(softness, bias, MeanInverseMass);

    /// <summary>Softness against moving the anchors along the joint's axis.</summary>
    public readonly KernelSpring AxialSoftness(float softness, float bias) => _tuning.FromSoftness(softness, bias, InverseMassAlong(WorldAxis));

    /// <summary>Softness against moving the anchors away from the joint's axis.</summary>
    public readonly KernelSpring LateralSoftness(float softness, float bias)
        => _tuning.FromSoftness(softness, bias, (3f * MeanInverseMass - InverseMassAlong(WorldAxis)) * 0.5f);

    /// <summary>Softness against changing the distance of the anchors.</summary>
    public readonly KernelSpring DistanceSoftness(float softness, float bias)
    {
        NVector3 span = B.Pose.Position + BepuMath.Rotate(B.Pose.Orientation, Frames.B.Position)
                        - A.Pose.Position - BepuMath.Rotate(A.Pose.Orientation, Frames.A.Position);
        float length = span.Length();
        return _tuning.FromSoftness(softness, bias, length > 1e-6f ? InverseMassAlong(span / length) : MeanInverseMass);
    }

    // Softness of angular constraints is defined per half angle, or per sine in the case of the cone, as in the
    // built-in physics. The factors convert it to angles.

    /// <summary>Softness against turning in any direction.</summary>
    public readonly KernelSpring AngularSoftness(float softness, float bias) => _tuning.FromSoftness(softness, bias * 0.5f, MeanInverseInertia);

    /// <summary>Softness against turning around the joint's axis.</summary>
    public readonly KernelSpring TwistSoftness(float softness, float bias) => _tuning.FromSoftness(4f * softness, bias, InverseInertiaAround(WorldAxis));

    /// <summary>Softness against tilting the joint's axis.</summary>
    public readonly KernelSpring TiltSoftness(float softness, float bias)
        => _tuning.FromSoftness(4f * softness, bias, (3f * MeanInverseInertia - InverseInertiaAround(WorldAxis)) * 0.5f);

    /// <summary>Softness against tilting the joint's axis while it rests on a cone of an angle in degrees.</summary>
    public readonly KernelSpring ConeSoftness(float softness, float bias, float angle)
    {
        float sine = MathF.Sin(Math.Clamp(angle, 0f, 180f) * (MathF.PI / 180f));
        return _tuning.FromSoftness(softness / MathF.Max(sine * sine, 1e-3f), bias,
            (3f * MeanInverseInertia - InverseInertiaAround(WorldAxis)) * 0.5f);
    }

    // ---- Building blocks ---------------------------------------------------------------------------

    /// <summary>Orientation of B relative to A at angle 0.</summary>
    private readonly NQuaternion RelativeOrientation() => BepuMath.Compose(Frames.A.Basis, NQuaternion.Conjugate(Frames.B.Basis));

    /// <summary>Keeps both anchors at the same point.</summary>
    public void Point(int slot, in KernelSpring spring)
        => Set(slot, new BallSocket { LocalOffsetA = Frames.A.Position, LocalOffsetB = Frames.B.Position, SpringSettings = spring });

    /// <summary>Keeps all angles at 0.</summary>
    public void Orientation(int slot, in KernelSpring spring)
    {
        if (!CanTurn) return;
        Set(slot, new AngularServo { TargetRelativeRotationLocalA = RelativeOrientation(), ServoSettings = ServoSettings.Default, SpringSettings = spring });
    }

    /// <summary>
    /// Keeps both the anchors and the orientation. One constraint, which is stiffer than two.
    /// </summary>
    public void Weld(int slot, in KernelSpring spring)
    {
        if (!CanTurn)
        {
            Point(slot, spring);
            return;
        }

        NQuaternion orientation = RelativeOrientation();
        Set(slot, new Weld
        {
            LocalOffset = Frames.A.Position - BepuMath.Rotate(orientation, Frames.B.Position),
            LocalOrientation = orientation,
            SpringSettings = spring,
        });
    }

    /// <summary>
    /// Keeps the anchors at the same point and the axes parallel, the angle around the axis in a range of degrees as in
    /// <see cref="HingeRange"/>, and drives that angle. Takes two slots.
    /// </summary>
    public void Hinge(int slot, float minimum, float maximum, float targetVelocity, float maximumTorque, in KernelSpring spring)
    {
        if (!CanTurn)
        {
            Point(slot, spring);
            return;
        }

        bool hasRange = ToAngles(ref minimum, ref maximum);
        // Equal ends hold the angle, whatever the motor wants.
        bool isHeld = hasRange && maximum - minimum < ExactRange;
        if (isHeld) minimum = maximum = (minimum + maximum) * 0.5f;
        bool hasMotor = IsMotor(ref maximumTorque) && !isHeld;
        if ((hasRange || hasMotor) && InverseInertiaAround(WorldAxis) > 0f)
            Set(slot + 1, new HingeDrive
            {
                LocalOffsetA = Frames.A.Position,
                LocalOffsetB = Frames.B.Position,
                LocalBasisA = Frames.A.Basis,
                LocalBasisB = Frames.B.Basis,
                MinimumAngle = hasRange ? minimum : float.MaxValue,
                MaximumAngle = hasRange ? maximum : float.MaxValue,
                TargetVelocity = targetVelocity,
                MaximumTorque = hasMotor ? maximumTorque : 0f,
                SpringSettings = spring,
            });

        Set(slot, new Hinge
        {
            LocalOffsetA = Frames.A.Position,
            LocalHingeAxisA = Frames.A.Axis,
            LocalOffsetB = Frames.B.Position,
            LocalHingeAxisB = Frames.B.Axis,
            SpringSettings = spring,
        });
    }

    /// <summary>Keeps the axes parallel.</summary>
    public void Parallel(int slot, in KernelSpring spring)
    {
        if (!CanTurn) return;
        Set(slot, new AngularHinge { LocalHingeAxisA = Frames.A.Axis, LocalHingeAxisB = Frames.B.Axis, SpringSettings = spring });
    }

    /// <summary>
    /// Keeps the angle around the axis in a range of degrees while the axes stay parallel. A range of a full turn, such
    /// as [-180, 180], is no limit. An infinite end is half a turn away.
    /// </summary>
    public void HingeRange(int slot, float minimum, float maximum, in KernelSpring spring)
    {
        if (!CanTurn || !ToAngles(ref minimum, ref maximum)) return;

        // Counted from the middle of the range the nearer end is always the right one, also in a range beyond half a turn.
        float middle = (minimum + maximum) * 0.5f, half = (maximum - minimum) * 0.5f;
        if (half * 2f < ExactRange) half = 0f;
        Set(slot, new TwistRange
        {
            Range = new AngleRange
            {
                LocalBasisA = BepuMath.Compose(Frames.A.Basis, NQuaternion.CreateFromAxisAngle(NVector3.UnitZ, middle)),
                LocalBasisB = Frames.B.Basis,
                Minimum = -half,
                Maximum = half,
                SpringSettings = spring,
            },
        });
    }

    /// <summary>
    /// Keeps the angle around the axis in a range of degrees while the axes may tilt. -180 and 180 are no limit.
    /// </summary>
    public void TwistRange(int slot, float minimum, float maximum, in KernelSpring spring)
    {
        if (CanTurn && IsRange(ref minimum, ref maximum) && TryGetRange(minimum, maximum, -180f, spring, out AngleRange range))
            Set(slot, new TwistRange { Range = range });
    }

    /// <summary>Keeps the angle between the axes in a range of degrees. 0 and 180 are no limit.</summary>
    public void Cone(int slot, float minimum, float maximum, in KernelSpring spring)
    {
        if (!CanTurn || !IsRange(ref minimum, ref maximum)) return;
        if (maximum < ExactCone) Parallel(slot, spring);
        else if (TryGetRange(minimum, maximum, 0f, spring, out AngleRange range)) Set(slot, new ConeRange { Range = range });
    }

    /// <summary>
    /// Describes a range of an angle in degrees that is always between <paramref name="lowest"/> and 180. False for no
    /// limit.
    /// </summary>
    private readonly bool TryGetRange(float minimum, float maximum, float lowest, in KernelSpring spring, out AngleRange range)
    {
        const float ToRadians = MathF.PI / 180f;
        minimum = Math.Clamp(minimum, lowest, 180f);
        maximum = Math.Clamp(maximum, lowest, 180f);
        range = new AngleRange { LocalBasisA = Frames.A.Basis, LocalBasisB = Frames.B.Basis, SpringSettings = spring };
        if ((maximum - minimum) * ToRadians < ExactRange)
        {
            range.Minimum = range.Maximum = (minimum + maximum) * (0.5f * ToRadians);
            return true;
        }

        bool hasMinimum = minimum > lowest, hasMaximum = maximum < 180f;
        range.Minimum = hasMinimum ? minimum * ToRadians : -float.MaxValue;
        range.Maximum = hasMaximum ? maximum * ToRadians : float.MaxValue;
        return hasMinimum || hasMaximum;
    }

    /// <summary>Keeps the distance of the anchors in a range. Infinite ends are no limit.</summary>
    /// <param name="slot">Where the constraint goes.</param>
    /// <param name="minimum">Shortest distance.</param>
    /// <param name="maximum">Longest distance.</param>
    /// <param name="spring">What brings the anchors back.</param>
    /// <param name="swings">Whether that is a real spring, which may be as fast as it is made.</param>
    public void DistanceRange(int slot, float minimum, float maximum, in KernelSpring spring, bool swings)
    {
        if (!IsRange(ref minimum, ref maximum) || minimum <= 0f && maximum >= float.MaxValue) return;

        minimum = MathF.Max(0f, minimum);
        maximum = Math.Clamp(maximum, 0f, float.MaxValue);
        if (maximum < ExactRange)
        {
            // No distance has no direction to pull in.
            Point(slot, spring);
        }
        else if (!swings)
        {
            Drive(slot, NVector3.Zero, minimum, maximum, 0f, 0f, spring);
        }
        else if (maximum - minimum < ExactRange)
        {
            Set(slot, new DistanceServo
            {
                LocalOffsetA = Frames.A.Position,
                LocalOffsetB = Frames.B.Position,
                TargetDistance = (minimum + maximum) * 0.5f,
                ServoSettings = ServoSettings.Default,
                SpringSettings = spring,
            });
        }
        else
        {
            Set(slot, new DistanceLimit
            {
                LocalOffsetA = Frames.A.Position,
                LocalOffsetB = Frames.B.Position,
                MinimumDistance = minimum,
                MaximumDistance = maximum,
                SpringSettings = spring,
            });
        }
    }

    /// <summary>Keeps the anchor of B on the line through the anchor of A along the axis.</summary>
    public void Line(int slot, in KernelSpring spring)
        => Set(slot, new PointOnLineServo
        {
            LocalOffsetA = Frames.A.Position,
            LocalOffsetB = Frames.B.Position,
            LocalDirection = Frames.A.Axis,
            ServoSettings = ServoSettings.Default,
            SpringSettings = spring,
        });

    /// <summary>
    /// Keeps the distance along the axis from the anchor of A to that of B in a range. Infinite ends are no limit.
    /// </summary>
    public void OffsetRange(int slot, float minimum, float maximum, in KernelSpring spring)
    {
        if (IsRange(ref minimum, ref maximum) && (minimum > -float.MaxValue || maximum < float.MaxValue))
            Drive(slot, Frames.A.Axis, minimum, maximum, 0f, 0f, spring);
    }

    /// <summary>Converts a range of degrees to radians. False for no limit.</summary>
    private static bool ToAngles(ref float minimum, ref float maximum)
    {
        if (!IsTurnRange(ref minimum, ref maximum)) return false;
        minimum *= MathF.PI / 180f;
        maximum *= MathF.PI / 180f;
        return true;
    }

    /// <summary>
    /// Puts the ends of a range in order. False when both are infinite in the same direction, which nothing can satisfy;
    /// like other infinite ends they then are no limit.
    /// </summary>
    public static bool IsRange(ref float minimum, ref float maximum)
    {
        if (minimum > maximum) (minimum, maximum) = (maximum, minimum);
        return minimum <= float.MaxValue && maximum >= -float.MaxValue;
    }

    /// <summary>
    /// The same for the angle of a hinge in degrees. It starts over after half a turn, so that is where an infinite end
    /// is, and a range of a full turn is no limit either.
    /// </summary>
    public static bool IsTurnRange(ref float minimum, ref float maximum)
    {
        if (!IsRange(ref minimum, ref maximum)) return false;
        if (float.IsInfinity(minimum)) minimum = -180f;
        if (float.IsInfinity(maximum)) maximum = 180f;
        return maximum - minimum is >= 0f and < 360f;
    }

    // ---- Motors --------------------------------------------------------------------------------------

    private static bool IsMotor(ref float maximumForce)
    {
        maximumForce = MathF.Min(maximumForce, float.MaxValue);
        return maximumForce > 0f;
    }

    /// <summary>
    /// Keeps the distance along the axis from the anchor of A to that of B in a range, and moves B along the axis relative
    /// to A, pushing at the anchors.
    /// </summary>
    public void Slider(int slot, float minimum, float maximum, float targetVelocity, float maximumForce)
    {
        if (!IsRange(ref minimum, ref maximum)) (minimum, maximum) = (-float.MaxValue, float.MaxValue);
        bool hasMotor = IsMotor(ref maximumForce);
        if (hasMotor || minimum > -float.MaxValue || maximum < float.MaxValue)
            Drive(slot, Frames.A.Axis, minimum, maximum, targetVelocity, hasMotor ? maximumForce : 0f, Rigid);
    }

    /// <param name="axis">Zero for the distance of the anchors in any direction.</param>
    private void Drive(int slot, NVector3 axis, float minimum, float maximum, float targetVelocity, float maximumForce, in KernelSpring spring)
    {
        // Equal ends hold the distance, whatever the motor wants.
        if (maximum - minimum < ExactRange)
        {
            minimum = maximum = (minimum + maximum) * 0.5f;
            maximumForce = 0f;
        }

        Set(slot, new LinearDrive
        {
            LocalOffsetA = Frames.A.Position,
            LocalOffsetB = Frames.B.Position,
            LocalAxis = axis,
            Minimum = MathF.Max(minimum, -float.MaxValue),
            Maximum = MathF.Min(maximum, float.MaxValue),
            TargetVelocity = targetVelocity,
            MaximumForce = maximumForce,
            SpringSettings = spring,
        });
    }

    /// <summary>Drives the speed of B around its axis minus the speed of A around its own.</summary>
    public void AngularMotor(int slot, float targetVelocity, float maximumTorque)
    {
        if (!IsMotor(ref maximumTorque) || !CanTurn) return;
        Set(slot, new AxisPairMotor { AngularA = Frames.A.Axis, AngularB = Frames.B.Axis, TargetVelocity = targetVelocity, MaximumForce = maximumTorque });
    }

    /// <summary>Drives the speed of B along its axis minus the speed of A along its own, pushing at the centres.</summary>
    public void LinearMotor(int slot, float targetVelocity, float maximumForce)
    {
        if (!IsMotor(ref maximumForce)) return;
        Set(slot, new AxisPairMotor { LinearA = Frames.A.Axis, LinearB = Frames.B.Axis, TargetVelocity = targetVelocity, MaximumForce = maximumForce });
    }
}
