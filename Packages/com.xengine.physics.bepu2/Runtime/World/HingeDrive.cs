// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Numerics;

using BepuPhysics;
using BepuPhysics.Constraints;

using BepuUtilities;
using BepuUtilities.Memory;

using KernelSpring = BepuPhysics.Constraints.SpringSettings;
using NVector = System.Numerics.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// The motor and the range of a hinge. Both know where the hinge is and push so that it stays closed.
/// </summary>
/// <remarks>
/// The angular motor and limit of the simulation only turn a body around its centre and leave it to the hinge to bring
/// the centre along. When most of the inertia comes from the distance to the hinge, as with a small body on a long arm,
/// the solver needs hundreds of passes to make both agree and the body swings around. A strong motor also pushes
/// straight through a limit it does not know of; this one slows down so that it ends there.
/// </remarks>
internal struct HingeDrive : ITwoBodyConstraintDescription<HingeDrive>
{
    /// <summary>Where the hinge is, in the space of each body.</summary>
    public Vector3 LocalOffsetA, LocalOffsetB;

    /// <summary>The Z axis is the axis of the hinge, and the X axes point the same way at angle 0.</summary>
    public Quaternion LocalBasisA, LocalBasisB;

    /// <summary>
    /// Angle of B relative to A in radians, less than a full turn apart. <see cref="float.MaxValue"/> in both for no
    /// range.
    /// </summary>
    public float MinimumAngle, MaximumAngle;

    /// <summary>Speed of B relative to A.</summary>
    public float TargetVelocity;

    /// <summary>0 for no motor.</summary>
    public float MaximumTorque;

    /// <summary>For the ends of the range.</summary>
    public KernelSpring SpringSettings;

    public static int ConstraintTypeId => HingeDriveTypeProcessor.BatchTypeId;
    public static Type TypeProcessorType => typeof(HingeDriveTypeProcessor);
    public static TypeProcessor CreateTypeProcessor() => new HingeDriveTypeProcessor();

    public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
    {
        ref HingeDrivePrestep target = ref GatherScatter.GetOffsetInstance(ref Buffer<HingeDrivePrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        Vector3Wide.WriteFirst(LocalOffsetA, ref target.LocalOffsetA);
        Vector3Wide.WriteFirst(LocalOffsetB, ref target.LocalOffsetB);
        QuaternionWide.WriteFirst(LocalBasisA, ref target.LocalBasisA);
        QuaternionWide.WriteFirst(LocalBasisB, ref target.LocalBasisB);
        GatherScatter.GetFirst(ref target.MinimumAngle) = MinimumAngle;
        GatherScatter.GetFirst(ref target.MaximumAngle) = MaximumAngle;
        GatherScatter.GetFirst(ref target.TargetVelocity) = TargetVelocity;
        GatherScatter.GetFirst(ref target.MaximumTorque) = MaximumTorque;
        SpringSettingsWide.WriteFirst(SpringSettings, ref target.SpringSettings);
    }

    public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out HingeDrive description)
    {
        ref HingeDrivePrestep source = ref GatherScatter.GetOffsetInstance(ref Buffer<HingeDrivePrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        Vector3Wide.ReadFirst(source.LocalOffsetA, out description.LocalOffsetA);
        Vector3Wide.ReadFirst(source.LocalOffsetB, out description.LocalOffsetB);
        QuaternionWide.ReadFirst(source.LocalBasisA, out description.LocalBasisA);
        QuaternionWide.ReadFirst(source.LocalBasisB, out description.LocalBasisB);
        description.MinimumAngle = GatherScatter.GetFirst(ref source.MinimumAngle);
        description.MaximumAngle = GatherScatter.GetFirst(ref source.MaximumAngle);
        description.TargetVelocity = GatherScatter.GetFirst(ref source.TargetVelocity);
        description.MaximumTorque = GatherScatter.GetFirst(ref source.MaximumTorque);
        SpringSettingsWide.ReadFirst(source.SpringSettings, out description.SpringSettings);
    }
}

internal struct HingeDrivePrestep
{
    public Vector3Wide LocalOffsetA, LocalOffsetB;
    public QuaternionWide LocalBasisA, LocalBasisB;
    public Vector<float> MinimumAngle, MaximumAngle, TargetVelocity, MaximumTorque;
    public SpringSettingsWide SpringSettings;
}

/// <summary>Torque impulses on B around the axis. That of the range is positive when it pushes away from the nearer end.</summary>
internal struct HingeDriveImpulses
{
    public Vector<float> Motor, Range;
}

internal struct HingeDriveFunctions : ITwoBodyConstraintFunctions<HingeDrivePrestep, HingeDriveImpulses>
{
    /// <summary>What a torque impulse of 1 between the bodies does while the hinge stays closed.</summary>
    private struct Response
    {
        /// <summary>Changes of the four velocities.</summary>
        public Vector3Wide LinearA, AngularA, LinearB, AngularB;

        /// <summary>
        /// The impulse with which the hinge answers, on A. The change it makes also is how much a speed with which the
        /// hinge comes apart counts as rotation, which is what makes both directions of the calculation agree.
        /// </summary>
        public Vector3Wide Reaction;

        public Vector<float> InverseMass;
    }

    public static bool RequiresIncrementalSubstepUpdates => false;

    public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide velocityA, in BodyVelocityWide velocityB, ref HingeDrivePrestep prestep) { }

    private static void ComputeResponse(in Vector3Wide axis, in Vector3Wide offsetA, in Vector3Wide offsetB,
        in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, out Response response)
    {
        Symmetric3x3Wide.TransformWithoutOverlap(axis, inertiaA.InverseInertiaTensor, out Vector3Wide negatedTurnA);
        Symmetric3x3Wide.TransformWithoutOverlap(axis, inertiaB.InverseInertiaTensor, out Vector3Wide turnB);

        // How fast the torque alone would pull the hinge apart, and the impulse in the hinge that prevents it.
        Vector3Wide.CrossWithoutOverlap(negatedTurnA, offsetA, out Vector3Wide openingA);
        Vector3Wide.CrossWithoutOverlap(turnB, offsetB, out Vector3Wide openingB);
        BallSocketShared.ComputeEffectiveMass(inertiaA, inertiaB, offsetA, offsetB, Vector<float>.One, out Symmetric3x3Wide hingeMass);
        Symmetric3x3Wide.TransformWithoutOverlap(openingA + openingB, hingeMass, out response.Reaction);

        Vector3Wide.CrossWithoutOverlap(offsetA, response.Reaction, out Vector3Wide leverA);
        Vector3Wide.CrossWithoutOverlap(response.Reaction, offsetB, out Vector3Wide leverB);
        Symmetric3x3Wide.TransformWithoutOverlap(leverA, inertiaA.InverseInertiaTensor, out Vector3Wide reactionTurnA);
        Symmetric3x3Wide.TransformWithoutOverlap(leverB, inertiaB.InverseInertiaTensor, out Vector3Wide reactionTurnB);
        response.LinearA = response.Reaction * inertiaA.InverseMass;
        response.AngularA = reactionTurnA - negatedTurnA;
        response.LinearB = -response.Reaction * inertiaB.InverseMass;
        response.AngularB = reactionTurnB + turnB;
        response.InverseMass = Vector3Wide.Dot(axis, response.AngularB - response.AngularA);
    }

    private static void Apply(in Response response, in Vector<float> impulse, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        velocityA.Linear += response.LinearA * impulse;
        velocityA.Angular += response.AngularA * impulse;
        velocityB.Linear += response.LinearB * impulse;
        velocityB.Angular += response.AngularB * impulse;
    }

    /// <summary>How fast B turns against A, with the correction for a hinge that is coming apart.</summary>
    private static Vector<float> Speed(in Response response, in Vector3Wide axis, in Vector3Wide offsetA, in Vector3Wide offsetB,
        in BodyVelocityWide velocityA, in BodyVelocityWide velocityB)
    {
        Vector3Wide.CrossWithoutOverlap(velocityA.Angular, offsetA, out Vector3Wide swingA);
        Vector3Wide.CrossWithoutOverlap(velocityB.Angular, offsetB, out Vector3Wide swingB);
        Vector3Wide opening = velocityA.Linear + swingA - velocityB.Linear - swingB;
        return Vector3Wide.Dot(axis, velocityB.Angular - velocityA.Angular) + Vector3Wide.Dot(response.Reaction, opening);
    }

    /// <summary>
    /// Finds the end of the range that is nearer. <paramref name="direction"/> leads from it back into the range, and
    /// <paramref name="error"/> is how far the angle is beyond it.
    /// </summary>
    private static void FindEnd(in HingeDrivePrestep prestep, in QuaternionWide orientationA, in QuaternionWide orientationB,
        out Vector3Wide axis, out Vector<float> direction, out Vector<float> error)
    {
        TwistServoFunctions.ComputeJacobian(orientationA, orientationB, prestep.LocalBasisA, prestep.LocalBasisB,
            out Vector3Wide basisBX, out Vector3Wide basisBZ, out Matrix3x3Wide basisA, out _);
        axis = basisA.Z;
        TwistServoFunctions.ComputeCurrentAngle(basisBX, basisBZ, basisA, out Vector<float> angle);
        MathHelper.GetSignedAngleDifference(prestep.MinimumAngle, angle, out Vector<float> beyondMinimum);
        MathHelper.GetSignedAngleDifference(prestep.MaximumAngle, angle, out Vector<float> beyondMaximum);
        Vector<int> useMinimum = NVector.LessThan(NVector.Abs(beyondMinimum), NVector.Abs(beyondMaximum)) | IsHeld(prestep);
        direction = NVector.ConditionalSelect(useMinimum, Vector<float>.One, -Vector<float>.One);
        error = NVector.ConditionalSelect(useMinimum, -beyondMinimum, beyondMaximum);
        error = NVector.ConditionalSelect(HasRange(prestep), error, new Vector<float>(-1e10f));
    }

    private static Vector<int> IsHeld(in HingeDrivePrestep prestep) => HasRange(prestep) & NVector.Equals(prestep.MinimumAngle, prestep.MaximumAngle);

    private static Vector<int> HasRange(in HingeDrivePrestep prestep) => NVector.LessThan(prestep.MinimumAngle, new Vector<float>(float.MaxValue));

    public static void WarmStart(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
        in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
        ref HingeDrivePrestep prestep, ref HingeDriveImpulses accumulated, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        FindEnd(prestep, orientationA, orientationB, out Vector3Wide axis, out Vector<float> direction, out _);
        QuaternionWide.TransformWithoutOverlap(prestep.LocalOffsetA, orientationA, out Vector3Wide offsetA);
        QuaternionWide.TransformWithoutOverlap(prestep.LocalOffsetB, orientationB, out Vector3Wide offsetB);
        ComputeResponse(axis, offsetA, offsetB, inertiaA, inertiaB, out Response response);
        Apply(response, accumulated.Motor + accumulated.Range * direction, ref velocityA, ref velocityB);
    }

    public static void Solve(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
        in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB, float dt, float inverseDt,
        ref HingeDrivePrestep prestep, ref HingeDriveImpulses accumulated, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        FindEnd(prestep, orientationA, orientationB, out Vector3Wide axis, out Vector<float> direction, out Vector<float> error);
        QuaternionWide.TransformWithoutOverlap(prestep.LocalOffsetA, orientationA, out Vector3Wide offsetA);
        QuaternionWide.TransformWithoutOverlap(prestep.LocalOffsetB, orientationB, out Vector3Wide offsetB);
        ComputeResponse(axis, offsetA, offsetB, inertiaA, inertiaB, out Response response);
        Vector<float> mass = Vector<float>.One / response.InverseMass;

        SpringSettingsWide.ComputeSpringiness(prestep.SpringSettings, dt, out Vector<float> errorToVelocity, out Vector<float> massScale, out Vector<float> impulseScale);
        // Away from the end: just fast enough to arrive there in this substep. Beyond it: back, as the spring says.
        InequalityHelpers.ComputeBiasVelocity(error, errorToVelocity, inverseDt, out Vector<float> slowest);
        Vector<float> fastest = new(AngleRange.MaximumRecoverySpeed);
        Vector<int> isHeld = IsHeld(prestep);
        slowest = NVector.ConditionalSelect(isHeld, NVector.Max(error * errorToVelocity, -fastest), slowest);
        slowest = NVector.Min(slowest, fastest);

        Vector<float> speed = Speed(response, axis, offsetA, offsetB, velocityA, velocityB);
        Vector<float> target = NVector.Max(prestep.TargetVelocity * direction, slowest) * direction;
        Vector<float> maximum = prestep.MaximumTorque * new Vector<float>(dt);
        Vector<float> previous = accumulated.Motor;
        accumulated.Motor = NVector.Min(NVector.Max(previous + (target - speed) * mass, -maximum), maximum);
        Vector<float> impulse = accumulated.Motor - previous;
        speed += impulse * response.InverseMass;

        // Second, because the range has the last word.
        Vector<float> correction = (slowest - speed * direction) * mass * massScale - accumulated.Range * impulseScale;
        previous = accumulated.Range;
        // An end of a range only pushes, equal ends hold.
        accumulated.Range = NVector.ConditionalSelect(isHeld, previous + correction, NVector.Max(previous + correction, Vector<float>.Zero));
        correction = accumulated.Range - previous;
        Apply(response, impulse + correction * direction, ref velocityA, ref velocityB);
    }
}

internal sealed class HingeDriveTypeProcessor : TwoBodyTypeProcessor<HingeDrivePrestep, HingeDriveImpulses, HingeDriveFunctions, AccessAll, AccessAll, AccessAll, AccessAll>
{
    public const int BatchTypeId = AxisPairMotorTypeProcessor.BatchTypeId + 1;
}
