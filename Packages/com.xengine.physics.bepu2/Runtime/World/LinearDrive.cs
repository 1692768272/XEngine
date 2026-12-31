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
/// The motor and the range of a slider, or the range of the distance between two anchors.
/// </summary>
/// <remarks>
/// The limits of the simulation take their whole error back in one substep, which flings a body away that a script put
/// outside of the range or whose range it changed. A strong motor also pushes straight through a limit it does not know
/// of; this one slows down so that it ends there.
/// </remarks>
internal struct LinearDrive : ITwoBodyConstraintDescription<LinearDrive>
{
    /// <summary>How fast a distance outside of its range is brought back at most, in units per second.</summary>
    public const float RecoverySpeed = 4f;

    /// <summary>
    /// Share of a large error that may be taken back per second all the same. Without it a body would be left behind by
    /// one that a script moves by its Transform.
    /// </summary>
    public const float RecoveryRate = 10f;

    public Vector3 LocalOffsetA, LocalOffsetB;

    /// <summary>Unit vector in the space of A. Zero to measure the distance of the anchors in any direction.</summary>
    public Vector3 LocalAxis;

    /// <summary>Offset of B's anchor from that of A. Equal ends hold it.</summary>
    public float Minimum, Maximum;

    /// <summary>Speed of B relative to A.</summary>
    public float TargetVelocity;

    /// <summary>0 for no motor.</summary>
    public float MaximumForce;

    public KernelSpring SpringSettings;

    public static int ConstraintTypeId => LinearDriveTypeProcessor.BatchTypeId;
    public static Type TypeProcessorType => typeof(LinearDriveTypeProcessor);
    public static TypeProcessor CreateTypeProcessor() => new LinearDriveTypeProcessor();

    public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
    {
        ref LinearDrivePrestep target = ref GatherScatter.GetOffsetInstance(ref Buffer<LinearDrivePrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        Vector3Wide.WriteFirst(LocalOffsetA, ref target.LocalOffsetA);
        Vector3Wide.WriteFirst(LocalOffsetB, ref target.LocalOffsetB);
        Vector3Wide.WriteFirst(LocalAxis, ref target.LocalAxis);
        GatherScatter.GetFirst(ref target.Minimum) = Minimum;
        GatherScatter.GetFirst(ref target.Maximum) = Maximum;
        GatherScatter.GetFirst(ref target.TargetVelocity) = TargetVelocity;
        GatherScatter.GetFirst(ref target.MaximumForce) = MaximumForce;
        SpringSettingsWide.WriteFirst(SpringSettings, ref target.SpringSettings);
    }

    public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out LinearDrive description)
    {
        ref LinearDrivePrestep source = ref GatherScatter.GetOffsetInstance(ref Buffer<LinearDrivePrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        Vector3Wide.ReadFirst(source.LocalOffsetA, out description.LocalOffsetA);
        Vector3Wide.ReadFirst(source.LocalOffsetB, out description.LocalOffsetB);
        Vector3Wide.ReadFirst(source.LocalAxis, out description.LocalAxis);
        description.Minimum = GatherScatter.GetFirst(ref source.Minimum);
        description.Maximum = GatherScatter.GetFirst(ref source.Maximum);
        description.TargetVelocity = GatherScatter.GetFirst(ref source.TargetVelocity);
        description.MaximumForce = GatherScatter.GetFirst(ref source.MaximumForce);
        SpringSettingsWide.ReadFirst(source.SpringSettings, out description.SpringSettings);
    }
}

internal struct LinearDrivePrestep
{
    public Vector3Wide LocalOffsetA, LocalOffsetB, LocalAxis;
    public Vector<float> Minimum, Maximum, TargetVelocity, MaximumForce;
    public SpringSettingsWide SpringSettings;
}

/// <summary>Impulses on B along the axis: positive makes the offset grow.</summary>
internal struct LinearDriveImpulses
{
    public Vector<float> Range, Motor;
}

internal struct LinearDriveFunctions : ITwoBodyConstraintFunctions<LinearDrivePrestep, LinearDriveImpulses>
{
    public static bool RequiresIncrementalSubstepUpdates => false;

    public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide velocityA, in BodyVelocityWide velocityB, ref LinearDrivePrestep prestep) { }

    /// <summary>The axis from A to B, the present offset along it, and the levers with which an impulse on B turns the bodies.</summary>
    private static void Measure(in Vector3Wide ab, in QuaternionWide orientationA, in QuaternionWide orientationB, in LinearDrivePrestep prestep,
        out Vector3Wide axis, out Vector<float> offset, out Vector3Wide leverA, out Vector3Wide leverB)
    {
        QuaternionWide.TransformWithoutOverlap(prestep.LocalOffsetA, orientationA, out Vector3Wide offsetA);
        QuaternionWide.TransformWithoutOverlap(prestep.LocalOffsetB, orientationB, out Vector3Wide offsetB);
        QuaternionWide.TransformWithoutOverlap(prestep.LocalAxis, orientationA, out Vector3Wide fixedAxis);
        Vector3Wide anchorB = ab + offsetB, span = anchorB - offsetA;
        Vector3Wide.Length(span, out Vector<float> distance);
        Vector<int> hasAxis = NVector.GreaterThan(Vector3Wide.Dot(prestep.LocalAxis, prestep.LocalAxis), Vector<float>.Zero);
        // Anchors at the same point can move apart in any direction, so any will do.
        Vector3Wide up;
        up.X = up.Z = Vector<float>.Zero;
        up.Y = Vector<float>.One;
        Vector3Wide.ConditionalSelect(NVector.GreaterThan(distance, new Vector<float>(1e-9f)), span / distance, up, out Vector3Wide along);
        Vector3Wide.ConditionalSelect(hasAxis, fixedAxis, along, out axis);
        offset = NVector.ConditionalSelect(hasAxis, Vector3Wide.Dot(span, axis), distance);
        Vector3Wide.CrossWithoutOverlap(axis, anchorB, out leverA);
        Vector3Wide.CrossWithoutOverlap(offsetB, axis, out leverB);
    }

    private static void Apply(in Vector3Wide axis, in Vector3Wide turnA, in Vector3Wide turnB, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB,
        in Vector<float> impulse, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        velocityA.Linear -= axis * (impulse * inertiaA.InverseMass);
        velocityA.Angular += turnA * impulse;
        velocityB.Linear += axis * (impulse * inertiaB.InverseMass);
        velocityB.Angular += turnB * impulse;
    }

    public static void WarmStart(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
        in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
        ref LinearDrivePrestep prestep, ref LinearDriveImpulses accumulated, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        Measure(positionB - positionA, orientationA, orientationB, prestep, out Vector3Wide axis, out _, out Vector3Wide leverA, out Vector3Wide leverB);
        Symmetric3x3Wide.TransformWithoutOverlap(leverA, inertiaA.InverseInertiaTensor, out Vector3Wide turnA);
        Symmetric3x3Wide.TransformWithoutOverlap(leverB, inertiaB.InverseInertiaTensor, out Vector3Wide turnB);
        Apply(axis, turnA, turnB, inertiaA, inertiaB, accumulated.Motor + accumulated.Range, ref velocityA, ref velocityB);
    }

    public static void Solve(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
        in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB, float dt, float inverseDt,
        ref LinearDrivePrestep prestep, ref LinearDriveImpulses accumulated, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        Measure(positionB - positionA, orientationA, orientationB, prestep, out Vector3Wide axis, out Vector<float> offset, out Vector3Wide leverA, out Vector3Wide leverB);
        Symmetric3x3Wide.TransformWithoutOverlap(leverA, inertiaA.InverseInertiaTensor, out Vector3Wide turnA);
        Symmetric3x3Wide.TransformWithoutOverlap(leverB, inertiaB.InverseInertiaTensor, out Vector3Wide turnB);
        Vector<float> inverseMass = inertiaA.InverseMass + inertiaB.InverseMass + Vector3Wide.Dot(leverA, turnA) + Vector3Wide.Dot(leverB, turnB);

        Vector<float> belowMinimum = prestep.Minimum - offset, aboveMaximum = offset - prestep.Maximum;
        Vector<int> useMinimum = NVector.GreaterThan(belowMinimum, aboveMaximum);
        Vector<float> direction = NVector.ConditionalSelect(useMinimum, Vector<float>.One, -Vector<float>.One);
        SpringSettingsWide.ComputeSpringiness(prestep.SpringSettings, dt, out Vector<float> errorToVelocity, out Vector<float> massScale, out Vector<float> impulseScale);
        // Away from the end: just fast enough to arrive there in this substep. Beyond it: back, as the spring says.
        Vector<float> error = NVector.ConditionalSelect(useMinimum, belowMinimum, aboveMaximum);
        InequalityHelpers.ComputeBiasVelocity(error, errorToVelocity, inverseDt, out Vector<float> wanted);
        Vector<float> fastest = NVector.Max(new Vector<float>(LinearDrive.RecoverySpeed), error * new Vector<float>(LinearDrive.RecoveryRate));

        Vector<float> speed = Vector3Wide.Dot(axis, velocityB.Linear - velocityA.Linear) + Vector3Wide.Dot(leverA, velocityA.Angular) + Vector3Wide.Dot(leverB, velocityB.Angular);
        Vector<float> target = NVector.Max(prestep.TargetVelocity * direction, NVector.Min(wanted, fastest)) * direction;
        Vector<float> maximum = prestep.MaximumForce * new Vector<float>(dt);
        Vector<float> previous = accumulated.Motor;
        accumulated.Motor = NVector.Min(NVector.Max(previous + (target - speed) / inverseMass, -maximum), maximum);
        Vector<float> impulse = accumulated.Motor - previous;
        speed += impulse * inverseMass;

        // Second, because the range has the last word. An end of it only pushes, equal ends hold.
        Vector<int> isHeld = NVector.Equals(prestep.Minimum, prestep.Maximum);
        previous = accumulated.Range;
        Vector<float> total = RangeSpring.Solve(previous * direction, speed * direction, wanted, fastest, Vector<float>.One / inverseMass, massScale, impulseScale);
        accumulated.Range = NVector.ConditionalSelect(isHeld, total, NVector.Max(total, Vector<float>.Zero)) * direction;
        Apply(axis, turnA, turnB, inertiaA, inertiaB, impulse + accumulated.Range - previous, ref velocityA, ref velocityB);
    }
}

internal sealed class LinearDriveTypeProcessor : TwoBodyTypeProcessor<LinearDrivePrestep, LinearDriveImpulses, LinearDriveFunctions, AccessAll, AccessAll, AccessAll, AccessAll>
{
    public const int BatchTypeId = ConeRangeTypeProcessor.BatchTypeId + 1;
}
