// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Numerics;

using BepuPhysics;
using BepuPhysics.Constraints;

using BepuUtilities;
using BepuUtilities.Memory;

using NVector = System.Numerics.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Drives the speed of body B along or around an axis of its own, minus that of body A along or around another one, to
/// a target. The motors of the simulation measure both bodies on one axis, which cannot describe a shaft with a bend or
/// a pair of gears, and the linear one also turns the bodies when they are not in line.
/// </summary>
internal struct AxisPairMotor : ITwoBodyConstraintDescription<AxisPairMotor>
{
    /// <summary>In the space of the body; zero for the part that does not count.</summary>
    public Vector3 LinearA, AngularA, LinearB, AngularB;

    public float TargetVelocity;

    /// <summary>In N or N·m.</summary>
    public float MaximumForce;

    public static int ConstraintTypeId => AxisPairMotorTypeProcessor.BatchTypeId;
    public static Type TypeProcessorType => typeof(AxisPairMotorTypeProcessor);
    public static TypeProcessor CreateTypeProcessor() => new AxisPairMotorTypeProcessor();

    public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
    {
        ref AxisPairMotorPrestep target = ref GatherScatter.GetOffsetInstance(ref Buffer<AxisPairMotorPrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        Vector3Wide.WriteFirst(LinearA, ref target.LinearA);
        Vector3Wide.WriteFirst(AngularA, ref target.AngularA);
        Vector3Wide.WriteFirst(LinearB, ref target.LinearB);
        Vector3Wide.WriteFirst(AngularB, ref target.AngularB);
        GatherScatter.GetFirst(ref target.TargetVelocity) = TargetVelocity;
        GatherScatter.GetFirst(ref target.MaximumForce) = MaximumForce;
    }

    public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out AxisPairMotor description)
    {
        ref AxisPairMotorPrestep source = ref GatherScatter.GetOffsetInstance(ref Buffer<AxisPairMotorPrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        Vector3Wide.ReadFirst(source.LinearA, out description.LinearA);
        Vector3Wide.ReadFirst(source.AngularA, out description.AngularA);
        Vector3Wide.ReadFirst(source.LinearB, out description.LinearB);
        Vector3Wide.ReadFirst(source.AngularB, out description.AngularB);
        description.TargetVelocity = GatherScatter.GetFirst(ref source.TargetVelocity);
        description.MaximumForce = GatherScatter.GetFirst(ref source.MaximumForce);
    }
}

internal struct AxisPairMotorPrestep
{
    public Vector3Wide LinearA, AngularA, LinearB, AngularB;
    public Vector<float> TargetVelocity, MaximumForce;
}

internal struct AxisPairMotorFunctions : ITwoBodyConstraintFunctions<AxisPairMotorPrestep, Vector<float>>
{
    public static bool RequiresIncrementalSubstepUpdates => false;

    public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide velocityA, in BodyVelocityWide velocityB, ref AxisPairMotorPrestep prestep) { }

    /// <summary>What the speed depends on: the axes in world space, those of A reversed.</summary>
    private static void ComputeJacobians(in AxisPairMotorPrestep prestep, in QuaternionWide orientationA, in QuaternionWide orientationB,
        out Vector3Wide linearA, out Vector3Wide angularA, out Vector3Wide linearB, out Vector3Wide angularB)
    {
        QuaternionWide.TransformWithoutOverlap(prestep.LinearA, orientationA, out linearA);
        QuaternionWide.TransformWithoutOverlap(prestep.AngularA, orientationA, out angularA);
        QuaternionWide.TransformWithoutOverlap(prestep.LinearB, orientationB, out linearB);
        QuaternionWide.TransformWithoutOverlap(prestep.AngularB, orientationB, out angularB);
        linearA = -linearA;
        angularA = -angularA;
    }

    public static void WarmStart(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
        in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
        ref AxisPairMotorPrestep prestep, ref Vector<float> accumulated, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        ComputeJacobians(prestep, orientationA, orientationB, out Vector3Wide linearA, out Vector3Wide angularA, out Vector3Wide linearB, out Vector3Wide angularB);
        Symmetric3x3Wide.TransformWithoutOverlap(angularA, inertiaA.InverseInertiaTensor, out Vector3Wide turnA);
        Symmetric3x3Wide.TransformWithoutOverlap(angularB, inertiaB.InverseInertiaTensor, out Vector3Wide turnB);
        Apply(linearA, turnA, inertiaA.InverseMass, linearB, turnB, inertiaB.InverseMass, accumulated, ref velocityA, ref velocityB);
    }

    public static void Solve(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
        in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB, float dt, float inverseDt,
        ref AxisPairMotorPrestep prestep, ref Vector<float> accumulated, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        ComputeJacobians(prestep, orientationA, orientationB, out Vector3Wide linearA, out Vector3Wide angularA, out Vector3Wide linearB, out Vector3Wide angularB);
        Symmetric3x3Wide.TransformWithoutOverlap(angularA, inertiaA.InverseInertiaTensor, out Vector3Wide turnA);
        Symmetric3x3Wide.TransformWithoutOverlap(angularB, inertiaB.InverseInertiaTensor, out Vector3Wide turnB);
        Vector<float> inverseMass = Vector3Wide.Dot(linearA, linearA) * inertiaA.InverseMass + Vector3Wide.Dot(angularA, turnA)
                                    + Vector3Wide.Dot(linearB, linearB) * inertiaB.InverseMass + Vector3Wide.Dot(angularB, turnB);

        Vector<float> speed = Vector3Wide.Dot(linearA, velocityA.Linear) + Vector3Wide.Dot(angularA, velocityA.Angular)
                              + Vector3Wide.Dot(linearB, velocityB.Linear) + Vector3Wide.Dot(angularB, velocityB.Angular);
        Vector<float> impulse = (prestep.TargetVelocity - speed) / inverseMass;

        Vector<float> maximum = prestep.MaximumForce * new Vector<float>(dt);
        Vector<float> previous = accumulated;
        accumulated = NVector.Min(NVector.Max(accumulated + impulse, -maximum), maximum);
        Apply(linearA, turnA, inertiaA.InverseMass, linearB, turnB, inertiaB.InverseMass, accumulated - previous, ref velocityA, ref velocityB);
    }

    private static void Apply(in Vector3Wide linearA, in Vector3Wide turnA, in Vector<float> inverseMassA,
        in Vector3Wide linearB, in Vector3Wide turnB, in Vector<float> inverseMassB,
        in Vector<float> impulse, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        velocityA.Linear += linearA * (impulse * inverseMassA);
        velocityA.Angular += turnA * impulse;
        velocityB.Linear += linearB * (impulse * inverseMassB);
        velocityB.Angular += turnB * impulse;
    }
}

internal sealed class AxisPairMotorTypeProcessor : TwoBodyTypeProcessor<AxisPairMotorPrestep, Vector<float>, AxisPairMotorFunctions, AccessAll, AccessAll, AccessAll, AccessAll>
{
    public const int BatchTypeId = AxisLockTypeProcessor.BatchTypeId + 1;
}
