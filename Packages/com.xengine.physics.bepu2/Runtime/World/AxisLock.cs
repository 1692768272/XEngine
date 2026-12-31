// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Numerics;

using BepuPhysics;
using BepuPhysics.Constraints;

using BepuUtilities;
using BepuUtilities.Memory;

namespace XEngine.Bepu2;

/// <summary>
/// Holds world-space components of a body's velocity at zero, for <see cref="Rigidbody3D.Constraints"/>. With nothing
/// locked it does nothing except make the body part of the solver, which then moves it once per substep.
/// </summary>
internal struct AxisLock : IOneBodyConstraintDescription<AxisLock>
{
    /// <summary>1 for a locked axis, 0 for a free one.</summary>
    public Vector3 Linear, Angular;

    public static int ConstraintTypeId => AxisLockTypeProcessor.BatchTypeId;
    public static Type TypeProcessorType => typeof(AxisLockTypeProcessor);
    public static TypeProcessor CreateTypeProcessor() => new AxisLockTypeProcessor();

    public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
    {
        ref AxisLockPrestep target = ref GatherScatter.GetOffsetInstance(ref Buffer<AxisLockPrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        Vector3Wide.WriteFirst(Linear, ref target.Linear);
        Vector3Wide.WriteFirst(Angular, ref target.Angular);
    }

    public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out AxisLock description)
    {
        ref AxisLockPrestep source = ref GatherScatter.GetOffsetInstance(ref Buffer<AxisLockPrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        Vector3Wide.ReadFirst(source.Linear, out description.Linear);
        Vector3Wide.ReadFirst(source.Angular, out description.Angular);
    }
}

internal struct AxisLockPrestep
{
    public Vector3Wide Linear, Angular;
}

internal struct AxisLockImpulses
{
    public Vector3Wide Linear, Angular;
}

internal struct AxisLockFunctions : IOneBodyConstraintFunctions<AxisLockPrestep, AxisLockImpulses>
{
    public static bool RequiresIncrementalSubstepUpdates => false;

    public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide velocity, ref AxisLockPrestep prestep) { }

    public static void WarmStart(in Vector3Wide position, in QuaternionWide orientation, in BodyInertiaWide inertia,
        ref AxisLockPrestep prestep, ref AxisLockImpulses accumulated, ref BodyVelocityWide velocity)
        => Apply(inertia, accumulated.Linear, accumulated.Angular, ref velocity);

    public static void Solve(in Vector3Wide position, in QuaternionWide orientation, in BodyInertiaWide inertia, float dt, float inverseDt,
        ref AxisLockPrestep prestep, ref AxisLockImpulses accumulated, ref BodyVelocityWide velocity)
    {
        Vector<float> mass = Vector<float>.One / inertia.InverseMass;
        Vector3Wide linear;
        linear.X = -velocity.Linear.X * prestep.Linear.X * mass;
        linear.Y = -velocity.Linear.Y * prestep.Linear.Y * mass;
        linear.Z = -velocity.Linear.Z * prestep.Linear.Z * mass;

        // The effective mass of the locked axes only. Rows of free axes become identity, so the matrix stays invertible.
        Symmetric3x3Wide i = inertia.InverseInertiaTensor;
        Vector3Wide locked = prestep.Angular;
        Vector<float> one = Vector<float>.One;
        Symmetric3x3Wide k;
        k.XX = locked.X * i.XX + (one - locked.X);
        k.YX = locked.Y * locked.X * i.YX;
        k.YY = locked.Y * i.YY + (one - locked.Y);
        k.ZX = locked.Z * locked.X * i.ZX;
        k.ZY = locked.Z * locked.Y * i.ZY;
        k.ZZ = locked.Z * i.ZZ + (one - locked.Z);
        Symmetric3x3Wide.Invert(k, out Symmetric3x3Wide effectiveMass);

        Vector3Wide residual;
        residual.X = -velocity.Angular.X * locked.X;
        residual.Y = -velocity.Angular.Y * locked.Y;
        residual.Z = -velocity.Angular.Z * locked.Z;
        Symmetric3x3Wide.TransformWithoutOverlap(residual, effectiveMass, out Vector3Wide angular);

        accumulated.Linear += linear;
        accumulated.Angular += angular;
        Apply(inertia, linear, angular, ref velocity);
    }

    private static void Apply(in BodyInertiaWide inertia, in Vector3Wide linear, in Vector3Wide angular, ref BodyVelocityWide velocity)
    {
        velocity.Linear += linear * inertia.InverseMass;
        Symmetric3x3Wide.TransformWithoutOverlap(angular, inertia.InverseInertiaTensor, out Vector3Wide change);
        velocity.Angular += change;
    }
}

internal sealed class AxisLockTypeProcessor : OneBodyTypeProcessor<AxisLockPrestep, AxisLockImpulses, AxisLockFunctions, AccessAll, AccessAll>
{
    /// <summary>First id after the ones the simulation uses. Other constraints of this package must take higher ones.</summary>
    public const int BatchTypeId = 56;
}
