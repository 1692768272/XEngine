// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Numerics;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Constraints;

using BepuUtilities;
using BepuUtilities.Memory;

using KernelSpring = BepuPhysics.Constraints.SpringSettings;
using NVector = System.Numerics.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Keeps an angle between two bodies in a range, or at one value. The base for the kinds of angles below, which differ in
/// how they measure.
/// </summary>
internal struct AngleRange
{
    /// <summary>
    /// How fast an angle outside of its range is brought back, in radians per second. A body can get there at once, for
    /// example when a script narrows the range or turns a ragdoll on in a wild pose, and a stiff spring would fling it.
    /// </summary>
    public const float MaximumRecoverySpeed = 4f;

    /// <summary>
    /// In the space of each body. The Z axis is the axis of the joint, and the X axes point the same way at angle 0.
    /// </summary>
    public Quaternion LocalBasisA, LocalBasisB;

    /// <summary>
    /// Angle of B relative to A in radians. Equal ends hold the bodies there. The largest finite number, with its sign, for
    /// an end that is no limit.
    /// </summary>
    public float Minimum, Maximum;

    public KernelSpring SpringSettings;

    public readonly void Write(ref TypeBatch batch, int bundleIndex, int innerIndex)
    {
        ref AngleRangePrestep target = ref GatherScatter.GetOffsetInstance(ref Buffer<AngleRangePrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        QuaternionWide.WriteFirst(LocalBasisA, ref target.LocalBasisA);
        QuaternionWide.WriteFirst(LocalBasisB, ref target.LocalBasisB);
        GatherScatter.GetFirst(ref target.Minimum) = Minimum;
        GatherScatter.GetFirst(ref target.Maximum) = Maximum;
        SpringSettingsWide.WriteFirst(SpringSettings, ref target.SpringSettings);
    }

    public static AngleRange Read(ref TypeBatch batch, int bundleIndex, int innerIndex)
    {
        ref AngleRangePrestep source = ref GatherScatter.GetOffsetInstance(ref Buffer<AngleRangePrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
        AngleRange range;
        QuaternionWide.ReadFirst(source.LocalBasisA, out range.LocalBasisA);
        QuaternionWide.ReadFirst(source.LocalBasisB, out range.LocalBasisB);
        range.Minimum = GatherScatter.GetFirst(ref source.Minimum);
        range.Maximum = GatherScatter.GetFirst(ref source.Maximum);
        SpringSettingsWide.ReadFirst(source.SpringSettings, out range.SpringSettings);
        return range;
    }
}

/// <summary>The spring behind the end of a range.</summary>
internal static class RangeSpring
{
    /// <summary>
    /// The impulse that a spring should have given by the end of the substep. It takes a body back into the range no faster
    /// than <paramref name="fastest"/>.
    /// </summary>
    /// <remarks>
    /// Only the speed is limited, not the force. A soft limit under a heavy load gives way far, and there it needs all of
    /// its force to hold the load.
    /// </remarks>
    /// <param name="previous">The impulse so far. Positive, like the speeds, is the way back.</param>
    /// <param name="speed">How fast the body is on its way back.</param>
    /// <param name="wanted">The speed the spring asks for.</param>
    /// <param name="fastest">The most it may ask for.</param>
    /// <param name="mass">What the impulse has to move.</param>
    /// <param name="massScale">Of the spring.</param>
    /// <param name="impulseScale">Of the spring.</param>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector<float> Solve(in Vector<float> previous, in Vector<float> speed, in Vector<float> wanted, in Vector<float> fastest,
        in Vector<float> mass, in Vector<float> massScale, in Vector<float> impulseScale)
    {
        Vector<float> given = previous - previous * impulseScale, softMass = mass * massScale;
        Vector<float> spring = given + (wanted - speed) * softMass;
        // As much as it takes to move that fast. Who is faster already is not stopped, except by the damping of the spring.
        Vector<float> limit = NVector.Max(previous + (fastest - speed) * mass, given + (NVector.Min(wanted, fastest) - speed) * softMass);
        return NVector.Min(spring, limit);
    }
}

internal struct AngleRangePrestep
{
    public QuaternionWide LocalBasisA, LocalBasisB;
    public Vector<float> Minimum, Maximum;
    public SpringSettingsWide SpringSettings;
}

internal struct AngleRangeImpulses
{
    /// <summary>Torque impulse on B in the direction of growing angles.</summary>
    public Vector<float> Impulse;

    /// <summary>The <c>side</c> of the measurement that belongs to it. 0 for none yet.</summary>
    public Vector<float> Side;
}

/// <summary>A way to measure an angle between two bodies.</summary>
internal interface IAngleMeasure
{
    /// <param name="basisA">Orientation of the joint's basis on A in the world.</param>
    /// <param name="basisB">The same on B.</param>
    /// <param name="axis">The unit vector around which the angle grows exactly as fast as B turns against A.</param>
    /// <param name="angle">The angle in radians.</param>
    /// <param name="side">
    /// Changes its sign, and is small, when the bodies pass through a pose where the direction of growing angles turns
    /// around.
    /// </param>
    static abstract void Measure(in QuaternionWide basisA, in QuaternionWide basisB, out Vector3Wide axis, out Vector<float> angle, out Vector<float> side);
}

internal struct AngleRangeFunctions<TMeasure> : ITwoBodyConstraintFunctions<AngleRangePrestep, AngleRangeImpulses> where TMeasure : unmanaged, IAngleMeasure
{
    public static bool RequiresIncrementalSubstepUpdates => false;

    public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide velocityA, in BodyVelocityWide velocityB, ref AngleRangePrestep prestep) { }

    private static void Measure(in AngleRangePrestep prestep, in QuaternionWide orientationA, in QuaternionWide orientationB,
        in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB,
        out Vector3Wide axis, out Vector<float> angle, out Vector<float> side, out Vector3Wide turnA, out Vector3Wide turnB)
    {
        QuaternionWide.ConcatenateWithoutOverlap(prestep.LocalBasisA, orientationA, out QuaternionWide basisA);
        QuaternionWide.ConcatenateWithoutOverlap(prestep.LocalBasisB, orientationB, out QuaternionWide basisB);
        TMeasure.Measure(basisA, basisB, out axis, out angle, out side);
        Symmetric3x3Wide.TransformWithoutOverlap(axis, inertiaA.InverseInertiaTensor, out turnA);
        Symmetric3x3Wide.TransformWithoutOverlap(axis, inertiaB.InverseInertiaTensor, out turnB);
    }

    public static void WarmStart(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
        in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
        ref AngleRangePrestep prestep, ref AngleRangeImpulses accumulated, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        Measure(prestep, orientationA, orientationB, inertiaA, inertiaB, out _, out _, out Vector<float> side, out Vector3Wide turnA, out Vector3Wide turnB);

        // The force goes on in the same direction, which is called the opposite one now. Without this it would be applied
        // reversed for one substep, which is a kick. A script that sets a rotation can also change the sign, but not close
        // to 0.
        Vector<int> hasTurnedAround = NVector.LessThan(side * accumulated.Side, Vector<float>.Zero) & NVector.LessThan(NVector.Abs(side), new Vector<float>(0.25f));
        accumulated.Impulse = NVector.ConditionalSelect(hasTurnedAround, -accumulated.Impulse, accumulated.Impulse);
        accumulated.Side = side;
        velocityA.Angular -= turnA * accumulated.Impulse;
        velocityB.Angular += turnB * accumulated.Impulse;
    }

    public static void Solve(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
        in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB, float dt, float inverseDt,
        ref AngleRangePrestep prestep, ref AngleRangeImpulses accumulated, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        Measure(prestep, orientationA, orientationB, inertiaA, inertiaB,
            out Vector3Wide axis, out Vector<float> angle, out accumulated.Side, out Vector3Wide turnA, out Vector3Wide turnB);
        SpringSettingsWide.ComputeSpringiness(prestep.SpringSettings, dt, out Vector<float> errorToVelocity, out Vector<float> massScale, out Vector<float> impulseScale);
        Vector<float> mass = Vector<float>.One / Vector3Wide.Dot(axis, turnA + turnB);

        Vector<float> belowMinimum = prestep.Minimum - angle, aboveMaximum = angle - prestep.Maximum;
        Vector<int> useMinimum = NVector.GreaterThan(belowMinimum, aboveMaximum);
        Vector<int> isHeld = NVector.Equals(prestep.Minimum, prestep.Maximum);
        InequalityHelpers.ComputeBiasVelocity(NVector.ConditionalSelect(useMinimum, belowMinimum, aboveMaximum), errorToVelocity, inverseDt, out Vector<float> bias);

        // Back towards the range counts as positive.
        Vector<float> direction = NVector.ConditionalSelect(useMinimum, Vector<float>.One, -Vector<float>.One);
        Vector<float> speed = Vector3Wide.Dot(axis, velocityB.Angular - velocityA.Angular);
        Vector<float> previous = accumulated.Impulse;
        Vector<float> total = RangeSpring.Solve(previous * direction, speed * direction, bias, new Vector<float>(AngleRange.MaximumRecoverySpeed), mass, massScale, impulseScale);
        // An end of a range only pushes, equal ends hold.
        accumulated.Impulse = NVector.ConditionalSelect(isHeld, total, NVector.Max(total, Vector<float>.Zero)) * direction;
        Vector<float> impulse = accumulated.Impulse - previous;
        velocityA.Angular -= turnA * impulse;
        velocityB.Angular += turnB * impulse;
    }
}

/// <summary>
/// Keeps the twist between two bodies in a range while they may tilt against each other. Twist is within half a turn to
/// either side.
/// </summary>
/// <remarks>
/// It is measured as twice the angle whose sine is the Z part of the relative rotation, as in the built-in physics.
/// Without tilt that is the twist angle, and with more tilt it reads less, down to nothing for bodies that are folded
/// back onto each other. There twist has no meaning, and the twist limit of the simulation, which measures the pure
/// angle, flings bodies away that swing through that pose.
/// </remarks>
internal struct TwistRange : ITwoBodyConstraintDescription<TwistRange>, IAngleMeasure
{
    public AngleRange Range;

    public static int ConstraintTypeId => TwistRangeTypeProcessor.BatchTypeId;
    public static Type TypeProcessorType => typeof(TwistRangeTypeProcessor);
    public static TypeProcessor CreateTypeProcessor() => new TwistRangeTypeProcessor();

    public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex) => Range.Write(ref batch, bundleIndex, innerIndex);

    public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out TwistRange description)
        => description.Range = AngleRange.Read(ref batch, bundleIndex, innerIndex);

    public static void Measure(in QuaternionWide basisA, in QuaternionWide basisB, out Vector3Wide axis, out Vector<float> angle, out Vector<float> side)
    {
        // Both signs of a quaternion are the same rotation. The angle is that of the one with a positive real part.
        QuaternionWide.ConcatenateWithoutOverlap(basisB, QuaternionWide.Conjugate(basisA), out QuaternionWide relative);
        side = relative.W;
        relative = QuaternionWide.ConditionalSelect(NVector.LessThan(side, Vector<float>.Zero), -relative, relative);

        // Without tilt this is the twist axis. It leans away from it with tilt.
        Vector<float> scale = Vector<float>.One / NVector.SquareRoot(NVector.Max(Vector<float>.One - relative.Z * relative.Z, new Vector<float>(1e-6f)));
        Vector3Wide local;
        local.X = relative.Y * scale;
        local.Y = -relative.X * scale;
        local.Z = relative.W * scale;
        QuaternionWide.TransformWithoutOverlap(local, basisA, out axis);
        angle = new Vector<float>(MathF.PI) - new Vector<float>(2f) * MathHelper.Acos(relative.Z);
    }
}

/// <summary>Keeps the angle between two axes in a range from 0 to half a turn.</summary>
/// <remarks>
/// The swing limit of the simulation works with the cosine of the angle, which hardly changes near 0 and 180 degrees. A
/// pose there that it wants to leave, such as one inside a cone that is closed to the axis, gets enormous speeds.
/// </remarks>
internal struct ConeRange : ITwoBodyConstraintDescription<ConeRange>, IAngleMeasure
{
    public AngleRange Range;

    public static int ConstraintTypeId => ConeRangeTypeProcessor.BatchTypeId;
    public static Type TypeProcessorType => typeof(ConeRangeTypeProcessor);
    public static TypeProcessor CreateTypeProcessor() => new ConeRangeTypeProcessor();

    public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex) => Range.Write(ref batch, bundleIndex, innerIndex);

    public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out ConeRange description)
        => description.Range = AngleRange.Read(ref batch, bundleIndex, innerIndex);

    public static void Measure(in QuaternionWide basisA, in QuaternionWide basisB, out Vector3Wide axis, out Vector<float> angle, out Vector<float> side)
    {
        side = Vector<float>.One;
        QuaternionWide.TransformUnitXZ(basisA, out Vector3Wide across, out Vector3Wide axisA);
        Vector3Wide axisB = QuaternionWide.TransformUnitZ(basisB);
        Vector3Wide.CrossWithoutOverlap(axisA, axisB, out Vector3Wide normal);
        Vector3Wide.Length(normal, out Vector<float> sine);
        // Parallel axes can move apart in any direction, so any will do.
        Vector3Wide.ConditionalSelect(NVector.GreaterThan(sine, new Vector<float>(1e-5f)), normal * (Vector<float>.One / sine), across, out axis);

        // The cosine is exact in the middle and the sine at the ends.
        Vector<float> cosine = Vector3Wide.Dot(axisA, axisB);
        Vector<float> small = new Vector<float>(MathF.PI * 0.5f) - MathHelper.Acos(sine);
        Vector<float> nearEnd = NVector.ConditionalSelect(NVector.GreaterThan(cosine, Vector<float>.Zero), small, new Vector<float>(MathF.PI) - small);
        angle = NVector.ConditionalSelect(NVector.LessThan(sine, new Vector<float>(0.7f)), nearEnd, MathHelper.Acos(cosine));
    }
}

internal sealed class TwistRangeTypeProcessor : TwoBodyTypeProcessor<AngleRangePrestep, AngleRangeImpulses, AngleRangeFunctions<TwistRange>, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular>
{
    public const int BatchTypeId = HingeDriveTypeProcessor.BatchTypeId + 1;
}

internal sealed class ConeRangeTypeProcessor : TwoBodyTypeProcessor<AngleRangePrestep, AngleRangeImpulses, AngleRangeFunctions<ConeRange>, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular>
{
    public const int BatchTypeId = TwistRangeTypeProcessor.BatchTypeId + 1;
}
