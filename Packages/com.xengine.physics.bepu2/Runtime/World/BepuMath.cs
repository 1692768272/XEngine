// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Runtime.CompilerServices;

using BepuUtilities;

using XEngine.Vector;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Conversions between the engine's vector types and <c>System.Numerics</c>, which the simulation uses.
/// Both sides are right handed and store quaternions as xyzw, so nothing changes but the type.
/// </summary>
internal static class BepuMath
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static NVector3 ToNumerics(this Float3 v) => new(v.X, v.Y, v.Z);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Float3 ToEngine(this NVector3 v) => new(v.X, v.Y, v.Z);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Quaternion ToEngine(this NQuaternion q) => new(q.X, q.Y, q.Z, q.W);

    /// <summary>
    /// Converts a rotation and makes it unit length. The simulation never renormalises what it is given, so a
    /// rotation that drifted by composing many small ones would skew inertia. A degenerate one becomes identity.
    /// </summary>
    public static NQuaternion ToNumerics(this Quaternion q)
    {
        float lengthSquared = q.X * q.X + q.Y * q.Y + q.Z * q.Z + q.W * q.W;
        if (!(lengthSquared > 1e-12f) || !float.IsFinite(lengthSquared)) return NQuaternion.Identity;
        float scale = 1f / System.MathF.Sqrt(lengthSquared);
        return new NQuaternion(q.X * scale, q.Y * scale, q.Z * scale, q.W * scale);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool IsFinite(NVector3 v) => float.IsFinite(v.X + v.Y + v.Z);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool IsFinite(NQuaternion q) => float.IsFinite(q.X + q.Y + q.Z + q.W);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static NVector3 Rotate(NQuaternion rotation, NVector3 v) => QuaternionEx.Transform(v, rotation);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static NVector3 RotateInverse(NQuaternion rotation, NVector3 v) => QuaternionEx.Transform(v, NQuaternion.Conjugate(rotation));

    /// <summary>The rotation that applies <paramref name="inner"/> first and <paramref name="outer"/> second.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static NQuaternion Compose(NQuaternion outer, NQuaternion inner) => NQuaternion.Normalize(outer * inner);

    /// <summary>Whether a rotation is identity up to rounding. The sign of a quaternion does not matter.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool IsIdentity(NQuaternion q) => q.X * q.X + q.Y * q.Y + q.Z * q.Z < 1e-12f;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static float MaxComponent(NVector3 v) => System.MathF.Max(v.X, System.MathF.Max(v.Y, v.Z));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static float MinComponent(NVector3 v) => System.MathF.Min(v.X, System.MathF.Min(v.Y, v.Z));
}
