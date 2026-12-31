// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;

using BepuUtilities;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Where a shape sits relative to its body, or in the world for static geometry: scale along the shape's own axes,
/// then rotation, then translation.
/// </summary>
internal struct ShapePlacement
{
    public NVector3 Position;
    public NQuaternion Orientation;

    /// <summary>Scale along the shape's own axes. A negative axis mirrors.</summary>
    public NVector3 Scale;

    /// <summary>Rotation and scale in one matrix; its rows are the images of the X, Y and Z axes.</summary>
    public Matrix3x3 Linear;

    /// <summary>
    /// True when <see cref="Linear"/> cannot be written as a rotation of a scale. Only nested
    /// <see cref="TransformedShape"/>s under a non-uniform scale get here.
    /// </summary>
    public bool Sheared;

    public ShapePlacement(NVector3 position, NQuaternion orientation, NVector3 scale)
    {
        Position = position;
        Orientation = orientation;
        Scale = scale;
        Sheared = false;
        Matrix3x3.CreateFromQuaternion(orientation, out Linear);
        Linear.X *= scale.X;
        Linear.Y *= scale.Y;
        Linear.Z *= scale.Z;
    }

    public static ShapePlacement Identity => new(NVector3.Zero, NQuaternion.Identity, NVector3.One);

    public readonly RigidPose Pose => new(Position, Orientation);

    public readonly float Determinant => NVector3.Dot(Linear.X, NVector3.Cross(Linear.Y, Linear.Z));

    public readonly NVector3 Transform(NVector3 point)
    {
        Matrix3x3.Transform(point, Linear, out NVector3 result);
        return result + Position;
    }

    /// <summary>The placement of something that is itself placed inside this one.</summary>
    public readonly ShapePlacement Nest(NVector3 position, NQuaternion orientation, NVector3 scale)
    {
        NVector3 worldPosition = Transform(position);

        if (!Sheared && IsUniform(Scale) && Scale.X > 0f)
            return new ShapePlacement(worldPosition, BepuMath.Compose(Orientation, orientation), Scale * scale);
        if (!Sheared && BepuMath.IsIdentity(orientation))
            return new ShapePlacement(worldPosition, Orientation, Scale * scale);

        var inner = new ShapePlacement(NVector3.Zero, orientation, scale);
        ShapePlacement result = default;
        result.Position = worldPosition;
        result.Orientation = NQuaternion.Identity;
        result.Scale = NVector3.One;
        result.Sheared = true;
        Matrix3x3.Multiply(inner.Linear, Linear, out result.Linear);
        return result;
    }

    public static bool IsUniform(NVector3 scale) => NearlyEqual(scale.X, scale.Y) && NearlyEqual(scale.X, scale.Z);

    /// <summary>Whether two scale factors are the same up to the rounding of a transform hierarchy.</summary>
    public static bool NearlyEqual(float a, float b)
        => MathF.Abs(a - b) <= 1e-4f * MathF.Max(MathF.Abs(a), MathF.Abs(b));
}
