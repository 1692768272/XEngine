// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>The arithmetic of drags: snapping, and rotating a direction or an angle with the mouse.</summary>
internal static class DragMath
{
    /// <summary>The unit vector of an axis.</summary>
    public static Float3 Unit(int axis) => axis == 0 ? Float3.UnitX : axis == 1 ? Float3.UnitY : Float3.UnitZ;

    /// <summary>Rounds to a multiple of <paramref name="step"/>; a step of 0 changes nothing.</summary>
    public static float Snap(float value, float step) => step > 0 ? MathF.Round(value / step) * step : value;

    /// <summary>Rounds each component to its own step.</summary>
    public static Float3 Snap(Float3 value, Float3 steps)
        => new(Snap(value.X, steps.X), Snap(value.Y, steps.Y), Snap(value.Z, steps.Z));

    /// <summary>
    /// Removes the noise that a round trip through a matrix leaves in the last digits, which would show in the
    /// Inspector as 0.2500001.
    /// </summary>
    public static float Tidy(float value) => MathF.Abs(value) < 1000f ? MathF.Round(value, 5) : value;

    /// <summary>Applies <see cref="Tidy(float)"/> to each component.</summary>
    public static Float3 Tidy(Float3 value) => new(Tidy(value.X), Tidy(value.Y), Tidy(value.Z));

    /// <summary>False for a point that went through the matrix of an object that is flat, with a scale of 0.</summary>
    public static bool IsFinite(Float3 value) => float.IsFinite(value.X) && float.IsFinite(value.Y) && float.IsFinite(value.Z);

    /// <summary>
    /// The step for a movement along a direction that is no axis of its own: that of the axis it follows most.
    /// </summary>
    public static float SnapAlong(Float3 direction, Float3 steps)
    {
        int axis = 0;
        for (int i = 1; i < 3; i++)
            if (MathF.Abs(direction[i]) > MathF.Abs(direction[axis]) + 1e-4f) axis = i;
        return steps[axis];
    }

    /// <summary>
    /// Turns an arrow of fixed length so that its tip follows a mouse that moved by <paramref name="delta"/> in the
    /// plane of the view. The tip moves over a sphere and stays on the half of it where it started, front or back.
    /// </summary>
    /// <param name="arrow">The arrow at the press, from its foot to its tip.</param>
    /// <param name="delta">Movement of the mouse since the press, at the depth of the tip.</param>
    /// <param name="viewDirection">Direction the camera looks in.</param>
    /// <returns>The new direction, with length 1.</returns>
    public static Float3 TurnArrow(Float3 arrow, Float3 delta, Float3 viewDirection)
    {
        float length = Float3.Length(arrow);
        float depth = Float3.Dot(arrow, viewDirection);
        Float3 flat = arrow + delta;
        flat -= viewDirection * Float3.Dot(flat, viewDirection);
        float reach = Float3.Length(flat);
        if (reach >= length) return flat / reach;
        float side = depth > 1e-4f * length ? 1f : -1f; // lying in the plane: come towards the camera
        return (flat + viewDirection * (side * MathF.Sqrt(length * length - reach * reach))) / length;
    }

    /// <summary>
    /// Rounds a direction to steps of <paramref name="degrees"/> in both its heading and its height, so that the main
    /// axes can be hit exactly.
    /// </summary>
    public static Float3 SnapDirection(Float3 direction, float degrees)
    {
        if (degrees <= 0) return direction;
        float step = degrees * (MathF.PI / 180f);
        float height = Snap(MathF.Asin(Math.Clamp(direction.Y, -1f, 1f)), step);
        float heading = Snap(MathF.Atan2(direction.X, direction.Z), step);
        float flat = MathF.Cos(height);
        return Tidy(new Float3(MathF.Sin(heading) * flat, MathF.Sin(height), MathF.Cos(heading) * flat));
    }

    /// <summary>Brings an angle in degrees to -180..180.</summary>
    public static float Wrap(float degrees) => degrees - 360f * MathF.Round(degrees / 360f);

    /// <summary>The angle in degrees of a point around an axis, from <paramref name="zero"/> towards <paramref name="quarter"/>.</summary>
    public static float AngleOf(Float3 offset, Float3 zero, Float3 quarter)
        => MathF.Atan2(Float3.Dot(offset, quarter), Float3.Dot(offset, zero)) * (180f / MathF.PI);

    /// <summary>The direction at an angle in degrees from <paramref name="zero"/> towards <paramref name="quarter"/>.</summary>
    public static Float3 AtAngle(float degrees, Float3 zero, Float3 quarter)
    {
        float radians = degrees * (MathF.PI / 180f);
        return zero * MathF.Cos(radians) + quarter * MathF.Sin(radians);
    }
}
