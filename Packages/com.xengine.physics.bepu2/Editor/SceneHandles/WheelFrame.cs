// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>Where a wheel is in the world, the same way its gizmo is drawn.</summary>
/// <param name="Mount">Top of the suspension travel.</param>
/// <param name="Center">Middle of the wheel.</param>
/// <param name="Up">Direction from the end of the travel to the mount.</param>
/// <param name="Axle">Direction of the axle, tilted by the camber.</param>
/// <param name="Forward">Direction the wheel rolls in, turned by the steering.</param>
internal readonly record struct WheelFrame(Float3 Mount, Float3 Center, Float3 Up, Float3 Axle, Float3 Forward)
{
    /// <summary>The frame of a wheel.</summary>
    public static WheelFrame Of(WheelCollider wheel)
    {
        Transform transform = wheel.Transform;
        Float3 up = transform.Up;
        Float3 forward = Float3.Normalize(Quaternion.AxisAngle(up, wheel.SteerAngle) * transform.Forward);
        Float3 axle = Float3.Normalize(Float3.Cross(up, forward));
        if (wheel.Camber != 0f) axle = Quaternion.AxisAngle(forward, wheel.Camber * (MathF.PI / 180f)) * axle;
        float travel = wheel.SuspensionDistance * (1f - wheel.SuspensionCompression);
        return new WheelFrame(transform.Position, transform.Position - up * travel, up, axle, forward);
    }

    /// <summary>The axle for 0, else one of the two directions across it.</summary>
    public Float3 Direction(int axis) => axis switch
    {
        0 => Axle,
        1 => Float3.Normalize(Float3.Cross(Axle, Forward)),
        _ => Forward
    };
}
