// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

namespace XEngine.Bepu2;

/// <summary>How a <see cref="Rigidbody3D"/> takes part in the simulation.</summary>
/// <remarks>The values are the ones the built-in physics serializes, so scenes convert without a remap.</remarks>
public enum MotionType
{
    /// <summary>Fully simulated: responds to forces, impulses, contacts and constraints.</summary>
    Dynamic = 0,

    /// <summary>Moved by its velocity or by scripts. Pushes dynamic bodies and is never pushed.</summary>
    Kinematic = 1,

    /// <summary>Does not move. Its colliders are static geometry.</summary>
    Static = 2,
}
