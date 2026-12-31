// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

namespace XEngine.Bepu2;

/// <summary>
/// Describes a spring by how fast it oscillates and how quickly it settles, independent of the masses it connects.
/// </summary>
public struct SpringSettings
{
    /// <summary>Oscillation frequency in Hz. 0 or less turns the spring off and keeps the constraint rigid.</summary>
    public float Frequency;

    /// <summary>Damping ratio: 0 never settles, 1 settles as fast as possible without overshooting.</summary>
    public float DampingRatio;

    public SpringSettings(float frequency, float dampingRatio)
    {
        Frequency = frequency;
        DampingRatio = dampingRatio;
    }

    /// <summary>True when the spring is off and the constraint should stay rigid.</summary>
    public readonly bool IsRigid => Frequency <= 0f;
}
