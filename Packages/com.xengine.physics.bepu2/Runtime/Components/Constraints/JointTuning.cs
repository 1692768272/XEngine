// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using KernelSpring = BepuPhysics.Constraints.SpringSettings;

namespace XEngine.Bepu2;

/// <summary>
/// Turns the stiffness settings of joints into what the solver wants: the frequency and damping of a spring between
/// the masses that a constraint connects.
/// </summary>
/// <remarks>
/// Nothing may be stiffer than a spring that swings once in two substeps. Beyond that the constraints of a chain with a
/// heavy end stop working together and tear it apart, and 1 kg on such a joint already gives way by only 0.1 mm per 14 N.
/// </remarks>
internal readonly struct JointTuning(float stepDuration, int substeps)
{
    /// <summary>The angle the stiffest spring turns through per substep.</summary>
    private const float MaximumAngle = MathF.PI;

    /// <summary>The same for the softest one. Below it the solver runs out of digits.</summary>
    private const float MinimumAngle = 1e-6f;

    /// <summary>A spring with this much damping does not move any more. The solver wants a finite number.</summary>
    private const float MaximumDampingRatio = 1e6f;

    /// <summary>
    /// A joint that takes its error back more slowly works against others on the same bodies, which take it back at once.
    /// The two then feed energy into the motion. 5 % per step still is a visible, soft pull.
    /// </summary>
    private const float MinimumBias = 0.05f;

    private float SubstepDuration => stepDuration / substeps;

    /// <summary>As stiff as possible, and back in place without overshooting.</summary>
    public KernelSpring Rigid => new() { AngularFrequency = MaximumAngle / SubstepDuration, TwiceDampingRatio = 2f };

    /// <summary>
    /// The spring that does the same as a pair of softness and bias. Both describe what happens to the error and the
    /// force within a step, so this is exact below the maximum stiffness. Above it only the bias still holds.
    /// </summary>
    /// <param name="softness">Speed with which the constraint gives way per unit of force. 0 for a rigid constraint.</param>
    /// <param name="bias">Share of the position error taken back per step.</param>
    /// <param name="inverseMass">1 / mass that the constraint has to move, rotation included.</param>
    public KernelSpring FromSoftness(float softness, float bias, float inverseMass)
    {
        float correction = Math.Clamp(bias, MinimumBias, 1f) / substeps;
        float stiffness = inverseMass * stepDuration / MathF.Max(softness, 1e-12f);
        float angle = Math.Clamp(MathF.Sqrt(correction * stiffness), MinimumAngle, MaximumAngle);
        return new KernelSpring
        {
            AngularFrequency = angle / SubstepDuration,
            TwiceDampingRatio = angle * (1f / correction - 1f),
        };
    }

    /// <summary>A spring the way it was authored, unless it is too stiff.</summary>
    public KernelSpring FromSpring(in SpringSettings spring)
    {
        float angle = MathF.Max(MinimumAngle, spring.Frequency * MathF.Tau * SubstepDuration);
        float twiceDamping = 2f * Math.Clamp(spring.DampingRatio, 0f, MaximumDampingRatio);
        if (angle >= MaximumAngle) return Rigid with { TwiceDampingRatio = MathF.Max(2f, twiceDamping) };

        // Integrating in finite parts damps by itself, by half the angle a spring turns through per substep. Without
        // taking that off, a spring that should swing for a while comes to rest early.
        float added = MathF.Max(0f, angle * (1f - 0.5f * twiceDamping * twiceDamping));
        return new KernelSpring { AngularFrequency = angle / SubstepDuration, TwiceDampingRatio = MathF.Max(0f, twiceDamping - added) };
    }
}
