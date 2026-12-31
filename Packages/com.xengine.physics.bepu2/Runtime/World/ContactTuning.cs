// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using KernelSpring = BepuPhysics.Constraints.SpringSettings;

namespace XEngine.Bepu2;

/// <summary>The numbers that decide how contacts feel. They depend on each other, so they live in one place.</summary>
internal static class ContactTuning
{
    /// <summary>
    /// Stiffness of a contact. 30 Hz critically damped is what the solver keeps stable down to one substep at 60 Hz;
    /// a resting body sinks in by gravity / (2 pi * 30)^2, about 0.3 mm.
    /// </summary>
    public static readonly KernelSpring Spring = new(30f, 1f);

    /// <summary>
    /// Stiffness in the step in which bodies hit each other at <see cref="ImpactSpeed"/> or faster. The soft spring
    /// above lets 15 % of the speed through in each substep, enough for a bullet to leave on the other side of a wall.
    /// </summary>
    public static readonly KernelSpring ImpactSpring = new(960f, 1f);

    /// <summary>Speed along the contact normal from which a contact is an impact.</summary>
    public const float ImpactSpeed = 2f;

    /// <summary>Speed at which overlapping bodies push apart. Faster looks like an explosion, slower like glue.</summary>
    public const float MaximumRecoveryVelocity = 2f;

    /// <summary>A touching pair separates when it is further apart than this, so rounding does not end contacts.</summary>
    public const float SeparationTolerance = 0.005f;

    /// <summary>Contacts are predicted this far ahead for a trigger, just enough to apply the tolerance above.</summary>
    public const float TriggerMargin = 0.01f;

    /// <summary>The speculative impulse below which an approaching pair does not count as touching.</summary>
    public const float MinimumTouchImpulse = 1e-6f;

    /// <summary>Passes of the restitution solver over all bouncing contacts. One is not enough for a box on its face.</summary>
    public const int RestitutionIterations = 8;

    /// <summary>
    /// How many pairs of bodies may touch at once. Far beyond what runs in real time, but a script that spawns a
    /// thousand bodies at one point gets there, and past half a million the simulation writes outside of its memory.
    /// </summary>
    public const int MaximumContactPairs = 400_000;

    /// <summary>
    /// How far ahead a body that is not swept predicts contacts. Enough to catch it before it sinks in at walking
    /// speed, small enough that it does not trip over edges it only passes by.
    /// </summary>
    public static float ContactMargin(float smallestHalfExtent) => Math.Clamp(smallestHalfExtent * 0.1f, 0.005f, 0.1f);
}
