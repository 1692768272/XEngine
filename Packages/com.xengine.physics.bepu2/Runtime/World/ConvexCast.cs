// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Moves one convex shape in a straight line until it touches another. The distance between the two comes from the GJK
/// algorithm, and the shape is moved by as much as a plane between them allows, over and over.
/// </summary>
/// <remarks>
/// The simulation's own sweeps are made for continuous collision detection: they stop a third of a millimetre early, and
/// about one in a thousand between boxes, capsules and cylinders reports a place that is centimetres off. A character that
/// is moved by casts gets stuck on that. This one works in double precision and finds the contact to a few micrometres.
/// </remarks>
internal static class ConvexCast
{
    /// <summary>From here on the normal cannot get any better and the rest of the way is taken in one step.</summary>
    private const double TouchingGap = 1e-5;

    private const int MaximumSteps = 100;

    /// <param name="a">The moving shape.</param>
    /// <param name="b">The resting shape.</param>
    /// <param name="direction">Unit direction.</param>
    /// <param name="reach">How far to move.</param>
    /// <param name="distance">How far the shape gets. 0 when the two overlap from the start.</param>
    /// <param name="normal">Unit normal from B to A where they touch. Zero when they overlap from the start.</param>
    /// <param name="point">Where they touch, on B. Not set when they overlap from the start.</param>
    public static bool Cast(in ConvexCore a, in ConvexCore b, Double3 direction, double reach,
        out double distance, out Double3 normal, out Double3 point)
    {
        distance = 0.0;
        normal = default;
        point = default;

        // The spheres around the two say when it can start at all, which is most of the way in most casts.
        Double3 offset = a.Center - b.Center;
        double radius = a.Radius + b.Radius + 0.5 * TouchingGap;
        double along = Double3.Dot(offset, direction);
        Double3 aside = offset - direction * along;
        double chordSquared = radius * radius - Double3.Dot(aside, aside);
        if (chordSquared < 0.0) return false;
        double chord = Math.Sqrt(chordSquared);
        if (-along + chord < 0.0) return false;
        double t = Math.Max(0.0, -along - chord);

        ConvexDistance pair = default;
        double margin = a.Margin + b.Margin;
        for (int i = 0; i < MaximumSteps; i++)
        {
            if (t > reach) return false;

            Double3 between = offset + direction * t;
            Double3 previousNormal = normal;
            double separation = pair.Separate(a, b, between, margin, 0.05, out normal, out double length);
            double gap = separation - margin;
            if (length - margin <= 0.0)
            {
                // Later than in the first step this is rounding, and the plane of the step before is the one they touch at.
                normal = previousNormal;
                distance = t;
                return true;
            }

            bool isTouching = gap < TouchingGap;
            if (isTouching)
            {
                separation = pair.Separate(a, b, between, margin, 1e-8, out normal, out length);
                gap = separation - margin;
            }

            double closing = -Double3.Dot(direction, normal);
            // Nothing passes the plane between the two when the shape does not move towards it.
            if (closing <= 0.0) return false;

            point = b.Center + pair.PointOnB() + normal * b.Margin;
            if (isTouching)
            {
                distance = t + Math.Max(gap, 0.0) / closing;
                return distance <= reach;
            }
            // Not all the way, so that rounding never ends a step inside, where there is no normal.
            t += (gap - 0.5 * TouchingGap) / closing;
            distance = t;
        }
        return true;
    }
}
