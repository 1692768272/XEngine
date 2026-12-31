// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Runtime.CompilerServices;

using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Distance between two convex shapes, by the GJK algorithm in double precision. Keeps what it learned about the pair, so
/// asking again after one of the two moved without turning is cheap.
/// </summary>
internal struct ConvexDistance
{
    private const int MaximumIterations = 64;

    // The corners of the simplex: points of A minus points of B, both relative to their centres, so that they stay valid
    // when A moves on. The weights say where between them the closest point is.
    private Corners _corners;
    private int _count;
    private Double3 _weights;

    [InlineArray(4)]
    private struct Corners
    {
        private Corner _first;
    }

    private struct Corner
    {
        public Double3 Difference;
        public Double3 OnB;
    }

    /// <summary>Whether two shapes overlap. Ones that only touch do not.</summary>
    public static bool Overlaps(in ConvexCore a, in ConvexCore b)
    {
        Double3 offset = a.Center - b.Center;
        double reach = a.Radius + b.Radius, margin = a.Margin + b.Margin;
        if (Double3.Dot(offset, offset) >= reach * reach) return false;

        ConvexDistance pair = default;
        pair.Separate(a, b, offset, margin, 0.5, out _, out double length);
        return length < margin || length == 0.0;
    }

    /// <summary>
    /// Finds the shortest vector from B to A and the plane that keeps the two apart the farthest.
    /// </summary>
    /// <param name="a">The first shape.</param>
    /// <param name="b">The second shape.</param>
    /// <param name="offset">From the centre of B to that of A.</param>
    /// <param name="margin">The margins of both. The result only has to be precise compared to the difference to them.</param>
    /// <param name="tolerance">How much of that difference the plane may miss.</param>
    /// <param name="toA">Unit normal of that plane, from B to A.</param>
    /// <param name="length">Length of the vector, 0 when the shapes without their margins overlap.</param>
    public double Separate(in ConvexCore a, in ConvexCore b, Double3 offset, double margin, double tolerance, out Double3 toA, out double length)
    {
        if (_count == 0) Add(a, b, offset);
        double separation = double.MinValue;
        double previous = double.MaxValue;
        toA = default;
        for (int i = 0; ; i++)
        {
            Double3 closest = FindClosest(offset);
            length = Math.Sqrt(Double3.Dot(closest, closest));
            if (length < 1e-10)
            {
                length = 0.0;
                return separation;
            }

            Double3 onA = a.Support(-closest), onB = b.Support(closest);
            Double3 difference = onA - onB;
            // The best plane so far need not be the last one: near a round edge they swing to and fro.
            double candidate = Double3.Dot(difference + offset, closest) / length;
            if (candidate > separation)
            {
                separation = candidate;
                toA = closest / length;
            }

            // Without progress there is nothing left but rounding.
            if (length - separation <= tolerance * Math.Abs(length - margin) || length >= previous || i >= MaximumIterations)
                return separation;
            previous = length;
            _corners[_count++] = new Corner { Difference = difference, OnB = onB };
        }
    }

    private void Add(in ConvexCore a, in ConvexCore b, Double3 offset)
    {
        Double3 onA = a.Support(-offset), onB = b.Support(offset);
        _corners[0] = new Corner { Difference = onA - onB, OnB = onB };
        _count = 1;
    }

    /// <summary>The end of the vector on B, without B's margin and relative to its centre.</summary>
    public readonly Double3 PointOnB()
    {
        Double3 point = _corners[0].OnB * _weights.X;
        if (_count > 1) point += _corners[1].OnB * _weights.Y;
        if (_count > 2) point += _corners[2].OnB * _weights.Z;
        return point;
    }

    // ---- The point of the simplex that is closest to the origin ------------------------------------

    /// <summary>
    /// Finds it, and drops the corners it does not depend on. All four stay when the origin is inside.
    /// </summary>
    private Double3 FindClosest(Double3 offset)
    {
        Double3 a = _corners[0].Difference + offset;
        if (_count == 1)
        {
            _weights = new Double3(1.0, 0.0, 0.0);
            return a;
        }

        Double3 b = _corners[1].Difference + offset;
        if (_count == 2) return Keep(OnSegment(a, b), 0, 1, 2);

        Double3 c = _corners[2].Difference + offset;
        if (_count == 3) return Keep(OnTriangle(a, b, c), 0, 1, 2);

        Double3 d = _corners[3].Difference + offset;
        Closest best = default;
        double bestSquared = double.MaxValue;
        int face = 0;
        if (IsOutside(a, b, c, d)) Consider(OnTriangle(a, b, c), 0, ref best, ref bestSquared, ref face);
        if (IsOutside(a, b, d, c)) Consider(OnTriangle(a, b, d), 1, ref best, ref bestSquared, ref face);
        if (IsOutside(a, c, d, b)) Consider(OnTriangle(a, c, d), 2, ref best, ref bestSquared, ref face);
        if (IsOutside(b, c, d, a)) Consider(OnTriangle(b, c, d), 3, ref best, ref bestSquared, ref face);
        if (bestSquared == double.MaxValue) return default;
        return face switch
        {
            0 => Keep(best, 0, 1, 2),
            1 => Keep(best, 0, 1, 3),
            2 => Keep(best, 0, 2, 3),
            _ => Keep(best, 1, 2, 3),
        };
    }

    private struct Closest
    {
        public Double3 Point;
        public Double3 Weights;
    }

    private static void Consider(in Closest candidate, int face, ref Closest best, ref double bestSquared, ref int bestFace)
    {
        double squared = Double3.Dot(candidate.Point, candidate.Point);
        if (squared >= bestSquared) return;
        bestSquared = squared;
        best = candidate;
        bestFace = face;
    }

    private Double3 Keep(in Closest closest, int first, int second, int third)
    {
        int count = 0;
        Double3 weights = default;
        if (closest.Weights.X > 0.0) Take(first, closest.Weights.X, ref count, ref weights);
        if (closest.Weights.Y > 0.0) Take(second, closest.Weights.Y, ref count, ref weights);
        if (closest.Weights.Z > 0.0) Take(third, closest.Weights.Z, ref count, ref weights);
        _count = count;
        _weights = weights;
        return closest.Point;
    }

    private void Take(int corner, double weight, ref int count, ref Double3 weights)
    {
        // Never overwrites a corner that is still needed, because they are taken in ascending order.
        _corners[count] = _corners[corner];
        if (count == 0) weights.X = weight;
        else if (count == 1) weights.Y = weight;
        else weights.Z = weight;
        count++;
    }

    /// <summary>
    /// Whether the origin is on the other side of a face than the fourth corner. A flat tetrahedron has no inside, so
    /// all of its faces count.
    /// </summary>
    private static bool IsOutside(Double3 a, Double3 b, Double3 c, Double3 fourth)
    {
        Double3 normal = Double3.Cross(b - a, c - a);
        double inner = Double3.Dot(normal, fourth - a), origin = -Double3.Dot(normal, a);
        return inner * origin <= 0.0 || inner * inner <= 1e-24 * Double3.Dot(normal, normal) * Double3.Dot(fourth - a, fourth - a);
    }

    private static Closest OnSegment(Double3 a, Double3 b)
    {
        Double3 ab = b - a;
        double t = -Double3.Dot(a, ab), lengthSquared = Double3.Dot(ab, ab);
        if (t <= 0.0 || lengthSquared <= 0.0) return new Closest { Point = a, Weights = new Double3(1.0, 0.0, 0.0) };
        if (t >= lengthSquared) return new Closest { Point = b, Weights = new Double3(0.0, 1.0, 0.0) };
        t /= lengthSquared;
        return new Closest { Point = a + ab * t, Weights = new Double3(1.0 - t, t, 0.0) };
    }

    private static Closest OnTriangle(Double3 a, Double3 b, Double3 c)
    {
        Double3 normal = Double3.Cross(b - a, c - a);
        double areaSquared = Double3.Dot(normal, normal);
        // How much of the triangle lies beyond each edge as seen from the origin.
        double u = Double3.Dot(Double3.Cross(c - b, -b), normal), v = Double3.Dot(Double3.Cross(a - c, -c), normal), w = Double3.Dot(Double3.Cross(b - a, -a), normal);
        if (u > 0.0 && v > 0.0 && w > 0.0)
        {
            double inverse = 1.0 / (u + v + w);
            // From the plane rather than from the corners, which would lose digits when they are far away.
            return new Closest { Point = normal * (Double3.Dot(a, normal) / areaSquared), Weights = new Double3(u * inverse, v * inverse, w * inverse) };
        }

        Closest best = OnSegment(a, b);
        double bestSquared = Double3.Dot(best.Point, best.Point);
        Closest candidate = OnSegment(b, c);
        double squared = Double3.Dot(candidate.Point, candidate.Point);
        if (squared < bestSquared)
        {
            bestSquared = squared;
            best = new Closest { Point = candidate.Point, Weights = new Double3(0.0, candidate.Weights.X, candidate.Weights.Y) };
        }
        candidate = OnSegment(a, c);
        if (Double3.Dot(candidate.Point, candidate.Point) < bestSquared)
            best = new Closest { Point = candidate.Point, Weights = new Double3(candidate.Weights.X, 0.0, candidate.Weights.Y) };
        return best;
    }
}
