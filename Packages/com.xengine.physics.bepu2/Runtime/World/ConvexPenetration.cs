// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Finds the shortest way out for two convex shapes that overlap. The points of A minus those of B form a convex shape
/// too, and the way is the shortest one from the origin to its surface: this grows a hull inside that shape until the
/// nearest face lies on the surface (the EPA algorithm). Reused, because the hull takes a few kilobytes.
/// </summary>
/// <remarks>
/// The contact tests of the simulation are made for bodies that barely touch. For deep overlaps between anything but
/// boxes and spheres they return a way out that is far from the shortest.
/// </remarks>
internal sealed class ConvexPenetration
{
    private const int MaximumCorners = 96;

    /// <summary>What a longer search could improve, relative to the size of the shapes.</summary>
    private const double Precision = 1e-5;

    private struct Corner
    {
        public Double3 Difference;
        public Double3 OnB;
    }

    private struct Face
    {
        public int A, B, C;
        public Double3 Normal;

        /// <summary>How far the plane of the face is from the origin, negative when the origin is outside.</summary>
        public double Distance;
    }

    private readonly Corner[] _corners = new Corner[MaximumCorners];
    private readonly Face[] _faces = new Face[MaximumCorners * 2];
    private readonly (int From, int To)[] _rim = new (int, int)[MaximumCorners * 3];
    private int _cornerCount, _faceCount, _rimCount;

    /// <param name="a">The shape that moves out.</param>
    /// <param name="b">The shape that stays.</param>
    /// <param name="depth">How far A has to move.</param>
    /// <param name="normal">Unit direction in which it has to.</param>
    /// <param name="point">The point of B that is deepest inside A.</param>
    /// <returns>False when the shapes do not overlap.</returns>
    public bool Find(in ConvexCore a, in ConvexCore b, out double depth, out Double3 normal, out Double3 point)
    {
        depth = 0.0;
        point = default;
        normal = default;
        Double3 offset = a.Center - b.Center;
        double margin = a.Margin + b.Margin;
        if (Double3.Dot(offset, offset) >= (a.Radius + b.Radius) * (a.Radius + b.Radius)) return false;

        ConvexDistance pair = default;
        pair.Separate(a, b, offset, margin, margin > 0.0 ? 1e-6 : 0.5, out normal, out double length);
        if (length > margin) return false;

        if (length > 1e-6 * (a.Radius + b.Radius))
        {
            // Only the round margins overlap, so the shortest way is along the line between what is inside them.
            depth = margin - length;
            point = b.Center + pair.PointOnB() + normal * b.Margin;
            return depth > 0.0;
        }

        double inner = 0.0;
        if (BuildFirstHull(a, b, offset, out normal, out Double3 onB)) inner = Expand(a, b, offset, ref normal, ref onB);
        depth = inner + margin;
        point = b.Center + onB + normal * b.Margin;
        return depth > 0.0;
    }

    // ---- First hull -------------------------------------------------------------------------------

    /// <summary>
    /// Four corners that enclose something. False when everything lies in one plane, as with two capsules: no way out is
    /// shorter than none at all then, and it goes across that plane.
    /// </summary>
    private bool BuildFirstHull(in ConvexCore a, in ConvexCore b, Double3 offset, out Double3 normal, out Double3 onB)
    {
        _cornerCount = _faceCount = 0;
        double tiny = 1e-9 * (a.Radius + b.Radius);
        onB = default;
        normal = new Double3(0.0, 1.0, 0.0);

        // The largest extent along an axis.
        double widest = 0.0;
        Corner first = default, second = default;
        for (int axis = 0; axis < 3; axis++)
        {
            var direction = new Double3(axis == 0 ? 1.0 : 0.0, axis == 1 ? 1.0 : 0.0, axis == 2 ? 1.0 : 0.0);
            Corner far = Support(a, b, offset, direction), near = Support(a, b, offset, -direction);
            double width = Double3.Dot(far.Difference - near.Difference, direction);
            if (width <= widest) continue;
            widest = width;
            first = near;
            second = far;
        }
        if (widest <= tiny)
        {
            onB = b.Support(normal);
            return false;
        }

        // The farthest corner from that line, then the farthest from the plane of the three.
        Double3 along = Double3.Normalize(second.Difference - first.Difference);
        Double3 across = Perpendicular(along);
        if (!TryFindOff(a, b, offset, first, across, tiny, out Corner third, out _)
            && !TryFindOff(a, b, offset, first, Double3.Cross(along, across), tiny, out third, out _))
        {
            normal = across;
            onB = b.Support(normal);
            return false;
        }

        Double3 plane = Double3.Cross(second.Difference - first.Difference, third.Difference - first.Difference);
        double size = Math.Sqrt(Double3.Dot(plane, plane));
        plane = size > 0.0 ? plane / size : across;
        if (!TryFindOff(a, b, offset, first, plane, tiny, out Corner fourth, out bool isBehind))
        {
            normal = Double3.Dot(plane, offset) < 0.0 ? -plane : plane;
            onB = b.Support(normal);
            return false;
        }

        _corners[0] = first;
        _corners[1] = isBehind ? second : third;
        _corners[2] = isBehind ? third : second;
        _corners[3] = fourth;
        _cornerCount = 4;
        AddFace(0, 1, 2);
        AddFace(0, 3, 1);
        AddFace(1, 3, 2);
        AddFace(2, 3, 0);
        return true;
    }

    private static bool TryFindOff(in ConvexCore a, in ConvexCore b, Double3 offset, in Corner origin, Double3 direction, double tiny,
        out Corner corner, out bool isBehind)
    {
        corner = Support(a, b, offset, direction);
        Corner behind = Support(a, b, offset, -direction);
        double ahead = Double3.Dot(corner.Difference - origin.Difference, direction), back = Double3.Dot(origin.Difference - behind.Difference, direction);
        isBehind = back > ahead;
        if (isBehind) corner = behind;
        return Math.Max(ahead, back) > tiny;
    }

    private static Double3 Perpendicular(Double3 v)
        => Double3.Normalize(Math.Abs(v.X) < 0.7 ? new Double3(0.0, -v.Z, v.Y) : new Double3(v.Z, 0.0, -v.X));

    private static Corner Support(in ConvexCore a, in ConvexCore b, Double3 offset, Double3 direction)
    {
        Double3 onB = b.Support(-direction);
        return new Corner { Difference = a.Support(direction) - onB + offset, OnB = onB };
    }

    // ---- Growing ----------------------------------------------------------------------------------

    /// <summary>Returns the depth. A moves along the negative normal of the face that is nearest in the end.</summary>
    private double Expand(in ConvexCore a, in ConvexCore b, Double3 offset, ref Double3 normal, ref Double3 onB)
    {
        double tolerance = Precision * (a.Radius + b.Radius);
        double best = double.MaxValue;
        while (true)
        {
            int nearest = 0;
            for (int i = 1; i < _faceCount; i++)
                if (_faces[i].Distance < _faces[nearest].Distance)
                    nearest = i;

            ref Face face = ref _faces[nearest];
            Corner corner = Support(a, b, offset, face.Normal);
            // Moving by this much along the normal separates the two for sure, whether or not it is the shortest way.
            double way = Double3.Dot(corner.Difference, face.Normal);
            if (way < best + tolerance)
            {
                best = Math.Min(best, way);
                normal = -face.Normal;
                onB = PointOnB(face);
            }

            bool isOnSurface = way - face.Distance <= tolerance;
            if (!isOnSurface && best > face.Distance + tolerance && _cornerCount < MaximumCorners && Grow(corner)) continue;

            // The point is on a flat face of the hull, which can cut below a round surface.
            onB += normal * Double3.Dot(b.Support(normal) - onB, normal);
            return Math.Max(best, 0.0);
        }
    }

    /// <summary>Adds a corner: the faces that see it go, and new ones connect it to the rim around them.</summary>
    private bool Grow(in Corner corner)
    {
        _rimCount = 0;
        for (int i = _faceCount - 1; i >= 0; i--)
        {
            Face face = _faces[i];
            if (Double3.Dot(corner.Difference - _corners[face.A].Difference, face.Normal) <= 1e-12) continue;
            AddRim(face.A, face.B);
            AddRim(face.B, face.C);
            AddRim(face.C, face.A);
            _faces[i] = _faces[--_faceCount];
        }
        if (_rimCount == 0 || _faceCount + _rimCount > _faces.Length) return false;

        _corners[_cornerCount] = corner;
        for (int i = 0; i < _rimCount; i++)
            AddFace(_rim[i].From, _rim[i].To, _cornerCount);
        _cornerCount++;
        return _faceCount > 0;
    }

    // An edge between two faces that both go comes up once in each direction.
    private void AddRim(int from, int to)
    {
        for (int i = 0; i < _rimCount; i++)
        {
            if (_rim[i].From != to || _rim[i].To != from) continue;
            _rim[i] = _rim[--_rimCount];
            return;
        }
        _rim[_rimCount++] = (from, to);
    }

    private void AddFace(int a, int b, int c)
    {
        Double3 corner = _corners[a].Difference;
        Double3 normal = Double3.Cross(_corners[b].Difference - corner, _corners[c].Difference - corner);
        double length = Math.Sqrt(Double3.Dot(normal, normal));
        // A face without area only fills the gap between its neighbours and must never be the nearest.
        if (length < 1e-18)
        {
            _faces[_faceCount++] = new Face { A = a, B = b, C = c, Distance = double.MaxValue };
            return;
        }
        normal /= length;
        _faces[_faceCount++] = new Face { A = a, B = b, C = c, Normal = normal, Distance = Double3.Dot(normal, corner) };
    }

    /// <summary>The point of B below the point of a face that is nearest to the origin.</summary>
    private Double3 PointOnB(in Face face)
    {
        ref Corner a = ref _corners[face.A], b = ref _corners[face.B], c = ref _corners[face.C];
        Double3 foot = face.Normal * face.Distance;
        double u = Math.Max(0.0, Double3.Dot(Double3.Cross(c.Difference - b.Difference, foot - b.Difference), face.Normal));
        double v = Math.Max(0.0, Double3.Dot(Double3.Cross(a.Difference - c.Difference, foot - c.Difference), face.Normal));
        double w = Math.Max(0.0, Double3.Dot(Double3.Cross(b.Difference - a.Difference, foot - a.Difference), face.Normal));
        double sum = u + v + w;
        return sum > 0.0 ? (a.OnB * u + b.OnB * v + c.OnB * w) / sum : a.OnB;
    }
}
