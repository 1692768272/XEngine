// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using BepuPhysics.Collidables;

using BepuUtilities;
using BepuUtilities.Memory;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// A convex hull that is computed once and shared by every collider that uses the same points.
/// </summary>
internal sealed class HullBake
{
    /// <summary>
    /// Contact generation tests every face, so a hull of a dense render mesh would cost more than the rest of the
    /// scene. Above this many corners the hull is replaced by one through its extreme points in evenly spread directions.
    /// </summary>
    private const int MaxCorners = 128;
    private const int SimplifiedDirections = 96;

    /// <summary>Thickness given to point sets without volume, such as a quad.</summary>
    private const float FlatThickness = 0.01f;

    private static readonly BufferPool s_scratch = new(1 << 16);

    /// <summary>The hull around its own centre of mass. Its buffers belong to this object and are never disposed.</summary>
    public readonly ConvexHull Hull;

    /// <summary>The hull's centre of mass in the space of the source points.</summary>
    public readonly NVector3 Center;

    /// <summary>Volume and moments in the space of the source points.</summary>
    public readonly MassProperties Mass;

    public readonly NVector3 Min, Max;

    private readonly NVector3[] _points;
    private readonly PinnedMemory _memory;
    private HullBake? _mirrored;

    private HullBake(NVector3[] points, in ConvexHull source, NVector3 center)
    {
        _points = points;
        Center = center;
        _memory = new PinnedMemory(
            PinnedMemory.SizeOf<Vector3Wide>(source.Points.Length)
            + PinnedMemory.SizeOf<HullBoundingPlanes>(source.BoundingPlanes.Length)
            + PinnedMemory.SizeOf<HullVertexIndex>(source.FaceVertexIndices.Length)
            + PinnedMemory.SizeOf<int>(source.FaceToVertexIndicesStart.Length));
        Hull.Points = _memory.Copy(source.Points, source.Points.Length);
        Hull.BoundingPlanes = _memory.Copy(source.BoundingPlanes, source.BoundingPlanes.Length);
        Hull.FaceVertexIndices = _memory.Copy(source.FaceVertexIndices, source.FaceVertexIndices.Length);
        Hull.FaceToVertexIndicesStart = _memory.Copy(source.FaceToVertexIndicesStart, source.FaceToVertexIndicesStart.Length);

        var triangles = new ConvexHull.ConvexHullTriangleSource(Hull);
        MeshInertiaHelper.ComputeClosedInertia(ref triangles, 1f, out float volume, out Symmetric3x3 inertia);
        Symmetric3x3.Scale(inertia, volume, out inertia);
        Mass = MassProperties.FromInertia(volume, inertia, center);

        Hull.ComputeBounds(System.Numerics.Quaternion.Identity, out Min, out Max);
        Min += center;
        Max += center;
    }

    /// <summary>
    /// The hull of the same points with X negated. A hull cannot be mirrored by transforming it, because that turns
    /// its faces inside out, so negative scales start from this one.
    /// </summary>
    public HullBake Mirrored
    {
        get
        {
            if (_mirrored != null) return _mirrored;

            var points = new NVector3[_points.Length];
            for (int i = 0; i < points.Length; i++)
                points[i] = new NVector3(-_points[i].X, _points[i].Y, _points[i].Z);
            _mirrored = Create(points)!;
            _mirrored._mirrored = this;
            return _mirrored;
        }
    }

    /// <summary>Computes a hull, or returns null when there is no finite point at all.</summary>
    public static HullBake? Create(ReadOnlySpan<NVector3> source)
    {
        NVector3[] points = RemoveUnusable(source);
        if (points.Length == 0) return null;

        lock (s_scratch)
        {
            try
            {
                if (!TryCompute(points, out ConvexHull hull, out NVector3 center))
                {
                    points = AddThickness(points);
                    if (!TryCompute(points, out hull, out center))
                    {
                        points = BoundingBoxCorners(points);
                        TryCompute(points, out hull, out center);
                    }
                }

                NVector3[] corners = CollectCorners(hull, center);
                if (corners.Length > MaxCorners)
                {
                    NVector3[] simplified = ExtremePoints(corners);
                    if (TryCompute(simplified, out ConvexHull simplifiedHull, out NVector3 simplifiedCenter))
                    {
                        hull = simplifiedHull;
                        center = simplifiedCenter;
                        corners = CollectCorners(hull, center);
                    }
                }

                return new HullBake(corners, hull, center);
            }
            finally
            {
                s_scratch.Clear();
            }
        }
    }

    private static bool TryCompute(NVector3[] points, out ConvexHull hull, out NVector3 center)
    {
        hull = default;
        center = default;
        if (points.Length < 4 || !HasVolume(points)) return false;
        return ConvexHullHelper.CreateShape(points, s_scratch, out center, out hull)
               && BepuMath.IsFinite(center) && hull.FaceToVertexIndicesStart.Length >= 4;
    }

    private static NVector3[] RemoveUnusable(ReadOnlySpan<NVector3> source)
    {
        var unique = new HashSet<NVector3>(source.Length);
        var points = new List<NVector3>(source.Length);
        foreach (NVector3 point in source)
            if (BepuMath.IsFinite(point) && unique.Add(point))
                points.Add(point);
        return points.ToArray();
    }

    /// <summary>Whether the points reach out of a plane by more than rounding.</summary>
    private static bool HasVolume(NVector3[] points)
    {
        FindPlane(points, out NVector3 origin, out NVector3 normal, out float extent);
        if (normal == NVector3.Zero) return false;

        float min = 0f, max = 0f;
        foreach (NVector3 point in points)
        {
            float distance = NVector3.Dot(point - origin, normal);
            min = MathF.Min(min, distance);
            max = MathF.Max(max, distance);
        }
        return max - min > 1e-4f * extent;
    }

    /// <summary>
    /// The plane through three points that are far apart. The normal is zero when all points are on one line.
    /// </summary>
    private static void FindPlane(NVector3[] points, out NVector3 origin, out NVector3 normal, out float extent)
    {
        origin = points[0];
        NVector3 along = NVector3.Zero;
        foreach (NVector3 point in points)
            if ((point - origin).LengthSquared() > along.LengthSquared())
                along = point - origin;

        NVector3 cross = NVector3.Zero;
        foreach (NVector3 point in points)
        {
            NVector3 candidate = NVector3.Cross(along, point - origin);
            if (candidate.LengthSquared() > cross.LengthSquared()) cross = candidate;
        }

        extent = along.Length();
        normal = cross.Length() > 1e-5f * extent * extent ? NVector3.Normalize(cross) : NVector3.Zero;
    }

    private static NVector3[] AddThickness(NVector3[] points)
    {
        FindPlane(points, out _, out NVector3 normal, out _);
        if (normal == NVector3.Zero) return points;

        var result = new NVector3[points.Length * 2];
        for (int i = 0; i < points.Length; i++)
        {
            result[i * 2] = points[i] + normal * (FlatThickness * 0.5f);
            result[i * 2 + 1] = points[i] - normal * (FlatThickness * 0.5f);
        }
        return result;
    }

    private static NVector3[] BoundingBoxCorners(NVector3[] points)
    {
        NVector3 min = points[0], max = points[0];
        foreach (NVector3 point in points)
        {
            min = NVector3.Min(min, point);
            max = NVector3.Max(max, point);
        }

        NVector3 center = (min + max) * 0.5f;
        NVector3 half = NVector3.Max((max - min) * 0.5f, new NVector3(FlatThickness * 0.5f));
        var corners = new NVector3[8];
        for (int i = 0; i < corners.Length; i++)
            corners[i] = center + half * new NVector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1);
        return corners;
    }

    private static NVector3[] CollectCorners(in ConvexHull hull, NVector3 center)
    {
        // The last bundle repeats points to fill its lanes, so collect through the faces.
        var seen = new HashSet<NVector3>();
        for (int i = 0; i < hull.FaceVertexIndices.Length; i++)
        {
            hull.GetPoint(hull.FaceVertexIndices[i], out NVector3 point);
            seen.Add(point + center);
        }

        var corners = new NVector3[seen.Count];
        seen.CopyTo(corners);
        return corners;
    }

    private static NVector3[] ExtremePoints(NVector3[] corners)
    {
        var chosen = new HashSet<NVector3>();
        float golden = MathF.PI * (3f - MathF.Sqrt(5f));
        for (int i = 0; i < SimplifiedDirections; i++)
        {
            float y = 1f - 2f * (i + 0.5f) / SimplifiedDirections;
            float ring = MathF.Sqrt(1f - y * y);
            var direction = new NVector3(MathF.Cos(golden * i) * ring, y, MathF.Sin(golden * i) * ring);
            chosen.Add(Support(corners, direction));
        }

        // Without these a long thin hull could lose its ends.
        for (int axis = 0; axis < 3; axis++)
        {
            var direction = new NVector3(axis == 0 ? 1 : 0, axis == 1 ? 1 : 0, axis == 2 ? 1 : 0);
            chosen.Add(Support(corners, direction));
            chosen.Add(Support(corners, -direction));
        }

        var result = new NVector3[chosen.Count];
        chosen.CopyTo(result);
        return result;
    }

    private static NVector3 Support(NVector3[] points, NVector3 direction)
    {
        NVector3 best = points[0];
        float bestDistance = NVector3.Dot(best, direction);
        for (int i = 1; i < points.Length; i++)
        {
            float distance = NVector3.Dot(points[i], direction);
            if (distance <= bestDistance) continue;
            bestDistance = distance;
            best = points[i];
        }
        return best;
    }
}
