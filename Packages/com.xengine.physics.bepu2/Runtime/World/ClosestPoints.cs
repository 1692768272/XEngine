// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;
using BepuPhysics.Collidables;

using BepuUtilities;
using BepuUtilities.Memory;

using KernelTriangle = BepuPhysics.Collidables.Triangle;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// The point of a convex shape that is closest to another point, computed exactly. The simulation only has an iterative
/// distance test for pairs of shapes.
/// </summary>
internal static unsafe class ClosestPoints
{
    /// <summary>Closest point in world space. That is <paramref name="point"/> itself when it is inside.</summary>
    public static NVector3 OnShape(int typeId, void* data, in RigidPose pose, NVector3 point)
    {
        NVector3 local = BepuMath.RotateInverse(pose.Orientation, point - pose.Position);
        NVector3 closest = typeId switch
        {
            Sphere.Id => OnBall(local, NVector3.Zero, ((Sphere*)data)->Radius),
            Capsule.Id => OnCapsule(*(Capsule*)data, local),
            Box.Id => OnBox(*(Box*)data, local),
            Cylinder.Id => OnCylinder(*(Cylinder*)data, local),
            KernelTriangle.Id => OnTriangle(((KernelTriangle*)data)->A, ((KernelTriangle*)data)->B, ((KernelTriangle*)data)->C, local),
            _ => OnHull(*(ConvexHull*)data, local),
        };
        // Not through the rotation and back, so that "inside" is exact.
        return closest == local ? point : pose.Position + BepuMath.Rotate(pose.Orientation, closest);
    }

    private static NVector3 OnBall(NVector3 point, NVector3 center, float radius)
    {
        NVector3 offset = point - center;
        float distanceSquared = offset.LengthSquared();
        return distanceSquared <= radius * radius ? point : center + offset * (radius / MathF.Sqrt(distanceSquared));
    }

    private static NVector3 OnCapsule(in Capsule capsule, NVector3 point)
        => OnBall(point, new NVector3(0f, Math.Clamp(point.Y, -capsule.HalfLength, capsule.HalfLength), 0f), capsule.Radius);

    private static NVector3 OnBox(in Box box, NVector3 point)
    {
        var half = new NVector3(box.HalfWidth, box.HalfHeight, box.HalfLength);
        return NVector3.Min(NVector3.Max(point, -half), half);
    }

    private static NVector3 OnCylinder(in Cylinder cylinder, NVector3 point)
    {
        float y = Math.Clamp(point.Y, -cylinder.HalfLength, cylinder.HalfLength);
        NVector3 onDisc = OnBall(new NVector3(point.X, 0f, point.Z), NVector3.Zero, cylinder.Radius);
        return new NVector3(onDisc.X, y, onDisc.Z);
    }

    private static NVector3 OnHull(in ConvexHull hull, NVector3 point)
    {
        NVector3 best = point;
        float bestSquared = float.MaxValue;
        for (int face = 0; face < hull.FaceToVertexIndicesStart.Length; face++)
        {
            BundleIndexing.GetBundleIndices(face, out int bundle, out int lane);
            ref HullBoundingPlanes planes = ref hull.BoundingPlanes[bundle];
            Vector3Wide.ReadSlot(ref planes.Normal, lane, out NVector3 normal);
            float height = NVector3.Dot(normal, point) - planes.Offset[lane];
            // The closest point is on a face that sees the point, and never nearer than the plane of the face.
            if (height <= 0f || height * height >= bestSquared) continue;

            hull.GetVertexIndicesForFace(face, out Buffer<HullVertexIndex> corners);
            hull.GetPoint(corners[0], out NVector3 a);
            hull.GetPoint(corners[1], out NVector3 b);
            for (int i = 2; i < corners.Length; i++)
            {
                hull.GetPoint(corners[i], out NVector3 c);
                NVector3 candidate = OnTriangle(a, b, c, point);
                float squared = (candidate - point).LengthSquared();
                if (squared < bestSquared)
                {
                    bestSquared = squared;
                    best = candidate;
                }
                b = c;
            }
        }
        return best;
    }

    /// <summary>Finds out which corner, edge or side the point is nearest to by its barycentric coordinates.</summary>
    public static NVector3 OnTriangle(NVector3 a, NVector3 b, NVector3 c, NVector3 point)
    {
        NVector3 ab = b - a, ac = c - a, ap = point - a;
        float d1 = NVector3.Dot(ab, ap), d2 = NVector3.Dot(ac, ap);
        if (d1 <= 0f && d2 <= 0f) return a;

        NVector3 bp = point - b;
        float d3 = NVector3.Dot(ab, bp), d4 = NVector3.Dot(ac, bp);
        if (d3 >= 0f && d4 <= d3) return b;

        float vc = d1 * d4 - d3 * d2;
        if (vc <= 0f && d1 >= 0f && d3 <= 0f) return a + ab * (d1 / (d1 - d3));

        NVector3 cp = point - c;
        float d5 = NVector3.Dot(ab, cp), d6 = NVector3.Dot(ac, cp);
        if (d6 >= 0f && d5 <= d6) return c;

        float vb = d5 * d2 - d1 * d6;
        if (vb <= 0f && d2 >= 0f && d6 <= 0f) return a + ac * (d2 / (d2 - d6));

        float va = d3 * d6 - d5 * d4;
        if (va <= 0f && d4 - d3 >= 0f && d5 - d6 >= 0f) return b + (c - b) * ((d4 - d3) / (d4 - d3 + (d5 - d6)));

        float inverse = 1f / (va + vb + vc);
        return a + ab * (vb * inverse) + ac * (vc * inverse);
    }
}
