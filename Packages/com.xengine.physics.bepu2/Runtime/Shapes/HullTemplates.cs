// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Hulls that stand in for round shapes the simulation has no primitive for: cones, and spheres, capsules and
/// cylinders under a scale that makes them elliptical.
/// </summary>
internal static class HullTemplates
{
    // More sides look rounder, but contact generation gets unreliable when faces are only a few degrees apart.
    private const int ConeSides = 16;
    private const int CylinderSides = 20;
    private const int CapsuleSides = 12;
    private const int CapsuleRings = 3;

    private static HullBake? s_box, s_sphere, s_cylinder, s_cone;

    /// <summary>A cube with edge length 1.</summary>
    public static HullBake Box => s_box ??= HullBake.Create(CreateBox())!;

    /// <summary>A sphere with radius 1.</summary>
    public static HullBake Sphere => s_sphere ??= HullBake.Create(CreateSphere())!;

    /// <summary>A cylinder along Y with radius 1 and height 1.</summary>
    public static HullBake Cylinder => s_cylinder ??= HullBake.Create(CreateCylinder())!;

    /// <summary>A cone along Y with radius 1 and height 1, its origin a quarter of the height above the base.</summary>
    public static HullBake Cone => s_cone ??= HullBake.Create(CreateCone())!;

    /// <summary>A capsule along Y. Not cached: its shape depends on both numbers, and only scaled capsules need it.</summary>
    public static HullBake Capsule(float radius, float length)
    {
        var points = new List<NVector3>();
        for (int side = 0; side < 2; side++)
        {
            float sign = side == 0 ? 1f : -1f;
            points.Add(new NVector3(0f, sign * (length * 0.5f + radius), 0f));
            for (int ring = 0; ring < CapsuleRings; ring++)
            {
                float elevation = MathF.PI * 0.5f * ring / CapsuleRings;
                AddRing(points, CapsuleSides, radius * MathF.Cos(elevation), sign * (length * 0.5f + radius * MathF.Sin(elevation)));
            }
        }
        return HullBake.Create(points.ToArray())!;
    }

    private static NVector3[] CreateBox()
    {
        var points = new NVector3[8];
        for (int i = 0; i < points.Length; i++)
            points[i] = new NVector3((i & 1) == 0 ? -0.5f : 0.5f, (i & 2) == 0 ? -0.5f : 0.5f, (i & 4) == 0 ? -0.5f : 0.5f);
        return points;
    }

    private static NVector3[] CreateSphere()
    {
        // An icosahedron with its edge midpoints: 42 corners. Slightly larger than the sphere, so that the error is
        // split between the corners, which stick out, and the faces, which cut in.
        const float Radius = 1.018f;
        float t = (1f + MathF.Sqrt(5f)) * 0.5f;
        NVector3[] corners =
        [
            new(-1, t, 0), new(1, t, 0), new(-1, -t, 0), new(1, -t, 0),
            new(0, -1, t), new(0, 1, t), new(0, -1, -t), new(0, 1, -t),
            new(t, 0, -1), new(t, 0, 1), new(-t, 0, -1), new(-t, 0, 1),
        ];

        var points = new List<NVector3>();
        for (int i = 0; i < corners.Length; i++)
        {
            points.Add(NVector3.Normalize(corners[i]) * Radius);
            for (int j = i + 1; j < corners.Length; j++)
                if ((corners[i] - corners[j]).LengthSquared() < 4.1f)
                    points.Add(NVector3.Normalize(corners[i] + corners[j]) * Radius);
        }
        return points.ToArray();
    }

    private static NVector3[] CreateCylinder()
    {
        var points = new List<NVector3>();
        AddRing(points, CylinderSides, 1f, -0.5f);
        AddRing(points, CylinderSides, 1f, 0.5f);
        return points.ToArray();
    }

    private static NVector3[] CreateCone()
    {
        var points = new List<NVector3> { new(0f, 0.75f, 0f) };
        AddRing(points, ConeSides, 1f, -0.25f);
        return points.ToArray();
    }

    private static void AddRing(List<NVector3> points, int sides, float radius, float y)
    {
        for (int i = 0; i < sides; i++)
        {
            float angle = 2f * MathF.PI * i / sides;
            points.Add(new NVector3(MathF.Cos(angle) * radius, y, MathF.Sin(angle) * radius));
        }
    }
}
