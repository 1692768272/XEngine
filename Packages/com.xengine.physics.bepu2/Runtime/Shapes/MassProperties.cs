// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuUtilities;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Volume, first moment and second moments of a solid with density 1. The moments are taken about the origin of
/// whatever space the values are in, so solids in the same space add up by adding the fields.
/// </summary>
/// <remarks>
/// Second moments rather than an inertia tensor, because they transform exactly under any scale: a scaled sphere, for
/// example, gets the true inertia of the ellipsoid. In double precision, since a body can combine very small and very
/// large colliders.
/// </remarks>
internal struct MassProperties
{
    public double Volume;
    public double X, Y, Z;
    public double XX, YY, ZZ, YX, ZX, ZY;

    /// <summary>A solid that is symmetric about its origin, given the mean squared extent along each axis.</summary>
    public static MassProperties Symmetric(double volume, double meanXX, double meanYY, double meanZZ)
        => new() { Volume = volume, XX = volume * meanXX, YY = volume * meanYY, ZZ = volume * meanZZ };

    public static MassProperties Box(NVector3 size)
        => Symmetric((double)size.X * size.Y * size.Z, size.X * size.X / 12.0, size.Y * size.Y / 12.0, size.Z * size.Z / 12.0);

    public static MassProperties Sphere(double radius)
    {
        double mean = radius * radius / 5.0;
        return Symmetric(4.0 / 3.0 * Math.PI * radius * radius * radius, mean, mean, mean);
    }

    public static MassProperties Cylinder(double radius, double height)
        => Symmetric(Math.PI * radius * radius * height, radius * radius / 4.0, height * height / 12.0, radius * radius / 4.0);

    /// <summary>A cone along Y whose origin is its centre of mass, a quarter of the height above the base.</summary>
    public static MassProperties Cone(double radius, double height)
        => Symmetric(Math.PI * radius * radius * height / 3.0, radius * radius * 3.0 / 20.0, height * height * 3.0 / 80.0, radius * radius * 3.0 / 20.0);

    public static MassProperties Capsule(double radius, double length)
    {
        double half = length * 0.5;
        double cylinder = Math.PI * radius * radius * length;
        double caps = 4.0 / 3.0 * Math.PI * radius * radius * radius;
        double across = cylinder * radius * radius / 4.0 + caps * radius * radius / 5.0;
        // A hemisphere's centre of mass sits 3/8 of the radius from its flat side.
        double along = cylinder * length * length / 12.0 + caps * (radius * radius / 5.0 + 2.0 * half * radius * 3.0 / 8.0 + half * half);
        return new MassProperties { Volume = cylinder + caps, XX = across, YY = along, ZZ = across };
    }

    /// <summary>Converts an inertia tensor about the origin of its space plus a centre of mass offset.</summary>
    public static MassProperties FromInertia(double volume, in Symmetric3x3 inertiaAboutCenter, NVector3 center)
    {
        double half = 0.5 * ((double)inertiaAboutCenter.XX + inertiaAboutCenter.YY + inertiaAboutCenter.ZZ);
        return new MassProperties
        {
            Volume = volume,
            X = volume * center.X,
            Y = volume * center.Y,
            Z = volume * center.Z,
            XX = half - inertiaAboutCenter.XX + volume * center.X * center.X,
            YY = half - inertiaAboutCenter.YY + volume * center.Y * center.Y,
            ZZ = half - inertiaAboutCenter.ZZ + volume * center.Z * center.Z,
            YX = -inertiaAboutCenter.YX + volume * center.Y * center.X,
            ZX = -inertiaAboutCenter.ZX + volume * center.Z * center.X,
            ZY = -inertiaAboutCenter.ZY + volume * center.Z * center.Y,
        };
    }

    /// <summary>Adds a solid that is placed inside this space.</summary>
    public void Add(in MassProperties local, in ShapePlacement placement)
    {
        ref readonly Matrix3x3 m = ref placement.Linear;
        double volumeScale = Math.Abs(
            (double)m.X.X * ((double)m.Y.Y * m.Z.Z - (double)m.Y.Z * m.Z.Y)
            - (double)m.X.Y * ((double)m.Y.X * m.Z.Z - (double)m.Y.Z * m.Z.X)
            + (double)m.X.Z * ((double)m.Y.X * m.Z.Y - (double)m.Y.Y * m.Z.X));
        double tx = placement.Position.X, ty = placement.Position.Y, tz = placement.Position.Z;

        // Rows of C * M: the second moments with their right side already transformed.
        double ax = local.XX * m.X.X + local.YX * m.Y.X + local.ZX * m.Z.X;
        double ay = local.XX * m.X.Y + local.YX * m.Y.Y + local.ZX * m.Z.Y;
        double az = local.XX * m.X.Z + local.YX * m.Y.Z + local.ZX * m.Z.Z;
        double bx = local.YX * m.X.X + local.YY * m.Y.X + local.ZY * m.Z.X;
        double by = local.YX * m.X.Y + local.YY * m.Y.Y + local.ZY * m.Z.Y;
        double bz = local.YX * m.X.Z + local.YY * m.Y.Z + local.ZY * m.Z.Z;
        double cx = local.ZX * m.X.X + local.ZY * m.Y.X + local.ZZ * m.Z.X;
        double cy = local.ZX * m.X.Y + local.ZY * m.Y.Y + local.ZZ * m.Z.Y;
        double cz = local.ZX * m.X.Z + local.ZY * m.Y.Z + local.ZZ * m.Z.Z;

        double fx = local.X * m.X.X + local.Y * m.Y.X + local.Z * m.Z.X;
        double fy = local.X * m.X.Y + local.Y * m.Y.Y + local.Z * m.Z.Y;
        double fz = local.X * m.X.Z + local.Y * m.Y.Z + local.Z * m.Z.Z;
        double v = local.Volume;

        Volume += volumeScale * v;
        X += volumeScale * (fx + v * tx);
        Y += volumeScale * (fy + v * ty);
        Z += volumeScale * (fz + v * tz);
        XX += volumeScale * (m.X.X * ax + m.Y.X * bx + m.Z.X * cx + 2.0 * fx * tx + v * tx * tx);
        YY += volumeScale * (m.X.Y * ay + m.Y.Y * by + m.Z.Y * cy + 2.0 * fy * ty + v * ty * ty);
        ZZ += volumeScale * (m.X.Z * az + m.Y.Z * bz + m.Z.Z * cz + 2.0 * fz * tz + v * tz * tz);
        YX += volumeScale * (m.X.Y * ax + m.Y.Y * bx + m.Z.Y * cx + fy * tx + fx * ty + v * tx * ty);
        ZX += volumeScale * (m.X.Z * ax + m.Y.Z * bx + m.Z.Z * cx + fz * tx + fx * tz + v * tx * tz);
        ZY += volumeScale * (m.X.Z * ay + m.Y.Z * by + m.Z.Z * cy + fz * ty + fy * tz + v * ty * tz);
    }

    /// <summary>
    /// The inverse inertia tensor about the origin when the whole solid weighs <paramref name="mass"/>. Falls back to
    /// the inertia of a unit sphere-like body for solids without a usable volume.
    /// </summary>
    public readonly Symmetric3x3 InverseInertia(double mass)
    {
        double scale = Volume > 0.0 ? mass / Volume : 0.0;
        double xx = (YY + ZZ) * scale, yy = (XX + ZZ) * scale, zz = (XX + YY) * scale;
        double yx = -YX * scale, zx = -ZX * scale, zy = -ZY * scale;

        double c00 = yy * zz - zy * zy;
        double c10 = zx * zy - yx * zz;
        double c20 = yx * zy - zx * yy;
        double determinant = xx * c00 + yx * c10 + zx * c20;
        double largest = Math.Max(xx, Math.Max(yy, zz));

        // The negated comparison also catches NaN.
        if (!(determinant > 1e-12 * largest * largest * largest) || !double.IsFinite(1.0 / determinant))
        {
            float inverse = (float)(1.0 / mass);
            return new Symmetric3x3 { XX = inverse, YY = inverse, ZZ = inverse };
        }

        double d = 1.0 / determinant;
        return new Symmetric3x3
        {
            XX = (float)(c00 * d),
            YX = (float)(c10 * d),
            ZX = (float)(c20 * d),
            YY = (float)((xx * zz - zx * zx) * d),
            ZY = (float)((yx * zx - xx * zy) * d),
            ZZ = (float)((xx * yy - yx * yx) * d),
        };
    }
}
