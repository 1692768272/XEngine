// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Numerics;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Collidables;

using BepuUtilities;

using XEngine.Vector;

using KernelTriangle = BepuPhysics.Collidables.Triangle;
using NVector3 = System.Numerics.Vector3;
using Sphere = BepuPhysics.Collidables.Sphere;

namespace XEngine.Bepu2;

/// <summary>
/// A convex shape for <see cref="ConvexDistance"/>: the point that lies farthest in a direction, and a round margin around
/// all of it. A sphere is a point with a margin, a capsule a segment with one.
/// </summary>
internal unsafe struct ConvexCore
{
    private readonly int _typeId;
    private readonly void* _data;

    // The shape's axes in world space.
    private readonly Double3 _x, _y, _z;

    /// <summary>Middle of the shape in world space.</summary>
    public readonly Double3 Center;

    public readonly double Margin;

    /// <summary>Radius of a sphere around <see cref="Center"/> that holds everything, margin included.</summary>
    public readonly double Radius;

    // The corners of a triangle relative to its middle.
    private readonly Double3 _a, _b, _c;

    public ConvexCore(int typeId, void* data, in RigidPose pose)
    {
        this = default;
        _typeId = typeId;
        _data = data;

        double x = pose.Orientation.X, y = pose.Orientation.Y, z = pose.Orientation.Z, w = pose.Orientation.W;
        double scale = 2.0 / (x * x + y * y + z * z + w * w);
        _x = new Double3(1.0 - scale * (y * y + z * z), scale * (x * y + z * w), scale * (x * z - y * w));
        _y = new Double3(scale * (x * y - z * w), 1.0 - scale * (x * x + z * z), scale * (y * z + x * w));
        _z = new Double3(scale * (x * z + y * w), scale * (y * z - x * w), 1.0 - scale * (x * x + y * y));
        Center = ToDouble(pose.Position);

        switch (typeId)
        {
            case Sphere.Id:
                Margin = Radius = ((Sphere*)data)->Radius;
                break;
            case Capsule.Id:
                Margin = ((Capsule*)data)->Radius;
                Radius = Margin + ((Capsule*)data)->HalfLength;
                break;
            case KernelTriangle.Id:
                // The triangles of a mesh can be far from its origin.
                var triangle = (KernelTriangle*)data;
                Double3 a = Rotate(ToDouble(triangle->A)), b = Rotate(ToDouble(triangle->B)), c = Rotate(ToDouble(triangle->C));
                Double3 middle = (a + b + c) * (1.0 / 3.0);
                Center += middle;
                _a = a - middle;
                _b = b - middle;
                _c = c - middle;
                Radius = Math.Sqrt(Math.Max(Double3.Dot(_a, _a), Math.Max(Double3.Dot(_b, _b), Double3.Dot(_c, _c))));
                break;
            default:
                Radius = new CastShape { TypeId = typeId, Data = data }.OuterRadius;
                break;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Double3 ToDouble(NVector3 v) => new(v.X, v.Y, v.Z);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private readonly Double3 Rotate(Double3 v) => _x * v.X + _y * v.Y + _z * v.Z;

    /// <summary>The farthest point in a direction, relative to <see cref="Center"/> and without the margin.</summary>
    public readonly Double3 Support(Double3 direction)
    {
        switch (_typeId)
        {
            case Sphere.Id:
                return default;

            case Capsule.Id:
                double half = ((Capsule*)_data)->HalfLength;
                return _y * (Double3.Dot(_y, direction) < 0.0 ? -half : half);

            case Box.Id:
                var box = (Box*)_data;
                return _x * (Double3.Dot(_x, direction) < 0.0 ? -box->HalfWidth : box->HalfWidth)
                       + _y * (Double3.Dot(_y, direction) < 0.0 ? -box->HalfHeight : box->HalfHeight)
                       + _z * (Double3.Dot(_z, direction) < 0.0 ? -box->HalfLength : box->HalfLength);

            case Cylinder.Id:
                var cylinder = (Cylinder*)_data;
                double x = Double3.Dot(_x, direction), z = Double3.Dot(_z, direction), length = Math.Sqrt(x * x + z * z);
                double onRim = length > 1e-12 ? cylinder->Radius / length : 0.0;
                return _x * (x * onRim) + _z * (z * onRim)
                       + _y * (Double3.Dot(_y, direction) < 0.0 ? -cylinder->HalfLength : cylinder->HalfLength);

            case KernelTriangle.Id:
                double a = Double3.Dot(_a, direction), b = Double3.Dot(_b, direction), c = Double3.Dot(_c, direction);
                return a >= b ? a >= c ? _a : _c : b >= c ? _b : _c;

            default:
                return SupportOfHull(direction);
        }
    }

    private readonly Double3 SupportOfHull(Double3 direction)
    {
        ref ConvexHull hull = ref *(ConvexHull*)_data;
        Vector3Wide.Broadcast(new NVector3((float)Double3.Dot(_x, direction), (float)Double3.Dot(_y, direction), (float)Double3.Dot(_z, direction)), out Vector3Wide local);

        Vector3Wide.Dot(hull.Points[0], local, out Vector<float> farthest);
        Vector<int> bundles = Vector<int>.Zero;
        for (int i = 1; i < hull.Points.Length; i++)
        {
            Vector3Wide.Dot(hull.Points[i], local, out Vector<float> distance);
            Vector<int> isFarther = System.Numerics.Vector.GreaterThan(distance, farthest);
            farthest = System.Numerics.Vector.ConditionalSelect(isFarther, distance, farthest);
            bundles = System.Numerics.Vector.ConditionalSelect(isFarther, new Vector<int>(i), bundles);
        }

        int lane = 0;
        for (int i = 1; i < Vector<float>.Count; i++)
            if (farthest[i] > farthest[lane])
                lane = i;
        Vector3Wide.ReadSlot(ref hull.Points[bundles[lane]], lane, out NVector3 corner);
        return Rotate(ToDouble(corner));
    }
}
