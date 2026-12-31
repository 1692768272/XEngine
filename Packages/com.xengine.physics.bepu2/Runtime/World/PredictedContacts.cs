// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Tells contacts between triangles that are going to happen from those that are not.
/// </summary>
/// <remarks>
/// Two surfaces of triangles need contacts before they touch, for a whole step ahead. The simulation predicts them from
/// the planes of the triangles, also where the triangles pass each other. Without this test a body would be deflected by
/// something it never touches.
/// </remarks>
internal static class PredictedContacts
{
    /// <summary>
    /// Triangles that pass each other this close count as touching. Where one slides along the other they have to overlap
    /// by as much instead: a body on a surface always sinks in a little, and the edges ahead of it are no obstacle.
    /// </summary>
    private const float Slack = ContactTuning.SeparationTolerance;

    /// <summary>
    /// How far a body may turn, in radians, while its triangles are taken to move in a straight line. A corner 1 m from the
    /// middle leaves that line by about 1 mm.
    /// </summary>
    private const float StraightTurn = 0.1f;

    /// <summary>Whether a triangle of each body meets the other within <paramref name="duration"/>. False for other shapes.</summary>
    public static bool Meet(Simulation simulation, in CollidablePair pair, int childA, int childB, float duration)
    {
        if (!TryGetTriangle(simulation, pair.A, childA, out MovingTriangle a)
            || !TryGetTriangle(simulation, pair.B, childB, out MovingTriangle b)) return false;

        float turn = MathF.Max(a.Velocity.Angular.Length(), b.Velocity.Angular.Length()) * duration;
        int parts = turn > StraightTurn ? (int)MathF.Min(MathF.Ceiling(turn / StraightTurn), 32f) : 1;
        float time = duration / parts;
        for (int i = 0; i < parts; i++)
        {
            Triangle triangleA = a.At((i + 0.5f) * time, time, out NVector3 motionA), triangleB = b.At((i + 0.5f) * time, time, out NVector3 motionB);
            if (Meet(triangleA, triangleB, motionA - motionB)) return true;
        }
        return false;
    }

    private static bool Meet(Triangle a, Triangle b, NVector3 motion)
    {
        // Near the origin, where the products below are exact enough.
        NVector3 origin = b.A;
        a.A -= origin; a.B -= origin; a.C -= origin;
        b.A -= origin; b.B -= origin; b.C -= origin;

        // Both move on in a straight line, so each axis that separates them now does so for a known share of the time.
        Span<NVector3> edgesA = [a.B - a.A, a.C - a.B, a.A - a.C], edgesB = [b.B - b.A, b.C - b.B, b.A - b.C];
        NVector3 normalA = NVector3.Cross(edgesA[0], edgesA[1]), normalB = NVector3.Cross(edgesB[0], edgesB[1]);
        float from = 0f, to = 1f;
        if (!Limit(normalA, a, b, motion, ref from, ref to) || !Limit(normalB, a, b, motion, ref from, ref to)) return false;
        for (int i = 0; i < 3; i++)
        {
            if (!Limit(NVector3.Cross(normalA, edgesA[i]), a, b, motion, ref from, ref to)
                || !Limit(NVector3.Cross(normalB, edgesB[i]), a, b, motion, ref from, ref to)) return false;
            for (int j = 0; j < 3; j++)
                if (!Limit(NVector3.Cross(edgesA[i], edgesB[j]), a, b, motion, ref from, ref to)) return false;
        }
        return true;
    }

    /// <summary>Limits the time to that in which the triangles overlap along an axis. False when none is left.</summary>
    private static bool Limit(NVector3 axis, in Triangle a, in Triangle b, NVector3 motion, ref float from, ref float to)
    {
        float length = axis.Length();
        if (length < 1e-9f) return true;

        axis /= length;
        Project(axis, a, out float minimumA, out float maximumA);
        Project(axis, b, out float minimumB, out float maximumB);
        // How far A has to move to touch B, and to be past it.
        float begin = minimumB - maximumA, end = maximumB - minimumA;
        float speed = NVector3.Dot(motion, axis);
        if (MathF.Abs(speed) < Slack) return begin < -Slack && end > Slack;

        float first = (begin - Slack) / speed, last = (end + Slack) / speed;
        if (first > last) (first, last) = (last, first);
        from = MathF.Max(from, first);
        to = MathF.Min(to, last);
        return from <= to;
    }

    private static void Project(NVector3 axis, in Triangle triangle, out float minimum, out float maximum)
    {
        float a = NVector3.Dot(triangle.A, axis), b = NVector3.Dot(triangle.B, axis), c = NVector3.Dot(triangle.C, axis);
        minimum = MathF.Min(a, MathF.Min(b, c));
        maximum = MathF.Max(a, MathF.Max(b, c));
    }

    /// <summary>A triangle of a collidable in its local space, and how the collidable moves.</summary>
    private struct MovingTriangle
    {
        public Triangle Local;
        public RigidPose Pose;
        public BodyVelocity Velocity;

        /// <summary>
        /// The triangle turned as it will be at <paramref name="time"/>, at the place where a straight way of
        /// <paramref name="duration"/> around that time begins.
        /// </summary>
        public readonly Triangle At(float time, float duration, out NVector3 motion)
        {
            RigidPose pose = Pose;
            PoseIntegration.Integrate(Pose.Orientation, Velocity.Angular, time, out pose.Orientation);
            NVector3 center = BepuMath.Rotate(pose.Orientation, (Local.A + Local.B + Local.C) / 3f);
            motion = (Velocity.Linear + NVector3.Cross(Velocity.Angular, center)) * duration;
            pose.Position += Velocity.Linear * time - motion * 0.5f;
            return Move(Local, pose);
        }
    }

    private static bool TryGetTriangle(Simulation simulation, CollidableReference collidable, int child, out MovingTriangle triangle)
    {
        triangle = default;
        TypedIndex shape;
        if (collidable.Mobility == CollidableMobility.Static)
        {
            ref Static target = ref simulation.Statics.GetDirectReference(collidable.StaticHandle);
            triangle.Pose = target.Pose;
            shape = target.Shape;
        }
        else
        {
            BodyReference body = simulation.Bodies[collidable.BodyHandle];
            triangle.Pose = body.Pose;
            shape = body.Collidable.Shape;
            triangle.Velocity = body.Velocity;
        }

        return TryGetLocalTriangle(simulation.Shapes, shape, child, out triangle.Local);
    }

    private static bool TryGetLocalTriangle(BepuPhysics.Collidables.Shapes shapes, TypedIndex shape, int child, out Triangle triangle)
    {
        triangle = default;
        switch (shape.Type)
        {
            case Mesh.Id:
                shapes.GetShape<Mesh>(shape.Index).GetLocalChild(child, out triangle);
                return true;
            case Heightfield.Id:
                shapes.GetShape<Heightfield>(shape.Index).GetLocalChild(child, out triangle);
                return true;
            case Compound.Id:
                return TryGetPart(shapes, shapes.GetShape<Compound>(shape.Index).Children[child], out triangle);
            case BigCompound.Id:
                return TryGetPart(shapes, shapes.GetShape<BigCompound>(shape.Index).Children[child], out triangle);
            default:
                return false;
        }
    }

    private static bool TryGetPart(BepuPhysics.Collidables.Shapes shapes, in CompoundChild part, out Triangle triangle)
    {
        triangle = default;
        if (part.ShapeIndex.Type != Triangle.Id) return false;

        triangle = Move(shapes.GetShape<Triangle>(part.ShapeIndex.Index), new RigidPose(part.LocalPosition, part.LocalOrientation));
        return true;
    }

    private static Triangle Move(in Triangle triangle, in RigidPose pose)
    {
        RigidPose.Transform(triangle.A, pose, out NVector3 a);
        RigidPose.Transform(triangle.B, pose, out NVector3 b);
        RigidPose.Transform(triangle.C, pose, out NVector3 c);
        return new Triangle(a, b, c);
    }
}
