// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

// Drawn from the serialized fields only, so that joints look the same in edit mode, where nothing is simulated. The
// scene handles of the editor sit on these lines: keep the sizes in step with JointHandles.
public abstract partial class PhysicsConstraint
{
    private protected const float TurnRadius = 0.5f, SecondTurnRadius = 0.35f, TiltRadius = 0.75f;
    private const float ConnectedAxisLength = 0.8f;

    /// <summary>Whose space the anchor and axis are in: the rigidbody this joint belongs to, or its own object without one.</summary>
    internal Transform OwnerTransform => (FindOwner() ?? (MonoBehaviour)this).Transform;

    /// <summary>Reference size for joint gizmo markers, derived from the owning body's scale.</summary>
    protected float GizmoScale => MathF.Max(0.25f, Float3.Length(OwnerTransform.LossyScale) * 0.25f);

    /// <summary>
    /// Where the anchors and axes are in the world, according to the serialized fields and the present Transforms. Also
    /// valid in edit mode.
    /// </summary>
    internal JointWorldFrame WorldFrame
    {
        get
        {
            JointGeometry geometry = Geometry;
            Transform owner = OwnerTransform;
            Transform? other = connectedBody is { IsDisposed: false } ? connectedBody.Transform : null;
            Float3 anchor = owner.TransformPoint(geometry.Anchor);
            Float3 axis = geometry.Axis is { } local ? Unit(owner.TransformDirection(local)) : Float3.Zero;
            return new JointWorldFrame
            {
                Anchor = anchor,
                Axis = axis,
                HasConnectedAnchor = geometry.ConnectedAnchor is not null,
                ConnectedAnchor = geometry.ConnectedAnchor is { } there ? other?.TransformPoint(there) ?? there : anchor,
                ConnectedAxis = geometry.ConnectedAxis is { } towards ? Unit(other?.TransformDirection(towards) ?? towards) : axis,
            };
        }
    }

    private static Float3 Unit(Float3 direction)
    {
        float length = Float3.Length(direction);
        return length > 1e-6f && float.IsFinite(length) ? direction / length : Float3.Zero;
    }

    /// <summary>
    /// Draws the anchors and what they are tied to, the axis, and the limits of the joint.
    /// </summary>
    public override void DrawGizmosSelected()
    {
        JointWorldFrame frame = WorldFrame;
        float scale = GizmoScale;
        Transform? other = connectedBody is { IsDisposed: false } ? connectedBody.Transform : null;

        DrawAnchorMarker(frame.Anchor, scale, Color.Yellow);
        Float3 far = FarEnd(frame);
        if (frame.HasConnectedAnchor || other is not null)
        {
            Debug.DrawLine(frame.Anchor, far, frame.HasConnectedAnchor ? Color.Cyan : Color.Yellow);
            DrawAnchorMarker(far, scale, Color.Orange);
        }

        Debug.DrawLine(frame.Anchor - frame.Axis * scale, frame.Anchor + frame.Axis * scale, Color.Red);
        if (Geometry.ConnectedAxis is not null)
            Debug.DrawLine(far, far + frame.ConnectedAxis * (scale * ConnectedAxisLength), Color.Orange);
        DrawLimits(frame, scale);
    }

    /// <summary>The anchor on the connected body, or its middle when it has none.</summary>
    private Float3 FarEnd(in JointWorldFrame frame) => frame.HasConnectedAnchor ? frame.ConnectedAnchor : ConnectedBodyPosition(frame.Anchor);

    /// <summary>Draws what the joint allows: ranges of angles and distances, and the way its motor pushes.</summary>
    private protected virtual void DrawLimits(in JointWorldFrame frame, float scale) { }

    /// <summary>Draws a point marker for a joint anchor: a wire sphere with a small inner core,
    /// so a lone anchor still reads as a point when the camera is far away.</summary>
    protected void DrawAnchorMarker(Float3 worldPos, float scale, Color color)
    {
        Debug.DrawWireSphere(worldPos, 0.12f * scale, color);
        Debug.DrawWireSphere(worldPos, 0.04f * scale, color);
    }

    /// <summary>Draws the span between the two anchors of a joint, with a marker on each end.</summary>
    protected void DrawAnchorPair(Float3 a, Float3 b, Color color)
    {
        Debug.DrawLine(a, b, color);
        DrawAnchorMarker(a, GizmoScale, color);
        DrawAnchorMarker(b, GizmoScale, color);
    }

    /// <summary>World position of the connected body's origin, or <paramref name="fallback"/> when
    /// no connected body is set (world-anchored constraint).</summary>
    protected Float3 ConnectedBodyPosition(Float3 fallback) => connectedBody is { IsDisposed: false } ? connectedBody.Transform.Position : fallback;

    /// <summary>Converts a local position to world space.</summary>
    protected Float3 LocalToWorld(Float3 localPos, Transform transform) => transform.TransformPoint(localPos);

    /// <summary>Converts a local direction to world space.</summary>
    protected Float3 LocalDirToWorld(Float3 localDir, Transform transform) => transform.TransformDirection(localDir);

    /// <summary>A direction across the axis that turns with the owner: where the connected body is at angle 0.</summary>
    private Float3 Across(Float3 axis)
    {
        Transform owner = OwnerTransform;
        Float3 local = owner.InverseTransformDirection(axis);
        Float3 other = MathF.Abs(local.Y) < 0.9f ? Float3.UnitY : Float3.UnitZ;
        return owner.TransformDirection(Float3.Normalize(other - local * Float3.Dot(other, local)));
    }

    private static Float3 AtAngle(float degrees, Float3 zero, Float3 quarter)
    {
        float radians = degrees * (MathF.PI / 180f);
        return zero * MathF.Cos(radians) + quarter * MathF.Sin(radians);
    }

    /// <summary>
    /// Whether the owner is the side that moves. Distances and angles are those of the connected body relative to it, so
    /// it moves the other way. Ranges and motors are drawn where they take the side that moves.
    /// </summary>
    private bool OwnerMoves => connectedBody is not { IsDisposed: false, MotionType: MotionType.Dynamic } && FindOwner() is { MotionType: MotionType.Dynamic };

    /// <summary>The present angle around the axis in degrees, for joints that limit it.</summary>
    private protected virtual float PresentAngle => 0f;

    /// <summary>Where a range of distances along the axis starts, and the way in which they grow.</summary>
    internal (Float3 Origin, Float3 Way) GetSlide(in JointWorldFrame frame)
    {
        if (!OwnerMoves) return (frame.Anchor, frame.Axis);
        float present = frame.HasConnectedAnchor ? Float3.Dot(frame.ConnectedAnchor - frame.Anchor, frame.Axis) : AxialOffset;
        return (frame.Anchor + frame.Axis * present, -frame.Axis);
    }

    /// <summary>Where a range of distances between the anchors starts, and the way to the side that moves. Down when both are at the same point.</summary>
    internal (Float3 Origin, Float3 Way) GetSpan(in JointWorldFrame frame)
    {
        (Float3 from, Float3 to) = OwnerMoves ? (frame.ConnectedAnchor, frame.Anchor) : (frame.Anchor, frame.ConnectedAnchor);
        Float3 way = Unit(to - from);
        return (from, way.Equals(Float3.Zero) ? -Float3.UnitY : way);
    }

    /// <summary>The middle of the cone in which the axis of the side that moves can tilt.</summary>
    internal Float3 GetTiltAxis(in JointWorldFrame frame) => OwnerMoves && IsReadable ? CapturedConnectedSide.Axis : frame.Axis;

    /// <summary>The middle of the sphere in which the anchor of the side that moves can be.</summary>
    internal Float3 GetReachCenter(in JointWorldFrame frame) => OwnerMoves && IsReadable ? CapturedConnectedSide.Anchor : frame.Anchor;

    /// <summary>
    /// The directions of 0 and 90 degrees in a range of angles around the axis. The present angle points to the middle of
    /// the body that moves, so that a range shows how far a door opens. Both belong to the side that stands still.
    /// </summary>
    internal (Float3 Zero, Float3 Quarter) GetTurn(in JointWorldFrame frame)
    {
        bool ownerMoves = OwnerMoves;
        Float3 axis = frame.Axis, zero = Across(axis);
        float shortest = 1e-2f * GizmoScale;
        Transform? mover = ownerMoves ? OwnerTransform : connectedBody is { IsDisposed: false } ? connectedBody.Transform : null;
        if (IsReadable) (zero, axis) = GetCapturedTurn(ownerMoves, OwnerTransform.InverseTransformDirection(zero), shortest);
        else if (mover is not null)
        {
            Float3 arm = mover.Position - frame.Anchor;
            arm -= axis * Float3.Dot(arm, axis);
            if (Float3.Length(arm) > shortest) zero = Unit(arm);
        }
        Float3 quarter = Float3.Cross(axis, zero);
        return (zero, ownerMoves ? -quarter : quarter);
    }

    /// <summary>
    /// Draws the range of an angle around the axis as a sector, or as a circle without limits, and the present angle as
    /// a line in it.
    /// </summary>
    private protected void DrawTurnRange(in JointWorldFrame frame, float minimum, float maximum, float radius)
    {
        if (frame.Axis.Equals(Float3.Zero) || float.IsNaN(minimum) || float.IsNaN(maximum)) return;
        (Float3 zero, Float3 quarter) = GetTurn(frame);
        zero *= radius;
        quarter *= radius;
        bool isLimited = JointBuilder.IsTurnRange(ref minimum, ref maximum);
        if (!isLimited) (minimum, maximum) = (-180f, 180f);

        DrawArc(frame.Anchor, zero, quarter, minimum, maximum);
        Debug.DrawLine(frame.Anchor, frame.Anchor + AtAngle(PresentAngle, zero, quarter), Color.Orange);
        if (!isLimited) return;
        Debug.DrawLine(frame.Anchor, frame.Anchor + AtAngle(minimum, zero, quarter), Color.Red);
        Debug.DrawLine(frame.Anchor, frame.Anchor + AtAngle(maximum, zero, quarter), Color.Red);
    }

    private static void DrawArc(Float3 center, Float3 zero, Float3 quarter, float from, float to)
    {
        int segments = Math.Clamp((int)MathF.Ceiling((to - from) / 10f), 1, 36);
        Float3 last = center + AtAngle(from, zero, quarter);
        for (int i = 1; i <= segments; i++)
        {
            Float3 next = center + AtAngle(from + (to - from) * i / segments, zero, quarter);
            Debug.DrawLine(last, next, Color.Red);
            last = next;
        }
    }

    /// <summary>Draws the cone that an axis tilted by an angle sweeps.</summary>
    private protected void DrawCone(in JointWorldFrame frame, float degrees, float radius)
    {
        if (frame.Axis.Equals(Float3.Zero) || !float.IsFinite(degrees)) return;
        float radians = Math.Clamp(degrees, 0f, 180f) * (MathF.PI / 180f);
        Float3 axis = GetTiltAxis(frame), zero = Across(axis), quarter = Float3.Cross(axis, zero);
        Float3 center = frame.Anchor + axis * (MathF.Cos(radians) * radius);
        zero *= MathF.Sin(radians) * radius;
        quarter *= MathF.Sin(radians) * radius;
        DrawArc(center, zero, quarter, -180f, 180f);
        for (int i = 0; i < 8; i++)
            Debug.DrawLine(frame.Anchor, center + AtAngle(i * 45f, zero, quarter), Color.Red);
    }

    /// <summary>Draws a range of distances along the axis.</summary>
    private protected void DrawSlideRange(in JointWorldFrame frame, float minimum, float maximum, float scale)
    {
        (Float3 origin, Float3 way) = GetSlide(frame);
        DrawSlideRange(origin, way, minimum, maximum, scale);
    }

    /// <summary>Draws the ends of a range of distances along a direction. Infinite ends are left out.</summary>
    private protected void DrawSlideRange(Float3 origin, Float3 direction, float minimum, float maximum, float scale)
    {
        if (direction.Equals(Float3.Zero)) return;
        if (float.IsFinite(minimum) && float.IsFinite(maximum))
            Debug.DrawLine(origin + direction * minimum, origin + direction * maximum, Color.Red);
        DrawMark(origin, direction, minimum, 0.25f * scale, Color.Red);
        DrawMark(origin, direction, maximum, 0.25f * scale, Color.Red);
    }

    /// <summary>Draws a small cross at a distance along a direction.</summary>
    private protected void DrawMark(Float3 origin, Float3 direction, float distance, float size, Color color)
    {
        if (direction.Equals(Float3.Zero) || !float.IsFinite(distance)) return;
        Float3 at = origin + direction * distance;
        Float3 across = Across(direction) * size, up = Float3.Cross(direction, across);
        Debug.DrawLine(at - across, at + across, color);
        Debug.DrawLine(at - up, at + up, color);
    }

    /// <summary>Draws a square across the axis at a distance along it.</summary>
    private protected void DrawPlane(in JointWorldFrame frame, float distance, float scale)
    {
        if (frame.Axis.Equals(Float3.Zero) || !float.IsFinite(distance)) return;
        (Float3 origin, Float3 way) = GetSlide(frame);
        Float3 center = origin + way * distance;
        Float3 across = Across(frame.Axis) * scale, up = Float3.Cross(frame.Axis, across);
        Debug.DrawLine(center - across - up, center + across - up, Color.Red);
        Debug.DrawLine(center + across - up, center + across + up, Color.Red);
        Debug.DrawLine(center + across + up, center - across + up, Color.Red);
        Debug.DrawLine(center - across + up, center - across - up, Color.Red);
    }

    /// <summary>Where the side that a motor moves has its axis. The connected body can have one of its own.</summary>
    private (Float3 Origin, Float3 Axis) GetMotorAxis(in JointWorldFrame frame)
        => OwnerMoves || Geometry.ConnectedAxis is null ? (frame.Anchor, frame.Axis) : (FarEnd(frame), frame.ConnectedAxis);

    /// <summary>Draws where a motor pushes the side that moves.</summary>
    private protected void DrawPush(in JointWorldFrame frame, float speed, float scale)
    {
        (Float3 origin, Float3 axis) = GetMotorAxis(frame);
        DrawPush(origin, axis, speed, scale);
    }

    private void DrawPush(Float3 from, Float3 direction, float speed, float scale)
    {
        if (OwnerMoves) speed = -speed;
        if (!direction.Equals(Float3.Zero) && (speed > 0f || speed < 0f))
            Debug.DrawArrow(from, direction * (speed > 0f ? scale : -scale), Color.Green);
    }

    /// <summary>Draws the way a motor turns the side that moves, on a circle around the axis.</summary>
    private protected void DrawSpin(in JointWorldFrame frame, float speed, float radius)
    {
        (Float3 center, Float3 axis) = GetMotorAxis(frame);
        if (axis.Equals(Float3.Zero)) return;
        Float3 zero = Across(axis) * radius;
        DrawPush(center + zero, Unit(Float3.Cross(axis, zero)), speed, radius);
    }
}
