// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>Where the parts of a joint are in the world.</summary>
/// <param name="Owner">Transform of the rigidbody the joint belongs to, whose space its anchor and axis are in.</param>
/// <param name="Connected">Transform of the connected body, or null for the world.</param>
/// <param name="Pivot">The anchor, or the middle of the owner for joints without one.</param>
/// <param name="ConnectedPivot">The anchor on the other side, or the middle of the connected body.</param>
/// <param name="Axis">The axis on the side of the owner.</param>
/// <param name="ConnectedAxis">The axis on the other side.</param>
/// <param name="Size">Length of the axes, as in the gizmos of the joints.</param>
internal readonly record struct JointHandleFrame(Transform Owner, Transform? Connected, Float3 Pivot, Float3 ConnectedPivot,
    Float3 Axis, Float3 ConnectedAxis, float Size)
{
    /// <summary>Where distances along the axis are measured from, and the way in which they grow.</summary>
    public (Float3 Origin, Float3 Way) Slide { get; private init; }

    /// <summary>The same for distances between the anchors.</summary>
    public (Float3 Origin, Float3 Way) Span { get; private init; }

    /// <summary>The directions of 0 and 90 degrees around the axis.</summary>
    public (Float3 Zero, Float3 Quarter) Turn { get; private init; }

    /// <summary>The middle of a cone.</summary>
    public Float3 TiltAxis { get; private init; }

    /// <summary>The middle of a sphere.</summary>
    public Float3 ReachCenter { get; private init; }

    /// <summary>The frame of a joint. A zero axis points up, so that there is something to turn it with.</summary>
    public static JointHandleFrame Of(PhysicsConstraint joint)
    {
        JointWorldFrame world = joint.WorldFrame;
        if (world.Axis.Equals(Float3.Zero)) world = world with { Axis = Float3.UnitY };
        Transform owner = joint.OwnerTransform;
        Transform? connected = joint.ConnectedBody is { IsDisposed: false } body ? body.Transform : null;
        return new JointHandleFrame(owner, connected, world.Anchor,
            world.HasConnectedAnchor ? world.ConnectedAnchor : connected?.Position ?? world.Anchor,
            world.Axis,
            world.ConnectedAxis.Equals(Float3.Zero) ? Float3.UnitY : world.ConnectedAxis,
            MathF.Max(0.25f, Float3.Length(owner.LossyScale) * 0.25f))
        {
            Slide = joint.GetSlide(world),
            Span = joint.GetSpan(world),
            Turn = joint.GetTurn(world),
            TiltAxis = joint.GetTiltAxis(world),
            ReachCenter = joint.GetReachCenter(world)
        };
    }
}

/// <summary>
/// Handles of the joints: squares on the anchors, a dot on the tip of each axis, dots on the ends of the limits.
/// Limits that are not set have small white dots where one could be; dragging it sets the limit.
/// </summary>
internal sealed class JointHandles(PhysicsConstraint target) : ComponentHandles(target)
{
    // Shares of the size of the joint's gizmo. The handles sit on its lines: keep them in step with
    // PhysicsConstraint.DrawGizmosSelected.
    private const float ConnectedAxisLength = 0.8f;
    private const float TurnRadius = 0.5f;
    private const float SecondTurnRadius = 0.35f;
    private const float TiltRadius = 0.75f;
    private const float StemLength = 0.25f;
    private const float ParkedDistance = 0.5f;

    /// <summary>A limit that is not set is shown this far from the end of the circle, so that both dots can be seen.</summary>
    private const float ParkedAngle = 170f;

    /// <summary>Dots of angles that are closer together than this are taken to be at the same place.</summary>
    private const float SameAngle = 1f;

    private readonly PhysicsConstraint _joint = target;

    public override string UndoName => "Edit Joint";

    // ---- Where the handles are -------------------------------------------------------------------

    public override void Collect(Float3 viewDirection, List<HandlePoint> points)
    {
        JointLayout geometry = JointLayout.Read(_joint);
        JointHandleFrame frame = JointHandleFrame.Of(_joint);

        if (geometry.Anchor is not null)
            points.Add(new(new Handle(HandleKind.Anchor), frame.Pivot, HandleLook.Square));
        if (geometry.ConnectedAnchor is not null)
            points.Add(new(new Handle(HandleKind.ConnectedAnchor), frame.ConnectedPivot, HandleLook.Square));
        if (geometry.Axis is not null && !IsEndOn(frame.Axis, viewDirection))
            points.Add(new(new Handle(HandleKind.Axis), frame.Pivot + frame.Axis * frame.Size));
        if (geometry.ConnectedAxis is not null && !IsEndOn(frame.ConnectedAxis, viewDirection))
            points.Add(new(new Handle(HandleKind.ConnectedAxis), frame.ConnectedPivot + frame.ConnectedAxis * (frame.Size * ConnectedAxisLength)));

        if (geometry.Target is { } target && !IsEndOn(frame.Span.Way, viewDirection))
        {
            (Float3 origin, Float3 along) = frame.Span;
            Float3 stem = SideOf(along, viewDirection) * (2 * StemLength * frame.Size);
            points.Add(OnStem(new Handle(HandleKind.Target), origin + along * target, stem, isSet: true));
        }
        CollectLimit(points, geometry, frame, viewDirection, second: false);
        CollectLimit(points, geometry, frame, viewDirection, second: true);
    }

    private static void CollectLimit(List<HandlePoint> points, in JointLayout geometry, in JointHandleFrame frame, Float3 viewDirection, bool second)
    {
        JointLimit limit = second ? geometry.SecondLimit : geometry.Limit;
        var min = new Handle(second ? HandleKind.SecondMin : HandleKind.Min);
        var max = new Handle(second ? HandleKind.SecondMax : HandleKind.Max);
        bool hasMin = limit.HasMin || limit.Single, hasMax = limit.HasMax || limit.Single;
        float low = ShownMin(geometry, limit, frame), high = ShownMax(geometry, limit, frame);

        switch (limit.Kind)
        {
            case LimitKind.Turn:
                points.Add(new(min, OnArc(frame, limit.Kind, min, low), Look(hasMin)));
                points.Add(new(max, OnArc(frame, limit.Kind, max, high), Look(hasMax)));
                break;

            case LimitKind.Tilt:
                for (int side = 0; side < 4; side++)
                {
                    AddTilt(points, frame, viewDirection, max with { Axis = side }, high, hasMax);
                    if (!limit.Single) AddTilt(points, frame, viewDirection, min with { Axis = side }, low, hasMin);
                }
                break;

            case LimitKind.Reach:
                for (int axis = 0; axis < 3; axis++)
                {
                    if (IsEndOn(DragMath.Unit(axis), viewDirection)) continue;
                    for (int sign = -1; sign <= 1; sign += 2)
                        points.Add(new(max with { Axis = axis, Sign = sign }, frame.ReachCenter + DragMath.Unit(axis) * (sign * high)));
                }
                break;

            case LimitKind.Slide or LimitKind.Span:
                (Float3 origin, Float3 along) = limit.Kind == LimitKind.Slide ? frame.Slide : frame.Span;
                if (IsEndOn(along, viewDirection)) break;
                // Beside the line: on it they would lie under the anchors, the tip of the axis and each other.
                Float3 stem = SideOf(along, viewDirection) * (StemLength * frame.Size);
                points.Add(OnStem(min, origin + along * low, -stem, hasMin));
                points.Add(OnStem(max, origin + along * high, stem, hasMax));
                break;
        }
    }

    private static void AddTilt(List<HandlePoint> points, in JointHandleFrame frame, Float3 viewDirection, Handle handle, float angle, bool isSet)
    {
        (Float3 zero, Float3 quarter) = ArcOf(frame, LimitKind.Tilt, handle);
        if (!IsEndOn(DragMath.AtAngle(angle + 90f, zero, quarter), viewDirection))
            points.Add(new(handle, OnArc(frame, LimitKind.Tilt, handle, angle), Look(isSet)));
    }

    private static HandleLook Look(bool isSet) => isSet ? HandleLook.Dot : HandleLook.Faint;

    private static HandlePoint OnStem(Handle handle, Float3 foot, Float3 stem, bool isSet)
        => new(handle, foot + stem, Look(isSet), foot);

    /// <summary>Across a line, in the plane of the view.</summary>
    private static Float3 SideOf(Float3 along, Float3 viewDirection) => Float3.Normalize(Float3.Cross(along, viewDirection));

    /// <summary>The lower end, or where its dot waits while there is none.</summary>
    private static float ShownMin(in JointLayout geometry, in JointLimit limit, in JointHandleFrame frame)
    {
        if (limit.HasMin || limit.Single) return limit.Min;
        return limit.Kind switch
        {
            LimitKind.Turn => -ParkedAngle,
            LimitKind.Slide => (limit.HasMax ? MathF.Min(limit.Max, 0f) : 0f) - ParkedDistance * frame.Size,
            LimitKind.Span => 0.5f * (limit.HasMax ? limit.Max : RestLength(geometry, frame)),
            _ => 0f
        };
    }

    /// <summary>The upper end, or where its dot waits while there is none.</summary>
    private static float ShownMax(in JointLayout geometry, in JointLimit limit, in JointHandleFrame frame)
    {
        if (limit.HasMax || limit.Single) return limit.Max;
        return limit.Kind switch
        {
            LimitKind.Turn or LimitKind.Tilt => ParkedAngle,
            LimitKind.Slide => (limit.HasMin ? MathF.Max(limit.Min, 0f) : 0f) + ParkedDistance * frame.Size,
            LimitKind.Span => MathF.Max(limit.HasMin ? limit.Min : 0f, RestLength(geometry, frame)) + ParkedDistance * frame.Size,
            _ => 0f
        };
    }

    private static float RestLength(in JointLayout geometry, in JointHandleFrame frame)
        => geometry.Target ?? Float3.Distance(frame.Pivot, frame.ConnectedPivot);

    /// <summary>The directions of angle 0 and 90 of a limit.</summary>
    private static (Float3 Zero, Float3 Quarter) ArcOf(in JointHandleFrame frame, LimitKind kind, Handle handle)
    {
        if (kind == LimitKind.Turn) return frame.Turn;
        Float3 zero = Across(frame), quarter = Float3.Cross(frame.TiltAxis, zero);
        Float3 side = (handle.Axis & 1) == 0 ? zero : quarter;
        return (frame.TiltAxis, handle.Axis < 2 ? side : -side);
    }

    private static Float3 OnArc(in JointHandleFrame frame, LimitKind kind, Handle handle, float angle)
    {
        (Float3 zero, Float3 quarter) = ArcOf(frame, kind, handle);
        bool second = handle.Kind is HandleKind.SecondMin or HandleKind.SecondMax;
        float radius = kind == LimitKind.Tilt ? TiltRadius : second ? SecondTurnRadius : TurnRadius;
        return frame.Pivot + DragMath.AtAngle(angle, zero, quarter) * (radius * frame.Size);
    }

    /// <summary>A direction across the middle of a cone that turns with the owner.</summary>
    private static Float3 Across(in JointHandleFrame frame)
    {
        Float3 axis = frame.Owner.InverseTransformDirection(frame.TiltAxis);
        Float3 other = MathF.Abs(axis.Y) < 0.9f ? Float3.UnitY : Float3.UnitZ;
        return frame.Owner.TransformDirection(Float3.Normalize(other - axis * Float3.Dot(other, axis)));
    }

    // ---- Dragging them ---------------------------------------------------------------------------

    public override HandleDrag? BeginDrag(in HandlePoint point, Ray ray, Float3 viewDirection)
    {
        Handle handle = point.Handle;
        JointLayout start = JointLayout.Read(_joint);
        JointHandleFrame frame = JointHandleFrame.Of(_joint);
        DragPlane plane;
        switch (handle.Kind)
        {
            case HandleKind.Anchor or HandleKind.ConnectedAnchor:
                return DragPlane.TryCreate(ray, point.World, viewDirection, out plane)
                    ? new AnchorDrag(_joint, handle.Kind, start, frame, plane) : null;

            case HandleKind.Axis or HandleKind.ConnectedAxis:
                return DragPlane.TryCreate(ray, point.World, viewDirection, out plane)
                    ? new AxisDrag(_joint, handle.Kind, start, frame, plane, viewDirection) : null;
        }

        bool second = handle.Kind is HandleKind.SecondMin or HandleKind.SecondMax;
        JointLimit limit = second ? start.SecondLimit : start.Limit;
        float value = handle.Kind switch
        {
            HandleKind.Target => start.Target!.Value,
            HandleKind.Min or HandleKind.SecondMin => ShownMin(start, limit, frame),
            _ => ShownMax(start, limit, frame)
        };

        if (limit.Kind is LimitKind.Turn or LimitKind.Tilt)
        {
            bool isMin = handle.Kind is HandleKind.Min or HandleKind.SecondMin, isTurn = limit.Kind == LimitKind.Turn;
            float lowest = isTurn && (isMin || !limit.Single) ? limit.Lowest : 0f, highest = isTurn && isMin && limit.Single ? 0f : limit.Highest;
            // Where dots lie on each other, only the way the mouse goes tells which one was meant.
            HandleKind below = handle.Kind, above = handle.Kind;
            bool hasBoth = isTurn || !limit.Single;
            if (hasBoth && MathF.Abs(ShownMax(start, limit, frame) - ShownMin(start, limit, frame)) < SameAngle)
            {
                (below, above) = second ? (HandleKind.SecondMin, HandleKind.SecondMax) : (HandleKind.Min, HandleKind.Max);
                if (isTurn) (lowest, highest) = (limit.Lowest, limit.Highest);
            }

            var arcs = new List<ArcDrag>();
            bool isPole = !isTurn && (value < SameAngle || value > 180f - SameAngle);
            // Of the four sides the one the mouse is on counts, so each needs the plain angle, up to half a turn either way.
            if (isPole) (lowest, highest) = (value - 180f + ArcDrag.Overshoot, value + 180f - ArcDrag.Overshoot);
            for (int side = 0; side < (isPole ? 4 : 1); side++)
            {
                (Float3 zero, Float3 quarter) = ArcOf(frame, limit.Kind, isPole ? handle with { Axis = side } : handle);
                if (ArcDrag.TryCreate(ray, frame.Pivot, point.World, zero, quarter, value, lowest, highest, out ArcDrag arc)) arcs.Add(arc);
            }
            return arcs.Count > 0 ? new AngleDrag(_joint, below, above, start, value, arcs) : null;
        }

        Float3 along = limit.Kind switch
        {
            LimitKind.Slide => frame.Slide.Way,
            LimitKind.Reach => DragMath.Unit(handle.Axis) * handle.Sign,
            _ => frame.Span.Way
        };
        return DragPlane.TryCreateAlong(ray, point.World, along, out plane)
            ? new DistanceDrag(_joint, handle.Kind, start, value, along, plane) : null;
    }

    /// <summary>Puts the value of a limit handle into a joint.</summary>
    private static JointLayout WithValue(in JointLayout start, HandleKind kind, float value) => kind switch
    {
        HandleKind.Min => start with { Limit = start.Limit.WithMin(value) },
        HandleKind.Max => start with { Limit = start.Limit.WithMax(value) },
        HandleKind.SecondMin => start with { SecondLimit = start.SecondLimit.WithMin(value) },
        HandleKind.SecondMax => start with { SecondLimit = start.SecondLimit.WithMax(value) },
        _ => start with { Target = MathF.Max(value, 0f) }
    };

    private sealed class AnchorDrag(PhysicsConstraint joint, HandleKind kind, JointLayout start, JointHandleFrame frame, DragPlane plane) : HandleDrag
    {
        public override void Move(Ray ray, in DragOptions options)
        {
            if (!plane.TryMove(ray, out Float3 moved)) return;
            bool first = kind == HandleKind.Anchor;
            Transform? space = first ? frame.Owner : frame.Connected;
            Float3 world = first ? frame.Pivot : frame.ConnectedPivot, delta = moved;
            if (space is not null) delta = space.InverseTransformPoint(world + moved) - space.InverseTransformPoint(world);
            if (!DragMath.IsFinite(delta)) return;
            delta = DragMath.Snap(delta, options.Snap);
            JointLayout joined = first ? start with { Anchor = DragMath.Tidy(start.Anchor!.Value + delta) }
                : start with { ConnectedAnchor = DragMath.Tidy(start.ConnectedAnchor!.Value + delta) };
            joined.Apply(joint);
        }
    }

    private sealed class AxisDrag(PhysicsConstraint joint, HandleKind kind, JointLayout start, JointHandleFrame frame, DragPlane plane,
        Float3 viewDirection) : HandleDrag
    {
        public override void Move(Ray ray, in DragOptions options)
        {
            if (!plane.TryMove(ray, out Float3 moved)) return;
            bool first = kind == HandleKind.Axis;
            Transform? space = first ? frame.Owner : frame.Connected;
            Float3 arrow = first ? frame.Axis * frame.Size : frame.ConnectedAxis * (frame.Size * ConnectedAxisLength);
            Float3 direction = DragMath.TurnArrow(arrow, moved, viewDirection);
            direction = DragMath.Tidy(DragMath.SnapDirection(space?.InverseTransformDirection(direction) ?? direction, options.AngleSnap));
            (first ? start with { Axis = direction } : start with { ConnectedAxis = direction }).Apply(joint);
        }
    }

    /// <param name="joint">The joint to change.</param>
    /// <param name="below">The end that moves when the angle gets smaller.</param>
    /// <param name="above">The end that moves when it gets larger. The same one unless both are at the same place.</param>
    /// <param name="start">The joint at the press.</param>
    /// <param name="value">The angle of the handle at the press.</param>
    /// <param name="arcs">The circles the handle is on: one, or all four sides of a cone at its tip.</param>
    private sealed class AngleDrag(PhysicsConstraint joint, HandleKind below, HandleKind above, JointLayout start, float value, List<ArcDrag> arcs) : HandleDrag
    {
        public override void Move(Ray ray, in DragOptions options)
        {
            // From the tip of a cone every way leads outwards.
            float sign = value > 90f ? -1f : 1f, best = float.NaN;
            foreach (ArcDrag arc in arcs)
                if (arc.TryMove(ray, out float turned) && !(turned * sign <= best * sign)) best = turned;
            if (float.IsNaN(best)) return;
            float delta = DragMath.Snap(best, options.AngleSnap);
            // A click sets nothing, also where the dot only shows the place of a limit that there is not. The angle is a
            // sum, so back at the start a little is left of it.
            (MathF.Abs(delta) < 1e-3f ? start : WithValue(start, delta < 0f ? below : above, DragMath.Tidy(value + delta))).Apply(joint);
        }
    }

    private sealed class DistanceDrag(PhysicsConstraint joint, HandleKind kind, JointLayout start, float value, Float3 along, DragPlane plane) : HandleDrag
    {
        public override void Move(Ray ray, in DragOptions options)
        {
            if (!plane.TryMove(ray, out Float3 moved)) return;
            float delta = DragMath.Snap(Float3.Dot(moved, along), DragMath.SnapAlong(along, options.Snap));
            (delta == 0f ? start : WithValue(start, kind, DragMath.Tidy(value + delta))).Apply(joint);
        }
    }
}

/// <summary>Turns the movement of a mouse into an angle on a circle.</summary>
internal sealed class ArcDrag
{
    /// <summary>How far past the end of the range a mouse is still followed.</summary>
    public const float Overshoot = 45f;

    private Float3 _center, _zero, _quarter, _tangent;
    private DragPlane _plane;
    private float _radius, _last, _turned, _lowest, _highest;
    private bool _isEdgeOn;

    /// <summary>Starts a drag at a point of the circle.</summary>
    /// <param name="ray">The mouse ray at the press.</param>
    /// <param name="center">Middle of the circle.</param>
    /// <param name="point">The handle on it.</param>
    /// <param name="zero">Direction of angle 0.</param>
    /// <param name="quarter">Direction of angle 90.</param>
    /// <param name="degrees">Angle of the handle.</param>
    /// <param name="lowest">Smallest angle the handle can have.</param>
    /// <param name="highest">Largest angle the handle can have.</param>
    /// <param name="drag">The drag.</param>
    public static bool TryCreate(Ray ray, Float3 center, Float3 point, Float3 zero, Float3 quarter, float degrees,
        float lowest, float highest, out ArcDrag drag)
    {
        Float3 normal = Float3.Cross(zero, quarter);
        drag = new ArcDrag
        {
            _center = center, _zero = zero, _quarter = quarter, _tangent = DragMath.AtAngle(degrees + 90f, zero, quarter),
            _lowest = lowest - degrees - Overshoot, _highest = highest - degrees + Overshoot
        };
        // Seen from the side the circle is a line. A pixel would then be many degrees, so follow that line instead.
        drag._isEdgeOn = MathF.Abs(Float3.Dot(ray.Direction, normal)) < 0.2f;
        if (drag._isEdgeOn)
        {
            drag._radius = Float3.Distance(center, point);
            return DragPlane.TryCreateAlong(ray, point, drag._tangent, out drag._plane);
        }
        if (!DragPlane.TryCreate(ray, center, normal, out drag._plane)) return false;
        drag._last = DragMath.AngleOf(drag._plane.Start - center, zero, quarter);
        return true;
    }

    /// <summary>
    /// How far the mouse went around since the press, in degrees. Counts on past half a turn, but a mouse that went well
    /// past the end of the range is taken to come from the other end: crossing the middle of the circle must not leave a
    /// whole turn behind.
    /// </summary>
    public bool TryMove(Ray ray, out float degrees)
    {
        degrees = 0f;
        if (!_plane.TryHit(ray, out Float3 hit)) return false;
        if (_isEdgeOn)
        {
            degrees = Float3.Dot(hit - _plane.Start, _tangent) / _radius * (180f / MathF.PI);
            return true;
        }
        float angle = DragMath.AngleOf(hit - _center, _zero, _quarter);
        _turned += DragMath.Wrap(angle - _last);
        if (_turned > _highest) _turned -= 360f;
        else if (_turned < _lowest) _turned += 360f;
        _last = angle;
        degrees = _turned;
        return true;
    }
}
