// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>What the limits of a joint measure.</summary>
internal enum LimitKind
{
    None,

    /// <summary>Rotation around the axis, in degrees from -180 to 180. The ends mean no limit.</summary>
    Turn,

    /// <summary>Tilt away from the axis, in degrees from 0 to 180.</summary>
    Tilt,

    /// <summary>Distance along the axis from the anchor.</summary>
    Slide,

    /// <summary>Distance between the two anchors.</summary>
    Span,

    /// <summary>Distance from the anchor in any direction.</summary>
    Reach,
}

/// <summary>The range of a joint.</summary>
/// <param name="Kind">What is measured.</param>
/// <param name="Min">Lower end. Infinite for none.</param>
/// <param name="Max">Upper end. Infinite for none.</param>
/// <param name="Single">The component only stores the upper end; the lower one is its mirror image or 0.</param>
internal readonly record struct JointLimit(LimitKind Kind, float Min, float Max, bool Single = false)
{
    /// <summary>Whether there is a lower end that does something.</summary>
    public bool HasMin => Kind switch
    {
        LimitKind.Turn => Min > -180f || IsWideTurn,
        LimitKind.Slide => float.IsFinite(Min),
        _ => float.IsFinite(Min) && Min > 0f
    };

    /// <summary>Whether there is an upper end that does something.</summary>
    public bool HasMax => Kind switch
    {
        LimitKind.Turn => Max < 180f || IsWideTurn,
        LimitKind.Tilt => Max < 180f,
        LimitKind.Span => float.IsFinite(Max) && Max > 0f && Max >= Min,
        _ => float.IsFinite(Max)
    };

    /// <summary>Whether a range of less than a full turn goes past half a turn, as 0 to 270 does.</summary>
    private bool IsWideTurn => (MathF.Min(Min, Max) < -180f || MathF.Max(Min, Max) > 180f) && MathF.Abs(Max - Min) < 360f;

    // The simulation puts ends in the wrong order right. They keep their own fields, so neither stops the other.
    private bool IsReversed => Min > Max;

    /// <summary>Moves the lower end, never past the upper one.</summary>
    public JointLimit WithMin(float value) => Single
        ? WithMax(-value)
        : this with { Min = MathF.Max(Lowest, HasMax && !IsReversed ? MathF.Min(value, Max) : MathF.Min(value, Highest)) };

    /// <summary>Moves the upper end, never past the lower one.</summary>
    public JointLimit WithMax(float value) => Single
        ? new JointLimit(Kind, Kind == LimitKind.Turn ? -Clamp(value) : 0f, Clamp(value), true)
        : this with { Max = MathF.Min(Highest, MathF.Max(value, HasMin && !IsReversed ? Min : Lowest)) };

    /// <summary>The smallest value an end can be moved to.</summary>
    public float Lowest => Kind switch
    {
        LimitKind.Turn => IsWideTurn ? MathF.Min(-180f, MathF.Min(Min, Max)) : -180f,
        LimitKind.Slide => float.NegativeInfinity,
        _ => 0f
    };

    /// <summary>The largest value an end can be moved to.</summary>
    public float Highest => Kind switch
    {
        LimitKind.Turn => IsWideTurn ? MathF.Max(180f, MathF.Max(Min, Max)) : 180f,
        LimitKind.Tilt => 180f,
        _ => float.PositiveInfinity
    };

    private float Clamp(float value) => MathF.Min(Highest, MathF.Max(value, 0f));
}

/// <summary>
/// The parts of a joint that have handles, in the coordinates the component stores them in. Null for what it does not
/// have.
/// </summary>
internal readonly record struct JointLayout
{
    /// <summary>Anchor in the space of the rigidbody the joint belongs to.</summary>
    public Float3? Anchor { get; init; }

    /// <summary>Anchor in the space of the connected body, or in the world without one.</summary>
    public Float3? ConnectedAnchor { get; init; }

    /// <summary>Axis in the space of the rigidbody the joint belongs to.</summary>
    public Float3? Axis { get; init; }

    /// <summary>Axis in the space of the connected body, or in the world without one.</summary>
    public Float3? ConnectedAxis { get; init; }

    /// <summary>The limits. For <see cref="LimitKind.Span"/> they are real distances, also where the component stores
    /// them relative to <see cref="Target"/>.</summary>
    public JointLimit Limit { get; init; }

    /// <summary>A second pair of limits.</summary>
    public JointLimit SecondLimit { get; init; }

    /// <summary>The distance a joint returns to.</summary>
    public float? Target { get; init; }

    /// <summary>Whether a joint has anything to drag. Only <see cref="FixedAngleConstraint"/> does not.</summary>
    public static bool HasHandles(PhysicsConstraint joint) => Read(joint) != default;

    /// <summary>Reads a joint. Types that are not part of the package have no handles.</summary>
    public static JointLayout Read(PhysicsConstraint joint) => joint switch
    {
        BallSocketConstraint ball => new() { Anchor = ball.Anchor },
        FixedJoint weld => new() { Anchor = weld.Anchor },
        HingeJoint hinge => new()
        {
            Anchor = hinge.Anchor, Axis = hinge.Axis,
            Limit = new(LimitKind.Turn, hinge.MinAngleDegrees, hinge.MaxAngleDegrees)
        },
        PrismaticJoint slider => new()
        {
            Anchor = slider.Anchor, Axis = slider.Axis,
            Limit = new(LimitKind.Slide, slider.MinDistance, slider.MaxDistance)
        },
        UniversalJoint universal => new()
        {
            Anchor = universal.Anchor, Axis = universal.Axis1, ConnectedAxis = universal.Axis2
        },
        CharacterJoint limb => new()
        {
            Anchor = limb.Anchor, Axis = limb.Axis,
            Limit = limb.EnableSwingLimit ? new(LimitKind.Tilt, 0f, MathF.Abs(limb.SwingLimit), Single: true) : default,
            SecondLimit = limb.EnableTwistLimit ? new(LimitKind.Turn, -MathF.Abs(limb.TwistLimit), MathF.Abs(limb.TwistLimit), Single: true) : default
        },
        ConfigurableJoint configurable => new()
        {
            Anchor = configurable.Anchor,
            Limit = Strictest(configurable.AngularXMotion, configurable.AngularYMotion, configurable.AngularZMotion) == ConfigurableJointMotion.Limited
                ? new(LimitKind.Tilt, 0f, MathF.Abs(configurable.AngularLimit), Single: true) : default,
            SecondLimit = Strictest(configurable.XMotion, configurable.YMotion, configurable.ZMotion) == ConfigurableJointMotion.Limited
                ? new(LimitKind.Reach, 0f, configurable.LinearLimit, Single: true) : default
        },
        SpringJoint spring => new()
        {
            Anchor = spring.Anchor, ConnectedAnchor = spring.ConnectedAnchor,
            Limit = new(LimitKind.Span, spring.MinDistance, spring.MaxDistance)
        },
        DistanceLimitConstraint distance => new()
        {
            Anchor = distance.Anchor, ConnectedAnchor = distance.ConnectedAnchor, Target = distance.TargetDistance,
            Limit = new(LimitKind.Span, distance.TargetDistance + distance.MinDistance, distance.TargetDistance + distance.MaxDistance)
        },
        ConeLimitConstraint cone => new() { Axis = cone.Axis, Limit = new(LimitKind.Tilt, cone.MinAngle, cone.MaxAngle) },
        TwistAngleConstraint twist => new()
        {
            Axis = twist.Axis1, ConnectedAxis = twist.Axis2, Limit = new(LimitKind.Turn, twist.MinAngle, twist.MaxAngle)
        },
        HingeAngleConstraint hinge => new() { Axis = hinge.HingeAxis, Limit = new(LimitKind.Turn, hinge.MinAngle, hinge.MaxAngle) },
        PointOnLineConstraint line => new()
        {
            Anchor = line.Anchor1, ConnectedAnchor = line.Anchor2, Axis = line.LineAxis,
            Limit = new(LimitKind.Slide, line.MinDistance, line.MaxDistance)
        },
        PointOnPlaneConstraint plane => new()
        {
            Anchor = plane.Anchor1, ConnectedAnchor = plane.Anchor2, Axis = plane.PlaneNormal,
            Limit = new(LimitKind.Slide, plane.MinDistance, plane.MaxDistance)
        },
        AngularMotorConstraint motor => new() { Axis = motor.Axis1, ConnectedAxis = motor.Axis2 },
        LinearMotorConstraint motor => new() { Axis = motor.Axis1, ConnectedAxis = motor.Axis2 },
        _ => default
    };

    /// <summary>Writes what differs from the joint's present state to it. The other fields keep their exact values.</summary>
    public void Apply(PhysicsConstraint joint)
    {
        JointLayout current = Read(joint);
        bool min = Limit.Min != current.Limit.Min, max = Limit.Max != current.Limit.Max;
        switch (joint)
        {
            case BallSocketConstraint ball: ball.Anchor = Anchor!.Value; break;
            case FixedJoint weld: weld.Anchor = Anchor!.Value; break;
            case HingeJoint hinge:
                hinge.Anchor = Anchor!.Value;
                hinge.Axis = Axis!.Value;
                if (min) hinge.MinAngleDegrees = Limit.Min;
                if (max) hinge.MaxAngleDegrees = Limit.Max;
                break;
            case PrismaticJoint slider:
                slider.Anchor = Anchor!.Value;
                slider.Axis = Axis!.Value;
                if (min) slider.MinDistance = Limit.Min;
                if (max) slider.MaxDistance = Limit.Max;
                break;
            case UniversalJoint universal:
                universal.Anchor = Anchor!.Value;
                universal.Axis1 = Axis!.Value;
                universal.Axis2 = ConnectedAxis!.Value;
                break;
            case CharacterJoint limb:
                limb.Anchor = Anchor!.Value;
                limb.Axis = Axis!.Value;
                if (max) limb.SwingLimit = Limit.Max;
                if (SecondLimit.Max != current.SecondLimit.Max) limb.TwistLimit = SecondLimit.Max;
                break;
            case ConfigurableJoint configurable:
                configurable.Anchor = Anchor!.Value;
                if (max) configurable.AngularLimit = Limit.Max;
                if (SecondLimit.Max != current.SecondLimit.Max) configurable.LinearLimit = SecondLimit.Max;
                break;
            case SpringJoint spring:
                spring.Anchor = Anchor!.Value;
                spring.ConnectedAnchor = ConnectedAnchor!.Value;
                if (min) spring.MinDistance = Limit.Min;
                if (max) spring.MaxDistance = Limit.Max;
                break;
            case DistanceLimitConstraint distance:
                distance.Anchor = Anchor!.Value;
                distance.ConnectedAnchor = ConnectedAnchor!.Value;
                // The limits are stored relative to the target and move with it.
                if (Target != current.Target) distance.TargetDistance = Target!.Value;
                else if (min) distance.MinDistance = DragMath.Tidy(Limit.Min - distance.TargetDistance);
                else if (max) distance.MaxDistance = DragMath.Tidy(Limit.Max - distance.TargetDistance);
                break;
            case ConeLimitConstraint cone:
                cone.Axis = Axis!.Value;
                if (min) cone.MinAngle = Limit.Min;
                if (max) cone.MaxAngle = Limit.Max;
                break;
            case TwistAngleConstraint twist:
                twist.Axis1 = Axis!.Value;
                twist.Axis2 = ConnectedAxis!.Value;
                if (min) twist.MinAngle = Limit.Min;
                if (max) twist.MaxAngle = Limit.Max;
                break;
            case HingeAngleConstraint hinge:
                hinge.HingeAxis = Axis!.Value;
                if (min) hinge.MinAngle = Limit.Min;
                if (max) hinge.MaxAngle = Limit.Max;
                break;
            case PointOnLineConstraint line:
                line.LineAxis = Axis!.Value;
                line.Anchor1 = Anchor!.Value;
                line.Anchor2 = ConnectedAnchor!.Value;
                if (min) line.MinDistance = Limit.Min;
                if (max) line.MaxDistance = Limit.Max;
                break;
            case PointOnPlaneConstraint plane:
                plane.PlaneNormal = Axis!.Value;
                plane.Anchor1 = Anchor!.Value;
                plane.Anchor2 = ConnectedAnchor!.Value;
                if (min) plane.MinDistance = Limit.Min;
                if (max) plane.MaxDistance = Limit.Max;
                break;
            case AngularMotorConstraint motor:
                motor.Axis1 = Axis!.Value;
                motor.Axis2 = ConnectedAxis!.Value;
                break;
            case LinearMotorConstraint motor:
                motor.Axis1 = Axis!.Value;
                motor.Axis2 = ConnectedAxis!.Value;
                break;
        }
    }

    private static ConfigurableJointMotion Strictest(ConfigurableJointMotion a, ConfigurableJointMotion b, ConfigurableJointMotion c)
        => (ConfigurableJointMotion)Math.Min((int)a, Math.Min((int)b, (int)c));
}
