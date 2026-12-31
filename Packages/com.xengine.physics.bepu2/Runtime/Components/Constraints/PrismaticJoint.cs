// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// A prismatic (slider) joint that constrains two bodies to move along a single axis.
/// Like a piston or drawer slide.
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Joints/Prismatic Joint")]
[LabelText("Prismatic Joint (Bepu2)")]
public class PrismaticJoint : PhysicsJoint
{
    [SerializeField] private Float3 anchor = Float3.Zero;
    [SerializeField] private Float3 axis = Float3.UnitX;
    [SerializeField] private float minDistance = float.NegativeInfinity;
    [SerializeField] private float maxDistance = float.PositiveInfinity;
    [SerializeField] private bool pinned = true;
    [SerializeField] private bool hasMotor = false;
    [SerializeField] private float motorTargetVelocity = 0.0f;
    [SerializeField] private float motorMaxForce = 100.0f;

    /// <summary>
    /// The anchor point in local space where the joint connects.
    /// </summary>
    public Float3 Anchor
    {
        get => anchor;
        set => Change(ref anchor, value);
    }

    /// <summary>
    /// The axis of movement in local space.
    /// </summary>
    public Float3 Axis
    {
        get => axis;
        set => Change(ref axis, value);
    }

    /// <summary>
    /// Minimum distance along the axis. Use float.NegativeInfinity for no limit.
    /// </summary>
    public float MinDistance
    {
        get => minDistance;
        set => Change(ref minDistance, value);
    }

    /// <summary>
    /// Maximum distance along the axis. Use float.PositiveInfinity for no limit.
    /// </summary>
    public float MaxDistance
    {
        get => maxDistance;
        set => Change(ref maxDistance, value);
    }

    /// <summary>
    /// If true, prevents all rotation. If false, allows rotation around the slider axis.
    /// </summary>
    public bool Pinned
    {
        get => pinned;
        set => Change(ref pinned, value);
    }

    /// <summary>
    /// Whether this joint has a motor attached.
    /// </summary>
    public bool HasMotor
    {
        get => hasMotor;
        set => Change(ref hasMotor, value);
    }

    /// <summary>
    /// Target velocity for the motor (if enabled), in units per second: how fast the connected body moves along the axis
    /// relative to this one.
    /// </summary>
    public float MotorTargetVelocity
    {
        get => motorTargetVelocity;
        set => Change(ref motorTargetVelocity, value);
    }

    /// <summary>
    /// Maximum force the motor can apply (if enabled), in N.
    /// </summary>
    public float MotorMaxForce
    {
        get => motorMaxForce;
        set => Change(ref motorMaxForce, value);
    }

    /// <summary>
    /// Gets the current distance along the slider axis: how far the connected body has moved relative to this one.
    /// </summary>
    public float CurrentDistance => AxialOffset;

    internal override JointGeometry Geometry => new() { Anchor = anchor, Axis = axis };

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        DrawSlideRange(frame, minDistance, maxDistance, scale);
        if (hasMotor && motorMaxForce > 0f) DrawPush(frame, motorTargetVelocity, scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(minDistance, nameof(MinDistance)) || !Check(maxDistance, nameof(MaxDistance))
            || !Check(motorTargetVelocity, nameof(MotorTargetVelocity)) || !Check(motorMaxForce, nameof(MotorMaxForce))) return false;
        joint.Line(0, joint.Rigid);
        if (pinned) joint.Orientation(1, joint.Rigid);
        else joint.Parallel(1, joint.Rigid);
        joint.Slider(2, minDistance, maxDistance, motorTargetVelocity, hasMotor ? motorMaxForce : 0f);
        return true;
    }
}
