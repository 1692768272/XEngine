// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// A hinge joint that constrains two bodies to rotate around a shared axis.
/// Similar to a door hinge.
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Joints/Hinge Joint")]
[LabelText("Hinge Joint (Bepu2)")]
public class HingeJoint : PhysicsJoint
{
    [SerializeField] private Float3 anchor = Float3.Zero;
    [SerializeField] private Float3 axis = Float3.UnitY;
    [SerializeField] private float minAngleDegrees = -180.0f;
    [SerializeField] private float maxAngleDegrees = 180.0f;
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
    /// The axis of rotation in local space.
    /// </summary>
    public Float3 Axis
    {
        get => axis;
        set => Change(ref axis, value);
    }

    /// <summary>
    /// Minimum angle limit in degrees. -180 together with a maximum of 180 means no limit.
    /// </summary>
    public float MinAngleDegrees
    {
        get => minAngleDegrees;
        set => Change(ref minAngleDegrees, value);
    }

    /// <summary>
    /// Maximum angle limit in degrees. 180 together with a minimum of -180 means no limit.
    /// </summary>
    public float MaxAngleDegrees
    {
        get => maxAngleDegrees;
        set => Change(ref maxAngleDegrees, value);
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
    /// Target velocity for the motor (if enabled), in radians per second: how fast the connected body turns around the
    /// axis relative to this one.
    /// </summary>
    public float MotorTargetVelocity
    {
        get => motorTargetVelocity;
        set => Change(ref motorTargetVelocity, value);
    }

    /// <summary>
    /// Maximum force the motor can apply (if enabled). It is a torque, in N·m.
    /// </summary>
    public float MotorMaxForce
    {
        get => motorMaxForce;
        set => Change(ref motorMaxForce, value);
    }

    /// <summary>
    /// Gets the current angle of the hinge in degrees, from -180 to 180.
    /// </summary>
    public float CurrentAngleDegrees => TwistDegrees;

    internal override JointGeometry Geometry => new() { Anchor = anchor, Axis = axis };

    private protected override float PresentAngle => CurrentAngleDegrees;

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        DrawTurnRange(frame, minAngleDegrees, maxAngleDegrees, TurnRadius * scale);
        if (hasMotor && motorMaxForce > 0f) DrawSpin(frame, motorTargetVelocity, TurnRadius * scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(minAngleDegrees, nameof(MinAngleDegrees)) || !Check(maxAngleDegrees, nameof(MaxAngleDegrees))
            || !Check(motorTargetVelocity, nameof(MotorTargetVelocity)) || !Check(motorMaxForce, nameof(MotorMaxForce))) return false;
        joint.Hinge(0, minAngleDegrees, maxAngleDegrees, motorTargetVelocity, hasMotor ? motorMaxForce : 0f, joint.Rigid);
        return true;
    }
}
