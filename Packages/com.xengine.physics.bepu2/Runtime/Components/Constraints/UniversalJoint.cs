// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// A universal joint (U-joint or Cardan joint) that allows rotation around two perpendicular axes.
/// Like the joint in a drive shaft.
/// </summary>
/// <remarks>
/// It carries the rotation around <see cref="Axis1"/> of this body over to <see cref="Axis2"/> of the connected one,
/// at the same speed, and lets the angle between the two axes change freely. For a drive shaft both are the shaft
/// direction of their own body.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Joints/Universal Joint")]
[LabelText("Universal Joint (Bepu2)")]
public class UniversalJoint : PhysicsJoint
{
    [SerializeField] private Float3 anchor = Float3.Zero;
    [SerializeField] private Float3 axis1 = Float3.UnitX;
    [SerializeField] private Float3 axis2 = Float3.UnitZ;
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
    /// The first rotation axis in local space.
    /// </summary>
    public Float3 Axis1
    {
        get => axis1;
        set => Change(ref axis1, value);
    }

    /// <summary>
    /// The second rotation axis, in local space of the connected rigidbody.
    /// If no connected body is specified, this is in world space.
    /// </summary>
    public Float3 Axis2
    {
        get => axis2;
        set => Change(ref axis2, value);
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
    /// Target velocity for the motor (if enabled), in radians per second: speed of the connected body around
    /// <see cref="Axis2"/> minus speed of this body around <see cref="Axis1"/>.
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
    /// Gets the current twist angle in degrees. The joint holds it at 0.
    /// </summary>
    public float CurrentAngleDegrees => TiltedTwistDegrees;

    internal override JointGeometry Geometry => new() { Anchor = anchor, Axis = axis1, ConnectedAxis = axis2 };

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        if (hasMotor && motorMaxForce > 0f) DrawSpin(frame, motorTargetVelocity, TurnRadius * scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(motorTargetVelocity, nameof(MotorTargetVelocity)) || !Check(motorMaxForce, nameof(MotorMaxForce))) return false;
        joint.Point(0, joint.Rigid);
        joint.TwistRange(1, 0f, 0f, joint.Rigid);
        if (hasMotor) joint.AngularMotor(2, motorTargetVelocity, motorMaxForce);
        return true;
    }
}
