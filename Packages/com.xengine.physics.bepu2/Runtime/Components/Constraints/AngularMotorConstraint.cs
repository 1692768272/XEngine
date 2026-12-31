// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// A motor constraint that drives relative angular movement between two axes fixed in the reference frames of the bodies.
/// Useful for creating powered hinges, rotating platforms, and wheels.
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Constraints/Angular Motor")]
[LabelText("Angular Motor Constraint (Bepu2)")]
public class AngularMotorConstraint : PhysicsConstraint
{
    [SerializeField] private Float3 axis1 = Float3.UnitY;
    [SerializeField] private Float3 axis2 = Float3.UnitY;
    [SerializeField] private float targetVelocity = 0.0f;
    [SerializeField] private float maximumForce = 0.0f;

    /// <summary>
    /// The motor axis in local space of the first rigidbody.
    /// </summary>
    public Float3 Axis1
    {
        get => axis1;
        set => Change(ref axis1, value);
    }

    /// <summary>
    /// The motor axis in local space of the second rigidbody.
    /// If no connected body is specified, this is in world space.
    /// </summary>
    public Float3 Axis2
    {
        get => axis2;
        set => Change(ref axis2, value);
    }

    /// <summary>
    /// Target angular velocity for the motor in radians per second: speed of the connected body around
    /// <see cref="Axis2"/> minus speed of this body around <see cref="Axis1"/>.
    /// </summary>
    public float TargetVelocity
    {
        get => targetVelocity;
        set => Change(ref targetVelocity, value);
    }

    /// <summary>
    /// Maximum torque the motor can apply, in N·m. Set to 0 to disable the motor.
    /// </summary>
    public float MaximumForce
    {
        get => maximumForce;
        set => Change(ref maximumForce, value);
    }

    /// <summary>
    /// Gets the local axis on the first body.
    /// </summary>
    public Float3 LocalAxis1 => Float3.LengthSquared(axis1) > 0f ? Float3.Normalize(axis1) : axis1;

    /// <summary>
    /// Gets the local axis on the second body.
    /// </summary>
    public Float3 LocalAxis2 => Float3.LengthSquared(axis2) > 0f ? Float3.Normalize(axis2) : axis2;

    internal override JointGeometry Geometry => new() { Axis = axis1, ConnectedAxis = axis2 };

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        if (maximumForce > 0f) DrawSpin(frame, targetVelocity, TurnRadius * scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(targetVelocity, nameof(TargetVelocity)) || !Check(maximumForce, nameof(MaximumForce))) return false;
        joint.AngularMotor(0, targetVelocity, maximumForce);
        return true;
    }
}
