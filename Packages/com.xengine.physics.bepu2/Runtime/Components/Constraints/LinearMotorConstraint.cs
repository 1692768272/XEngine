// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// A motor constraint that drives relative translational movement along two axes fixed in the reference frames of the bodies.
/// Useful for creating powered sliders and linear actuators.
/// </summary>
/// <remarks>It pushes at the centres of the bodies and does not turn them.</remarks>
[AddComponentMenu("Physics (Bepu2)/Constraints/Linear Motor")]
[LabelText("Linear Motor Constraint (Bepu2)")]
public class LinearMotorConstraint : PhysicsConstraint
{
    [SerializeField] private Float3 axis1 = Float3.UnitX;
    [SerializeField] private Float3 axis2 = Float3.UnitX;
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
    /// Target velocity for the motor in units per second: speed of the connected body along <see cref="Axis2"/> minus
    /// speed of this body along <see cref="Axis1"/>.
    /// </summary>
    public float TargetVelocity
    {
        get => targetVelocity;
        set => Change(ref targetVelocity, value);
    }

    /// <summary>
    /// Maximum force the motor can apply, in N. Set to 0 to disable the motor.
    /// </summary>
    public float MaximumForce
    {
        get => maximumForce;
        set => Change(ref maximumForce, value);
    }

    /// <summary>
    /// Gets the impulse this constraint applied to the connected body along its axis in the last substep, in N·s.
    /// Divide by the duration of a substep to get the force.
    /// </summary>
    public float Impulse => ImpulseOf(0, out _).X;

    internal override JointGeometry Geometry => new() { Axis = axis1, ConnectedAxis = axis2 };

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        if (maximumForce > 0f) DrawPush(frame, targetVelocity, scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(targetVelocity, nameof(TargetVelocity)) || !Check(maximumForce, nameof(MaximumForce))) return false;
        joint.LinearMotor(0, targetVelocity, maximumForce);
        return true;
    }
}
