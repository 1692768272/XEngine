// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Constrains the relative twist of two bodies around specified axes.
/// This constraint removes one angular degree of freedom when the limit is enforced.
/// </summary>
/// <remarks>
/// The bodies may also tilt against each other. The more they do, the less of a twist counts: at a right angle a twist of
/// 30 degrees reads as 21.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Constraints/Twist Angle")]
[LabelText("Twist Angle Constraint (Bepu2)")]
public class TwistAngleConstraint : PhysicsConstraint
{
    [SerializeField] private Float3 axis1 = Float3.UnitX;
    [SerializeField] private Float3 axis2 = Float3.UnitX;
    [SerializeField] private float minAngle = -45.0f;
    [SerializeField] private float maxAngle = 45.0f;
    [SerializeField] private float softness = 0.0001f;
    [SerializeField] private float biasFactor = 0.2f;

    /// <summary>
    /// The first twist axis in local space of this rigidbody.
    /// </summary>
    public Float3 Axis1
    {
        get => axis1;
        set => Change(ref axis1, value);
    }

    /// <summary>
    /// The second twist axis in local space of the connected rigidbody.
    /// If no connected body is specified, this is in world space.
    /// </summary>
    public Float3 Axis2
    {
        get => axis2;
        set => Change(ref axis2, value);
    }

    /// <summary>
    /// Minimum twist angle in degrees. Default is -45.
    /// </summary>
    public float MinAngle
    {
        get => minAngle;
        set => Change(ref minAngle, value);
    }

    /// <summary>
    /// Maximum twist angle in degrees. Default is 45.
    /// </summary>
    public float MaxAngle
    {
        get => maxAngle;
        set => Change(ref maxAngle, value);
    }

    /// <summary>
    /// Softness of the constraint. Higher values make the constraint softer.
    /// </summary>
    public float Softness
    {
        get => softness;
        set => Change(ref softness, value);
    }

    /// <summary>
    /// Bias factor for error correction. Higher values correct errors faster.
    /// </summary>
    public float BiasFactor
    {
        get => biasFactor;
        set => Change(ref biasFactor, value);
    }

    /// <summary>
    /// Gets the current twist angle in degrees, from -180 to 180.
    /// </summary>
    public float Angle => TiltedTwistDegrees;

    /// <summary>
    /// Gets the angular impulse this constraint applied to the connected body around the axis in the last substep, in
    /// N·m·s. Divide by the duration of a substep to get the torque.
    /// </summary>
    public float Impulse => RangeImpulseOf(0, Angle, minAngle, maxAngle);

    internal override JointGeometry Geometry => new() { Axis = axis1, ConnectedAxis = axis2 };

    private protected override float PresentAngle => Angle;

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        DrawTurnRange(frame, minAngle, maxAngle, TurnRadius * scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(minAngle, nameof(MinAngle)) || !Check(maxAngle, nameof(MaxAngle))
            || !Check(softness, nameof(Softness)) || !Check(biasFactor, nameof(BiasFactor))) return false;
        joint.TwistRange(0, minAngle, maxAngle, joint.TwistSoftness(softness, biasFactor));
        return true;
    }
}
