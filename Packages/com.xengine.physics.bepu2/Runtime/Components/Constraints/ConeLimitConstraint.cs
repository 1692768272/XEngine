// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Restricts the tilt of one body relative to another body within a cone shape.
/// Useful for creating ball-and-socket joints with angular limits (ragdoll joints).
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Constraints/Cone Limit")]
[LabelText("Cone Limit Constraint (Bepu2)")]
public class ConeLimitConstraint : PhysicsConstraint
{
    [SerializeField] private Float3 axis = Float3.UnitY;
    [SerializeField] private float minAngle = 0.0f;
    [SerializeField] private float maxAngle = 45.0f;
    [SerializeField] private float softness = 0.001f;
    [SerializeField] private float biasFactor = 0.2f;

    /// <summary>
    /// The cone axis in local space of this rigidbody.
    /// </summary>
    public Float3 Axis
    {
        get => axis;
        set => Change(ref axis, value);
    }

    /// <summary>
    /// Minimum cone angle in degrees. Default is 0.
    /// </summary>
    public float MinAngle
    {
        get => minAngle;
        set => Change(ref minAngle, value);
    }

    /// <summary>
    /// Maximum cone angle in degrees. Default is 45.
    /// This defines the cone's opening angle from the axis.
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
    /// Gets the current angle between the axes in degrees.
    /// </summary>
    public float Angle => TiltDegrees;

    /// <summary>
    /// Gets the angular impulse this constraint applied in the last substep, in N·m·s: positive when it made the
    /// angle larger, negative when it made it smaller. Divide by the duration of a substep to get the torque.
    /// </summary>
    public float Impulse
    {
        get
        {
            NVector3 impulse = ImpulseOf(0, out int type);
            // A closed cone holds the axis in two directions instead of keeping an angle.
            return type == ConeRange.ConstraintTypeId ? impulse.X : -impulse.Length();
        }
    }

    internal override JointGeometry Geometry => new() { Axis = axis };

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        if (minAngle > 0f) DrawCone(frame, minAngle, TiltRadius * scale);
        if (maxAngle < 180f) DrawCone(frame, maxAngle, TiltRadius * scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(minAngle, nameof(MinAngle)) || !Check(maxAngle, nameof(MaxAngle))
            || !Check(softness, nameof(Softness)) || !Check(biasFactor, nameof(BiasFactor))) return false;
        joint.Cone(0, minAngle, maxAngle, joint.ConeSoftness(softness, biasFactor, maxAngle < 180f ? maxAngle : minAngle));
        return true;
    }
}
