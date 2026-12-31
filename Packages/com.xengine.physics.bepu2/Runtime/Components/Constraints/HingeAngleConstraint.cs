// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Constrains two bodies to only allow rotation around a specified axis, removing two angular degrees of freedom.
/// A hinge joint that can optionally enforce angle limits.
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Constraints/Hinge Angle")]
[LabelText("Hinge Angle Constraint (Bepu2)")]
public class HingeAngleConstraint : PhysicsConstraint
{
    [SerializeField] private Float3 hingeAxis = Float3.UnitY;
    [SerializeField] private float minAngle = -180.0f;
    [SerializeField] private float maxAngle = 180.0f;
    [SerializeField] private float softness = 0.001f;
    [SerializeField] private float limitSoftness = 0.001f;
    [SerializeField] private float biasFactor = 0.2f;
    [SerializeField] private float limitBias = 0.1f;

    /// <summary>
    /// The hinge axis in local space of this rigidbody.
    /// </summary>
    public Float3 HingeAxis
    {
        get => hingeAxis;
        set => Change(ref hingeAxis, value);
    }

    /// <summary>
    /// Minimum angle in degrees. Default is -180, which means no limit.
    /// </summary>
    public float MinAngle
    {
        get => minAngle;
        set => Change(ref minAngle, value);
    }

    /// <summary>
    /// Maximum angle in degrees. Default is 180, which means no limit.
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
    /// Softness of the angle limit. Higher values make the limit softer.
    /// </summary>
    public float LimitSoftness
    {
        get => limitSoftness;
        set => Change(ref limitSoftness, value);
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
    /// Bias factor for limit error correction.
    /// </summary>
    public float LimitBias
    {
        get => limitBias;
        set => Change(ref limitBias, value);
    }

    /// <summary>
    /// Gets the current hinge angle in degrees, from -180 to 180.
    /// </summary>
    public float Angle => TwistDegrees;

    /// <summary>
    /// Gets the angular impulse this constraint applied to the connected body in the last substep, in N·m·s: X and Y
    /// across the hinge axis, Z around it by the angle limit. Divide by the duration of a substep to get the torque.
    /// </summary>
    public Float3 Impulse
    {
        get
        {
            Float3 impulse = ImpulseOf(0, out _).ToEngine();
            impulse.Z = ImpulseOf(1, out _).X;
            return impulse;
        }
    }

    internal override JointGeometry Geometry => new() { Axis = hingeAxis };

    private protected override float PresentAngle => Angle;

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        DrawTurnRange(frame, minAngle, maxAngle, TurnRadius * scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(minAngle, nameof(MinAngle)) || !Check(maxAngle, nameof(MaxAngle))
            || !Check(softness, nameof(Softness)) || !Check(biasFactor, nameof(BiasFactor))
            || !Check(limitSoftness, nameof(LimitSoftness)) || !Check(limitBias, nameof(LimitBias))) return false;
        joint.Parallel(0, joint.TiltSoftness(softness, biasFactor));
        joint.HingeRange(1, minAngle, maxAngle, joint.TwistSoftness(limitSoftness, limitBias));
        return true;
    }
}
