// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Constrains a fixed point on one body to a line that is fixed on another body.
/// This constraint removes one or two degrees of translational freedom depending on the limit.
/// Useful for creating slider joints with rails.
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Constraints/Point On Line")]
[LabelText("Point On Line Constraint (Bepu2)")]
public class PointOnLineConstraint : PhysicsConstraint
{
    [SerializeField] private Float3 lineAxis = Float3.UnitX;
    [SerializeField] private Float3 anchor1 = Float3.Zero;
    [SerializeField] private Float3 anchor2 = Float3.Zero;
    [SerializeField] private float minDistance = float.NegativeInfinity;
    [SerializeField] private float maxDistance = float.PositiveInfinity;
    [SerializeField] private float softness = 0.00001f;
    [SerializeField] private float limitSoftness = 0.0001f;
    [SerializeField] private float biasFactor = 0.01f;
    [SerializeField] private float limitBias = 0.2f;

    /// <summary>
    /// The line axis in local space of the first rigidbody.
    /// </summary>
    public Float3 LineAxis
    {
        get => lineAxis;
        set => Change(ref lineAxis, value);
    }

    /// <summary>
    /// Anchor point on the first body that defines the line.
    /// </summary>
    public Float3 Anchor1
    {
        get => anchor1;
        set => Change(ref anchor1, value);
    }

    /// <summary>
    /// Anchor point on the second body that is constrained to the line.
    /// If no connected body is specified, this is in world space.
    /// </summary>
    public Float3 Anchor2
    {
        get => anchor2;
        set => Change(ref anchor2, value);
    }

    /// <summary>
    /// Minimum allowed distance along the line axis. Use float.NegativeInfinity for no minimum.
    /// </summary>
    public float MinDistance
    {
        get => minDistance;
        set => Change(ref minDistance, value);
    }

    /// <summary>
    /// Maximum allowed distance along the line axis. Use float.PositiveInfinity for no maximum.
    /// </summary>
    public float MaxDistance
    {
        get => maxDistance;
        set => Change(ref maxDistance, value);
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
    /// Softness of the distance limit. Higher values make the limit softer.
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
    /// Gets the current distance along the line axis: from the anchor on this body to the one on the connected body.
    /// </summary>
    public float Distance => AxialOffset;

    /// <summary>
    /// Gets the impulse this constraint applied to the connected body in the last substep, in N·s: X and Y across the
    /// line, Z along it by the distance limit. Divide by the duration of a substep to get the force.
    /// </summary>
    public Float3 Impulse
    {
        get
        {
            Float3 impulse = ImpulseOf(0, out _).ToEngine();
            impulse.Z = RangeImpulseOf(1, Distance, minDistance, maxDistance);
            return impulse;
        }
    }

    internal override JointGeometry Geometry => new() { Anchor = anchor1, Axis = lineAxis, ConnectedAnchor = anchor2 };

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        DrawSlideRange(frame, minDistance, maxDistance, scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(minDistance, nameof(MinDistance)) || !Check(maxDistance, nameof(MaxDistance))
            || !Check(softness, nameof(Softness)) || !Check(biasFactor, nameof(BiasFactor))
            || !Check(limitSoftness, nameof(LimitSoftness)) || !Check(limitBias, nameof(LimitBias))) return false;
        joint.Line(0, joint.LateralSoftness(softness, biasFactor));
        joint.OffsetRange(1, minDistance, maxDistance, joint.AxialSoftness(limitSoftness, limitBias));
        return true;
    }
}
