// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Constrains a fixed point on one body to a plane that is fixed on another body.
/// This constraint removes one degree of translational freedom if the limit is enforced.
/// Useful for creating sliding surfaces or limiting movement to a plane.
/// </summary>
/// <remarks>
/// With the default, infinite limits the constraint does nothing. Set <see cref="MinDistance"/> and
/// <see cref="MaxDistance"/> to 0 to keep the point in the plane.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Constraints/Point On Plane")]
[LabelText("Point On Plane Constraint (Bepu2)")]
public class PointOnPlaneConstraint : PhysicsConstraint
{
    [SerializeField] private Float3 planeNormal = Float3.UnitY;
    [SerializeField] private Float3 anchor1 = Float3.Zero;
    [SerializeField] private Float3 anchor2 = Float3.Zero;
    [SerializeField] private float minDistance = float.NegativeInfinity;
    [SerializeField] private float maxDistance = float.PositiveInfinity;
    [SerializeField] private float softness = 0.00001f;
    [SerializeField] private float biasFactor = 0.01f;

    /// <summary>
    /// The plane normal in local space of the first rigidbody.
    /// </summary>
    public Float3 PlaneNormal
    {
        get => planeNormal;
        set => Change(ref planeNormal, value);
    }

    /// <summary>
    /// Anchor point on the first body that defines the plane position.
    /// </summary>
    public Float3 Anchor1
    {
        get => anchor1;
        set => Change(ref anchor1, value);
    }

    /// <summary>
    /// Anchor point on the second body that is constrained to the plane.
    /// If no connected body is specified, this is in world space.
    /// </summary>
    public Float3 Anchor2
    {
        get => anchor2;
        set => Change(ref anchor2, value);
    }

    /// <summary>
    /// Minimum allowed distance from the plane. Use float.NegativeInfinity for no minimum.
    /// </summary>
    public float MinDistance
    {
        get => minDistance;
        set => Change(ref minDistance, value);
    }

    /// <summary>
    /// Maximum allowed distance from the plane. Use float.PositiveInfinity for no maximum.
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
    /// Bias factor for error correction. Higher values correct errors faster.
    /// </summary>
    public float BiasFactor
    {
        get => biasFactor;
        set => Change(ref biasFactor, value);
    }

    /// <summary>
    /// Gets the impulse this constraint applied to the connected body along the normal in the last substep, in N·s.
    /// Divide by the duration of a substep to get the force.
    /// </summary>
    public float Impulse => RangeImpulseOf(0, AxialOffset, minDistance, maxDistance);

    internal override JointGeometry Geometry => new() { Anchor = anchor1, Axis = planeNormal, ConnectedAnchor = anchor2 };

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        DrawPlane(frame, minDistance, scale);
        if (maxDistance != minDistance) DrawPlane(frame, maxDistance, scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(minDistance, nameof(MinDistance)) || !Check(maxDistance, nameof(MaxDistance))
            || !Check(softness, nameof(Softness)) || !Check(biasFactor, nameof(BiasFactor))) return false;
        joint.OffsetRange(0, minDistance, maxDistance, joint.AxialSoftness(softness, biasFactor));
        return true;
    }
}
