// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Constrains the distance between two anchor points on two rigidbodies.
/// Can be used to create rope-like connections or maintain a specific distance.
/// </summary>
/// <remarks>
/// The distance may be anything from <see cref="TargetDistance"/> + <see cref="MinDistance"/> to
/// <see cref="TargetDistance"/> + <see cref="MaxDistance"/>. With both at 0 the anchors keep exactly the target
/// distance, with both infinite, which is the default, the constraint does nothing.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Constraints/Distance Limit")]
[LabelText("Distance Limit Constraint (Bepu2)")]
public class DistanceLimitConstraint : PhysicsConstraint
{
    [SerializeField] private Float3 anchor = Float3.Zero;
    [SerializeField] private Float3 connectedAnchor = Float3.Zero;
    [SerializeField] private float targetDistance = 1.0f;
    [SerializeField] private float minDistance = float.NegativeInfinity;
    [SerializeField] private float maxDistance = float.PositiveInfinity;
    [SerializeField] private float softness = 0.001f;
    [SerializeField] private float biasFactor = 0.2f;

    /// <summary>
    /// The anchor point in local space of this rigidbody.
    /// </summary>
    public Float3 Anchor
    {
        get => anchor;
        set => Change(ref anchor, value);
    }

    /// <summary>
    /// The anchor point in local space of the connected rigidbody.
    /// If no connected body is specified, this is in world space.
    /// </summary>
    public Float3 ConnectedAnchor
    {
        get => connectedAnchor;
        set => Change(ref connectedAnchor, value);
    }

    /// <summary>
    /// The target distance to maintain between the anchors.
    /// </summary>
    public float TargetDistance
    {
        get => targetDistance;
        set => Change(ref targetDistance, value);
    }

    /// <summary>
    /// Minimum allowed distance, relative to <see cref="TargetDistance"/>. Use float.NegativeInfinity for no minimum.
    /// </summary>
    public float MinDistance
    {
        get => minDistance;
        set => Change(ref minDistance, value);
    }

    /// <summary>
    /// Maximum allowed distance, relative to <see cref="TargetDistance"/>. Use float.PositiveInfinity for no maximum.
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
    /// Gets the current distance between the anchors.
    /// </summary>
    public float CurrentDistance => AnchorOffset.Length();

    /// <summary>
    /// Gets the impulse this constraint applied in the last substep, in N·s: positive when it pushed the anchors
    /// apart, negative when it pulled them together. Divide by the duration of a substep to get the force.
    /// </summary>
    public float Impulse => RangeImpulseOf(0, CurrentDistance, targetDistance + minDistance, targetDistance + maxDistance);

    internal override JointGeometry Geometry => new() { Anchor = anchor, ConnectedAnchor = connectedAnchor };

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        (Float3 origin, Float3 way) = GetSpan(frame);
        DrawMark(origin, way, targetDistance, 0.5f * scale, Color.Yellow);
        DrawSlideRange(origin, way, MathF.Max(0f, targetDistance + minDistance), targetDistance + maxDistance, scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        float minimum = targetDistance + minDistance, maximum = targetDistance + maxDistance;
        if (!Check(targetDistance, nameof(TargetDistance)) || !Check(minimum, nameof(MinDistance)) || !Check(maximum, nameof(MaxDistance))
            || !Check(softness, nameof(Softness)) || !Check(biasFactor, nameof(BiasFactor))) return false;
        joint.DistanceRange(0, minimum, maximum, joint.DistanceSoftness(softness, biasFactor), swings: false);
        return true;
    }
}
