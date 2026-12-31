// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// A ball-and-socket constraint that connects two rigidbodies at a point,
/// allowing free rotation but constraining translation.
/// Also known as a point-to-point constraint or spherical joint.
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Constraints/Ball Socket")]
[LabelText("Ball Socket Constraint (Bepu2)")]
public class BallSocketConstraint : PhysicsConstraint
{
    [SerializeField] private Float3 anchor = Float3.Zero;
    [SerializeField] private float softness = 0.0f;
    [SerializeField] private float biasFactor = 0.2f;

    /// <summary>
    /// The anchor point in local space of this rigidbody. Changing it moves the joint on this body only, so the body is
    /// pulled until the new point is where the old one was held.
    /// </summary>
    public Float3 Anchor
    {
        get => anchor;
        set => Change(ref anchor, value);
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
    /// Gets the impulse this constraint applied to the connected body in the last substep, in N·s and world space.
    /// This body got the opposite. Divide by the duration of a substep to get the force.
    /// </summary>
    public Float3 Impulse => ImpulseOf(0, out _).ToEngine();

    internal override JointGeometry Geometry => new() { Anchor = anchor };

    private protected override bool AnchorPullsOwner => true;

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(softness, nameof(Softness)) || !Check(biasFactor, nameof(BiasFactor))) return false;
        joint.Point(0, joint.PointSoftness(softness, biasFactor));
        return true;
    }
}
