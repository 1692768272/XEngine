// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Constrains the relative orientation between two rigidbodies, preventing all rotation.
/// Also known as a weld joint (when combined with position constraints).
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Constraints/Fixed Angle")]
[LabelText("Fixed Angle Constraint (Bepu2)")]
public class FixedAngleConstraint : PhysicsConstraint
{
    [SerializeField] private float softness = 0.001f;
    [SerializeField] private float biasFactor = 0.2f;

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
    /// Gets the angular impulse this constraint applied to the connected body in the last substep, in N·m·s and world
    /// space. This body got the opposite. Divide by the duration of a substep to get the torque.
    /// </summary>
    public Float3 Impulse => ImpulseOf(0, out _).ToEngine();

    internal override JointGeometry Geometry => default;

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(softness, nameof(Softness)) || !Check(biasFactor, nameof(BiasFactor))) return false;
        joint.Orientation(0, joint.AngularSoftness(softness, biasFactor));
        return true;
    }
}
