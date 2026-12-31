// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Welds two rigidbodies together, locking both position and rotation.
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Joints/Fixed Joint")]
[LabelText("Fixed Joint (Bepu2)")]
public class FixedJoint : PhysicsJoint
{
    [SerializeField] private Float3 anchor = Float3.Zero;
    [SerializeField] private SpringSettings spring;

    /// <summary>Anchor in local space of this rigidbody.</summary>
    public Float3 Anchor
    {
        get => anchor;
        set => Change(ref anchor, value);
    }

    /// <summary>
    /// Optional spring on the weld. Frequency 0 (default) keeps the joint rigid.
    /// </summary>
    public SpringSettings Spring
    {
        get => spring;
        set => Change(ref spring, value);
    }

    internal override JointGeometry Geometry => new() { Anchor = anchor };

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(spring, nameof(Spring))) return false;
        if (spring.IsRigid)
        {
            joint.Weld(0, joint.Rigid);
            return true;
        }

        // Two constraints, because where a spring acts matters: one weld would act at the centre of the connected body.
        joint.Point(0, joint.Spring(spring));
        joint.Orientation(1, joint.Spring(spring));
        return true;
    }
}
