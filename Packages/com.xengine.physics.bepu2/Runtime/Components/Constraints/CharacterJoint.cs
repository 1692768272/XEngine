// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Ragdoll-style joint: ball socket plus swing (cone) and twist limits.
/// Constraint-based characters stay a documented
/// alternative; gameplay characters use <see cref="CharacterController"/>.
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Joints/Character Joint")]
[LabelText("Character Joint (Bepu2)")]
public class CharacterJoint : PhysicsJoint
{
    [SerializeField] private Float3 anchor = Float3.Zero;
    [SerializeField] private Float3 axis = Float3.UnitY;
    [SerializeField] private float swingLimit = 20f;
    [SerializeField] private float twistLimit = 20f;
    [SerializeField] private bool enableSwingLimit = true;
    [SerializeField] private bool enableTwistLimit = true;

    /// <summary>The point both bodies share, in local space.</summary>
    public Float3 Anchor
    {
        get => anchor;
        set => Change(ref anchor, value);
    }

    /// <summary>The axis of the limb in local space: swing tilts it, twist turns around it.</summary>
    public Float3 Axis
    {
        get => axis;
        set => Change(ref axis, value);
    }

    /// <summary>How far the axis may tilt to any side, in degrees.</summary>
    public float SwingLimit
    {
        get => swingLimit;
        set => Change(ref swingLimit, value);
    }

    /// <summary>How far the bodies may turn against each other around the axis, in degrees to either side.</summary>
    public float TwistLimit
    {
        get => twistLimit;
        set => Change(ref twistLimit, value);
    }

    /// <summary>Whether <see cref="SwingLimit"/> applies. Otherwise the axis tilts freely.</summary>
    public bool EnableSwingLimit
    {
        get => enableSwingLimit;
        set => Change(ref enableSwingLimit, value);
    }

    /// <summary>Whether <see cref="TwistLimit"/> applies. Otherwise the bodies turn freely around the axis.</summary>
    public bool EnableTwistLimit
    {
        get => enableTwistLimit;
        set => Change(ref enableTwistLimit, value);
    }

    internal override JointGeometry Geometry => new() { Anchor = anchor, Axis = axis };

    private protected override float PresentAngle => TiltedTwistDegrees;

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        if (enableSwingLimit) DrawCone(frame, MathF.Abs(swingLimit), TiltRadius * scale);
        if (enableTwistLimit) DrawTurnRange(frame, -twistLimit, twistLimit, SecondTurnRadius * scale);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(swingLimit, nameof(SwingLimit)) || !Check(twistLimit, nameof(TwistLimit))) return false;
        joint.Point(0, joint.Rigid);
        if (enableSwingLimit) joint.Cone(1, 0f, MathF.Abs(swingLimit), joint.Rigid);
        if (enableTwistLimit) joint.TwistRange(2, -twistLimit, twistLimit, joint.Rigid);
        return true;
    }
}
