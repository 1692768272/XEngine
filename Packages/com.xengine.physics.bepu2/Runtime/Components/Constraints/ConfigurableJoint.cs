// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Configurable joint built from simpler constraints.
/// Linear axes that are Locked use a ball socket; Limited uses a distance limit;
/// angular Locked uses a fixed angle, Limited uses a cone limit.
/// Per-axis linear lock (X locked / Y free) is not modelled — treat the three linear
/// axes as one group, same for the three angular axes.
/// </summary>
/// <remarks>
/// The strictest setting of a group counts for all of it. The cone opens around the Y axis of the rigidbody and does
/// not limit rotation around that axis.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Joints/Configurable Joint")]
[LabelText("Configurable Joint (Bepu2)")]
public class ConfigurableJoint : PhysicsJoint
{
    [SerializeField] private Float3 anchor = Float3.Zero;
    [SerializeField] private ConfigurableJointMotion xMotion = ConfigurableJointMotion.Locked;
    [SerializeField] private ConfigurableJointMotion yMotion = ConfigurableJointMotion.Locked;
    [SerializeField] private ConfigurableJointMotion zMotion = ConfigurableJointMotion.Locked;
    [SerializeField] private ConfigurableJointMotion angularXMotion = ConfigurableJointMotion.Locked;
    [SerializeField] private ConfigurableJointMotion angularYMotion = ConfigurableJointMotion.Locked;
    [SerializeField] private ConfigurableJointMotion angularZMotion = ConfigurableJointMotion.Locked;
    [SerializeField] private float linearLimit = 0.1f;
    [SerializeField] private float angularLimit = 45f;
    [SerializeField] private SpringSettings slerpDrive;

    /// <summary>The point both bodies share, in local space.</summary>
    public Float3 Anchor
    {
        get => anchor;
        set => Change(ref anchor, value);
    }

    /// <summary>Linear motion along X. The strictest of the three linear settings counts for all.</summary>
    public ConfigurableJointMotion XMotion { get => xMotion; set => Change(ref xMotion, value); }

    /// <inheritdoc cref="XMotion"/>
    public ConfigurableJointMotion YMotion { get => yMotion; set => Change(ref yMotion, value); }

    /// <inheritdoc cref="XMotion"/>
    public ConfigurableJointMotion ZMotion { get => zMotion; set => Change(ref zMotion, value); }

    /// <summary>Rotation around X. The strictest of the three angular settings counts for all.</summary>
    public ConfigurableJointMotion AngularXMotion { get => angularXMotion; set => Change(ref angularXMotion, value); }

    /// <inheritdoc cref="AngularXMotion"/>
    public ConfigurableJointMotion AngularYMotion { get => angularYMotion; set => Change(ref angularYMotion, value); }

    /// <inheritdoc cref="AngularXMotion"/>
    public ConfigurableJointMotion AngularZMotion { get => angularZMotion; set => Change(ref angularZMotion, value); }

    /// <summary>How far the anchors may move apart while the linear axes are Limited.</summary>
    public float LinearLimit { get => linearLimit; set => Change(ref linearLimit, value); }

    /// <summary>How far the bodies may tilt against each other while the angular axes are Limited, in degrees.</summary>
    public float AngularLimit { get => angularLimit; set => Change(ref angularLimit, value); }

    /// <summary>
    /// Makes every locked or limited axis give way like a spring. Frequency 0 (default) keeps them rigid.
    /// </summary>
    public SpringSettings SlerpDrive
    {
        get => slerpDrive;
        set => Change(ref slerpDrive, value);
    }

    // The cone needs a direction, the other parts do not care.
    internal override JointGeometry Geometry => new() { Anchor = anchor, Axis = Float3.UnitY };

    internal ConfigurableJointMotion LinearMotion => Strictest(xMotion, yMotion, zMotion);
    internal ConfigurableJointMotion AngularMotion => Strictest(angularXMotion, angularYMotion, angularZMotion);

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        if (AngularMotion == ConfigurableJointMotion.Limited) DrawCone(frame, MathF.Abs(angularLimit), TiltRadius * scale);
        if (LinearMotion == ConfigurableJointMotion.Limited && linearLimit > 0f && float.IsFinite(linearLimit))
            Debug.DrawWireSphere(GetReachCenter(frame), linearLimit, Color.Red);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(linearLimit, nameof(LinearLimit)) || !Check(angularLimit, nameof(AngularLimit)) || !Check(slerpDrive, nameof(SlerpDrive))) return false;

        ConfigurableJointMotion linear = LinearMotion, angular = AngularMotion;
        if (linear == ConfigurableJointMotion.Locked && angular == ConfigurableJointMotion.Locked && slerpDrive.IsRigid)
        {
            joint.Weld(0, joint.Rigid);
            return true;
        }

        if (linear == ConfigurableJointMotion.Locked) joint.Point(0, joint.Spring(slerpDrive));
        else if (linear == ConfigurableJointMotion.Limited) joint.DistanceRange(0, 0f, MathF.Max(0f, linearLimit), joint.Spring(slerpDrive), swings: !slerpDrive.IsRigid);
        if (angular == ConfigurableJointMotion.Locked) joint.Orientation(1, joint.Spring(slerpDrive));
        else if (angular == ConfigurableJointMotion.Limited) joint.Cone(1, 0f, MathF.Abs(angularLimit), joint.Spring(slerpDrive));
        return true;
    }

    private static ConfigurableJointMotion Strictest(ConfigurableJointMotion a, ConfigurableJointMotion b, ConfigurableJointMotion c)
        => (ConfigurableJointMotion)Math.Min((int)a, Math.Min((int)b, (int)c));
}
