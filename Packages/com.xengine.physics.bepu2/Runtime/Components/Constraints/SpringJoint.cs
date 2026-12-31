// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// A springy distance joint.
/// Softness/bias remain settable; <see cref="Spring"/> is the frequency/damping parameterization.
/// </summary>
/// <remarks>
/// The spring acts while the anchors are closer than <see cref="MinDistance"/> or further apart than
/// <see cref="MaxDistance"/> + <see cref="Tolerance"/>. With both distances at 0, the default, it keeps the distance
/// the anchors have when the joint is enabled.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Joints/Spring Joint")]
[LabelText("Spring Joint (Bepu2)")]
public class SpringJoint : PhysicsConstraint
{
    [SerializeField] private Float3 anchor = Float3.Zero;
    [SerializeField] private Float3 connectedAnchor = Float3.Zero;
    [SerializeField] private float minDistance;
    [SerializeField] private float maxDistance;
    [SerializeField] private float tolerance = 0.025f;
    [SerializeField] private SpringSettings spring;
    [SerializeField] private float softness = 0.001f;
    [SerializeField] private float biasFactor = 0.2f;

    /// <summary>The anchor point in local space of this rigidbody.</summary>
    public Float3 Anchor
    {
        get => anchor;
        set => Change(ref anchor, value);
    }

    /// <summary>
    /// The anchor point in local space of the connected rigidbody, or in world space without one.
    /// </summary>
    public Float3 ConnectedAnchor
    {
        get => connectedAnchor;
        set => Change(ref connectedAnchor, value);
    }

    /// <summary>Minimum distance. The rest length is <c>minDistance</c> when max equals min.</summary>
    public float MinDistance
    {
        get => minDistance;
        set => Change(ref minDistance, value);
    }

    /// <summary>Maximum distance. 0 means "use minDistance" (a rest-length spring).</summary>
    public float MaxDistance
    {
        get => maxDistance;
        set => Change(ref maxDistance, value);
    }

    /// <summary>Slack added before the distance limit engages.</summary>
    public float Tolerance
    {
        get => tolerance;
        set => Change(ref tolerance, value);
    }

    /// <summary>Frequency (Hz) and damping ratio. Frequency 0 falls back to Softness/Bias.</summary>
    public SpringSettings Spring
    {
        get => spring;
        set => Change(ref spring, value);
    }

    /// <summary>
    /// Softness of the constraint. Higher values make the constraint softer. Only used without a <see cref="Spring"/>.
    /// </summary>
    public float Softness
    {
        get => softness;
        set => Change(ref softness, value);
    }

    /// <summary>
    /// Bias factor for error correction. Higher values correct errors faster. Only used without a <see cref="Spring"/>.
    /// </summary>
    public float BiasFactor
    {
        get => biasFactor;
        set => Change(ref biasFactor, value);
    }

    /// <summary>Gets the current distance between the anchors.</summary>
    public float CurrentDistance => AnchorOffset.Length();

    internal override JointGeometry Geometry => new() { Anchor = anchor, ConnectedAnchor = connectedAnchor };

    /// <summary>The distances between which the spring does not act.</summary>
    internal void GetRange(float restLength, out float minimum, out float maximum)
    {
        minimum = minDistance;
        maximum = MathF.Max(minDistance, maxDistance);
        if (maximum <= 0f) minimum = maximum = restLength;
        maximum += MathF.Max(0f, tolerance);
    }

    private protected override void DrawLimits(in JointWorldFrame frame, float scale)
    {
        GetRange(IsReadable ? CapturedDistance : Float3.Distance(frame.Anchor, frame.ConnectedAnchor), out float minimum, out float maximum);
        (Float3 origin, Float3 way) = GetSpan(frame);
        DrawSlideRange(origin, way, minimum, maximum, scale);
        // The spring acts from the end mark on, the tolerance behind the distance that is set.
        if (maxDistance > 0f && maxDistance > minDistance) DrawMark(origin, way, maxDistance, 0.125f * scale, Color.Red);
    }

    private protected override bool Build(ref JointBuilder joint)
    {
        if (!Check(minDistance, nameof(MinDistance)) || !Check(maxDistance, nameof(MaxDistance)) || !Check(tolerance, nameof(Tolerance))
            || !Check(spring, nameof(Spring)) || !Check(softness, nameof(Softness)) || !Check(biasFactor, nameof(BiasFactor))) return false;
        GetRange(CapturedDistance, out float minimum, out float maximum);
        joint.DistanceRange(0, minimum, maximum, spring.IsRigid ? joint.DistanceSoftness(softness, biasFactor) : joint.Spring(spring), swings: !spring.IsRigid);
        return true;
    }
}
