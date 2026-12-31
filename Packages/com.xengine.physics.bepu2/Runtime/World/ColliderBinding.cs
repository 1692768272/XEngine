// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using BepuPhysics;

using XEngine.Runtime;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// What the simulation needs to know about one <see cref="Collider"/>, flattened so that contact callbacks on worker
/// threads never touch a component. Written on the main thread between steps only.
/// </summary>
internal sealed class ColliderBinding
{
    /// <summary>The collider. Never null; may be disposed when the binding outlives it by a step.</summary>
    public readonly Collider Collider;

    /// <summary>Instance id of the collider: the order pairs are reported in.</summary>
    public readonly int Id;

    /// <summary>The rigidbody the collider belongs to, or null for static geometry without one.</summary>
    public Rigidbody3D? Rigidbody;

    /// <summary>Instance id of <see cref="Rigidbody"/>, or 0 without one.</summary>
    public int BodyId;

    public int Layer;
    public bool IsTrigger;

    /// <summary>Friction and bounce of this collider: its material, the default one, or its body's own values.</summary>
    public SurfaceValues Surface = SurfaceValues.Bare;

    /// <summary>The world's record of the material behind <see cref="Surface"/>, which counts its users.</summary>
    public object? SurfaceUser;

    /// <summary>The collider's own sweep threshold, or 0 to use the world's.</summary>
    public float SweepVelocityThreshold;

    /// <summary>The callbacks implemented next to this collider or next to its rigidbody.</summary>
    public PhysicsCallbacks Listeners;

    /// <summary>
    /// Counts registrations. A pair remembers the number it started with, so a collider that was disabled and enabled
    /// again between two steps leaves and enters instead of staying.
    /// </summary>
    public int Registration;

    /// <summary>Whether the collider is enabled and part of a world.</summary>
    public bool Registered;

    /// <summary>The static this collider is, or an invalid handle while a body carries it.</summary>
    public StaticHandle Static = new(-1);

    /// <summary>The shape of <see cref="Static"/>.</summary>
    public BuiltShape StaticShape;

    /// <summary>What has to be redone for the static at the next flush.</summary>
    public StaticChange PendingStaticChange;

    /// <summary>The scale <see cref="StaticShape"/> was built with.</summary>
    public NVector3 StaticScale;

    // Where the static sits relative to the collider's placement: a hull is stored around its centre of mass.
    private RigidPose _staticOffset;

    public ColliderBinding(Collider collider)
    {
        Collider = collider;
        Id = collider.InstanceID;
    }

    /// <summary>Remembers how <see cref="StaticShape"/> relates to the placement it was built for.</summary>
    public void RememberStaticPlacement(in ShapePlacement placement)
    {
        StaticScale = placement.Scale;
        NQuaternion inverse = NQuaternion.Conjugate(placement.Orientation);
        _staticOffset.Position = BepuMath.Rotate(inverse, StaticShape.Pose.Position - placement.Position);
        _staticOffset.Orientation = BepuMath.Compose(inverse, StaticShape.Pose.Orientation);
    }

    /// <summary>The pose of the same shape at another placement with the same scale.</summary>
    public RigidPose StaticPoseAt(in ShapePlacement placement)
        => new(placement.Position + BepuMath.Rotate(placement.Orientation, _staticOffset.Position),
            BepuMath.Compose(placement.Orientation, _staticOffset.Orientation));

    public bool ReportsTriggers => (Listeners & PhysicsCallbacks.AnyTrigger) != 0;
    public bool ReportsCollisions => (Listeners & PhysicsCallbacks.AnyCollision) != 0;
}

/// <summary>How much of a static has to be redone.</summary>
internal enum StaticChange
{
    None,

    /// <summary>Only a property changed that resting bodies have to notice.</summary>
    WakeNeighbours,

    /// <summary>The static moved.</summary>
    Pose,

    /// <summary>The shape or its scale changed.</summary>
    Shape,

    /// <summary>The collider is gone or belongs to a moving body now.</summary>
    Remove,
}

/// <summary>Friction and bounce, plus how they combine with the other side's.</summary>
internal sealed class SurfaceValues
{
    /// <summary>Marks values that leave the way of combining to the other collider.</summary>
    public const int Abstain = -1;

    /// <summary>The surface of static geometry that has no material and no rigidbody.</summary>
    public static readonly SurfaceValues Bare = new() { Friction = 0.2f };

    public float Friction;
    public float Restitution;
    public int FrictionCombine = Abstain;
    public int RestitutionCombine = Abstain;

    public void Read(PhysicsMaterial material)
    {
        Friction = material.Friction;
        Restitution = material.Bounciness;
        FrictionCombine = (int)material.FrictionCombine;
        RestitutionCombine = (int)material.BounceCombine;
    }

    /// <summary>
    /// Combines the coefficients of two surfaces. The rule with the larger enum value wins; without any rule the
    /// larger coefficient does, which is how bodies behaved before materials existed.
    /// </summary>
    public static float Combine(float a, float b, int ruleA, int ruleB)
    {
        int rule = ruleA > ruleB ? ruleA : ruleB;
        return rule switch
        {
            (int)PhysicsMaterialCombine.Average => (a + b) * 0.5f,
            (int)PhysicsMaterialCombine.Minimum => a < b ? a : b,
            (int)PhysicsMaterialCombine.Multiply => a * b,
            _ => a > b ? a : b,
        };
    }
}
