// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Runtime.CompilerServices;

using BepuPhysics;

using XEngine.Vector;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>What a joint holds on to, in the words of its serialized fields.</summary>
internal struct JointGeometry : IEquatable<JointGeometry>
{
    /// <summary>In the space of the owner, whatever object below it the joint is on.</summary>
    public Float3 Anchor;

    /// <summary>In the space of the owner. Null for joints without a direction.</summary>
    public Float3? Axis;

    /// <summary>
    /// In the space of the connected body, or of the world without one. Null when both bodies share
    /// <see cref="Anchor"/>.
    /// </summary>
    public Float3? ConnectedAnchor;

    /// <inheritdoc cref="ConnectedAnchor"/>
    public Float3? ConnectedAxis;

    public readonly bool Equals(JointGeometry other)
        => Anchor.Equals(other.Anchor) && Nullable.Equals(Axis, other.Axis)
           && Nullable.Equals(ConnectedAnchor, other.ConnectedAnchor) && Nullable.Equals(ConnectedAxis, other.ConnectedAxis);

    public override readonly bool Equals(object? obj) => obj is JointGeometry other && Equals(other);

    public override readonly int GetHashCode() => HashCode.Combine(Anchor, Axis, ConnectedAnchor, ConnectedAxis);
}

/// <summary>The same in world space, for gizmos and scene handles. Valid in edit mode.</summary>
internal struct JointWorldFrame
{
    public Float3 Anchor, ConnectedAnchor;

    /// <summary>Unit vectors, or zero for joints without a direction and for fields that hold a zero vector.</summary>
    public Float3 Axis, ConnectedAxis;

    /// <summary>Whether the connected body has an anchor of its own instead of sharing the first one.</summary>
    public bool HasConnectedAnchor;
}

/// <summary>Where a joint holds one body, in that body's space.</summary>
internal struct JointFrame
{
    public NVector3 Position;

    /// <summary>Unit vector.</summary>
    public NVector3 Axis;

    /// <summary>A rotation whose Z axis is <see cref="Axis"/>, for measuring angles.</summary>
    public NQuaternion Basis;
}

/// <summary>
/// Taken once from the poses of both bodies. While the bodies stand like that, the anchors have their distance and all
/// angles are 0.
/// </summary>
internal struct JointFrames
{
    public JointFrame A, B;

    /// <summary>The space of <see cref="B"/> when no body is connected.</summary>
    public RigidPose World;

    /// <summary>Distance of the anchors at that moment.</summary>
    public float Distance;
}

/// <summary>One constraint in the simulation. The default value stands for none.</summary>
internal struct JointPart
{
    private int _handlePlusOne;

    public int TypeId;

    public ConstraintHandle Handle
    {
        readonly get => new(_handlePlusOne - 1);
        set => _handlePlusOne = value.Value + 1;
    }

    public readonly bool Exists => _handlePlusOne > 0;
}

[InlineArray(Capacity)]
internal struct JointParts
{
    public const int Capacity = 4;

    private JointPart _first;
}
