// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Base class for all physics constraints that connect two rigidbodies.
/// </summary>
/// <remarks>
/// <para>
/// The owner is the nearest enabled <see cref="Rigidbody3D"/> on this GameObject or above it. Its object is the space
/// of the anchor and axis, also for a joint on an object below it. Distances, angles and motor speeds are those of the
/// connected body relative to the owner, so a joint to the world with a positive motor speed moves the owner the other
/// way.
/// </para>
/// <para>
/// Anchors and axes are taken when the component is enabled and when one of them or <see cref="ConnectedBody"/>
/// changes; how the two bodies stand to each other at that moment is distance and angle 0. Everything else can be
/// changed at any time without losing that. The order in which the bodies and the joint are enabled does not matter:
/// a joint waits for its bodies, and comes back when a body does.
/// </para>
/// <para>
/// The smaller number of a range is its lower end, whichever of the two fields it is in, and an infinite end is no
/// limit. Two equal ends hold the bodies there.
/// </para>
/// </remarks>
[ComponentIcon("\uf0c1")] // Link inherited by all joints/constraints
public abstract partial class PhysicsConstraint : MonoBehaviour
{
    [SerializeField] protected Rigidbody3D? connectedBody;
    [SerializeField] protected bool enabledOnStart = true;
    [SerializeField] protected bool enableCollision;

    /// <summary>
    /// The rigidbody connected by this constraint. If null, the constraint connects to the world.
    /// </summary>
    public Rigidbody3D? ConnectedBody
    {
        get => connectedBody;
        set
        {
            if (ReferenceEquals(connectedBody, value)) return;
            connectedBody = value;
            RecreateConstraint();
        }
    }

    /// <summary>
    /// When true, the two connected rigidbodies still generate contacts with each other.
    /// Default false: a jointed pair does not collide.
    /// </summary>
    public bool EnableCollision
    {
        get => enableCollision;
        set
        {
            if (enableCollision == value) return;
            enableCollision = value;
            if (IsRegistered) UpdateJoinedPair();
        }
    }

    /// <summary>
    /// The first rigidbody (owner of this component).
    /// </summary>
    protected Rigidbody3D? Body1 => FindOwner();

    /// <summary>
    /// Gets or sets whether this constraint is active. An inactive one does nothing, but its bodies still do not
    /// collide with each other. False while the component is disabled or has no rigidbody. Every time the component is
    /// enabled it starts with the serialized setting.
    /// </summary>
    public bool Active
    {
        get => IsRegistered && _owner is not null && _active;
        set
        {
            if (!IsRegistered || _active == value) return;
            _active = value;
            Refresh();
        }
    }

    public override void OnEnable() => Register();

    public override void OnDisable() => Unregister();

    public override void OnValidate()
    {
        if (!IsRegistered) return;
        if (enabledOnStart != _appliedEnabledOnStart) _active = _appliedEnabledOnStart = enabledOnStart;
        if (!ReferenceEquals(connectedBody, _attachedTo))
        {
            RecreateConstraint();
            return;
        }
        UpdateJoinedPair();
        Refresh();
    }

    /// <summary>
    /// Takes anchors and axes anew: how the bodies stand to each other now becomes distance and angle 0.
    /// </summary>
    protected void RecreateConstraint()
    {
        if (!IsRegistered) return;
        _isCaptured = false;
        AttachBodies();
        Refresh();
    }

    /// <summary>
    /// Copies the handles of the simulation constraints this component consists of right now, for features this package
    /// does not wrap, and returns how many there are. They change whenever the component or one of its bodies does.
    /// </summary>
    public int GetConstraintHandles(Span<ConstraintHandle> handles)
    {
        if (!IsReadable) return 0;
        int count = 0;
        for (int i = 0; i < JointParts.Capacity && count < handles.Length; i++)
            if (_parts[i].Handle.Value >= 0)
                handles[count++] = _parts[i].Handle;
        return count;
    }
}
