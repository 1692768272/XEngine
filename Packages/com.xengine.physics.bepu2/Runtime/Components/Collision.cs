// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// One point of contact between two colliders, as reported to <c>OnCollision*</c>.
/// </summary>
public readonly struct ContactPoint
{
    /// <summary>The position of the contact, in world space.</summary>
    public readonly Float3 Point;

    /// <summary>
    /// The surface normal at the contact, in world space, pointing from
    /// <see cref="OtherCollider"/> towards <see cref="ThisCollider"/>.
    /// </summary>
    public readonly Float3 Normal;

    /// <summary>
    /// Distance between the colliders along <see cref="Normal"/>. Negative while they overlap.
    /// </summary>
    public readonly float Separation;

    /// <summary>The collider receiving the callback.</summary>
    public readonly Collider ThisCollider;

    /// <summary>The collider being touched.</summary>
    public readonly Collider OtherCollider;

    internal ContactPoint(Float3 point, Float3 normal, float separation, Collider thisCollider, Collider otherCollider)
    {
        Point = point;
        Normal = normal;
        Separation = separation;
        ThisCollider = thisCollider;
        OtherCollider = otherCollider;
    }
}

/// <summary>
/// Describes a collision, as passed to <see cref="PhysicsBehaviour.OnCollisionEnter"/> and its siblings.
/// </summary>
/// <remarks>
/// Instances are pooled and reused across callbacks, so do not hold on to one past the end of the
/// callback that received it. Copy out the values you need instead.
/// </remarks>
public sealed class Collision
{
    private ContactPoint[] _contacts = new ContactPoint[SolverContactReader.MaximumContactCount];
    private int _contactCount;

    /// <summary>The collider that was hit.</summary>
    public Collider Collider { get; private set; } = null!;

    /// <summary>The rigidbody of the collider that was hit, or null if it is static geometry.</summary>
    public Rigidbody3D? Rigidbody { get; private set; }

    /// <summary>The transform of the collider that was hit.</summary>
    public Transform? Transform => Collider?.GameObject?.Transform;

    /// <summary>The GameObject of the collider that was hit.</summary>
    public GameObject? GameObject => Collider?.GameObject;

    /// <summary>The number of contact points in this collision.</summary>
    public int ContactCount => _contactCount;

    /// <summary>
    /// Velocity of the other collider's body relative to this one's when they met: from before the solver changed it.
    /// Zero when the collision ends and while both bodies sleep.
    /// </summary>
    public Float3 RelativeVelocity { get; private set; }

    /// <summary>
    /// The impulse that acted on this side in the last substep, friction and bounce included, in world space. Divide
    /// by the duration of a substep to get a force.
    /// </summary>
    public Float3 Impulse { get; private set; }

    /// <summary>The contact points of this collision. Empty when it ends.</summary>
    public ReadOnlySpan<ContactPoint> Contacts => new(_contacts, 0, _contactCount);

    /// <summary>
    /// Gets a contact point by index.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">If the index is outside <see cref="ContactCount"/>.</exception>
    public ContactPoint GetContact(int index)
    {
        if ((uint)index >= (uint)_contactCount)
            throw new ArgumentOutOfRangeException(nameof(index));
        return _contacts[index];
    }

    internal void Reset(Collider collider, Rigidbody3D? rigidbody, Float3 relativeVelocity, Float3 impulse)
    {
        Collider = collider;
        Rigidbody = rigidbody;
        RelativeVelocity = relativeVelocity;
        Impulse = impulse;
        Array.Clear(_contacts, 0, _contactCount);
        _contactCount = 0;
    }

    internal void AddContact(in ContactPoint contact)
    {
        if (_contactCount == _contacts.Length)
            Array.Resize(ref _contacts, _contacts.Length * 2);
        _contacts[_contactCount++] = contact;
    }
}
