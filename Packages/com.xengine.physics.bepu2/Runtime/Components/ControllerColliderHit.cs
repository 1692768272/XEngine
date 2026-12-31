// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// Information about a hit produced by <see cref="CharacterController.Move"/>.
/// </summary>
public struct ControllerColliderHit
{
    /// <summary>The controller that moved.</summary>
    public CharacterController Controller;

    /// <summary>The collider it met.</summary>
    public Collider Collider;

    /// <summary>The rigidbody of <see cref="Collider"/>, or null for static geometry without one.</summary>
    public Rigidbody3D? Rigidbody;

    /// <summary>The Transform of <see cref="Collider"/>.</summary>
    public Transform Transform;

    /// <summary>The GameObject of <see cref="Collider"/>.</summary>
    public GameObject GameObject;

    /// <summary>Where the two touch, in world space.</summary>
    public Float3 Point;

    /// <summary>Normal of the surface there, towards the controller.</summary>
    public Float3 Normal;

    /// <summary>
    /// Direction of the part of the move that ended at the hit. A move goes sideways and up first and then straight
    /// down, so this is straight down for the ground a controller stands on.
    /// </summary>
    public Float3 MoveDirection;

    /// <summary>How far that part of the move was meant to go.</summary>
    public float MoveLength;
}
