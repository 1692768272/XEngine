// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;

using XEngine.Runtime;

namespace XEngine.Bepu2;

// Joints look after themselves. The world only tells them what they cannot see from their bodies.
public sealed partial class PhysicsWorld
{
    private readonly List<PhysicsConstraint> _joints = [];

    internal void RegisterJoint(PhysicsConstraint joint)
    {
        joint.WorldIndex = _joints.Count;
        _joints.Add(joint);
    }

    internal void UnregisterJoint(PhysicsConstraint joint)
    {
        RemoveAt(_joints, joint.WorldIndex, static (moved, index) => moved.WorldIndex = index);
        joint.WorldIndex = -1;
    }

    /// <summary>
    /// Offers a new rigidbody to the joints that would belong to it: those on its own object, and those below it that
    /// have none so far.
    /// </summary>
    private void OfferToJoints(Rigidbody3D body)
    {
        List<MonoBehaviour> components = body.GameObject._components;
        for (int i = 0; i < components.Count; i++)
            if (components[i] is PhysicsConstraint joint)
                joint.FindBodies();

        for (int i = _joints.Count - 1; i >= 0 && JointsWithoutBody > 0; i--)
            if (!_joints[i].HasOwner)
                _joints[i].FindBodies();
    }

    /// <summary>Number of registered joints without a rigidbody. Nearly always 0.</summary>
    internal int JointsWithoutBody { get; set; }

    /// <summary>The stiffness of a joint is tuned to the duration of a substep.</summary>
    private void RetuneJoints(float substepDuration)
    {
        for (int i = 0; i < _joints.Count; i++)
            _joints[i].Retune(substepDuration);
    }

    private void DropJoints()
    {
        for (int i = 0; i < _joints.Count; i++) _joints[i].OnWorldGone();
        _joints.Clear();
        JointsWithoutBody = 0;
    }
}
