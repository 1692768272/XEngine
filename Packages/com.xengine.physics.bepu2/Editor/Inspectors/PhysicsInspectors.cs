// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Editor;
using XEngine.Editor.GUI;
using XEngine.Rosetta;
using XEngine.Runtime;

namespace XEngine.Bepu2.Editor;

/// <summary>Inspector of all colliders.</summary>
[CustomEditor(typeof(Collider))]
internal sealed class ColliderInspector : PhysicsInspector
{
    protected override string EditLabel => Loc.Get("inspector.collider.edit");

    protected override string? FindProblem(MonoBehaviour component)
    {
        if (component is not MeshCollider mesh) return null;
        if (mesh.Mesh.IsExplicitNull && mesh.GameObject.GetComponent<MeshRenderer>() is null)
            return "No mesh is assigned and there is no Mesh Renderer on this object to take one from. The collider has no shape.";
        if (!mesh.Convex && mesh.GetComponentInParent<Rigidbody3D>() is { MotionType: MotionType.Dynamic })
            return "Triangles on a dynamic Rigidbody3D have no inside: other objects can get through them, and two of them do not collide "
                + "with each other reliably. Turn on Convex, or use several simple colliders.";
        return null;
    }
}

/// <summary>Inspector of all joints and constraints.</summary>
[CustomEditor(typeof(PhysicsConstraint))]
internal sealed class JointInspector : PhysicsInspector
{
    protected override string EditLabel => "Edit Joint";

    protected override string? FindProblem(MonoBehaviour component)
    {
        var joint = (PhysicsConstraint)component;
        if (joint.GetComponentInParent<Rigidbody3D>() is not { } body)
            return "This joint does nothing: it needs a Rigidbody3D (Bepu2) on this object or on a parent.";
        Rigidbody3D? connected = joint.ConnectedBody;
        if (connected is null or { IsDisposed: true })
            return body.MotionType == MotionType.Dynamic ? null
                : "This joint does nothing: without a Connected Body it holds its Rigidbody3D to the world, and this one is not dynamic.";
        if (ReferenceEquals(connected, body))
            return "This joint does nothing: its Connected Body is the Rigidbody3D it belongs to.";
        if (!ReferenceEquals(connected.Scene, body.Scene))
            return "This joint does nothing: its Connected Body is in another scene or a prefab asset.";
        return body.MotionType == MotionType.Dynamic || connected.MotionType == MotionType.Dynamic ? null
            : "This joint does nothing: neither of its two Rigidbody3D is dynamic.";
    }
}

/// <summary>Inspector of <see cref="WheelCollider"/>.</summary>
[CustomEditor(typeof(WheelCollider))]
internal sealed class WheelInspector : PhysicsInspector
{
    protected override string EditLabel => "Edit Wheel";

    protected override string? FindProblem(MonoBehaviour component)
        => component.GetComponentInParent<Rigidbody3D>() is null
            ? "This wheel does nothing: it needs a Rigidbody3D (Bepu2) on this object or on a parent." : null;
}

/// <summary>Inspector of <see cref="CharacterController"/>.</summary>
[CustomEditor(typeof(CharacterController))]
internal sealed class CharacterControllerInspector : PhysicsInspector
{
    protected override string EditLabel => "Edit Controller";
}

/// <summary>Inspector of <see cref="TriggerVolume"/>.</summary>
[CustomEditor(typeof(TriggerVolume))]
internal sealed class TriggerVolumeInspector : PhysicsInspector
{
    protected override string EditLabel => "Edit Volume";
}
