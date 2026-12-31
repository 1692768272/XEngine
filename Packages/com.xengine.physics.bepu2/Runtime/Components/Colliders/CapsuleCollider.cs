// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>A capsule along Y. Under a scale that is not the same on all axes it becomes a hull with elliptical caps.</summary>
[AddComponentMenu("Physics (Bepu2)/Colliders/Capsule Collider")]
[LabelText("Capsule Collider (Bepu2)")]
[ComponentIcon("\uf46b")] // Capsules
public sealed class CapsuleCollider : Collider
{
    [SerializeField] private float radius = 0.5f;
    [SerializeField] private float height = 2;

    /// <summary>
    /// Gets or sets the radius of the capsule, raised to <see cref="Collider.MinExtent"/> if smaller.
    /// </summary>
    public float Radius
    {
        get => radius;
        set
        {
            radius = ClampExtent(value);
            OnValidate();
        }
    }

    /// <summary>
    /// Gets or sets the total height of the capsule, hemispherical caps included. A height at or below twice the
    /// radius leaves no cylinder in between, and the capsule is then a sphere.
    /// </summary>
    public float Height
    {
        get => height;
        set
        {
            height = ClampExtent(value);
            OnValidate();
        }
    }

    /// <summary>
    /// The cylindrical section between the two caps, which is what the shape is built from.
    /// </summary>
    private float CylinderLength
    {
        get
        {
            float length = ClampExtent(height) - 2f * ClampExtent(radius);
            return length > 0f ? length : 0f;
        }
    }

    public override RigidBodyShape[] CreateShapes() => [new CapsuleShape(ClampExtent(radius), CylinderLength)];

    public override void DrawGizmosSelected()
    {
        Float4x4 matrix = Float4x4.CreateTRS(Transform.Position, Transform.Rotation * Quaternion.FromEuler(Rotation), ClampScale(Transform.LossyScale));
        Debug.PushMatrix(matrix);
        float halfLength = CylinderLength * 0.5f;
        Debug.DrawWireCapsule(Center + new Float3(0, -halfLength, 0), Center + new Float3(0, halfLength, 0), ClampExtent(radius), GizmoColor);
        Debug.PopMatrix();
    }
}
