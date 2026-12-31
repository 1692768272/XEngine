// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// A cone along Y with its tip up, simulated as a hull with 16 sides. The object sits at its centre of mass, a quarter
/// of the height above the base.
/// </summary>
[AddComponentMenu("Physics (Bepu2)/Colliders/Cone Collider")]
[LabelText("Cone Collider (Bepu2)")]
[ComponentIcon("\ue4dc")] // Burst
public sealed class ConeCollider : Collider
{
    [SerializeField] private float radius = 0.5f;
    [SerializeField] private float height = 2;

    /// <summary>
    /// Gets or sets the radius of the cone's base, raised to <see cref="Collider.MinExtent"/> if smaller.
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
    /// Gets or sets the height of the cone, raised to <see cref="Collider.MinExtent"/> if smaller.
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

    public override RigidBodyShape[] CreateShapes() => [new ConeShape(ClampExtent(radius), ClampExtent(height))];

    public override void DrawGizmosSelected()
    {
        Float4x4 matrix = Float4x4.CreateTRS(Transform.Position, Transform.Rotation * Quaternion.FromEuler(Rotation), ClampScale(Transform.LossyScale));
        Debug.PushMatrix(matrix);
        float h = ClampExtent(height);
        Debug.DrawWireCone(Center + new Float3(0, -h * 0.25f, 0), new Float3(0, h, 0), ClampExtent(radius), GizmoColor);
        Debug.PopMatrix();
    }
}
