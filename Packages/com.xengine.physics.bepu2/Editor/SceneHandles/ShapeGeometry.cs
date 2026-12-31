// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>The shapes that can be resized with face handles.</summary>
internal enum ShapeKind
{
    Box,
    Sphere,
    Capsule,
    Cylinder,
    Cone,

    /// <summary>Only the centre can be moved.</summary>
    Mesh,
}

/// <summary>
/// Where the coordinates of a shape are in the world, the same way its gizmo is drawn.
/// </summary>
internal readonly record struct ShapeFrame(Float3 Position, Quaternion Rotation, Float3 Scale)
{
    /// <summary>The frame of a component <see cref="ShapeGeometry.Supports"/> says yes to.</summary>
    public static ShapeFrame Of(MonoBehaviour target)
    {
        Transform transform = target.Transform;
        switch (target)
        {
            case CharacterController:
                return new ShapeFrame(transform.Position, Quaternion.Identity, Float3.One); // always upright, never scaled
            case TriggerVolume volume:
                Float3 scale = transform.LossyScale;
                if (volume.Shape == TriggerShape.Sphere)
                    scale = new Float3(MathF.Max(MathF.Abs(scale.X), MathF.Max(MathF.Abs(scale.Y), MathF.Abs(scale.Z))));
                else if (volume.Shape == TriggerShape.Capsule)
                    scale.X = scale.Z = MathF.Max(MathF.Abs(scale.X), MathF.Abs(scale.Z));
                return new ShapeFrame(transform.Position, transform.Rotation, ClampScale(scale));
            default:
                return new ShapeFrame(transform.Position,
                    transform.Rotation * Quaternion.FromEuler(((Collider)target).Rotation), ClampScale(transform.LossyScale));
        }
    }

    /// <summary>A point of the shape in the world.</summary>
    public Float3 ToWorld(Float3 local) => Position + Rotation * (local * Scale);

    /// <summary>A direction and length in the world, in the units of the shape.</summary>
    public Float3 ToLocal(Float3 worldDelta) => Quaternion.Inverse(Rotation) * worldDelta / Scale;

    private static Float3 ClampScale(Float3 scale)
    {
        for (int i = 0; i < 3; i++)
            if (MathF.Abs(scale[i]) < 0.0001f) scale[i] = scale[i] < 0 ? -0.0001f : 0.0001f;
        return scale;
    }
}

/// <summary>
/// Centre and full size of a shape, caps of a capsule included, in the coordinates of its <see cref="ShapeFrame"/>.
/// The rules are those of the handles of the built-in colliders.
/// </summary>
/// <param name="Center">The point the shape is described around. For a cone a quarter of its height above the base.</param>
/// <param name="Size">Full size along each axis.</param>
/// <param name="Kind">What the size means.</param>
/// <param name="CapRatio">Smallest height of a capsule per unit of its diameter. Not 1 where height and radius do not
/// share the scale of the object.</param>
internal readonly record struct ShapeGeometry(Float3 Center, Float3 Size, ShapeKind Kind, float CapRatio = 1f)
{
    /// <summary>Smallest size a handle gives a shape.</summary>
    public const float MinSize = 0.01f;

    private const int HeightAxis = 1;

    private bool IsRound => Kind != ShapeKind.Box;

    /// <summary>Whether the shape has a height besides its radius.</summary>
    public bool HasHeight => Kind is ShapeKind.Capsule or ShapeKind.Cylinder or ShapeKind.Cone;

    /// <summary>Whether a component is a shape with handles.</summary>
    public static bool Supports(MonoBehaviour target) => target is BoxCollider or SphereCollider or CapsuleCollider
        or CylinderCollider or ConeCollider or MeshCollider or TriggerVolume or CharacterController;

    /// <summary>Reads the shape of a component.</summary>
    public static ShapeGeometry Read(MonoBehaviour target)
    {
        switch (target)
        {
            case BoxCollider box: return new(box.Center, box.Size, ShapeKind.Box);
            case SphereCollider sphere: return new(sphere.Center, new Float3(2 * sphere.Radius), ShapeKind.Sphere);
            case CapsuleCollider capsule: return Tall(capsule.Center, capsule.Radius, capsule.Height, ShapeKind.Capsule);
            case CylinderCollider cylinder: return Tall(cylinder.Center, cylinder.Radius, cylinder.Height, ShapeKind.Cylinder);
            case ConeCollider cone: return Tall(cone.Center, cone.Radius, cone.Height, ShapeKind.Cone);
            case CharacterController controller:
                ShapeKind kind = controller.Shape == CharacterController.ColliderShape.Capsule ? ShapeKind.Capsule : ShapeKind.Cylinder;
                ShapeGeometry upright = Tall(controller.Center, controller.Radius, controller.Height, kind);
                return upright with { Center = upright.Center + Float3.UnitY * (upright.Size.Y * 0.5f) }; // the centre is at the feet
            case TriggerVolume volume:
                ShapeFrame frame = ShapeFrame.Of(volume);
                // The volume places its centre with the whole matrix, which can shear; the shape itself cannot.
                Float3 center = frame.ToLocal(volume.Transform.TransformPoint(volume.Center) - frame.Position);
                return volume.Shape switch
                {
                    TriggerShape.Sphere => new(center, new Float3(2 * volume.Radius), ShapeKind.Sphere),
                    TriggerShape.Capsule => Tall(center, volume.Radius, volume.Height, ShapeKind.Capsule, MathF.Abs(frame.Scale.X / frame.Scale.Y)),
                    _ => new(center, volume.Size, ShapeKind.Box)
                };
            case Collider collider: return new(collider.Center, Float3.Zero, ShapeKind.Mesh);
            default: throw new ArgumentException("Not a shape with handles.", nameof(target));
        }
    }

    private static ShapeGeometry Tall(Float3 center, float radius, float height, ShapeKind kind, float capRatio = 1f)
    {
        float diameter = 2 * radius;
        if (kind == ShapeKind.Capsule) height = MathF.Max(height, diameter * capRatio);
        return new(center, new Float3(diameter, height, diameter), kind, capRatio);
    }

    /// <summary>The middle of a face, or the point of the surface on that axis.</summary>
    public Float3 Face(int axis, int sign)
    {
        Float3 point = Center;
        if (Kind == ShapeKind.Cone) point.Y -= Size.Y * 0.25f;
        if (Kind == ShapeKind.Cone && axis == HeightAxis)
            point.Y += sign > 0 ? Size.Y : 0;
        else
            point[axis] += sign * Size[axis] * 0.5f;
        return point;
    }

    /// <summary>
    /// Moves one face by <paramref name="delta"/> and keeps the opposite one in place, or the centre when
    /// <paramref name="symmetric"/>.
    /// </summary>
    public ShapeGeometry Resize(int axis, int sign, float delta, bool symmetric, bool uniform = false)
    {
        Float3 size = Size, center = Center;
        bool radial = IsRound && !(HasHeight && axis == HeightAxis);
        float fraction = Kind == ShapeKind.Cone && axis == HeightAxis ? (sign > 0 ? 0.75f : 0.25f) : 0.5f;
        float min = radial ? 2 * MinSize : Kind == ShapeKind.Capsule && !uniform ? size.X * CapRatio : MinSize;
        float extent = MathF.Max(min, Size[axis] + sign * delta / (symmetric ? fraction : 1));
        if (uniform && Size[axis] > 0)
        {
            float factor = extent / Size[axis];
            for (int i = 0; i < 3; i++)
            {
                float limit = IsRound && !(HasHeight && i == HeightAxis) ? 2 * MinSize : MinSize;
                if (Size[i] > 0) factor = MathF.Max(factor, limit / Size[i]);
            }
            size *= factor;
        }
        else if (radial)
        {
            for (int i = 0; i < 3; i++)
                if (!(HasHeight && i == HeightAxis)) size[i] = extent;
            if (Kind == ShapeKind.Capsule) size.Y = MathF.Max(size.Y, extent * CapRatio);
        }
        else size[axis] = extent;

        if (!symmetric) center[axis] += sign * (size[axis] - Size[axis]) * (1 - fraction);
        return this with { Center = center, Size = size };
    }

    /// <summary>Writes what differs from the component's present shape to it.</summary>
    public void Apply(MonoBehaviour target)
    {
        ShapeGeometry current = Read(target);
        bool moved = Center != current.Center, resized = Size != current.Size;
        if (!moved && !resized) return;

        float radius = Size.X * 0.5f;
        switch (target)
        {
            case Collider collider:
                if (moved)
                {
                    collider.Center = Center;
                    if (!resized) collider.OnValidate(); // a field; the setters below do it themselves
                }
                if (resized) ApplySize(collider, radius);
                break;

            case CharacterController controller:
                if (controller.Radius != radius) controller.Radius = radius;
                if (Size.Y != current.Size.Y) controller.Height = Size.Y;
                Float3 feet = DragMath.Tidy(Center - Float3.UnitY * (Size.Y * 0.5f));
                for (int i = 0; i < 3; i++)
                    if (i == HeightAxis ? moved || Size.Y != current.Size.Y : Center[i] != current.Center[i]) controller.Center[i] = feet[i];
                break;

            case TriggerVolume volume:
                if (moved)
                {
                    ShapeFrame frame = ShapeFrame.Of(volume);
                    Float3 center = DragMath.Tidy(volume.Transform.InverseTransformPoint(frame.ToWorld(Center)));
                    if (DragMath.IsFinite(center)) volume.Center = center;
                }
                if (Kind == ShapeKind.Box) volume.Size = Size;
                else if (volume.Radius != radius) volume.Radius = radius;
                if (Kind == ShapeKind.Capsule && Size.Y != current.Size.Y) volume.Height = Size.Y;
                break;
        }
    }

    private void ApplySize(Collider target, float radius)
    {
        switch (target)
        {
            case BoxCollider box: box.Size = Size; break;
            case SphereCollider sphere: sphere.Radius = radius; break;
            case CapsuleCollider capsule:
                if (capsule.Radius != radius) capsule.Radius = radius;
                if (capsule.Height != Size.Y) capsule.Height = Size.Y;
                break;
            case CylinderCollider cylinder:
                if (cylinder.Radius != radius) cylinder.Radius = radius;
                if (cylinder.Height != Size.Y) cylinder.Height = Size.Y;
                break;
            case ConeCollider cone:
                if (cone.Radius != radius) cone.Radius = radius;
                if (cone.Height != Size.Y) cone.Height = Size.Y;
                break;
        }
    }
}
