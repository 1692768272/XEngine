// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// A non-solid sensor volume. It does not collide with or push anything; instead it queries the physics
/// world each fixed step for overlapping rigidbodies and raises enter/stay/exit events. Use it for pickups,
/// checkpoints, damage zones, detectors, and similar gameplay triggers.
/// </summary>
/// <remarks>
/// Only colliders of a <see cref="Rigidbody3D"/> are reported, not other static geometry and not a
/// <see cref="CharacterController"/> without a rigidbody. The rigidbody the volume itself is attached to does not count.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Trigger Volume")]
[LabelText("Trigger Volume (Bepu2)")]
[ComponentIcon("\uf0c8")] // Square (region)
public sealed class TriggerVolume : MonoBehaviour, IOverlapListener<Rigidbody3D>
{
    [SerializeField] private TriggerShape shape = TriggerShape.Box;

    /// <summary>Local-space offset of the volume from the GameObject's origin.</summary>
    public Float3 Center = Float3.Zero;

    /// <summary>Box full extents (width, height, depth). Used when <see cref="Shape"/> is Box.</summary>
    public Float3 Size = Float3.One;

    /// <summary>Radius. Used when <see cref="Shape"/> is Sphere or Capsule.</summary>
    public float Radius = 0.5f;

    /// <summary>Capsule total height along the local up axis. Used when <see cref="Shape"/> is Capsule.</summary>
    public float Height = 2.0f;

    /// <summary>Which layers the volume detects.</summary>
    public LayerMask LayerMask = LayerMask.Everything;

    /// <summary>The form of the volume.</summary>
    public TriggerShape Shape { get => shape; set => shape = value; }

    /// <summary>Raised once when a rigidbody first enters the volume.</summary>
    public event Action<Rigidbody3D>? Entered;

    /// <summary>Raised every fixed step for each rigidbody that was inside the volume already.</summary>
    public event Action<Rigidbody3D>? Staying;

    /// <summary>
    /// Raised once when a rigidbody leaves the volume, is destroyed while inside, or the volume is disabled.
    /// </summary>
    public event Action<Rigidbody3D>? Exited;

    private readonly List<ShapeCastHit> _hits = [];
    private readonly OverlapTracker<Rigidbody3D> _overlaps = new();

    /// <summary>The rigidbodies currently inside the volume.</summary>
    public IReadOnlyCollection<Rigidbody3D> Overlapping => _overlaps.Current;

    public override void FixedUpdate()
    {
        FindOverlaps(PhysicsWorld.Of(GameObject.Scene!));

        Rigidbody3D? self = GetComponentInParent<Rigidbody3D>();
        _overlaps.Begin();
        for (int i = 0; i < _hits.Count; i++)
        {
            Rigidbody3D? other = _hits[i].Rigidbody;
            if (other is not null && !ReferenceEquals(other, self)) _overlaps.Add(other);
        }
        _hits.Clear();
        _overlaps.Report(this);
    }

    public override void OnDisable() => _overlaps.Clear(this);

    void IOverlapListener<Rigidbody3D>.OnOverlap(PhysicsEventPhase phase, Rigidbody3D other)
    {
        // A throwing subscriber must not keep the others from hearing about the rest.
        try
        {
            switch (phase)
            {
                case PhysicsEventPhase.Enter: Entered?.Invoke(other); break;
                case PhysicsEventPhase.Stay: Staying?.Invoke(other); break;
                case PhysicsEventPhase.Exit: Exited?.Invoke(other); break;
            }
        }
        catch (Exception ex)
        {
            Debug.LogError($"[{Name}/{nameof(TriggerVolume)}] A subscriber of the {phase} event threw: {ex.Message}\n{ex.StackTrace}");
        }
    }

    private void FindOverlaps(PhysicsWorld world)
    {
        Float3 center = Transform.TransformPoint(Center);
        Float3 scale = Transform.LossyScale;
        switch (shape)
        {
            case TriggerShape.Sphere:
                world.OverlapSphere(center, Radius * MaxComponent(scale), _hits, LayerMask);
                break;

            case TriggerShape.Capsule:
                GetCapsule(center, scale, out Float3 top, out Float3 bottom, out float radius);
                world.OverlapCapsule(top, bottom, radius, _hits, LayerMask);
                break;

            default:
                // A mirrored object has a negative scale, but its volume is the same.
                Float3 size = Size * scale;
                world.OverlapBox(center, new Float3(Maths.Abs(size.X), Maths.Abs(size.Y), Maths.Abs(size.Z)), Transform.Rotation, _hits, LayerMask);
                break;
        }
    }

    private void GetCapsule(Float3 center, Float3 scale, out Float3 top, out Float3 bottom, out float radius)
    {
        radius = Radius * Maths.Max(Maths.Abs(scale.X), Maths.Abs(scale.Z));
        Float3 half = Transform.Up * Maths.Max(0.0f, Height * 0.5f * Maths.Abs(scale.Y) - radius);
        top = center + half;
        bottom = center - half;
    }

    private static float MaxComponent(Float3 v) => Maths.Max(Maths.Abs(v.X), Maths.Max(Maths.Abs(v.Y), Maths.Abs(v.Z)));

    public override void DrawGizmosSelected()
    {
        Color color = Overlapping.Count > 0 ? new Color(1f, 0.85f, 0f, 1f) : new Color(0f, 1f, 0.4f, 1f);
        Float3 center = Transform.TransformPoint(Center);
        Float3 scale = Transform.LossyScale;

        switch (shape)
        {
            case TriggerShape.Sphere:
                Debug.DrawWireSphere(center, Radius * MaxComponent(scale), color, 16);
                break;

            case TriggerShape.Capsule:
                GetCapsule(center, scale, out Float3 top, out Float3 bottom, out float radius);
                Debug.DrawWireSphere(top, radius, color, 12);
                Debug.DrawWireSphere(bottom, radius, color, 12);
                Float3 right = Transform.Right * radius;
                Float3 forward = Transform.Forward * radius;
                Debug.DrawLine(top + right, bottom + right, color);
                Debug.DrawLine(top - right, bottom - right, color);
                Debug.DrawLine(top + forward, bottom + forward, color);
                Debug.DrawLine(top - forward, bottom - forward, color);
                break;

            default:
                Debug.PushMatrix(Float4x4.CreateTRS(Transform.Position, Transform.Rotation, scale));
                Debug.DrawWireCube(Center, Size * 0.5f, color);
                Debug.PopMatrix();
                break;
        }
    }
}
