// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;

using XEngine.Runtime;
using XEngine.Vector;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// A character controller that handles collision detection and movement.
/// provides just the core functionality.
/// </summary>
/// <remarks>
/// The controller is not part of the simulation: it moves only in <see cref="Move"/>, stops at everything solid on its
/// layers and pushes nothing. Other bodies do not notice it unless its object has a collider too. The controller ignores
/// colliders on its own GameObject and below it. A platform that moves into the controller pushes it along at the next
/// move, and one that sinks below it is followed; sideways it is not carried.
/// <para>
/// The body that moves is an upright capsule for both shapes, because a flat bottom would catch on every edge.
/// </para>
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Character Controller")]
[LabelText("Character Controller (Bepu2)")]
[ComponentIcon("\uf70c")] // PersonRunning
public partial class CharacterController : MonoBehaviour, IOverlapListener<Collider>
{
    /// <summary>
    /// The shape type used for the character controller collision detection.
    /// </summary>
    public enum ColliderShape
    {
        Capsule,
        Cylinder
    }

    /// <summary>
    /// The shape that finds triggers and is drawn in the Scene view. The controller always moves like a capsule.
    /// </summary>
    public ColliderShape Shape = ColliderShape.Cylinder;

    /// <summary>Offset of the feet from the GameObject's origin, in world units and not rotated.</summary>
    public Float3 Center = Float3.Zero;

    public float Radius = 0.5f;

    /// <summary>Total height. Less than twice the radius makes the controller move like a ball of that height.</summary>
    public float Height = 1.8f;

    /// <summary>
    /// Distance the inner body keeps from everything, which is what keeps it from getting stuck. The shape as drawn stops
    /// exactly at a surface.
    /// </summary>
    public float SkinWidth = 0.02f;

    /// <summary>Collision layer mask used by movement sweeps, height/radius checks, and trigger queries.</summary>
    public LayerMask CollisionLayerMask = LayerMask.Everything;

    /// <summary>
    /// Maximum angle in degrees for a surface to be considered walkable (default: 55 degrees).
    /// Alias name: <see cref="SlopeLimit"/>.
    /// </summary>
    public float MaxSlopeAngle = 55.0f;

    /// <summary>Alias for <see cref="MaxSlopeAngle"/>.</summary>
    public float SlopeLimit
    {
        get => MaxSlopeAngle;
        set => MaxSlopeAngle = value;
    }

    /// <summary>
    /// Extra degrees allowed to *stay* grounded after already being supported, so that a slope right at the limit does
    /// not flicker between walkable and not.
    /// </summary>
    public float SlopeHysteresis = 5.0f;

    /// <summary>
    /// Distance to snap down to ground when walking off slopes (default: 0.5)
    /// </summary>
    public float SnapDownDistance = 0.5f;

    /// <summary>
    /// Maximum height the character can step up onto (default: 0.3).
    /// Alias name: <see cref="StepOffset"/>.
    /// </summary>
    public float StepSize = 0.3f;

    /// <summary>Alias for <see cref="StepSize"/>.</summary>
    public float StepOffset
    {
        get => StepSize;
        set => StepSize = value;
    }

    /// <summary>Moves smaller than this are ignored.</summary>
    public float MinMoveDistance = 0.001f;

    /// <summary>Which sides hit during the last <see cref="Move"/>.</summary>
    public CollisionFlags collisionFlags { get; private set; }

    /// <summary>
    /// Whether the character controller is currently grounded.
    /// </summary>
    public bool IsGrounded { get; private set; }

    private readonly OverlapTracker<Collider> _triggers = new();
    private readonly List<ShapeCastHit> _overlapHits = [];
    private readonly List<PhysicsBehaviour> _scripts = [];
    private float _simpleMoveVertical;

    // For the gizmos.
    private ShapeCastHit _lastGroundHit;
    private bool _hasFailedHeight;
    private float _failedHeight, _failedRadius;

    /// <summary>
    /// Moves with <paramref name="speed"/> * dt and applies gravity.
    /// Returns true when the controller hit the ground.
    /// </summary>
    public bool SimpleMove(Float3 speed)
    {
        float dt = Time.DeltaTime;
        if (IsGrounded && speed.Y <= 0f)
            _simpleMoveVertical = 0f;
        else if (GameObject.Scene is { } scene)
            _simpleMoveVertical += PhysicsWorld.Of(scene).Gravity.Y * dt;

        Move((speed + new Float3(0f, _simpleMoveVertical, 0f)) * dt);
        if (IsGrounded)
            _simpleMoveVertical = 0f;
        return IsGrounded || (collisionFlags & CollisionFlags.Below) != 0;
    }

    /// <summary>
    /// Attempts to set the height of the collider.
    /// Returns true if successful, false if the new size would collide with something.
    /// </summary>
    public bool TrySetHeight(float newHeight)
    {
        _hasFailedHeight = false;
        float minHeight = Shape == ColliderShape.Capsule ? Radius * 2 : 0.1f;
        if (!(newHeight > minHeight) || !float.IsFinite(newHeight)) return false;

        if (FitsAt(newHeight, Radius))
        {
            Height = newHeight;
            return true;
        }

        // Store failed attempt for debug visualization
        _hasFailedHeight = true;
        _failedHeight = newHeight;
        _failedRadius = Radius;
        return false;
    }

    /// <summary>
    /// Attempts to set the radius of the collider.
    /// Returns true if successful, false if the new size would collide with something.
    /// </summary>
    public bool TrySetRadius(float newRadius)
    {
        if (!(newRadius > 0) || !float.IsFinite(newRadius)) return false;
        if (Shape == ColliderShape.Capsule && newRadius * 2 >= Height) return false;
        if (!FitsAt(Height, newRadius)) return false;

        Radius = newRadius;
        return true;
    }

    /// <summary>Whether nothing solid is where the controller would be with this size.</summary>
    private bool FitsAt(float height, float radius)
    {
        if (GameObject.Scene is not { } scene) return true;
        PhysicsWorld world = PhysicsWorld.Of(scene);
        return !world.CheckFast(PlaceBody(world, Transform.Position.ToNumerics(), height, radius), CreateFilter(world, QueryTriggerInteraction.Ignore));
    }

    // ---- Triggers --------------------------------------------------------------------------------

    public override void OnDisable() => _triggers.Clear(this);

    void IOverlapListener<Collider>.OnOverlap(PhysicsEventPhase phase, Collider other)
    {
        GameObject.GetComponents(_scripts);
        for (int i = 0; i < _scripts.Count; i++)
            _scripts[i].RaiseTrigger(phase, other);
    }

    private void UpdateTriggers(PhysicsWorld world)
    {
        // Nobody would tell the scripts that a disabled controller left.
        if (!EnabledInHierarchy) return;

        _triggers.Begin();
        if (HasTriggerListeners())
        {
            NVector3 position = Transform.Position.ToNumerics();
            QueryFilter filter = CreateFilter(world, QueryTriggerInteraction.Collide);
            world.OverlapFast(Shape == ColliderShape.Capsule ? PlaceBody(world, position, Height, Radius) : PlaceCylinder(world, position), filter, _overlapHits);
            for (int i = 0; i < _overlapHits.Count; i++)
                if (_overlapHits[i].Collider.IsTrigger)
                    _triggers.Add(_overlapHits[i].Collider);
            _overlapHits.Clear();
        }
        _triggers.Report(this);
    }

    private bool HasTriggerListeners()
    {
        GameObject.GetComponents(_scripts);
        for (int i = 0; i < _scripts.Count; i++)
            if ((_scripts[i].Callbacks & PhysicsCallbacks.AnyTrigger) != 0)
                return true;
        return false;
    }

    // ---- Gizmos ----------------------------------------------------------------------------------

    public override void DrawGizmosSelected()
    {
        DrawShape(Height, Radius, Color.Cyan);
        _lastGroundHit.DrawGizmos();
        if (_hasFailedHeight) DrawShape(_failedHeight, _failedRadius, Color.Red);
    }

    private void DrawShape(float height, float radius, Color color)
    {
        Float3 feet = Transform.Position + Center;
        if (Shape == ColliderShape.Capsule)
            Debug.DrawWireCapsule(feet + new Float3(0, radius, 0), feet + new Float3(0, height - radius, 0), radius, color, 16);
        else
            Debug.DrawWireCylinder(feet + new Float3(0, height * 0.5f, 0), Quaternion.Identity, radius, height, color, 16);
    }
}
