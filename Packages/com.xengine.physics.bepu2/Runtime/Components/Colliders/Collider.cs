// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;

using BepuPhysics;
using BepuPhysics.Collidables;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Base class of everything a <see cref="Rigidbody3D"/> or a query can hit. A collider belongs to the nearest enabled
/// rigidbody on its object or above it, and is static geometry without one.
/// </summary>
[ComponentIcon("\uf1b2")] // Cube subclasses override with their specific shape
public abstract class Collider : MonoBehaviour
{
    /// <summary>
    /// Smallest dimension a collider is allowed to have. Clamping happens on the serialized field rather than only
    /// where the shape is built, so the number shown, the gizmo drawn and the shape simulated are the same size.
    /// </summary>
    protected const float MinExtent = 0.01f;

    /// <summary>Raises a dimension to <see cref="MinExtent"/> if it is smaller.</summary>
    protected static float ClampExtent(float value) => value >= MinExtent ? value : MinExtent;

    /// <summary>Raises each component of a dimension to <see cref="MinExtent"/>.</summary>
    protected static Float3 ClampExtent(Float3 value)
        => new(ClampExtent(value.X), ClampExtent(value.Y), ClampExtent(value.Z));

    /// <summary>Smallest magnitude a transform-scale axis may contribute to a collider shape.</summary>
    protected const float MinScale = 1e-4f;

    /// <summary>
    /// Clamps the magnitude of one transform-scale axis rather than its value, so a mirrored (negative)
    /// axis stays mirrored instead of flipping to a tiny positive one, and a zero axis degrades to the
    /// minimum instead of producing a degenerate shape.
    /// </summary>
    protected static float ClampScale(float value)
        => value <= -MinScale || value >= MinScale ? value : value < 0.0f ? -MinScale : MinScale;

    /// <summary>Applies <see cref="ClampScale(float)"/> to each component of the transform scale.</summary>
    protected static Float3 ClampScale(Float3 scale)
        => new(ClampScale(scale.X), ClampScale(scale.Y), ClampScale(scale.Z));

    /// <summary>Offset of the shape from the object, in the object's own scale. Turned by <see cref="Rotation"/>.</summary>
    public Float3 Center;

    /// <summary>Rotation of the shape relative to the object, as Euler angles in degrees.</summary>
    public Float3 Rotation;

    /// <summary>
    /// Scene-view wire colour: cyan for triggers, green for solid colliders.
    /// </summary>
    protected internal Color GizmoColor => IsTrigger ? Color.Cyan : Color.Green;

    [SerializeField] private bool isTrigger;

    /// <summary>
    /// When true the collider reports overlaps but generates no contacts, so nothing collides with
    /// it physically.
    /// </summary>
    public bool IsTrigger
    {
        get => isTrigger;
        set
        {
            if (isTrigger == value)
                return;
            isTrigger = value;
            SyncBindings();
        }
    }

    [SerializeField] private AssetRef<PhysicsMaterial> sharedMaterial;

    /// <summary>
    /// Friction and bounciness for this collider's surface, shared across all instances, or null to inherit.
    /// </summary>
    /// <remarks>
    /// With no material the collider falls back to the world's default material, and failing that to
    /// its <see cref="Rigidbody3D"/>'s own friction and restitution. That layering is what lets a body
    /// set one surface for all its colliders and have an individual collider override it — a metal
    /// crate with one rubber face.
    /// <para>
    /// Assigning another material and editing the material's values both count from the next step, also for contacts
    /// that exist already. Neither wakes a sleeping body: call <see cref="Rigidbody3D.WakeUp"/> if it has to react.
    /// </para>
    /// </remarks>
    public PhysicsMaterial? SharedMaterial
    {
        get => sharedMaterial.Res;
        set
        {
            sharedMaterial = new AssetRef<PhysicsMaterial>(value);
            AssignSurface();
        }
    }

    [SerializeField] private float sweepVelocityThreshold;

    /// <summary>
    /// Relative speed from which a <see cref="CollisionDetectionMode.ContinuousSpeculative"/> body predicts contacts
    /// with this collider as far ahead as it moves, or 0 to use the world's
    /// <see cref="PhysicsWorld.SweepVelocityThreshold"/>.
    /// </summary>
    /// <remarks>
    /// Set this on the collider that is easy to tunnel through — a thin wall, a floorboard — rather than lowering the
    /// world value. A pair uses the lower of the two colliders' thresholds.
    /// </remarks>
    public float SweepVelocityThreshold
    {
        get => sweepVelocityThreshold;
        set
        {
            sweepVelocityThreshold = value > 0f ? value : 0f;
            SyncBindings();
        }
    }

    private ColliderBinding? _binding;
    private Rigidbody3D? _attachedRigidbody;
    private PhysicsWorld? _world;
    private uint _lastTransformVersion;

    /// <summary>Position in the world's list of colliders.</summary>
    internal int WorldIndex { get; set; } = -1;

    /// <summary>Whether the component is enabled and part of a living world.</summary>
    internal bool IsRegistered => _binding is { Registered: true } && _world is { IsAlive: true };

    /// <summary>What the simulation knows about this collider. The same object for as long as it stays in one scene.</summary>
    internal ColliderBinding Binding => _binding ??= new ColliderBinding(this);

    /// <summary>The world the collider is in, or null while it is disabled.</summary>
    internal PhysicsWorld? World => IsRegistered ? _world : null;

    /// <summary>Whether the collider is geometry that no moving body carries.</summary>
    private bool IsStatic => _attachedRigidbody is not { MotionType: not MotionType.Static };

    protected Rigidbody3D? RigidBody => GetComponentInParent<Rigidbody3D>();

    /// <summary>
    /// The <see cref="Rigidbody3D"/> this collider belongs to, or null when it is static geometry.
    /// </summary>
    public Rigidbody3D? AttachedRigidbody => _attachedRigidbody;

    /// <summary>
    /// The world-space axis-aligned bounding box enclosing this collider.
    /// </summary>
    /// <remarks>
    /// Empty (a degenerate box at the origin) while the collider is not registered with a physics
    /// world, since it has no shapes to bound until then.
    /// </remarks>
    public AABB Bounds
    {
        get
        {
            if (!IsRegistered || !_world!.EnsureQueryReady()) return new AABB(Float3.Zero, Float3.Zero);

            NVector3 min = new(float.MaxValue), max = new(float.MinValue);
            for (int i = 0; _world.TryGetPart(Binding, ref i, out TypedIndex shape, out RigidPose pose); i++)
            {
                _world.Simulation.Shapes.UpdateBounds(pose, shape, out BepuUtilities.BoundingBox box);
                min = NVector3.Min(min, box.Min);
                max = NVector3.Max(max, box.Max);
            }
            return min.X > max.X ? new AABB(Float3.Zero, Float3.Zero) : new AABB(min.ToEngine(), max.ToEngine());
        }
    }

    /// <summary>
    /// Returns true if this collider currently takes part in the simulation, on a rigidbody or as static geometry.
    /// </summary>
    public bool IsClaimed => IsRegistered;

    /// <summary>
    /// Describes the shapes of this collider, before the scale of the object. Several shapes, for example
    /// <see cref="TransformedShape"/>s, act as one collider. Null or empty for no shape.
    /// </summary>
    /// <remarks>
    /// Called when the collider is enabled, changed or scaled. Call <see cref="OnValidate"/> after changing something the
    /// result depends on.
    /// </remarks>
    public abstract RigidBodyShape[]? CreateShapes();

    /// <summary>
    /// The shapes of this collider placed and scaled the way the simulation uses them: relative to the rigidbody, or
    /// in the world without one.
    /// </summary>
    public RigidBodyShape[]? CreateTransformedShapes()
    {
        RigidBodyShape[]? shapes = CreateShapes();
        if (shapes == null) return null;

        Rigidbody3D? body = _attachedRigidbody ?? FindBody(except: null);
        ShapePlacement placement = body is not null ? GetPlacementInBody(body) : GetWorldPlacement();
        var result = new RigidBodyShape[shapes.Length];
        for (int i = 0; i < shapes.Length; i++)
            result[i] = new TransformedShape(shapes[i], placement.Position.ToEngine(), placement.Orientation.ToEngine(), placement.Scale.ToEngine());
        return result;
    }

    // ---- Attachment ------------------------------------------------------------------------------

    public override void OnEnable()
    {
        if (IsRegistered) return;
        PhysicsWorld world = PhysicsWorld.Of(GameObject.Scene!);
        // In another scene it starts anew: the old world may still have to clean up what the binding stands for there.
        if (_world is not null && !ReferenceEquals(world, _world)) _binding = null;
        _world = world;
        Binding.Registered = true;
        Binding.Registration++;
        _world.RegisterCollider(this);
        Attach();
    }

    public override void OnDisable()
    {
        if (_binding is null) return;
        if (!IsRegistered)
        {
            _binding.Registered = false;
            _attachedRigidbody = null;
            return;
        }

        Binding.Registered = false;
        LeaveBody();
        _world!.MarkStaticChanged(Binding, StaticChange.Remove);
        _world.UnregisterCollider(this);
    }

    /// <summary>The world ended or was cleared: everything that pointed into it is gone.</summary>
    internal void OnWorldGone()
    {
        ColliderBinding binding = Binding;
        binding.Registered = false;
        binding.Rigidbody = null;
        binding.BodyId = 0;
        binding.Static = new StaticHandle(-1);
        binding.StaticShape = default;
        binding.PendingStaticChange = StaticChange.None;
        binding.SurfaceUser = null;
        _attachedRigidbody = null;
        _world = null;
        WorldIndex = -1;
    }

    /// <summary>
    /// Finds the rigidbody the collider belongs to now and moves it there. Called when it is enabled, when a rigidbody
    /// around it comes or goes, and when it changes its place in the hierarchy.
    /// </summary>
    /// <param name="except">A rigidbody that is about to go and therefore does not count.</param>
    internal void Attach(Rigidbody3D? except = null)
    {
        Rigidbody3D? body = FindBody(except);
        if (!ReferenceEquals(body, _attachedRigidbody) || body is not { MotionType: not MotionType.Static })
        {
            // Pairs remember the bodies they began with, whose scripts get the events. With another one they begin anew.
            if (!ReferenceEquals(body, _attachedRigidbody)) Binding.Registration++;
            LeaveBody();
            _attachedRigidbody = body;
            Binding.Rigidbody = body;
            Binding.BodyId = body?.InstanceID ?? 0;
            body?.AddCollider(this);
            _world!.MarkStaticChanged(Binding, IsStatic ? StaticChange.Shape : StaticChange.Remove);
        }
        _lastTransformVersion = ComputeTransformVersion();
        Binding.Layer = GameObject.LayerIndex;
        Binding.IsTrigger = isTrigger;
        Binding.SweepVelocityThreshold = sweepVelocityThreshold;
        Binding.Listeners = FindListeners();
        AssignSurface();
    }

    private void LeaveBody()
    {
        if (_attachedRigidbody is null) return;
        _attachedRigidbody.RemoveCollider(this);
        _attachedRigidbody = null;
        Binding.Rigidbody = null;
        Binding.BodyId = 0;
    }

    /// <summary>
    /// The nearest enabled rigidbody. One that is enabled but has not run its OnEnable yet counts, so it does not
    /// matter in which order a scene enables its components.
    /// </summary>
    private Rigidbody3D? FindBody(Rigidbody3D? except)
    {
        for (GameObject? current = GameObject; current is { IsDisposed: false }; current = current.Parent)
        {
            Rigidbody3D? body = current.GetComponent<Rigidbody3D>();
            if (body is { IsDisposed: false, EnabledInHierarchy: true } && !ReferenceEquals(body, except)) return body;
        }
        return null;
    }

    /// <summary>
    /// A number that changes when this object moves relative to what carries it: its rigidbody, or the world. It also
    /// changes when the object gets another parent.
    /// </summary>
    private uint ComputeTransformVersion()
    {
        Transform? end = IsStatic ? null : _attachedRigidbody!.Transform;
        uint version = 17;
        for (Transform? current = Transform; current != end; current = current.Parent)
        {
            if (current == null) return 0; // the rigidbody is no longer above this object
            version = version * 31 + current.Version;
        }
        return version != 0 ? version : 1;
    }

    /// <summary>
    /// Notices what scripts did to the object since the last frame: moved it, gave it another parent or another layer.
    /// </summary>
    public override void Update()
    {
        if (!IsRegistered) return;

        uint version = ComputeTransformVersion();
        if (version != _lastTransformVersion)
        {
            if (!ReferenceEquals(FindBody(except: null), _attachedRigidbody))
            {
                Attach();
            }
            else
            {
                _lastTransformVersion = version;
                if (IsStatic) _world!.MarkStaticChanged(Binding, StaticChange.Pose);
                else _attachedRigidbody!.MarkShapeChanged();
            }
        }

        if (Binding.Layer != GameObject.LayerIndex) SyncBindings();
    }

    public override void OnValidate()
    {
        sweepVelocityThreshold = sweepVelocityThreshold > 0f ? sweepVelocityThreshold : 0f;
        if (!IsRegistered) return;
        SyncBindings();
        AssignSurface();
        MarkShapeChanged();
    }

    /// <summary>Has the simulation shape built again at the next opportunity.</summary>
    internal void MarkShapeChanged()
    {
        if (!IsRegistered) return;
        if (IsStatic) _world!.MarkStaticChanged(Binding, StaticChange.Shape);
        else _attachedRigidbody!.MarkShapeChanged();
    }

    /// <summary>Called by a rigidbody whose static colliders are affected by something it did.</summary>
    internal void MarkStaticChanged(StaticChange change)
    {
        if (!IsRegistered || (!IsStatic && change != StaticChange.Remove)) return;
        _world!.MarkStaticChanged(Binding, change);
        _lastTransformVersion = ComputeTransformVersion();
    }

    /// <summary>
    /// Pushes trigger state, layer, thresholds and listeners to the simulation without rebuilding the shape.
    /// </summary>
    internal void SyncBindings()
    {
        if (!IsRegistered) return;

        ColliderBinding binding = Binding;
        int layer = GameObject.LayerIndex;
        bool affectsContacts = binding.IsTrigger != isTrigger || binding.Layer != layer;
        binding.Layer = layer;
        binding.IsTrigger = isTrigger;
        binding.SweepVelocityThreshold = sweepVelocityThreshold;
        binding.Listeners = FindListeners();
        ApplyBinding(affectsContacts);
    }

    /// <summary>
    /// Tells the simulation that the binding changed. Pairs of sleeping bodies are not tested again by themselves, so
    /// whatever may now fall or be hit has to wake up.
    /// </summary>
    private void ApplyBinding(bool wake)
    {
        if (!IsStatic)
        {
            _attachedRigidbody!.SummarizeEntry();
            if (wake) _attachedRigidbody.WakeUp();
        }
        else if (wake)
        {
            _world!.MarkStaticChanged(Binding, StaticChange.WakeNeighbours);
        }
        else
        {
            _world!.SummarizeStatic(Binding);
        }
    }

    /// <summary>Resolves the material this collider uses now.</summary>
    internal void AssignSurface()
    {
        if (!IsRegistered) return;
        // A material that is still streaming would otherwise be missed for good.
        sharedMaterial.EnsureLoaded();
        _world!.AssignSurface(Binding, sharedMaterial.Res);
    }

    // ---- Listeners -------------------------------------------------------------------------------

    /// <summary>Looks again for scripts that want this collider's events.</summary>
    internal void RefreshListeners()
    {
        if (!IsRegistered) return;
        PhysicsCallbacks listeners = FindListeners();
        if (listeners == Binding.Listeners) return;
        Binding.Listeners = listeners;
        // A sleeping pair is not tested, so a script added to it would hear nothing until it moves.
        ApplyBinding(wake: true);
    }

    /// <summary>Refreshes the colliders whose events a component on <paramref name="target"/> would receive.</summary>
    internal static void RefreshListenersAround(GameObject target)
    {
        List<MonoBehaviour> components = target._components;
        for (int i = 0; i < components.Count; i++)
        {
            if (components[i] is Collider collider) collider.RefreshListeners();
            else if (components[i] is Rigidbody3D body)
                for (int j = 0; j < body.AttachedColliders.Count; j++)
                    body.AttachedColliders[j].RefreshListeners();
        }
    }

    /// <summary>
    /// Which callbacks are implemented by components that would receive this collider's events: those on its own
    /// GameObject, plus those on its rigidbody's GameObject when that differs. A pair without any is not recorded.
    /// </summary>
    private PhysicsCallbacks FindListeners()
    {
        PhysicsCallbacks listeners = CollectListeners(GameObject);
        if (_attachedRigidbody is null) return listeners;

        if (_attachedRigidbody.HasCollideSubscribers) listeners |= PhysicsCallbacks.CollisionEnter | PhysicsCallbacks.CollisionExit;
        GameObject owner = _attachedRigidbody.GameObject;
        if (owner is not null && !ReferenceEquals(owner, GameObject)) listeners |= CollectListeners(owner);
        return listeners;
    }

    private static PhysicsCallbacks CollectListeners(GameObject target)
    {
        var listeners = PhysicsCallbacks.None;
        List<MonoBehaviour> components = target._components;
        for (int i = 0; i < components.Count; i++)
            if (components[i] is PhysicsBehaviour { IsDisposed: false } component)
                listeners |= component.Callbacks;
        return listeners;
    }

    // ---- Placement -------------------------------------------------------------------------------

    /// <summary>
    /// Where the shape goes in the space of a rigidbody. Follows the hierarchy in between instead of taking the
    /// difference of two world poses, which would lose precision far from the origin.
    /// </summary>
    internal ShapePlacement GetPlacementInBody(Rigidbody3D body)
    {
        NVector3 scale = ClampScale(Transform.LossyScale).ToNumerics();
        NVector3 position = NVector3.Zero;
        Quaternion rotation = Quaternion.Identity;
        for (Transform? current = Transform; current != null && current != body.Transform; current = current.Parent)
        {
            position = (current.LocalRotation * (current.LocalScale * position.ToEngine()) + current.LocalPosition).ToNumerics();
            rotation = current.LocalRotation * rotation;
        }
        // The loop placed this object's origin in the unscaled frame of the rigidbody.
        position *= body.Transform.LossyScale.ToNumerics();

        NQuaternion orientation = (rotation * Quaternion.FromEuler(Rotation)).ToNumerics();
        position += BepuMath.Rotate(orientation, scale * Center.ToNumerics());
        return new ShapePlacement(position, orientation, scale);
    }

    private ShapePlacement GetWorldPlacement()
    {
        NVector3 scale = ClampScale(Transform.LossyScale).ToNumerics();
        NQuaternion orientation = (Transform.Rotation * Quaternion.FromEuler(Rotation)).ToNumerics();
        NVector3 position = Transform.Position.ToNumerics() + BepuMath.Rotate(orientation, scale * Center.ToNumerics());
        return new ShapePlacement(position, orientation, scale);
    }

    /// <summary>
    /// Where the shape goes in the world as static geometry. Placed from the rigidbody if there is one, like the parts
    /// of a moving body.
    /// </summary>
    internal ShapePlacement GetStaticPlacement()
    {
        if (_attachedRigidbody is null) return GetWorldPlacement();

        ShapePlacement local = GetPlacementInBody(_attachedRigidbody);
        RigidPose pose = _attachedRigidbody.PoseNow;
        return new ShapePlacement(pose.Position + BepuMath.Rotate(pose.Orientation, local.Position),
            BepuMath.Compose(pose.Orientation, local.Orientation), local.Scale);
    }
}
