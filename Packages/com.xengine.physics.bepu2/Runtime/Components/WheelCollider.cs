// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// A raycast-vehicle wheel. Ground contact is a grid of downward rays across the wheel face, riding over
/// bumps/kerbs; the ray distances are analytic so the contact is stable. Suspension is a spring/damper
/// tuned from a natural frequency, grip uses a saturating slip model clamped to a friction circle, and a
/// fully compressed wheel depenetrates out of the surface.
///
/// The wheel applies forces to the parent <see cref="Rigidbody3D"/>; it does not add a collision
/// shape of its own. Place the wheel GameObject so its position marks the top of the suspension
/// travel; the wheel hangs below along -up.
/// </summary>
/// <remarks>
/// The rays hit every solid collider but those of the wheel's own rigidbody, whatever its layer. The ground can be a
/// moving body; a dynamic one is pushed back. A vehicle that stands still, on a slope with its brakes on, stays where it
/// is and falls asleep like any other body. It wakes up when a torque, the steering or something around a wheel changes.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Wheel Collider")]
[LabelText("Wheel Collider (Bepu2)")]
[ComponentIcon("\uf5e4")] // CarSide
public sealed partial class WheelCollider : MonoBehaviour
{
    // Geometry
    [SerializeField] private float radius = 0.35f;
    [SerializeField] private float width = 0.25f;
    [SerializeField] private float camber = 0.0f; // wheel tilt in degrees about the forward axis (auto-mirrored per side)

    // Ground detection (raycast grid)
    [SerializeField] private int forwardRayCount = 9; // rays along the wheel length (odd keeps a centre ray)
    [SerializeField] private int sideRayCount = 3;    // raycast grid: scan planes across the wheel width
    [SerializeField] private bool depenetrate = true; // push out of objects when the suspension bottoms out

    // Suspension
    [SerializeField] private float suspensionDistance = 0.3f;
    [SerializeField] private float suspensionFrequency = 2.0f;    // Hz, higher = stiffer
    [SerializeField] private float suspensionDampingRatio = 0.5f; // 1 = critically damped
    [SerializeField] private float sprungMass = 0.0f;            // 0 = auto (body mass / wheel count)

    // Friction (friction-circle)
    [SerializeField] private float forwardFriction = 1.6f;       // longitudinal grip coefficient
    [SerializeField] private float sidewaysFriction = 1.8f;      // lateral grip coefficient
    [SerializeField] private float gripSaturationSpeed = 4.0f;   // slip speed (m/s) at which grip saturates
    [SerializeField] private float dragTorque = 30.0f;          // rolling resistance (N*m) so the wheel/car comes to rest

    // Wheel spin
    [SerializeField] private float wheelMass = 15.0f;            // for spin inertia I = 0.5*m*r^2

    /// <summary>Steering angle in radians (rotation about the suspension axis). Set by a controller.</summary>
    public float SteerAngle;

    /// <summary>Drive torque in N*m applied to the wheel spin this step. Set by a controller each frame.</summary>
    public float MotorTorque;

    /// <summary>Brake torque in N*m opposing the wheel spin this step. Set by a controller each frame.</summary>
    public float BrakeTorque;

    /// <summary>Optional visual wheel transform. When set it is placed at the wheel centre and rotated
    /// for steering (about the suspension axis) and spin (about the axle) each frame. Keep this separate
    /// from the WheelCollider's own GameObject, which marks the fixed suspension mount used by physics.</summary>
    /// <remarks>
    /// The serialized field keeps its lowercase name for asset compatibility; <see cref="VisualTransform"/>
    /// is its PascalCase accessor.
    /// </remarks>
    public Transform? visualTransform;

    /// <summary>PascalCase accessor for <see cref="visualTransform"/>.</summary>
    public Transform? VisualTransform
    {
        get => visualTransform;
        set => visualTransform = value;
    }

    // ---- Configuration ---------------------------------------------------------------------------

    public float Radius { get => radius; set => radius = Maths.Max(0.01f, value); }
    public float Width { get => width; set => width = Maths.Max(0.01f, value); }
    /// <summary>Wheel camber in degrees (tilt about the forward axis). Auto-mirrored for left/right wheels.</summary>
    public float Camber { get => camber; set => camber = value; }
    /// <summary>Raycast grid: number of rays along the wheel length. Odd keeps a centre ray.</summary>
    public int ForwardRayCount { get => forwardRayCount; set => forwardRayCount = Maths.Max(1, value); }
    /// <summary>Raycast grid: number of scan planes across the wheel width.</summary>
    public int SideRayCount { get => sideRayCount; set => sideRayCount = Maths.Max(1, value); }
    /// <summary>Push the wheel (and chassis) out along the contact normal when the suspension bottoms out against an object.</summary>
    public bool Depenetrate { get => depenetrate; set => depenetrate = value; }
    public float SuspensionDistance { get => suspensionDistance; set => suspensionDistance = Maths.Max(0.0f, value); }
    public float SuspensionFrequency { get => suspensionFrequency; set => suspensionFrequency = Maths.Max(0.1f, value); }
    public float SuspensionDampingRatio { get => suspensionDampingRatio; set => suspensionDampingRatio = Maths.Max(0.0f, value); }
    /// <summary>Sprung mass (kg) this wheel supports. 0 = auto-estimate from the body mass and wheel count.</summary>
    public float SprungMass { get => sprungMass; set => sprungMass = Maths.Max(0.0f, value); }
    public float ForwardFriction { get => forwardFriction; set => forwardFriction = Maths.Max(0.0f, value); }
    public float SidewaysFriction { get => sidewaysFriction; set => sidewaysFriction = Maths.Max(0.0f, value); }
    public float GripSaturationSpeed { get => gripSaturationSpeed; set => gripSaturationSpeed = Maths.Max(0.1f, value); }
    /// <summary>Rolling resistance torque (N*m). Brakes the wheel toward rest so the car doesn't coast on perturbations.</summary>
    public float DragTorque { get => dragTorque; set => dragTorque = Maths.Max(0.0f, value); }
    public float WheelMass { get => wheelMass; set => wheelMass = Maths.Max(0.01f, value); }

    // The inspector writes the backing fields directly (bypassing the property setters), so clamp
    // them here to keep inspector-entered values valid. The properties still validate scripting use.
    public override void OnValidate()
    {
        radius = Maths.Max(0.01f, radius);
        width = Maths.Max(0.01f, width);
        forwardRayCount = Maths.Max(1, forwardRayCount);
        sideRayCount = Maths.Max(1, sideRayCount);
        suspensionDistance = Maths.Max(0.0f, suspensionDistance);
        suspensionFrequency = Maths.Max(0.1f, suspensionFrequency);
        suspensionDampingRatio = Maths.Max(0.0f, suspensionDampingRatio);
        sprungMass = Maths.Max(0.0f, sprungMass);
        forwardFriction = Maths.Max(0.0f, forwardFriction);
        sidewaysFriction = Maths.Max(0.0f, sidewaysFriction);
        gripSaturationSpeed = Maths.Max(0.1f, gripSaturationSpeed);
        dragTorque = Maths.Max(0.0f, dragTorque);
        wheelMass = Maths.Max(0.01f, wheelMass);
    }

    // ---- State -----------------------------------------------------------------------------------

    private bool _isEnabled, _isCounted;

    private bool _isGrounded;
    private float _compression;        // of the suspension, 0..suspensionDistance
    private float _side = 1.0f;        // +1 right, -1 left; mirrors camber so a single angle works on both sides
    private float _angularVelocity;    // wheel spin (rad/s)
    private float _rotation;           // accumulated spin (rad), for visuals
    private NVector3 _contactPoint, _contactNormal = NVector3.UnitY;

    /// <summary>Whether the wheel touched the ground in the last step.</summary>
    public bool IsGrounded => _isGrounded;

    /// <summary>How far the suspension is compressed, from 0 to 1.</summary>
    public float SuspensionCompression => suspensionDistance > 0 ? _compression / suspensionDistance : 0;

    /// <summary>Spin of the wheel in radians per second, positive when it rolls forward.</summary>
    public float AngularVelocity => _angularVelocity;

    /// <summary>Angle the wheel has turned in total, in radians.</summary>
    public float WheelRotation => _rotation;

    /// <summary>Where the wheel touched the ground last, in world space.</summary>
    public Float3 ContactPoint => _contactPoint.ToEngine();

    /// <summary>Normal of the ground where the wheel touched it last.</summary>
    public Float3 ContactNormal => _contactNormal.ToEngine();

    // ---- Lifetime --------------------------------------------------------------------------------

    public override void OnEnable()
    {
        _isEnabled = true;
        _isCounted = false; // recount on the first physics step, once all sibling wheels exist
        Recalculate();
        if (_body is { IsRegistered: true }) _body.WakeUp();
        if (_body is null) Debug.LogError("WheelCollider requires a Rigidbody3D on a parent GameObject.");
    }

    public override void OnDisable()
    {
        _isEnabled = _isResting = false;
        // A sleeping body does not notice that it stands on one wheel less.
        if (_isGrounded && _body is { IsRegistered: true }) _body.WakeUp();
        LoseGround();
        if (_world is null) return;
        _world.PreStep -= OnPreStep;
        _world.PreSubStep -= OnPreSubStep;
        _world = null;
    }

    /// <summary>Re-resolves the rigidbody and counts sibling wheels (for auto sprung-mass). Call after
    /// adding/removing wheels on the vehicle.</summary>
    public void Recalculate()
    {
        _body = GetComponentInParent<Rigidbody3D>();
        if (_body is null) return;

        // Not those of a trailer below it.
        _wheels = [.. _body.GameObject.GetComponentsInChildren<WheelCollider>()];
        _wheels = Array.FindAll(_wheels, wheel => ReferenceEquals(wheel.GetComponentInParent<Rigidbody3D>(), _body));

        if (!_isEnabled) return;
        // The forces of a wheel depend on what the substep before did to the velocity.
        _body.IntegrateInSubsteps = true;
        if (_world is not null) return;
        _world = PhysicsWorld.Of(GameObject.Scene!);
        _world.PreStep += OnPreStep;       // ground and suspension constants, once per step
        _world.PreSubStep += OnPreSubStep; // suspension, friction and spin
    }

    public override void Update()
    {
        if (visualTransform == null) return;

        // The mount transform (this GameObject) gives the base wheel frame: up = suspension axis,
        // right = axle. Steer rotates about the suspension axis, camber tilts about forward, spin about the axle.
        Quaternion steer = Quaternion.AxisAngle(Float3.UnitY, SteerAngle);
        Quaternion tilt = Quaternion.AxisAngle(Float3.UnitZ, CamberRadians);
        Quaternion spin = Quaternion.AxisAngle(Float3.UnitX, _rotation);
        visualTransform.Rotation = Transform.Rotation * steer * tilt * spin;
        visualTransform.Position = GetWheelCenter();
    }

    /// <summary>The current world-space wheel centre (accounts for suspension compression).</summary>
    public Float3 GetWheelCenter() => Transform.Position - Transform.Up * (suspensionDistance - _compression);

    private float CamberRadians => camber * (Maths.PI / 180.0f) * _side;

    // ---- Gizmos ----------------------------------------------------------------------------------

    public override void DrawGizmosSelected()
    {
        Float3 center = GetWheelCenter();
        Float3 up = Transform.Up;

        // Wheel frame: steered forward + axle, and a radial basis (r1, r2) in the roll plane.
        Float3 r1 = Float3.Normalize(Quaternion.AxisAngle(up, SteerAngle) * Transform.Forward);
        Float3 axle = Quaternion.AxisAngle(r1, CamberRadians) * Float3.Normalize(Float3.Cross(up, r1));
        Float3 r2 = Float3.Normalize(Float3.Cross(axle, r1));

        float halfWidth = width * 0.5f;
        Float3 left = center + axle * halfWidth;
        Float3 right = center - axle * halfWidth;

        Color color = _isGrounded ? new Color(0f, 1f, 0f, 1f) : new Color(1f, 0.5f, 0f, 1f);

        Debug.DrawWireCircle(left, axle, radius, color, 24);
        Debug.DrawWireCircle(right, axle, radius, color, 24);

        // Spinning spokes (one red) so the wheel's spin is visible. If they don't turn, it isn't spinning.
        for (int i = 0; i < 4; i++)
        {
            float angle = i * (Maths.PI * 0.5f) + _rotation;
            Float3 spoke = (r1 * Maths.Cos(angle) + r2 * Maths.Sin(angle)) * radius;
            Color spokeColor = i == 0 ? new Color(1f, 0f, 0f, 1f) : color;
            Debug.DrawLine(left + spoke, right + spoke, spokeColor);
            Debug.DrawLine(center, center + spoke, spokeColor);
        }

        // Suspension travel line (yellow).
        Debug.DrawLine(Transform.Position, Transform.Position - up * suspensionDistance, new Color(1f, 1f, 0f, 1f));

        if (!_isGrounded) return;
        Float3 contact = ContactPoint, forward = _planeForward.ToEngine(), sideways = _planeLeft.ToEngine();
        DrawCross(contact, 0.06f, new Color(1f, 1f, 1f, 1f));                                                 // contact point (white)
        Debug.DrawLine(contact, contact + ContactNormal * 0.3f, new Color(0f, 0.8f, 1f, 1f));                 // normal (cyan)
        Debug.DrawLine(contact, contact + forward * 0.4f, new Color(0.2f, 0.4f, 1f, 1f));                     // roll dir (blue)
        Debug.DrawLine(contact, contact + sideways * 0.3f, new Color(1f, 0f, 1f, 1f));                        // lateral (magenta)
        Debug.DrawLine(contact, contact + forward * (_forwardForce * 0.002f), new Color(1f, 1f, 0f, 1f));     // long force (yellow)
        Debug.DrawLine(contact, contact + sideways * (_sidewaysForce * 0.002f), new Color(1f, 0.5f, 0f, 1f)); // lat force (orange)
    }

    private static void DrawCross(Float3 p, float s, Color c)
    {
        Debug.DrawLine(p - new Float3(s, 0, 0), p + new Float3(s, 0, 0), c);
        Debug.DrawLine(p - new Float3(0, s, 0), p + new Float3(0, s, 0), c);
        Debug.DrawLine(p - new Float3(0, 0, s), p + new Float3(0, 0, s), c);
    }
}
