// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;
using BepuPhysics.Collidables;

using BepuUtilities;

using XEngine.Runtime;
using XEngine.Vector;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

// The rays are cast once per step and the forces worked out in every substep from the velocity of that moment. Arms are
// relative to the origin of the vehicle, so during the substeps the contact travels with it.
//
// How the forces get into the simulation: a change of velocity from inside a substep moves the body before gravity gets
// hold of it, so a vehicle carried by impulses alone would come to rest at a small downward speed and too high. The force
// of the last step is therefore handed over as a force, which acts together with gravity, and the substeps only add the
// difference to what is needed now. That is nothing for a vehicle at rest.
public sealed partial class WheelCollider
{
    /// <summary>
    /// Below this part of <see cref="GripSaturationSpeed"/> a tyre learns what it has to hold against. The grip depends on
    /// the slip speed, and that alone lets every parked vehicle creep.
    /// </summary>
    private const float LearningRange = 0.5f;

    /// <summary>Seconds until the tyre knows it.</summary>
    private const float LearningTime = 0.1f;

    /// <summary>Below this speed (m/s) a tyre does not slip any more but stands.</summary>
    private const float StandingSpeed = 0.08f;

    /// <summary>How fast a standing tyre takes away what speed is left, per second.</summary>
    private const float StandingDamping = 20f;

    /// <summary>
    /// Strongest acceleration (m/s^2) that a wheel gives a body it stands on. More would press a light one through what it
    /// lies on.
    /// </summary>
    private const float MaximumGroundAcceleration = 500f;

    // Largest change of speed in one substep, as a part of the speed or of compression / dt, for a wheel that carries its
    // share of the mass. A pitching vehicle feels up to four times as much, and 4 is the limit for all of it together.
    private const float MaximumStiffness = 0.3f, MaximumDamping = 0.5f;

    private PhysicsWorld? _world; // set while subscribed to its steps
    private Rigidbody3D? _body, _ground;
    private WheelCollider[] _wheels = []; // all wheels of the vehicle, this one included

    // Of the contact, worked out once per step.
    private NVector3 _mountArm, _contactArm, _up, _planeForward, _planeLeft;
    private float _springStiffness, _damping, _maximumDamping, _carriedMass;

    // What acts through the whole step, and the sum over its substeps of what should have acted.
    private NVector3 _force, _torque, _forceSum, _torqueSum;
    private int _forceCount;

    // Of the last substep. The two forces are also for the gizmos.
    private NVector3 _slip;                       // speed of the contact over the ground
    private float _forwardForce, _sidewaysForce;  // of the tyre
    private NVector3 _reaction;                   // the part of it that holds against what pushes the vehicle
    private bool _isHolding;                      // whether brake and rolling resistance can stop the wheel

    private bool _isResting;
    private int _settings, _surroundings;

    private void LoseGround()
    {
        _isGrounded = _isHolding = false;
        _ground = null;
        _compression = 0.0f;
        _forwardForce = _sidewaysForce = 0.0f;
        _force = _torque = _forceSum = _torqueSum = NVector3.Zero;
        _forceCount = 0;
    }

    // ---- Once per step ---------------------------------------------------------------------------

    private void OnPreStep(float dt)
    {
        if (!_isCounted)
        {
            Recalculate();
            _isCounted = true;
        }
        if (_body is not { IsRegistered: true } body)
        {
            LoseGround();
            return;
        }

        // Wheel frame: suspension axis (up), steered forward, axle.
        GetMount(body, out NVector3 mount, out NQuaternion orientation);
        RigidPose pose = body.PoseNow;
        NVector3 up = BepuMath.Rotate(orientation, NVector3.UnitY);
        NVector3 forward = BepuMath.Rotate(NQuaternion.CreateFromAxisAngle(up, Finite(SteerAngle)), BepuMath.Rotate(orientation, NVector3.UnitZ));
        NVector3 axle = NVector3.Cross(up, forward);

        // Camber tilts the wheel (its axle) about the forward axis; the suspension axis stays vertical.
        // Mirror it per side so one positive angle leans the tops of both wheels the same way.
        _side = NVector3.Dot(mount - pose.Position, axle) >= 0.0f ? 1.0f : -1.0f;
        if (camber != 0.0f) axle = BepuMath.Rotate(NQuaternion.CreateFromAxisAngle(forward, CamberRadians), axle);

        if (StaysAtRest(body, mount, up, forward, axle)) return;

        Rigidbody3D? lastGround = _ground;
        float lastCompression = _compression;
        if (!FindGround(body, mount, up, forward, axle, out float compression))
        {
            // The body fell asleep in the very step the ground went away.
            if (_isGrounded) body.WakeUp();
            LoseGround();
            return;
        }

        _isGrounded = true;
        _compression = Maths.Clamp(compression, 0.0f, suspensionDistance);
        if (_isResting && Maths.Abs(_compression - lastCompression) > 1e-3f) body.WakeUp();
        _up = up;
        _mountArm = mount - pose.Position;
        _contactArm = _contactPoint - pose.Position;

        // The spring/damper forces themselves are evaluated per substep so the suspension is integrated at the same
        // rate as the body.
        _carriedMass = sprungMass > 0.0f ? sprungMass : body.Mass / _wheels.Length;
        float omega = 2.0f * Maths.PI * suspensionFrequency;
        // A suspension that swings through within a substep would throw the vehicle into the air. It gets softer instead.
        float substep = dt / _world!.SubstepCount;
        _springStiffness = _carriedMass * Maths.Min(omega * omega, MaximumStiffness / (substep * substep));
        _damping = _carriedMass * Maths.Min(2.0f * suspensionDampingRatio * omega, MaximumDamping / substep);
        _maximumDamping = _springStiffness * suspensionDistance;

        // Friction-plane basis (perpendicular to the contact normal).
        NVector3 inPlane = forward - _contactNormal * NVector3.Dot(forward, _contactNormal);
        _planeForward = inPlane.LengthSquared() < 1e-8f ? forward : NVector3.Normalize(inPlane);
        _planeLeft = NVector3.Normalize(NVector3.Cross(_contactNormal, _planeForward));

        ShareActivity(body, lastGround);

        // Suspension bottomed out and the wheel is inside the surface: push it back out.
        float penetration = compression - suspensionDistance;
        if (depenetrate && penetration > 0.0f) PushOut(body, penetration, dt);
        Carry(body);
    }

    /// <summary>Has the mean force of the last step act through the coming one, on the vehicle and against the ground.</summary>
    private void Carry(Rigidbody3D body)
    {
        float scale = _forceCount > 0 ? 1.0f / _forceCount : 0.0f;
        _force = _forceSum * scale;
        _torque = _torqueSum * scale;
        _forceSum = _torqueSum = NVector3.Zero;
        _forceCount = 0;

        // Something may wake a sleeping vehicle in the middle of the step, and then all of the force is missing.
        if (body.IsActive) body.AddRestingForce(_force, _torque);
        else _force = _torque = NVector3.Zero;

        if (_ground is not { IsActive: true }) return;
        float strongest = MaximumGroundAcceleration * _ground.Mass;
        NVector3 reaction = -_force * Maths.Min(1.0f, strongest / Maths.Max(strongest, _force.Length()));
        _ground.AddRestingForce(reaction, NVector3.Cross(_contactPoint - _ground.PoseNow.Position, reaction));
    }

    /// <summary>
    /// Where the wheel hangs in the simulation, which is not where its Transform is: that one shows the pose of the last
    /// frame, or one between two steps. Follows the hierarchy instead of taking the difference of two world poses, which
    /// would lose precision far from the origin.
    /// </summary>
    private void GetMount(Rigidbody3D body, out NVector3 position, out NQuaternion orientation)
    {
        Float3 offset = Float3.Zero;
        Quaternion rotation = Quaternion.Identity;
        for (Transform? current = Transform; current != null && current != body.Transform; current = current.Parent)
        {
            offset = current.LocalRotation * (current.LocalScale * offset) + current.LocalPosition;
            rotation = current.LocalRotation * rotation;
        }

        RigidPose pose = body.PoseNow;
        position = pose.Position + BepuMath.Rotate(pose.Orientation, (offset * body.Transform.LossyScale).ToNumerics());
        orientation = BepuMath.Compose(pose.Orientation, rotation.ToNumerics());
    }

    /// <summary>
    /// Casts a grid of downward rays across the wheel face. Each ray's hit is turned into an equivalent spring
    /// compression using the wheel's curvature at that forward offset (a point further along the tyre sits higher on the
    /// round profile), and deep contacts weigh most, so the wheel rides up over bumps and kerbs. The compression can
    /// exceed the suspension travel; the rest is how deep the wheel is in the ground.
    /// </summary>
    private bool FindGround(Rigidbody3D body, NVector3 mount, NVector3 up, NVector3 forward, NVector3 axle, out float compression)
    {
        QueryFilter filter = _world!.CreateFilter(LayerMask.Everything, QueryTriggerInteraction.Ignore, body);
        float columnStep = sideRayCount == 1 ? 0.0f : width / (sideRayCount - 1);
        float rowStep = forwardRayCount == 1 ? 0.0f : radius * 2.0f / (forwardRayCount - 1);

        float deepest = 0.0f, weightSum = 0.0f, compressionSum = 0.0f;
        NVector3 offsetSum = default, normalSum = default;
        ColliderBinding? ground = null;
        for (int row = 0; row < forwardRayCount; row++)
        {
            float y = forwardRayCount == 1 ? 0.0f : -radius + rowStep * row;
            float curvature = Maths.Sqrt(Maths.Max(0.0f, radius * radius - y * y));
            float reach = suspensionDistance + curvature;
            for (int column = 0; column < sideRayCount; column++)
            {
                float x = sideRayCount == 1 ? 0.0f : -width * 0.5f + columnStep * column;
                NVector3 offset = forward * y + axle * x;
                if (!_world.RaycastFast(mount + offset, -up, reach, filter, out QueryHit hit)) continue;

                // Curvature lifts the equivalent ground contact to the tyre surface at this offset.
                float c = reach - hit.Distance;
                NVector3 normal = NVector3.Dot(hit.Normal, up) < 0.1f ? up : hit.Normal;

                float weight = c * c * c * c * c;
                weightSum += weight;
                compressionSum += c * weight;
                offsetSum += (offset - up * hit.Distance) * weight;
                normalSum += normal * weight;
                if (c > deepest)
                {
                    deepest = c;
                    ground = hit.Binding;
                }
            }
        }

        // The weights of a touch this light would be lost in rounding.
        compression = 0.0f;
        if (deepest < 1e-5f) return false;

        float scale = 1.0f / weightSum;
        compression = compressionSum * scale;
        _contactPoint = mount + offsetSum * scale;
        _contactNormal = NVector3.Normalize(normalSum * scale);
        _ground = ground!.Rigidbody;
        return true;
    }

    /// <summary>
    /// Penalty contact for when the suspension is fully compressed and the wheel is still inside an object (a kerb, a
    /// hard landing). Pushes the chassis, and a dynamic ground body, apart along the contact normal, scaled by
    /// penetration depth plus a closing-speed term, so the rigid wheel doesn't sink in.
    /// </summary>
    private void PushOut(Rigidbody3D body, float penetration, float dt)
    {
        var car = new Side(body);
        var ground = new Side(_ground);
        float separating = NVector3.Dot(car.Linear - ground.Linear, _contactNormal);

        float strength = body.Mass / _wheels.Length * 9.81f / radius; // weight-per-wheel scaled by radius
        float impulse = penetration * strength * 12.0f * dt - separating * dt * strength * (separating < 0.0f ? 0.8f : 3.0f);
        if (impulse <= 0.0f) return;

        car.Push(_contactNormal * impulse, NVector3.Cross(_mountArm, _contactNormal * impulse));
        if (_ground is not null)
        {
            // What the suspension presses down with, see Carry, counts towards the same limit.
            float pressed = _forceCount > 0 ? _forceSum.Length() / _forceCount : 0.0f;
            impulse = Maths.Min(impulse, Maths.Max(0.0f, MaximumGroundAcceleration * _ground.Mass - pressed) * dt);
        }
        ground.Push(_contactNormal * -impulse, NVector3.Cross(_contactPoint - ground.Position, _contactNormal * -impulse));
        car.Store();
        ground.Store();
    }

    // ---- Sleep -----------------------------------------------------------------------------------

    /// <summary>
    /// The simulation does not know that the vehicle stands on something, so it has to hear from the wheel when one of
    /// the two must stay awake or wake up.
    /// </summary>
    private void ShareActivity(Rigidbody3D body, Rigidbody3D? lastGround)
    {
        if (!body.IsActive) return;

        // A ground that still moves may take the vehicle along, and a spinning wheel is motion too.
        if (_ground is { IsActive: true } || Maths.Abs(_angularVelocity) * radius > body.LinearSleepThreshold)
            _world!.RestartActivity(body.Handle);

        // Sleeping ground carries what stands on it already. It has to notice what arrives or moves.
        if (_ground is { IsActive: false } && (!ReferenceEquals(_ground, lastGround) || IsMoving(body)))
            _ground.WakeUp();
    }

    private static bool IsMoving(Rigidbody3D body)
    {
        if (!body.HasBody) return false;
        BodyReference reference = body.Body;
        return reference.Velocity.Linear.LengthSquared() > reference.Activity.SleepThreshold
               || reference.Velocity.Angular.LengthSquared() > reference.Activity.AngularSleepThreshold;
    }

    /// <summary>
    /// Whether the vehicle sleeps and nothing happened that concerns this wheel. Nobody else would notice when its brake
    /// is released or the ground below it is taken away, because the wheel is no body.
    /// </summary>
    private bool StaysAtRest(Rigidbody3D body, NVector3 mount, NVector3 up, NVector3 forward, NVector3 axle)
    {
        int settings = HashCode.Combine(MotorTorque, BrakeTorque, SteerAngle, Transform.Version,
            HashCode.Combine(radius, suspensionDistance, suspensionFrequency, sprungMass, forwardFriction, sidewaysFriction));
        bool isChanged = settings != _settings;
        _settings = settings;
        if (body.IsActive)
        {
            // It may be about to fall asleep in this very step.
            if (isChanged) _world!.RestartActivity(body.Handle);
            _isResting = false;
            return false;
        }

        int surroundings = DescribeSurroundings(body, mount, up, forward, axle);
        isChanged |= _isResting && surroundings != _surroundings;
        _surroundings = surroundings;
        if (isChanged) body.WakeUp();
        bool wasResting = _isResting;
        _isResting = !body.IsActive;
        return wasResting && !isChanged;
    }

    /// <summary>A number that changes when something comes, goes or moves where the rays of the wheel are.</summary>
    private int DescribeSurroundings(Rigidbody3D body, NVector3 mount, NVector3 up, NVector3 forward, NVector3 axle)
    {
        NVector3 end = mount - up * (suspensionDistance + radius);
        NVector3 extent = NVector3.Abs(forward) * radius + NVector3.Abs(axle) * (width * 0.5f);
        var collector = new SurroundingsHash(_world!, _world!.CreateFilter(LayerMask.Everything, QueryTriggerInteraction.Ignore, body));
        _world.Simulation.BroadPhase.GetOverlaps(NVector3.Min(mount, end) - extent, NVector3.Max(mount, end) + extent, _world.Pool, ref collector);
        return collector.Value;
    }

    private struct SurroundingsHash(PhysicsWorld world, QueryFilter filter) : IBreakableForEach<CollidableReference>
    {
        public int Value { get; private set; }

        public bool LoopBody(CollidableReference collidable)
        {
            if (!world.TryEnter(collidable, filter, out _, out _)) return true;
            world.Locate(collidable, out RigidPose pose, out TypedIndex shape);
            // A sum, because the order in which the tree lists them may change.
            Value += HashCode.Combine(collidable.Packed, shape.Packed, pose.Position, pose.Orientation);
            return true;
        }
    }

    // ---- Every substep ---------------------------------------------------------------------------

    private void OnPreSubStep(float dt)
    {
        if (_body is not { IsRegistered: true } body) return;

        // The wheel spin is a free flywheel: drive torque, brake and rolling resistance, and the reaction of the tyre are
        // the only torques; grip-limited friction transfers spin momentum to the car and pulls the spin toward the
        // rolling speed. All of them are kept as torques that act for this substep, the spin the wheel has included.
        float inertia = Maths.Max(1e-6f, 0.5f * wheelMass * radius * radius);
        float torque = Finite(MotorTorque) + _angularVelocity * inertia / dt;
        float resistance = Maths.Max(0.0f, Finite(BrakeTorque));
        if (_isGrounded)
        {
            // The wheels of a sleeping vehicle stand still.
            if (body.HasBody && !body.IsActive) return;

            // Rolling resistance is what brings a coasting wheel - and the car - to rest, so it doesn't drift forever on
            // tiny perturbations.
            resistance += dragTorque;
            torque -= ApplyForces(body, torque, resistance, inertia, dt) * radius;
        }

        _angularVelocity = Maths.Abs(torque) <= resistance ? 0.0f : (torque > 0.0f ? torque - resistance : torque + resistance) * dt / inertia;
        _rotation += _angularVelocity * dt;
    }

    /// <summary>
    /// Pushes the vehicle with what suspension and tyre do in this substep. Returns the force of the tyre in rolling
    /// direction.
    /// </summary>
    private float ApplyForces(Rigidbody3D body, float torque, float resistance, float inertia, float dt)
    {
        var car = new Side(body);
        var ground = new Side(_ground);
        NVector3 toGround = car.Position - ground.Position; // turns an arm of the vehicle into one of the ground

        // Suspension: spring (from the cast compression) + damper (from the mount velocity along the suspension axis),
        // applied at the mount.
        float extending = NVector3.Dot(car.VelocityAt(_mountArm) - ground.VelocityAt(_mountArm + toGround), _up);
        // The rays are only cast once per step, but the wheel has moved in the substeps since.
        if (_forceCount > 0) _compression = Maths.Clamp(_compression - extending * dt, 0.0f, suspensionDistance);
        float damper = Maths.Clamp(-_damping * extending, -_maximumDamping, _maximumDamping);
        float load = Maths.Max(0.0f, _springStiffness * _compression + damper);

        // Tyre friction at the height of the centre of mass (measured there too, so it's dissipative).
        NVector3 arm = _contactArm + _contactNormal * Maths.Max(0.0f, -NVector3.Dot(_contactArm, _contactNormal));
        NVector3 slip = car.VelocityAt(arm) - ground.VelocityAt(arm + toGround);
        float forwardSpeed = NVector3.Dot(slip, _planeForward);
        float sidewaysSpeed = NVector3.Dot(slip, _planeLeft);

        float forwardGrip = forwardFriction * load;
        float sidewaysGrip = sidewaysFriction * load;
        float forwardForce = Roll(forwardSpeed, forwardGrip / gripSaturationSpeed, torque, resistance, inertia, dt);
        float sidewaysForce = -Maths.Clamp(sidewaysSpeed / gripSaturationSpeed, -1.0f, 1.0f) * sidewaysGrip;
        Hold(slip, torque / radius, resistance / radius, dt, ref forwardForce, ref sidewaysForce);

        // Clamped to the friction ellipse, so on a slope too steep for the grip it still slides.
        float x = forwardGrip > 0.0f ? forwardForce / forwardGrip : 0.0f;
        float y = sidewaysGrip > 0.0f ? sidewaysForce / sidewaysGrip : 0.0f;
        float used = Maths.Max(1.0f, Maths.Sqrt(x * x + y * y));
        _forwardForce = forwardGrip > 0.0f ? forwardForce / used : 0.0f;
        _sidewaysForce = sidewaysGrip > 0.0f ? sidewaysForce / used : 0.0f;

        NVector3 suspension = _up * load;
        NVector3 tyre = _planeForward * _forwardForce + _planeLeft * _sidewaysForce;
        NVector3 force = suspension + tyre;
        NVector3 turn = NVector3.Cross(_mountArm, suspension) + NVector3.Cross(arm, tyre);
        _forceSum += force;
        _torqueSum += turn;
        _forceCount++;
        car.Push((force - _force) * dt, (turn - _torque) * dt);
        car.Store();
        return _forwardForce;
    }

    /// <summary>
    /// Force of the tyre in rolling direction, from how much faster the ground passes than the rim at the end of the
    /// substep. The slip at its start would do for a heavy wheel; a light one under a heavy load overshoots with that and
    /// swings between driving and braking.
    /// </summary>
    private float Roll(float forwardSpeed, float grip, float torque, float resistance, float inertia, float dt)
    {
        float standing = -Maths.Clamp(forwardSpeed, -gripSaturationSpeed, gripSaturationSpeed) * grip;
        float turning = torque - standing * radius;
        if (Maths.Abs(turning) <= resistance) return standing;

        float rimSpeed = (torque - (turning > 0.0f ? resistance : -resistance)) * dt / inertia * radius;
        float slip = (forwardSpeed - rimSpeed) / (1.0f + grip * radius * radius * dt / inertia);
        return -Maths.Clamp(slip, -gripSaturationSpeed, gripSaturationSpeed) * grip;
    }

    /// <summary>
    /// Adds what the tyre holds against: the slope and whatever else pushes the vehicle along the ground, so that it does
    /// not drift while it drives and stands still when it stands. In rolling direction that takes a wheel that brake and
    /// rolling resistance can stop.
    /// </summary>
    /// <param name="slip">Speed of the contact over the ground.</param>
    /// <param name="drive">Force of the motor at the rim, the momentum of the wheel included.</param>
    /// <param name="resistance">Largest force of brake and rolling resistance at the rim.</param>
    /// <param name="dt">Duration of the substep.</param>
    /// <param name="forwardForce">The force of the tyre in rolling direction.</param>
    /// <param name="sidewaysForce">The force of the tyre along the axle.</param>
    private void Hold(NVector3 slip, float drive, float resistance, float dt, ref float forwardForce, ref float sidewaysForce)
    {
        float forwardSpeed = NVector3.Dot(slip, _planeForward), sidewaysSpeed = NVector3.Dot(slip, _planeLeft);
        float speed = Maths.Max(Maths.Abs(forwardSpeed), Maths.Abs(sidewaysSpeed));
        bool isStanding = speed < StandingSpeed;

        NVector3 weight = _world!.Gravity.ToNumerics() * _carriedMass;
        if (_isHolding && speed < LearningRange * gripSaturationSpeed)
        {
            // Whatever changed the speed other than this tyre is what it has to hold against. That finds the share of each
            // wheel when only some are braked, and also counts a suspension that is not at right angles to the ground.
            NVector3 push = (slip - _slip) * (_carriedMass / dt) - (_planeForward * _forwardForce + _planeLeft * _sidewaysForce);
            _reaction -= (push + _reaction) * Maths.Min(1.0f, dt / LearningTime);
        }
        else
        {
            _reaction = -weight;
        }
        _slip = slip;

        float forward = NVector3.Dot(_reaction, _planeForward);
        _isHolding = Maths.Abs(drive - forward) <= resistance;
        // A wheel that rolls is not learning, because a vehicle that drives needs some slip to feel right.
        float sideways = NVector3.Dot(_isHolding ? _reaction : -weight, _planeLeft);
        if (!_isHolding) forward = 0.0f;
        _reaction = _planeForward * forward + _planeLeft * sideways;

        // Friction does not push along what still slides.
        if (isStanding || forward * forwardSpeed < 0.0f) forwardForce += forward;
        sidewaysForce += sideways;
        if (!isStanding) return;

        float damping = _carriedMass * Maths.Min(StandingDamping, 0.5f / dt);
        sidewaysForce -= damping * sidewaysSpeed;
        // More would turn the wheel, and one that turns does not hold.
        if (_isHolding) forwardForce = Maths.Clamp(forwardForce - damping * forwardSpeed, drive - resistance, drive + resistance);
    }

    private static float Finite(float value) => float.IsFinite(value) ? value : 0.0f;

    /// <summary>One of the two bodies at the contact, while impulses change its velocity. Ground without a body stands still.</summary>
    private struct Side
    {
        public readonly NVector3 Position;
        public NVector3 Linear;
        private NVector3 _angular;
        private readonly float _inverseMass;
        private readonly Symmetric3x3 _inverseInertia;
        private readonly Rigidbody3D? _body;

        public Side(Rigidbody3D? body)
        {
            if (body is null) return;
            Position = body.SubstepPose.Position;
            if (!body.HasBody) return;

            BodyReference reference = body.Body;
            Linear = reference.Velocity.Linear;
            _angular = reference.Velocity.Angular;
            // A sleeping body does not feel anything.
            if (body.MotionType != MotionType.Dynamic || !reference.Awake) return;

            _body = body;
            BodyInertia inertia = reference.LocalInertia;
            _inverseMass = inertia.InverseMass;
            PoseIntegration.RotateInverseInertia(inertia.InverseInertiaTensor, reference.Pose.Orientation, out _inverseInertia);
        }

        public readonly NVector3 VelocityAt(NVector3 arm) => Linear + NVector3.Cross(_angular, arm);

        public void Push(NVector3 impulse, NVector3 angularImpulse)
        {
            Linear += impulse * _inverseMass;
            Symmetric3x3.TransformWithoutOverlap(angularImpulse, _inverseInertia, out NVector3 turned);
            _angular += turned;
        }

        /// <summary>
        /// Written directly: <see cref="Rigidbody3D.ApplyImpulse(Float3, Float3)"/> would keep the body awake for good.
        /// </summary>
        public readonly void Store()
        {
            if (_body is not null) _body.Body.Velocity = new BodyVelocity(Linear, _angular);
        }
    }
}
