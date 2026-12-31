// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;
using BepuPhysics.Collidables;

using XEngine.Runtime;
using XEngine.Vector;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

// A move has two halves: first sideways and up, sliding along walls and climbing steps, then down to the ground. The body
// that is swept is smaller than the controller by the skin on all sides, and every sweep stops as soon as its distance to
// a surface is the skin. So a sweep never starts touching anything, and the controller stands on the ground without
// sinking or trembling.
public partial class CharacterController
{
    private const int MaximumSlides = 5;

    /// <summary>
    /// Thinner skins than this get lost in rounding some kilometres from the origin.
    /// </summary>
    private const float MinimumSkin = 1e-3f;

    /// <summary>
    /// A surface that is approached at a flat angle comes within the skin long before the body gets there. Sweeps look
    /// this many skins further than they move to find those.
    /// </summary>
    private const float SkinReach = 4f;

    /// <summary>How far the ground may sink away between two moves and still carry a controller that stands still.</summary>
    private const float StandingSnapDistance = 0.05f;

    /// <summary>How close the ground has to be to count for a controller that did not move, or moved up.</summary>
    private const float ContactTolerance = 2e-3f;

    /// <summary>Steeper than about 87 degrees is a wall, whatever <see cref="MaxSlopeAngle"/> says.</summary>
    private const float SmallestGroundNormal = 0.05f;

    /// <summary>Cosine up to which the normal at a contact is the one of a surface and not of an edge.</summary>
    private const float SameSurface = 0.98f;

    /// <summary>The move in progress. A callback can start another one in the middle of it.</summary>
    private struct Progress
    {
        public PhysicsWorld World;
        public QueryFilter Filter;
        public Float3 Start;
        public NVector3 Position;
        public bool WasGrounded;
        public bool IsSupported;

        /// <summary>How far the surface the body stands on is above its lowest point, at the edge of a step.</summary>
        public float Footing;

        /// <summary>A callback moved or disabled the controller, so the rest of the move is dropped.</summary>
        public bool IsInterrupted;
    }

    private Progress _move;
    private float _footing;

    private float Skin => Math.Clamp(SkinWidth, MinimumSkin, MathF.Max(MinimumSkin, Radius * 0.5f));

    /// <summary>
    /// Moves the character controller by the specified motion vector.
    /// This handles collision detection and sliding.
    /// Also updates the IsGrounded state.
    /// </summary>
    /// <remarks>
    /// A callback of this move may do anything. When it moves or disables the controller, the rest of the move is dropped.
    /// </remarks>
    public void Move(Float3 motion)
    {
        collisionFlags = CollisionFlags.None;
        if (GameObject.Scene is not { IsDisposed: false } scene) return;
        if (!BepuMath.IsFinite(motion.ToNumerics()))
        {
            Debug.LogErrorOnce("Physics.InvalidMove",
                $"[Physics] {nameof(CharacterController)}.{nameof(Move)} on '{GameObject.Name}' was given {motion}, which is not a finite value. The call is ignored.");
            return;
        }

        PhysicsWorld world = PhysicsWorld.Of(scene);
        _move = new Progress
        {
            World = world,
            Filter = CreateFilter(world, QueryTriggerInteraction.Ignore),
            Start = Transform.Position,
            Position = Transform.Position.ToNumerics(),
            WasGrounded = IsGrounded,
            Footing = IsGrounded ? _footing : 0f,
        };

        if (Float3.Length(motion) < MinMoveDistance)
        {
            // Not even a controller that stands still loses the platform below it.
            TouchGround(motion.Y > 0f ? 0f : GetSnapDistance(default));
        }
        else
        {
            Slide(new NVector3(motion.X, MathF.Max(0f, motion.Y), motion.Z), isFalling: false);
            if (!_move.IsInterrupted)
            {
                if (motion.Y > 0f) TouchGround(0f);
                else Descend(-motion.Y, GetSnapDistance(motion));
            }
        }

        if (IsDisposed || !world.IsAlive) return;
        // Every write tells the renderer that something moved.
        Float3 end = _move.Position.ToEngine();
        if (!end.Equals(_move.Start)) Transform.Position = end;
        IsGrounded = _move.IsSupported;
        _footing = _move.Footing;
        UpdateTriggers(world);
    }

    private float GetSnapDistance(Float3 motion)
    {
        if (!_move.WasGrounded) return 0f;
        bool walks = motion.X * motion.X + motion.Z * motion.Z > 1e-8f;
        return MathF.Max(0f, walks ? SnapDownDistance : MathF.Min(SnapDownDistance, StandingSnapDistance));
    }

    // ---- Movement --------------------------------------------------------------------------------

    /// <summary>
    /// Moves the body and lets it slide along what is in the way.
    /// </summary>
    /// <param name="motion">The way to go. Points down only when the body falls.</param>
    /// <param name="isFalling">Whether the body slides down something steep. It then stops at the first ground.</param>
    private void Slide(NVector3 motion, bool isFalling)
    {
        Span<NVector3> planes = stackalloc NVector3[MaximumSlides];
        int planeCount = 0;
        bool isRising = motion.Y > 0f;
        NVector3 remaining = motion;
        for (int i = 0; i < MaximumSlides; i++)
        {
            float length = remaining.Length();
            if (length < 1e-4f) return;

            NVector3 direction = remaining / length;
            if (!Sweep(direction, length, out QueryHit hit, out float advance))
            {
                _move.Position += remaining;
                return;
            }
            // Nowhere to go: something overlaps the body and there is no way out.
            if (hit.Normal == NVector3.Zero) return;

            _move.Position += direction * advance;
            remaining -= direction * advance;
            bool isGround = IsWalkable(hit.Normal, _move.WasGrounded);
            if (!RecordHit(hit, direction, length, isGround)) return;

            if (isGround && isFalling)
            {
                _move.IsSupported = true;
                return;
            }
            // Up a slope the horizontal speed stays the same.
            float climb = -(hit.Normal.X * remaining.X + hit.Normal.Z * remaining.Z) / hit.Normal.Y;
            if (isGround && NVector3.Dot(GetSurface(hit), hit.Normal) > SameSurface)
            {
                remaining.Y = climb;
                continue;
            }
            if (_move.WasGrounded && !isRising && !isFalling && TryStepUp(ref remaining))
            {
                planeCount = 0;
                continue;
            }
            if (isGround && IsWithinStep(hit, _move.Position.Y))
            {
                // The round end of the body rolls over an edge, but not further up than to its top.
                remaining.Y = MathF.Min(climb, hit.Point.Y - (_move.Position.Y + Center.Y));
                continue;
            }

            NVector3 plane = hit.Normal;
            if (!isRising && !isFalling)
            {
                // Something steep is a wall for a body that walks: it neither climbs it nor gets pressed down by it.
                remaining.Y = 0f;
                var flat = new NVector3(plane.X, 0f, plane.Z);
                if (flat.LengthSquared() > 1e-4f) plane = NVector3.Normalize(flat);
            }
            planes[planeCount++] = plane;
            remaining = Clip(remaining, planes[..planeCount]);
            // Between two steep surfaces the body stands on both, unless the line where they meet is steep as well.
            if (isFalling && planeCount > 1 && remaining.Y >= -MathF.Sin(Math.Clamp(MaxSlopeAngle, 0f, 90f) * (MathF.PI / 180f)) * remaining.Length())
            {
                _move.IsSupported = true;
                return;
            }
            // In a sharp corner the way along the second wall can lead back.
            if (NVector3.Dot(remaining, motion) <= 0f) return;
        }
    }

    /// <summary>The part of a motion that leads into none of the planes.</summary>
    private static NVector3 Clip(NVector3 motion, ReadOnlySpan<NVector3> planes)
    {
        for (int i = planes.Length - 1; i >= 0; i--)
        {
            NVector3 along = motion - planes[i] * NVector3.Dot(motion, planes[i]);
            if (IsClear(along, planes, i)) return along;
        }
        if (planes.Length != 2) return NVector3.Zero;

        // Between two planes only the line where they meet is left.
        NVector3 crease = NVector3.Cross(planes[0], planes[1]);
        float length = crease.LengthSquared();
        return length > 1e-6f ? crease * (NVector3.Dot(crease, motion) / length) : NVector3.Zero;
    }

    private static bool IsClear(NVector3 motion, ReadOnlySpan<NVector3> planes, int except)
    {
        for (int i = 0; i < planes.Length; i++)
            if (i != except && NVector3.Dot(motion, planes[i]) < -1e-6f)
                return false;
        return true;
    }

    /// <summary>
    /// Attempts to step up onto an obstacle: up, forward and down again. Takes what it moved off
    /// <paramref name="remaining"/>.
    /// </summary>
    private bool TryStepUp(ref NVector3 remaining)
    {
        var forward = new NVector3(remaining.X, 0f, remaining.Z);
        float distance = forward.Length();
        if (!(StepSize > 0f) || distance < 1e-4f) return false;
        forward /= distance;

        NVector3 start = _move.Position;
        float skin = Skin;
        float rise = StepSize + _move.Footing;
        if (Cast(NVector3.UnitY, rise + skin, out QueryHit hit)) rise = MathF.Min(rise, hit.Distance - skin);
        if (rise > 0f)
        {
            _move.Position.Y += rise;
            NVector3 raised = _move.Position;
            Sweep(forward, distance, out _, out float advance);
            // A long way can end above the next step but one. Then a shorter one gets to the next.
            for (int i = 0; i < MaximumSlides && advance > 1e-4f; i++, advance *= 0.5f)
            {
                _move.Position = raised + forward * advance;
                // Landing at the same height counts too: within the skin the edge is not below the body yet.
                if (!Cast(-NVector3.UnitY, rise + skin + ContactTolerance, out hit)) break;
                if (!IsWithinStep(hit, start.Y)) continue;
                if (!IsWalkable(hit.Normal, true) && !IsWalkable(GetSurface(hit), true)) break;

                float landing = MathF.Min(rise, hit.Distance - skin);
                // The shorter one ends in front of the obstacle, so there is no step.
                if (i > 0 && rise - landing < ContactTolerance) break;

                _move.Position.Y -= landing;
                _move.Footing = GetFooting(hit);
                remaining = forward * (distance - advance);
                return true;
            }
        }
        _move.Position = start;
        return false;
    }

    /// <summary>
    /// Moves the body down until it stands on something.
    /// </summary>
    /// <param name="fall">How far to move when there is nothing.</param>
    /// <param name="snap">How far to look for ground to stay on.</param>
    private void Descend(float fall, float snap)
    {
        float skin = Skin;
        if (!CastDown(MathF.Max(fall, snap) + skin, out QueryHit hit, out float distance))
        {
            _move.Position.Y -= fall;
            return;
        }
        if (hit.Normal == NVector3.Zero) return;

        float drop = distance - skin;
        bool isGround = IsGround(hit, _move.Position.Y - drop);
        if (drop > fall && !isGround)
        {
            _move.Position.Y -= fall;
            return;
        }

        // Also up a little when the ground rose or a slope took some of the skin.
        _move.Position.Y -= isGround ? drop : MathF.Max(drop, skin * -0.5f);
        _move.Footing = isGround ? GetFooting(hit) : 0f;
        _move.IsSupported = isGround;
        if (!RecordHit(hit, -NVector3.UnitY, fall, isGround) || isGround) return;

        // A body that stood may be wedged in. Without a fall that would not show.
        float left = MathF.Max(fall, _move.WasGrounded ? ContactTolerance : 0f) - MathF.Max(0f, drop);
        if (left <= 0f) return;
        // Too steep to stand on.
        NVector3 down = new(0f, -left, 0f);
        Slide(down - hit.Normal * NVector3.Dot(down, hit.Normal), isFalling: true);
    }

    /// <summary>Finds out whether the body stands on something. Follows ground that moved by up to <paramref name="snap"/>.</summary>
    private void TouchGround(float snap)
    {
        if (!CastDown(Skin + MathF.Max(snap, ContactTolerance), out QueryHit hit, out float distance) || hit.Normal == NVector3.Zero) return;
        float drop = distance - Skin;
        if (!IsGround(hit, _move.Position.Y - drop)) return;

        if (snap > 0f && MathF.Abs(drop) > 1e-4f) _move.Position.Y -= drop;
        _move.IsSupported = true;
        _move.Footing = GetFooting(hit);
        RememberGround(hit);
    }

    // ---- Sweeps ----------------------------------------------------------------------------------

    /// <summary>
    /// Finds what the body meets on its way.
    /// </summary>
    /// <param name="direction">Unit direction.</param>
    /// <param name="length">How far the body wants to go.</param>
    /// <param name="hit">What is in the way. Its normal is zero when the body is stuck.</param>
    /// <param name="advance">How far it can go.</param>
    /// <returns>False when nothing is in the way.</returns>
    private bool Sweep(NVector3 direction, float length, out QueryHit hit, out float advance)
    {
        advance = length;
        float skin = Skin;
        if (!Cast(direction, length + skin * SkinReach, out hit)) return false;

        float facing = MathF.Max(-NVector3.Dot(direction, hit.Normal), 1f / SkinReach);
        float free = hit.Normal == NVector3.Zero ? 0f : hit.Distance - skin / facing;
        if (free >= length) return false;
        advance = MathF.Max(0f, free);
        return true;
    }

    /// <summary>
    /// Looks down from a little higher, so that ground which has come closer than the skin is found where it is.
    /// </summary>
    /// <param name="length">How far down from where the body is.</param>
    /// <param name="hit">The ground.</param>
    /// <param name="distance">Distance from the body to the ground, negative when that is above its lowest point.</param>
    private bool CastDown(float length, out QueryHit hit, out float distance)
    {
        float skin = Skin;
        bool found;
        for (float lift = skin * 2f; lift > skin * 0.4f; lift *= 0.5f)
        {
            found = CastBody(_move.Position + new NVector3(0f, lift, 0f), -NVector3.UnitY, length + lift, out hit);
            distance = hit.Distance - lift;
            // Further up than it was lifted there may be no room.
            if (!found || (hit.Normal != NVector3.Zero && distance >= skin - lift)) return found;
        }

        // No room above the head, or deep in the ground.
        found = Cast(-NVector3.UnitY, length, out hit);
        distance = MathF.Max(hit.Distance, Skin);
        return found;
    }

    /// <summary>First thing the body meets. Gets the body out of what it overlaps before.</summary>
    private bool Cast(NVector3 direction, float length, out QueryHit hit)
    {
        if (!CastBody(_move.Position, direction, length, out hit)) return false;
        if (hit.Normal != NVector3.Zero) return true;

        PushOut();
        return CastBody(_move.Position, direction, length, out hit);
    }

    private bool CastBody(NVector3 position, NVector3 direction, float length, out QueryHit hit)
        => _move.World.ShapeCastFast(PlaceBody(_move.World, position, Height, Radius), direction, length, _move.Filter, out hit);

    /// <summary>
    /// Moves the body out of everything it overlaps: a platform that came up, a body that rolled into it, a wall it was
    /// placed in.
    /// </summary>
    private void PushOut()
    {
        NVector3 start = _move.Position;
        Rigidbody3D? loose = null;
        for (int i = 0; _move.World.OverlapFast(PlaceBody(_move.World, _move.Position, Height, Radius), _move.Filter, _overlapHits) > 0; i++)
        {
            ShapeCastHit deepest = default;
            for (int j = 0; j < _overlapHits.Count; j++)
            {
                if (_overlapHits[j].Penetration > deepest.Penetration) deepest = _overlapHits[j];
                if (_overlapHits[j].Rigidbody is { MotionType: MotionType.Dynamic } body) loose = body;
            }
            _overlapHits.Clear();

            if (i < MaximumSlides)
            {
                _move.Position += (deepest.Normal * (deepest.Penetration + Skin)).ToNumerics();
                continue;
            }

            _move.Position = start;
            // Wedged in. A loose body will move away, and until then the controller has to be able to walk out of it.
            if (loose is null || _move.Filter.ExcludedBodyId != 0) return;
            _move.Filter.ExcludedBodyId = loose.InstanceID;
            i = -1;
        }
    }

    private QueryFilter CreateFilter(PhysicsWorld world, QueryTriggerInteraction triggers)
    {
        QueryFilter filter = world.CreateFilter(CollisionLayerMask, triggers);
        filter.ExcludedObject = GameObject;
        return filter;
    }

    /// <summary>The body that is swept: an upright capsule inside of the controller, smaller by the skin.</summary>
    private CastShape PlaceBody(PhysicsWorld world, NVector3 position, float height, float radius)
    {
        radius = MathF.Max(MinimumSkin * 2f, MathF.Min(radius, height * 0.5f));
        float length = MathF.Max(0f, height - radius * 2f);
        return world.CastShapes.Capsule(new Capsule(radius - MathF.Min(Skin, radius * 0.5f), length), PoseOfCenter(position, height));
    }

    private CastShape PlaceCylinder(PhysicsWorld world, NVector3 position)
        => world.CastShapes.Cylinder(new Cylinder(MathF.Max(MinimumSkin, Radius - Skin), MathF.Max(MinimumSkin, Height)), PoseOfCenter(position, Height));

    private RigidPose PoseOfCenter(NVector3 position, float height)
        => new(position + Center.ToNumerics() + new NVector3(0f, height * 0.5f, 0f));

    // ---- Ground ----------------------------------------------------------------------------------

    private bool IsWalkable(NVector3 normal, bool currentlySupported)
    {
        float limit = Math.Clamp(currentlySupported ? MaxSlopeAngle + SlopeHysteresis : MaxSlopeAngle, 0f, 180f);
        return normal.Y >= MathF.Max(SmallestGroundNormal, MathF.Cos(limit * (MathF.PI / 180f)) - 1e-5f);
    }

    /// <summary>
    /// Whether the body can stand on what is below it once its feet are at <paramref name="feet"/>. At the edge of a step
    /// the normal is as steep as the round end of the body, so what counts for a body that comes from the ground is the
    /// surface behind the edge. Otherwise it would only get up steps it takes in one move, which depends on its speed and
    /// on the frame rate.
    /// </summary>
    private bool IsGround(in QueryHit hit, float feet)
        => IsWalkable(hit.Normal, _move.WasGrounded)
           || (_move.WasGrounded && IsWithinStep(hit, feet) && IsWalkable(GetSurface(hit), true));

    /// <summary>Whether something is not higher than a step for feet at <paramref name="feet"/>.</summary>
    private bool IsWithinStep(in QueryHit hit, float feet) => hit.Point.Y - (feet + _move.Footing + Center.Y) <= StepSize + MinimumSkin;

    private float GetFooting(in QueryHit hit) => Math.Clamp(hit.Point.Y - (_move.Position.Y + Center.Y), 0f, MathF.Max(0f, StepSize));

    /// <summary>The normal of the surface behind a point where the body touches something, or zero without one.</summary>
    private NVector3 GetSurface(in QueryHit hit)
    {
        const float Behind = 0.02f, Above = 0.05f;
        NVector3 axis = _move.Position + Center.ToNumerics();
        var outward = new NVector3(hit.Point.X - axis.X, 0f, hit.Point.Z - axis.Z);
        float length = outward.Length();
        if (hit.Normal.Y <= 0f || length < 1e-4f) return hit.Normal;

        NVector3 above = hit.Point + outward * (Behind / length) + new NVector3(0f, Above, 0f);
        return _move.World.RaycastFast(above, -NVector3.UnitY, Above * 2f, _move.Filter, out QueryHit surface) ? surface.Normal : NVector3.Zero;
    }

    private void RememberGround(in QueryHit hit)
        => _lastGroundHit = new ShapeCastHit { Hit = true, Point = hit.Point.ToEngine(), HitPoint = hit.Point.ToEngine(), Normal = hit.Normal.ToEngine() };

    // ---- Callbacks -------------------------------------------------------------------------------

    /// <summary>
    /// Notes the hit and tells the scripts next to the controller. False when one of them took over.
    /// </summary>
    private bool RecordHit(in QueryHit hit, NVector3 direction, float length, bool isGround)
    {
        if (isGround || hit.Normal.Y > 0.5f)
        {
            collisionFlags |= CollisionFlags.Below;
            RememberGround(hit);
        }
        else if (hit.Normal.Y < -0.5f)
        {
            collisionFlags |= CollisionFlags.Above;
        }
        else
        {
            collisionFlags |= CollisionFlags.Sides;
        }

        GameObject.GetComponents(_scripts);
        if (_scripts.Count == 0) return true;

        Collider collider = hit.Binding!.Collider;
        var info = new ControllerColliderHit
        {
            Controller = this,
            Collider = collider,
            Rigidbody = hit.Binding.Rigidbody,
            Transform = collider.Transform,
            GameObject = collider.GameObject,
            Point = hit.Point.ToEngine(),
            Normal = hit.Normal.ToEngine(),
            MoveDirection = direction.ToEngine(),
            MoveLength = length,
        };

        Progress move = _move;
        CollisionFlags flags = collisionFlags;
        bool wasEnabled = EnabledInHierarchy;
        for (int i = 0; i < _scripts.Count && !move.IsInterrupted; i++)
        {
            PhysicsBehaviour script = _scripts[i];
            if (!script.ShouldExecuteGameplay) continue;
            try
            {
                script.OnControllerColliderHit(info);
            }
            catch (Exception ex)
            {
                Debug.LogError($"[{Name}/{script.GetType().Name}] {nameof(PhysicsBehaviour.OnControllerColliderHit)}() threw: {ex.Message}\n{ex.StackTrace}");
            }

            if (IsDisposed || !move.World.IsAlive)
            {
                move.IsInterrupted = true;
            }
            else if (!Transform.Position.Equals(move.Start))
            {
                move.Start = Transform.Position;
                move.Position = move.Start.ToNumerics();
                move.IsInterrupted = true;
            }
            else
            {
                move.IsInterrupted = wasEnabled && !EnabledInHierarchy;
            }
        }
        _move = move;
        collisionFlags = flags;
        return !move.IsInterrupted;
    }
}
