// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Trees;

using XEngine.Runtime;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>A body close to a surface of triangles, and where both were when the step began.</summary>
internal struct SurfaceRecord : IComparable<SurfaceRecord>
{
    public CollidableReference Body, Surface;
    public RigidPose BodyPose, SurfacePose;

    public readonly int CompareTo(SurfaceRecord other)
        => Body.Packed != other.Body.Packed ? Body.Packed.CompareTo(other.Body.Packed) : Surface.Packed.CompareTo(other.Surface.Packed);
}

/// <summary>
/// Keeps the middle of a convex shape from passing through a surface of triangles within a step.
/// </summary>
/// <remarks>
/// A triangle has no inside, so on which side a shape is depends on where its middle is. Once that is through, the
/// contacts vanish or push the wrong way. Contacts alone do not prevent it when one end of a thin body already touches
/// and the other one slaps down: a door moves by more than its thickness in that step. So the way of the middle is
/// looked at after the step, and what went through is put back to where it met the surface. The next contacts then push
/// it out to the right side.
/// </remarks>
internal sealed class SurfaceGuard(PhysicsWorld world)
{
    /// <summary>How far in front of the surface the middle is put, along the way it came.</summary>
    private const float Gap = 0.005f;

    private SurfaceRecord[] _records = [];
    private SurfaceRecord _record;
    private int _part;
    private float _hit;

    /// <summary>Called when the solver is done with the poses of the step.</summary>
    public void Apply(WorkerContacts[] workers, int workerCount)
    {
        int count = 0;
        for (int i = 0; i < workerCount; i++)
        {
            ref RecordList<SurfaceRecord> surfaces = ref workers[i].Surfaces;
            if (_records.Length < count + surfaces.Count) Array.Resize(ref _records, Math.Max(16, (count + surfaces.Count) * 2));
            for (int j = 0; j < surfaces.Count; j++)
                _records[count++] = surfaces[j];
        }

        // A body can be held by several surfaces, and which worker found which is up to the scheduler.
        if (world.Simulation.Deterministic) _records.AsSpan(0, count).Sort();
        for (int i = 0; i < count; i++)
        {
            _record = _records[i];
            Hold();
        }
    }

    private void Hold()
    {
        TypedIndex shape = world.Simulation.Bodies[_record.Body.BodyHandle].Collidable.Shape;
        switch (shape.Type)
        {
            case Compound.Id:
                HoldParts(world.Simulation.Shapes.GetShape<Compound>(shape.Index).Children);
                break;
            case BigCompound.Id:
                HoldParts(world.Simulation.Shapes.GetShape<BigCompound>(shape.Index).Children);
                break;
            default:
                HoldPart(0, NVector3.Zero);
                break;
        }
    }

    private void HoldParts(BepuUtilities.Memory.Buffer<CompoundChild> parts)
    {
        for (int i = 0; i < parts.Length; i++)
            HoldPart(i, parts[i].LocalPosition);
    }

    private void HoldPart(int part, NVector3 middle)
    {
        ref RigidPose body = ref world.Simulation.Bodies[_record.Body.BodyHandle].Pose;
        GetTarget(out TypedIndex shape, out RigidPose surface);

        // In the space of the surface, which may move as well.
        NVector3 start = ToLocal(ToWorld(middle, _record.BodyPose), _record.SurfacePose), way = ToLocal(ToWorld(middle, body), surface) - start;
        float length = way.Length();
        if (length < 1e-6f) return;

        _part = part;
        _hit = 1f;
        float maximum = 1f;
        var ray = new RayData { Origin = start, Direction = way };
        var handler = new Handler(this);
        world.Simulation.Shapes[shape.Type].RayTest(shape.Index, RigidPose.Identity, ray, ref maximum, world.Pool, ref handler);
        if (_hit >= 1f) return;

        // Back along the way, so that a locked axis stays where it is.
        float reached = MathF.Max(0f, _hit - Gap / length);
        body.Position += BepuMath.Rotate(surface.Orientation, way * (reached - 1f));
    }

    private void GetTarget(out TypedIndex shape, out RigidPose pose)
    {
        if (_record.Surface.Mobility == CollidableMobility.Static)
        {
            ref Static target = ref world.Simulation.Statics.GetDirectReference(_record.Surface.StaticHandle);
            shape = target.Shape;
            pose = target.Pose;
        }
        else
        {
            BodyReference target = world.Simulation.Bodies[_record.Surface.BodyHandle];
            shape = target.Collidable.Shape;
            pose = target.Pose;
        }
    }

    private static NVector3 ToWorld(NVector3 point, in RigidPose pose) => pose.Position + BepuMath.Rotate(pose.Orientation, point);

    private static NVector3 ToLocal(NVector3 point, in RigidPose pose) => BepuMath.RotateInverse(pose.Orientation, point - pose.Position);

    private readonly struct Handler(SurfaceGuard guard) : IShapeRayHitHandler
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool AllowTest(int childIndex) => guard.Allows(childIndex);

        public void OnRayHit(in RayData ray, ref float maximumT, float t, NVector3 normal, int childIndex)
        {
            // 0 is a start inside of a solid part.
            if (t > 0f && t < guard._hit) guard._hit = maximumT = t;
        }
    }

    private bool Allows(int surfacePart)
    {
        ColliderBinding part = world.EntryOf(_record.Body).Resolve(_part), surface = world.EntryOf(_record.Surface).Resolve(surfacePart);
        return !part.IsTrigger && !surface.IsTrigger && CollisionMatrix.GetLayerCollision(part.Layer, surface.Layer);
    }
}
