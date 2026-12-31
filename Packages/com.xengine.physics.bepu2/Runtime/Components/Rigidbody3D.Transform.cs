// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuPhysics;

using XEngine.Runtime;
using XEngine.Vector;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

// Which place counts, that of the Transform or that of the body:
//
// - A static rigidbody has no body. It is where its Transform is, whoever moves that: a script or a parent.
// - Any other one is where the simulation has it. Once per frame Update shows this in the Transform, smoothed by the
//   interpolation. If a parent moved the object away, it is put back.
// - What a script writes into the Transform is an order to be there. Position, rotation and scale count each for itself,
//   and what the script left alone goes on as the simulation has it. Only local values are compared, so the motion of a
//   parent is no order. Orders are carried out before each step, before queries (AutoSyncTransforms) and in Update before
//   it writes, so that none is lost, however many frames and steps lie in between.
// - Every difference counts, because slow motion consists of tiny ones. But a script that writes back what it just read
//   changes the value by rounding, and this must not take a body back to where it was shown if it has moved on since.
//   So a difference of that size is added to where the body is instead of replacing it.
// - What was ordered is shown at once. The other parts keep their smoothing.
public sealed partial class Rigidbody3D
{
    /// <summary>Square of the relative difference that a value can get on its way through a parent's space and back.</summary>
    private const float RoundingSquared = 1e-12f;

    // The Transform as the last exchange left it.
    private uint _syncedVersion, _syncedParentVersion;
    private Transform? _syncedParent;
    private Float3 _syncedLocalPosition, _syncedScale;
    private Quaternion _syncedLocalRotation;

    // The pose the last exchange left in the Transform, and whether the object is somewhere else without an order.
    private RigidPose _shownPose;
    private bool _isDisplaced;

    // The poses after the last two steps, and whether there is a way to blend between them.
    private RigidPose _previousPose, _currentPose;
    private bool _blendsPosition, _blendsRotation;

    /// <summary>Starts from where the Transform is.</summary>
    private void AdoptTransform()
    {
        _state.Pose = _shownPose = new RigidPose(Transform.Position.ToNumerics(), Transform.Rotation.ToNumerics());
        _syncedScale = Transform.LossyScale;
        _isDisplaced = false;
        DropPoseHistory();
        RememberTransform();
    }

    private void RememberTransform()
    {
        _syncedVersion = Transform.Version;
        _syncedParent = Transform.Parent;
        _syncedParentVersion = _syncedParent?.WorldVersion ?? 0;
        _syncedLocalPosition = Transform.LocalPosition;
        _syncedLocalRotation = Transform.LocalRotation;
    }

    // ---- From the Transform to the simulation ------------------------------------------------------

    /// <summary>
    /// Carries out what scripts wrote into the Transform since the last exchange. Called by the physics world before
    /// each step and, when AutoSyncTransforms is on, before queries.
    /// </summary>
    internal void SyncTransformToBody() => SyncTransformToBody(motionType);

    /// <param name="rules">A static body goes wherever its Transform goes, the others stay when only a parent moves.</param>
    private void SyncTransformToBody(MotionType rules)
    {
        if (!IsRegistered) return;
        Transform? parent = Transform.Parent;
        bool hasNewParent = !ReferenceEquals(parent, _syncedParent);
        bool parentMoved = hasNewParent || (parent?.WorldVersion ?? 0) != _syncedParentVersion;
        if (Transform.Version == _syncedVersion && !parentMoved) return;

        Float3 scale = Transform.LossyScale;
        if (!scale.Equals(_syncedScale))
        {
            _syncedScale = scale;
            if (motionType != MotionType.Static) MarkChanged(BodyParts.Shape);
            for (int i = 0; i < _colliders.Count; i++)
                _colliders[i].MarkStaticChanged(StaticChange.Shape);
        }

        var target = new RigidPose(Transform.Position.ToNumerics(), Transform.Rotation.ToNumerics());
        RigidPose unedited = _shownPose;
        bool moved, turned;
        if (rules == MotionType.Static || hasNewParent)
        {
            moved = target.Position != unedited.Position;
            turned = target.Orientation != unedited.Orientation;
        }
        else
        {
            moved = !Transform.LocalPosition.Equals(_syncedLocalPosition);
            turned = Transform.LocalRotation != _syncedLocalRotation;
            if (parentMoved && parent is not null)
                unedited = new RigidPose(parent.TransformPoint(_syncedLocalPosition).ToNumerics(), parent.TransformRotation(_syncedLocalRotation).ToNumerics());
        }
        _isDisplaced |= parentMoved;
        RememberTransform();

        if (moved && !CheckInput(Transform.Position, nameof(Position)))
        {
            _isDisplaced = true;
            moved = false;
        }
        if (!moved && !turned) return;

        RigidPose pose = PoseNow;
        if (moved)
        {
            NVector3 step = target.Position - unedited.Position;
            if (step.LengthSquared() <= RoundingSquared * MathF.Max(1f, target.Position.LengthSquared()))
            {
                pose.Position += step;
                _shownPose.Position += step;
                _previousPose.Position += step;
                _currentPose.Position += step;
            }
            else
            {
                pose.Position = _shownPose.Position = target.Position;
                _blendsPosition = false;
            }
        }
        if (turned)
        {
            if ((target.Orientation - unedited.Orientation).LengthSquared() <= RoundingSquared)
            {
                NQuaternion turn = target.Orientation * NQuaternion.Conjugate(unedited.Orientation);
                pose.Orientation = BepuMath.Compose(turn, pose.Orientation);
                _shownPose.Orientation = BepuMath.Compose(turn, _shownPose.Orientation);
                _previousPose.Orientation = BepuMath.Compose(turn, _previousPose.Orientation);
                _currentPose.Orientation = BepuMath.Compose(turn, _currentPose.Orientation);
            }
            else
            {
                pose.Orientation = _shownPose.Orientation = target.Orientation;
                _blendsRotation = false;
            }
        }
        Place(pose);
    }

    /// <summary>Puts the body, or the geometry of a static rigidbody, somewhere else.</summary>
    private void Place(in RigidPose pose)
    {
        _state.Pose = pose;
        if (HasBody)
        {
            _world!.Wake(this);
            BodyReference body = Body;
            body.Pose = pose;
            // Queries and sleeping neighbours are found through the bounds.
            body.UpdateBounds();
            return;
        }

        if (motionType != MotionType.Static) return;
        for (int i = 0; i < _colliders.Count; i++)
            _colliders[i].MarkStaticChanged(StaticChange.Pose);
        Notify(BodyChange.Created);
    }

    /// <summary>Puts a body whose motion became invalid back to the last pose the scene saw.</summary>
    internal void RestoreValidPose()
    {
        NVector3 position = Transform.Position.ToNumerics();
        BodyReference body = Body;
        body.Pose = new RigidPose(BepuMath.IsFinite(position) ? position : NVector3.Zero, Transform.Rotation.ToNumerics());
        body.Velocity = default;
        body.UpdateBounds();
        DropPoseHistory();
    }

    // ---- From the simulation to the Transform ------------------------------------------------------

    /// <summary>
    /// Records the simulated pose for interpolation. Called by the physics world after each step.
    /// </summary>
    internal void CapturePose()
    {
        if (!HasBody) return;
        RigidPose pose = Body.Pose;
        // A part that jumped starts anew: blending from its old value would draw a motion that never happened.
        _previousPose.Position = _blendsPosition ? _currentPose.Position : pose.Position;
        _previousPose.Orientation = _blendsRotation ? _currentPose.Orientation : pose.Orientation;
        _currentPose = pose;
        _blendsPosition = _blendsRotation = true;
    }

    private void DropPoseHistory() => _blendsPosition = _blendsRotation = false;

    /// <summary>The pose to show this frame, which is the simulated pose only when interpolation is off.</summary>
    private RigidPose ResolvePresentationPose()
    {
        RigidPose pose = Body.Pose;
        // How far this frame sits past the last step, at most one step.
        float alpha = Time.FixedAlpha;
        switch (interpolation)
        {
            // Equal ends must give exactly their value, or a resting object would be written again in every frame.
            case RigidbodyInterpolation.Interpolate:
                if (_blendsPosition) pose.Position = _previousPose.Position + (_currentPose.Position - _previousPose.Position) * alpha;
                if (_blendsRotation && _previousPose.Orientation != _currentPose.Orientation)
                    pose.Orientation = NQuaternion.Slerp(_previousPose.Orientation, _currentPose.Orientation, alpha);
                break;

            case RigidbodyInterpolation.Extrapolate when Body.Awake:
                PoseIntegration.Integrate(Body.Pose, Body.Velocity, alpha * Time.FixedDeltaTime, out pose);
                break;
        }
        return pose;
    }

    private void Show(in RigidPose pose)
    {
        // Written only when it changed, because every write makes the renderer rebuild what depends on this object.
        if (!_isDisplaced && pose.Position == _shownPose.Position && pose.Orientation == _shownPose.Orientation) return;

        Transform.SetPositionAndRotation(pose.Position.ToEngine(), pose.Orientation.ToEngine());
        _shownPose = pose;
        _isDisplaced = false;
        RememberTransform();
    }
}
