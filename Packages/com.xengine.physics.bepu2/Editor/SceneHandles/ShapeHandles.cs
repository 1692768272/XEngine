// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Handles of the colliders, <see cref="TriggerVolume"/> and <see cref="CharacterController"/>: a square in the centre
/// and a dot on each face.
/// </summary>
internal sealed class ShapeHandles(MonoBehaviour target) : ComponentHandles(target)
{
    public override string UndoName => Target switch
    {
        TriggerVolume => "Edit Trigger Volume",
        CharacterController => "Edit Character Controller",
        _ => "Edit Collider"
    };

    public override void Collect(Float3 viewDirection, List<HandlePoint> points)
    {
        ShapeGeometry shape = ShapeGeometry.Read(Target);
        ShapeFrame frame = ShapeFrame.Of(Target);
        points.Add(new(new Handle(HandleKind.Center), frame.ToWorld(shape.Center), HandleLook.Square));
        if (shape.Kind == ShapeKind.Mesh) return;

        for (int axis = 0; axis < 3; axis++)
        {
            if (IsEndOn(frame.Rotation * DragMath.Unit(axis), viewDirection)) continue;
            for (int sign = -1; sign <= 1; sign += 2)
                points.Add(new(new Handle(HandleKind.Face, axis, sign), frame.ToWorld(shape.Face(axis, sign))));
        }
    }

    public override HandleDrag? BeginDrag(in HandlePoint point, Ray ray, Float3 viewDirection)
    {
        ShapeFrame frame = ShapeFrame.Of(Target);
        bool started = point.Handle.Kind == HandleKind.Face
            ? DragPlane.TryCreateAlong(ray, point.World, frame.Rotation * DragMath.Unit(point.Handle.Axis), out DragPlane plane)
            : DragPlane.TryCreate(ray, point.World, viewDirection, out plane);
        return started ? new Drag(Target, point.Handle, ShapeGeometry.Read(Target), frame, plane) : null;
    }

    private sealed class Drag(MonoBehaviour target, Handle handle, ShapeGeometry start, ShapeFrame frame, DragPlane plane) : HandleDrag
    {
        public override void Move(Ray ray, in DragOptions options)
        {
            if (!plane.TryMove(ray, out Float3 moved)) return;
            Float3 delta = DragMath.Snap(frame.ToLocal(moved), options.Snap);
            ShapeGeometry shape = handle.Kind == HandleKind.Face
                ? start.Resize(handle.Axis, handle.Sign, delta[handle.Axis], options.Symmetric, options.Uniform)
                : start with { Center = start.Center + delta };
            shape.Apply(target);
        }
    }
}

/// <summary>
/// Handles of a <see cref="WheelCollider"/>: radius, width, and the end of the suspension travel. The wheel has no
/// centre of its own; it hangs from the position of the object.
/// </summary>
internal sealed class WheelHandles(WheelCollider target) : ComponentHandles(target)
{
    private readonly WheelCollider _wheel = target;

    public override string UndoName => "Edit Wheel Collider";

    public override void Collect(Float3 viewDirection, List<HandlePoint> points)
    {
        WheelFrame frame = WheelFrame.Of(_wheel);
        if (!IsEndOn(frame.Up, viewDirection))
            points.Add(new(new Handle(HandleKind.Suspension), frame.Mount - frame.Up * _wheel.SuspensionDistance));
        for (int axis = 0; axis < 3; axis++)
        {
            Float3 direction = frame.Direction(axis);
            if (IsEndOn(direction, viewDirection)) continue;
            HandleKind kind = axis == 0 ? HandleKind.WheelWidth : HandleKind.WheelRadius;
            float reach = axis == 0 ? _wheel.Width * 0.5f : _wheel.Radius;
            for (int sign = -1; sign <= 1; sign += 2)
                points.Add(new(new Handle(kind, axis, sign), frame.Center + direction * (sign * reach)));
        }
    }

    public override HandleDrag? BeginDrag(in HandlePoint point, Ray ray, Float3 viewDirection)
    {
        WheelFrame frame = WheelFrame.Of(_wheel);
        Handle handle = point.Handle;
        Float3 outward = handle.Kind == HandleKind.Suspension ? -frame.Up : frame.Direction(handle.Axis) * handle.Sign;
        if (!DragPlane.TryCreateAlong(ray, point.World, outward, out DragPlane plane)) return null;
        return new Drag(_wheel, handle, outward, handle.Kind switch
        {
            HandleKind.WheelWidth => _wheel.Width,
            HandleKind.WheelRadius => _wheel.Radius,
            _ => _wheel.SuspensionDistance
        }, plane);
    }

    private sealed class Drag(WheelCollider wheel, Handle handle, Float3 outward, float start, DragPlane plane) : HandleDrag
    {
        public override void Move(Ray ray, in DragOptions options)
        {
            if (!plane.TryMove(ray, out Float3 moved)) return;
            Float3 axis = Quaternion.Inverse(wheel.Transform.Rotation) * outward;
            float delta = DragMath.Snap(Float3.Dot(moved, outward), DragMath.SnapAlong(axis, options.Snap));
            switch (handle.Kind)
            {
                case HandleKind.WheelWidth: wheel.Width = start + 2 * delta; break; // both sides move
                case HandleKind.WheelRadius: wheel.Radius = start + delta; break;
                default: wheel.SuspensionDistance = start + delta; break;
            }
        }
    }
}
