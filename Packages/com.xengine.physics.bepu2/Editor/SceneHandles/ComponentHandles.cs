// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>How a handle is drawn.</summary>
internal enum HandleLook
{
    /// <summary>A round dot that slides along a line or an arc.</summary>
    Dot,

    /// <summary>A square that moves freely in the plane of the view.</summary>
    Square,

    /// <summary>A small white dot: a limit that is not set yet. Dragging it sets one.</summary>
    Faint,
}

/// <summary>What a handle changes.</summary>
internal enum HandleKind
{
    Center,
    Face,
    WheelRadius,
    WheelWidth,
    Suspension,
    Anchor,
    ConnectedAnchor,
    Axis,
    ConnectedAxis,
    Min,
    Max,
    Target,
    SecondMin,
    SecondMax,
}

/// <summary>Names one handle of a component. <paramref name="Axis"/> and <paramref name="Sign"/> tell equal ones apart.</summary>
internal readonly record struct Handle(HandleKind Kind, int Axis = 0, int Sign = 0);

/// <summary>A handle and where it is in the world.</summary>
/// <param name="Handle">Its name.</param>
/// <param name="World">Its place.</param>
/// <param name="Look">How it is drawn.</param>
/// <param name="Foot">The place it stands for when it is drawn beside it; a line connects the two.</param>
internal readonly record struct HandlePoint(Handle Handle, Float3 World, HandleLook Look = HandleLook.Dot, Float3? Foot = null);

/// <summary>Snapping and modifier keys while a handle is dragged.</summary>
/// <param name="Snap">Step of each axis in the units of the changed field, 0 for none.</param>
/// <param name="AngleSnap">Step of angles in degrees, 0 for none.</param>
/// <param name="Symmetric">Keep the centre where it is instead of the opposite face.</param>
/// <param name="Uniform">Scale all dimensions together.</param>
internal readonly record struct DragOptions(Float3 Snap, float AngleSnap = 0f, bool Symmetric = false, bool Uniform = false);

/// <summary>
/// The Scene view handles of one component: where they are and what dragging them changes. Knows nothing about windows,
/// mouse buttons or undo.
/// </summary>
internal abstract class ComponentHandles(MonoBehaviour target)
{
    /// <summary>The component being edited.</summary>
    public MonoBehaviour Target { get; } = target;

    /// <summary>Name of the undo step of a drag.</summary>
    public abstract string UndoName { get; }

    /// <summary>Lists the handles, in the order in which they win when several are equally close to the mouse.</summary>
    /// <param name="viewDirection">Direction the camera looks in. Handles that slide along it are left out.</param>
    /// <param name="points">Receives the handles.</param>
    public abstract void Collect(Float3 viewDirection, List<HandlePoint> points);

    /// <summary>
    /// Starts a drag. Null when the handle cannot be moved from this direction.
    /// </summary>
    /// <param name="point">The handle, as <see cref="Collect"/> listed it.</param>
    /// <param name="ray">The mouse ray at the moment of the press.</param>
    /// <param name="viewDirection">Direction the camera looks in.</param>
    public abstract HandleDrag? BeginDrag(in HandlePoint point, Ray ray, Float3 viewDirection);

    /// <summary>The handles of a component, or null when it has none.</summary>
    public static ComponentHandles? Create(MonoBehaviour? component) => component switch
    {
        null or { IsDisposed: true } => null,
        WheelCollider wheel => new WheelHandles(wheel),
        PhysicsConstraint joint when JointLayout.HasHandles(joint) => new JointHandles(joint),
        _ when ShapeGeometry.Supports(component) => new ShapeHandles(component),
        _ => null
    };

    /// <summary>Whether <see cref="Create"/> gives handles for a component.</summary>
    public static bool CanEdit(MonoBehaviour? component) => component switch
    {
        null or { IsDisposed: true } => false,
        WheelCollider => true,
        PhysicsConstraint joint => JointLayout.HasHandles(joint),
        _ => ShapeGeometry.Supports(component)
    };

    /// <summary>Whether a line points at the camera, so that a handle on it would cover the others and hardly move.</summary>
    protected static bool IsEndOn(Float3 direction, Float3 viewDirection)
        => MathF.Abs(Float3.Dot(direction, viewDirection)) > 0.999f;
}

/// <summary>
/// One drag. Every move is computed from the state at the press, so there is no drift, and passing a limit and coming
/// back leaves no trace.
/// </summary>
internal abstract class HandleDrag
{
    /// <summary>Changes the component to what the mouse ray points at.</summary>
    public abstract void Move(Ray ray, in DragOptions options);
}

/// <summary>
/// The plane a drag happens in. It is fixed at the press: with one that follows the mouse, a press beside the handle or
/// the perspective would make the value jump.
/// </summary>
internal readonly record struct DragPlane(Float3 Point, Float3 Normal, Float3 Start)
{
    /// <summary>A plane through <paramref name="point"/>. False when the ray runs along it.</summary>
    public static bool TryCreate(Ray ray, Float3 point, Float3 normal, out DragPlane plane)
    {
        bool hit = TryIntersect(ray, point, normal, out Float3 start);
        plane = new DragPlane(point, normal, start);
        return hit;
    }

    /// <summary>The plane that contains <paramref name="axis"/> and faces the ray as much as possible.</summary>
    public static bool TryCreateAlong(Ray ray, Float3 point, Float3 axis, out DragPlane plane)
        => TryCreate(ray, point, ray.Direction - axis * Float3.Dot(ray.Direction, axis), out plane);

    /// <summary>Where the ray meets the plane.</summary>
    public bool TryHit(Ray ray, out Float3 hit) => TryIntersect(ray, Point, Normal, out hit);

    /// <summary>How far the mouse moved in the plane since the press.</summary>
    public bool TryMove(Ray ray, out Float3 delta)
    {
        bool hit = TryIntersect(ray, Point, Normal, out Float3 position);
        delta = position - Start;
        return hit;
    }

    private static bool TryIntersect(Ray ray, Float3 point, Float3 normal, out Float3 hit)
    {
        hit = default;
        float facing = Float3.Dot(ray.Direction, normal);
        if (MathF.Abs(facing) < 0.005f) return false;
        float distance = Float3.Dot(point - ray.Origin, normal) / facing;
        if (distance < 0 || !float.IsFinite(distance)) return false;
        hit = ray.Origin + ray.Direction * distance;
        return true;
    }
}
