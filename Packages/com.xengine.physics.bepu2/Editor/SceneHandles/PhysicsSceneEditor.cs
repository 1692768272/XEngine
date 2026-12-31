// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;

using XEngine.Editor;
using XEngine.Editor.Core;
using XEngine.Editor.GUI.Panels;
using XEngine.Editor.GUI.SceneView;
using XEngine.OrigamiUI.Gizmo;
using XEngine.PaperUI;
using XEngine.Runtime;
using XEngine.Runtime.Resources;
using XEngine.Vector;

using Color = System.Drawing.Color;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Scene view handles of one physics component, switched on from its Inspector or from the Scene tools. Looks and
/// behaves like the collider handles of the editor.
/// </summary>
internal sealed class PhysicsSceneEditor(ComponentHandles handles) : ISceneViewEditor
{
    private const float HitRadius = 9f;

    private readonly ComponentHandles _handles = handles;
    private readonly List<HandlePoint> _points = [];
    private readonly List<(HandlePoint Point, Float2 Screen, Float2? Foot)> _visible = [];
    private readonly List<View> _views = [];

    // The transform tool of each Scene view when the handles appeared. The hand tool lets no input through, so for the
    // view they were switched on in this starts right then.
    private readonly Dictionary<SceneViewPanel, SceneTransformToolIcon> _tools =
        SceneViewPanel.ActiveInstance is { } panel ? new() { [panel] = panel.CurrentToolIcon } : [];

    private Handle? _hover;
    private Camera? _hoverCamera;
    private Camera? _cancelledPress;
    private Gesture? _gesture;

    /// <summary>
    /// A Scene view that shows the handles, and where it is in the window.
    /// </summary>
    private readonly record struct View(Camera Camera, Float2 Position, Float2 Size);

    private sealed record Gesture(Camera Camera, Handle Handle, HandleDrag Drag, Undo.ComponentDrag Edit);

    /// <summary>The component being edited.</summary>
    internal MonoBehaviour Target => _handles.Target;

    /// <inheritdoc/>
    public bool SuppressesTransformGizmo => IsLive;

    private bool IsLive => CanToggle(Target);

    // ---- Switching on and off --------------------------------------------------------------------

    /// <summary>The editor of a component while its handles are shown, else null.</summary>
    internal static PhysicsSceneEditor? Find(MonoBehaviour component)
        => SceneViewPanel.ActiveSceneViewEditor is PhysicsSceneEditor editor && ReferenceEquals(editor.Target, component) ? editor : null;

    /// <summary>
    /// Whether the handles of a component can be shown now: exactly its object is selected, in the scene that is open.
    /// Entering and leaving a prefab swaps the scene without touching the selection.
    /// </summary>
    internal static bool CanToggle(MonoBehaviour component) => ComponentHandles.CanEdit(component)
        && component.GameObject is { IsDisposed: false } owner && ReferenceEquals(component.Scene, Scene.Current)
        && Selection.Count == 1 && Selection.IsSelected(owner)
        && ReferenceEquals(owner.GetComponentByIdentifier(component.Identifier), component);

    /// <summary>Shows the handles of a component, or hides them when they are shown.</summary>
    internal static void Toggle(MonoBehaviour component)
    {
        if (!CanToggle(component)) return;
        bool editing = Find(component) is not null;
        SceneViewPanel.DeactivateSceneViewEditor();
        if (!editing)
        {
            // The registry of scene editors only offers the first one that fits an object, so a light, a terrain or a
            // sprite on the same object would make its colliders uneditable.
            SceneViewPanel.ActiveSceneViewTarget = component.GameObject;
            SceneViewPanel.ActiveSceneViewEditor = new PhysicsSceneEditor(ComponentHandles.Create(component)!);
        }
        SceneViewPanel.InvalidateAll();
    }

    /// <inheritdoc/>
    public void OnDeactivate()
    {
        _gesture?.Edit.Complete(cancel: false);
        _gesture = null;
        _hover = null;
        _hoverCamera = _cancelledPress = null;
        _views.Clear();
        _visible.Clear();
        _tools.Clear();
    }

    /// <summary>
    /// Hides the handles when their object is gone or no longer the only selected one, or when another transform tool
    /// was picked in the Scene view that is being drawn. True when it did.
    /// </summary>
    private bool CloseIfStale()
    {
        if (IsLive && !WasToolPicked()) return false;
        Close();
        return true;
    }

    private bool WasToolPicked() => SceneViewPanel.ActiveInstance is { } panel
        && !_tools.TryAdd(panel, panel.CurrentToolIcon) && _tools[panel] != panel.CurrentToolIcon;

    private void Close()
    {
        if (ReferenceEquals(SceneViewPanel.ActiveSceneViewEditor, this)) SceneViewPanel.DeactivateSceneViewEditor();
        else OnDeactivate();
    }

    /// <summary>The keys of the transform tools leave the edit mode, also the key of the tool that was active before.</summary>
    private static bool IsToolKeyPressed() => !IsTyping && !ShortcutManager.IsRebinding
        && (ShortcutManager.IsPressed("Scene/ToolHand") || ShortcutManager.IsPressed("Scene/ToolTranslate")
            || ShortcutManager.IsPressed("Scene/ToolRotate") || ShortcutManager.IsPressed("Scene/ToolScale")
            || ShortcutManager.IsPressed("Scene/ToolRect") || ShortcutManager.IsPressed("Scene/ToolUniversal"));

    private static bool IsTyping => EditorApplication.Instance?.PaperInstance?.WantsCaptureKeyboard == true;

    // ---- Input -----------------------------------------------------------------------------------

    /// <inheritdoc/>
    public bool OnSceneInput(Camera camera, Scene scene, Rect viewport, Ray mouseRay, Float2 mousePos, bool viewportHovered)
    {
        if (CloseIfStale()) return false;
        RememberView(camera, viewport, mousePos);
        if (SceneViewPanel.ActiveInstance is { } panel) HandleFieldsOverlay.AddTo(panel);
        KeepGizmoVisible();

        if (ReferenceEquals(_cancelledPress, camera))
        {
            if (!Input.GetMouseButton(0)) _cancelledPress = null;
            return true;
        }
        // Saving, undo and closing the scene end the edit; closing the Scene view leaves it without a camera.
        if (_gesture is { Camera.IsDisposed: true }) _gesture.Edit.Complete(cancel: false);
        if (_gesture is { Edit.Active: false }) _gesture = null;

        bool ownsDrag = _gesture is not null && ReferenceEquals(_gesture.Camera, camera);
        if (ReferenceEquals(_hoverCamera, camera)) _hover = null;
        if ((ownsDrag || viewportHovered && _gesture is null && !IsTyping) && Input.GetKeyDown(KeyCode.Escape))
        {
            if (_gesture is null)
            {
                Close();
                return true;
            }
            _gesture.Edit.Complete(cancel: true);
            if (Input.GetMouseButton(0)) _cancelledPress = camera;
            _gesture = null;
            return true;
        }

        if (ownsDrag)
        {
            ContinueDrag(mouseRay);
            return true;
        }
        if (_gesture is not null) return false;
        bool anyButton = Input.GetMouseButton(0) || Input.GetMouseButton(1) || Input.GetMouseButton(2);
        if (viewportHovered && !anyButton && IsToolKeyPressed())
        {
            Close(); // the Scene view sees the same key and switches the tool
            return false;
        }
        if (!viewportHovered || Input.IsAltPressed || Input.GetMouseButton(1) || Input.GetMouseButton(2)) return false;

        _hoverCamera = camera;
        HandlePoint? hit = Pick(camera, viewport, mousePos);
        _hover = hit?.Handle;
        if (hit is not { } point || !Input.GetMouseButtonDown(0)) return false;

        if (_handles.BeginDrag(point, mouseRay, camera.Transform.Forward) is { } drag)
            _gesture = new Gesture(camera, point.Handle, drag, new Undo.ComponentDrag(Target, _handles.UndoName));
        return true;
    }

    private void ContinueDrag(Ray mouseRay)
    {
        bool pressed = Input.GetMouseButton(0), released = Input.GetMouseButtonUp(0);
        if (pressed || released) _gesture!.Drag.Move(mouseRay, ReadOptions());
        if (pressed && !released) return;
        _gesture!.Edit.Complete(cancel: false);
        _gesture = null;
    }

    private static DragOptions ReadOptions()
    {
        SceneViewSettings? settings = SceneViewPanel.ActiveInstance?.Settings;
        bool snap = Input.IsCtrlPressed;
        return new DragOptions(
            settings is not null && (snap || settings.MoveSnapEnabled) ? settings.MoveSnapSizes : Float3.Zero,
            settings is not null && (snap || settings.AngleSnapEnabled) ? settings.RotateSnap : 0f,
            Input.IsAltPressed, Input.IsShiftPressed);
    }

    /// <summary>The handle closest to the mouse, in the logical pixels it is drawn in.</summary>
    private HandlePoint? Pick(Camera camera, Rect viewport, Float2 mouse)
    {
        Project(camera, viewport);
        float best = HitRadius * HitRadius;
        HandlePoint? found = null;
        foreach ((HandlePoint point, Float2 screen, _) in _visible)
        {
            float distance = Float2.DistanceSquared(screen, mouse);
            if (distance >= best) continue;
            best = distance;
            found = point;
        }
        return found;
    }

    /// <summary>
    /// With gizmos switched off the outline of the component is drawn anyway while it is edited: dots without a shape
    /// say nothing.
    /// </summary>
    private void KeepGizmoVisible()
    {
        if (SceneViewPanel.ActiveInstance?.Settings.ShowGizmos != false) return;
        if (SceneViewPanel.ActiveInstance.Camera is { } editorCamera) editorCamera.ForceActiveColliderGizmo = true;
        if (SceneViewPanel.AnyShowsGizmos || GameViewPanel.AnyShowsGizmos) return; // recorded with all the others
        Debug.BeginGizmoObject(Target);
        try { Target.DrawGizmosSelected(); }
        finally { Debug.EndGizmoObject(); }
    }

    // ---- Drawing ---------------------------------------------------------------------------------

    /// <inheritdoc/>
    public bool DrawToolbar(Paper paper, string id, Scribe.FontFile font)
    {
        if (!CloseIfStale()) PhysicsSceneToolbar.DrawButton(paper, id, Target.GameObject);
        return false;
    }

    /// <inheritdoc/>
    public void DrawOverlay(Quill.Canvas canvas, Rect viewport)
    {
        if (!IsLive || FindCamera(viewport) is not { } camera) return;
        Project(camera, viewport);
        foreach ((HandlePoint point, Float2 p, Float2? foot) in _visible)
        {
            bool hot = _gesture is not null ? _gesture.Handle == point.Handle : ReferenceEquals(_hoverCamera, camera) && _hover == point.Handle;
            bool faint = point.Look == HandleLook.Faint;
            Color fill = hot ? Color.Gold : faint ? Color.White : Color.FromArgb(96, 247, 143);
            if (foot is { } from)
            {
                canvas.BeginPath();
                canvas.MoveTo(from.X, from.Y);
                canvas.LineTo(p.X, p.Y);
                canvas.SetStrokeColor(fill);
                canvas.SetStrokeWidth(1f);
                canvas.Stroke();
            }
            if (point.Look == HandleLook.Square)
            {
                canvas.RectFilled(p.X - 6, p.Y - 6, 12, 12, Color.Black);
                canvas.RectFilled(p.X - 5, p.Y - 5, 10, 10, fill);
                canvas.RectFilled(p.X - 3, p.Y - 3, 6, 6, Color.Black);
            }
            else
            {
                float radius = hot ? 5 : faint ? 3 : 4;
                canvas.CircleFilled(p.X, p.Y, radius + 1, Color.Black);
                canvas.CircleFilled(p.X, p.Y, radius, fill);
            }
        }
    }

    private void Project(Camera camera, Rect viewport)
    {
        _points.Clear();
        _visible.Clear();
        Float3 eye = camera.Transform.Position, forward = camera.Transform.Forward;
        _handles.Collect(forward, _points);

        Float4x4 viewProjection = camera.ProjectionMatrix * camera.ViewMatrix;
        foreach (HandlePoint point in _points)
        {
            float depth = Float3.Dot(point.World - eye, forward);
            if (depth < camera.NearClipPlane || depth > camera.FarClipPlane) continue;
            if (GizmoUtils.WorldToScreen(viewport, viewProjection, point.World) is { } screen && viewport.Contains(screen))
                _visible.Add((point, screen, point.Foot is { } foot ? GizmoUtils.WorldToScreen(viewport, viewProjection, foot) : null));
        }
    }

    /// <summary>
    /// The overlay is painted after all Scene views had their input and is only told its place in the window, so the
    /// places of the views are noted here.
    /// </summary>
    private void RememberView(Camera camera, Rect viewport, Float2 mousePos)
    {
        Float2 pointer = EditorApplication.Instance?.PaperInstance?.PointerPos ?? mousePos;
        _views.RemoveAll(static other => other.Camera.IsDisposed);
        int index = _views.FindIndex(other => ReferenceEquals(other.Camera, camera));
        var view = new View(camera, pointer - mousePos, viewport.Size);
        if (index < 0) _views.Add(view);
        else _views[index] = view;
    }

    private Camera? FindCamera(Rect viewport)
    {
        // Without input, as with the hand tool, no view has reported yet.
        Camera? best = _views.Count == 0 ? SceneViewPanel.ActiveInstance?.Camera?.Camera : null;
        float bestDistance = float.MaxValue;
        foreach (View view in _views)
        {
            float distance = Float2.DistanceSquared(view.Position, viewport.Min) + Float2.DistanceSquared(view.Size, viewport.Size);
            if (view.Camera.IsDisposed || distance >= bestDistance) continue;
            bestDistance = distance;
            best = view.Camera;
        }
        return best;
    }
}
