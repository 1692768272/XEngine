// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;

using XEngine.Editor;
using XEngine.Editor.Core;
using XEngine.Editor.GUI;
using XEngine.Editor.GUI.CustomEditors;
using XEngine.Editor.GUI.Panels;
using XEngine.Editor.GUI.SceneView;
using XEngine.Editor.Theming;
using XEngine.OrigamiUI;
using XEngine.PaperUI;
using XEngine.Runtime;
using XEngine.Runtime.Resources;
using XEngine.Vector;

using Color = System.Drawing.Color;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// What the Scene view uses while an object with physics components is selected and nothing is edited: it only adds the
/// button that starts editing to the Scene tools.
/// </summary>
/// <remarks>
/// The registry takes one component type per class, hence the empty classes below. The low priority leaves an object
/// that also is a light, a terrain, a sprite or UI to the tools of those; the button in the Inspector works there too.
/// </remarks>
internal abstract class PhysicsSceneToolbar : ISceneViewEditor
{
    private static readonly List<MonoBehaviour> s_components = [];

    private GameObject? _target;

    /// <inheritdoc/>
    public int Priority => 30;

    /// <inheritdoc/>
    public void OnActivate(GameObject target) => _target = target;

    /// <inheritdoc/>
    public void OnDeactivate() => _target = null;

    /// <inheritdoc/>
    public bool DrawToolbar(Paper paper, string id, Scribe.FontFile font)
    {
        if (_target is { IsDisposed: false }) DrawButton(paper, id, _target);
        return false;
    }

    /// <inheritdoc/>
    public bool OnSceneInput(Camera camera, Scene scene, Rect viewport, Ray mouseRay, Float2 mousePos, bool viewportHovered)
    {
        // The Scene view looks for a tool only when the selection changes. Let it look again when a light or the like was
        // added to this object, or the last physics component removed.
        if (_target is not { IsDisposed: false } target || !ReferenceEquals(EditorRegistries.FindSceneViewEditor(target), this))
            SceneViewPanel.DeactivateSceneViewEditor();
        return false;
    }

    /// <summary>Draws the edit button for an object, highlighted while one of its components is edited.</summary>
    internal static void DrawButton(Paper paper, string id, GameObject target)
    {
        CollectEditable(target);
        bool any = s_components.Count > 0;
        s_components.Clear();
        if (!any || Selection.Count != 1 || !ReferenceEquals(target.Scene, Scene.Current)) return;

        var editor = SceneViewPanel.ActiveSceneViewEditor as PhysicsSceneEditor;
        bool editing = editor is not null;
        var chrome = EditorTheme.SceneViewChrome;
        Color tint = !editing ? EditorTheme.Ink300 : EditorTheme.IsLight ? EditorTheme.Ink500 : Color.White;
        paper.Box(id + "_physics").Size(37, chrome.ControlHeight).Rounded(3)
            .BackgroundColor(editing ? chrome.ButtonChecked : chrome.ButtonNormal)
            .Hovered.BackgroundColor(editing ? chrome.ButtonCheckedHover : chrome.ButtonHover).End()
            .Icon(paper, ColliderEditor.EditIcon, tint, size: 16)
            .Tooltip(editor is not null ? PhysicsInspector.FinishLabel(editor.Target) : "Edit Physics Shape or Joint")
            // Not with the object as a separate argument: used handlers of that kind wait in a pool of PaperUI, and one of
            // them would keep this assembly loaded when the scripts are compiled again.
            .OnClick(e => Choose(target, e.PointerPosition));
    }

    private static void Choose(GameObject target, Float2 pointer)
    {
        if (target.IsDisposed) return;
        if (SceneViewPanel.ActiveSceneViewEditor is PhysicsSceneEditor active && ReferenceEquals(active.Target.GameObject, target))
        {
            PhysicsSceneEditor.Toggle(active.Target);
            return;
        }

        CollectEditable(target);
        if (s_components.Count == 1)
        {
            PhysicsSceneEditor.Toggle(s_components[0]);
        }
        else if (s_components.Count > 1)
        {
            // Bound to the components, not to their numbers: the menu may still be open when one is removed.
            MonoBehaviour[] choices = s_components.ToArray();
            Origami.ContextMenu(pointer.X, pointer.Y, menu =>
            {
                menu.Header("Edit Physics Shape or Joint");
                for (int i = 0; i < choices.Length; i++)
                {
                    MonoBehaviour component = choices[i];
                    menu.Item($"{i + 1}. {PropertyGridUtils.NicifyName(component.GetType().Name)}", () => PhysicsSceneEditor.Toggle(component));
                }
            });
        }
        s_components.Clear();
    }

    private static void CollectEditable(GameObject target)
    {
        target.GetComponents(s_components);
        s_components.RemoveAll(static component => !ComponentHandles.CanEdit(component));
    }
}

[SceneViewEditorFor(typeof(Collider))]
internal sealed class ColliderToolbar : PhysicsSceneToolbar;

[SceneViewEditorFor(typeof(PhysicsConstraint))]
internal sealed class JointToolbar : PhysicsSceneToolbar;

[SceneViewEditorFor(typeof(WheelCollider))]
internal sealed class WheelToolbar : PhysicsSceneToolbar;

[SceneViewEditorFor(typeof(CharacterController))]
internal sealed class CharacterControllerToolbar : PhysicsSceneToolbar;

[SceneViewEditorFor(typeof(TriggerVolume))]
internal sealed class TriggerVolumeToolbar : PhysicsSceneToolbar;
