// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using XEngine.Editor;
using XEngine.Editor.Core;
using XEngine.Editor.GUI;
using XEngine.Editor.GUI.Panels;
using XEngine.Editor.GUI.SceneView;
using XEngine.Editor.Theming;
using XEngine.OrigamiUI;
using XEngine.PaperUI;
using XEngine.Rosetta;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// The small panel in the Scene view that shows the numbers behind the handles while a component is edited, like the one
/// of the collider handles of the editor.
/// </summary>
internal static class HandleFieldsOverlay
{
    private const string Id = "physics-bepu2";

    private static readonly List<SceneOverlayHost> s_hosts = [];

    /// <summary>Adds the panel to a Scene view that does not have it yet. Not while the view draws its overlays.</summary>
    public static void AddTo(SceneViewPanel panel)
    {
        SceneOverlayHost host = panel._overlays;
        if (host.Find(Id) is not null) return;
        host.Add(new SceneOverlay(Id, "Edit Physics", EditorIcons.VectorSquare, static (paper, _) => Draw(paper))
        {
            IsAvailable = static () => SceneViewPanel.ActiveSceneViewEditor is PhysicsSceneEditor,
            ShowInOverlayBar = false,
            Corner = OverlayCorner.BottomLeft,
            Offset = new Float2(54, 48),
            Width = 286,
        });
        s_hosts.Add(host);
    }

    /// <summary>The Scene views survive a reload of this assembly and would keep the old one alive.</summary>
    [OnAssemblyUnload]
    private static void RemoveAll()
    {
        foreach (SceneOverlayHost host in s_hosts)
            if (host.Overlays is List<SceneOverlay> overlays) overlays.RemoveAll(static overlay => overlay.Id == Id);
        s_hosts.Clear();
    }

    private static void Draw(Paper paper)
    {
        if (SceneViewPanel.ActiveSceneViewEditor is PhysicsSceneEditor { Target: { IsDisposed: false } target }) DrawFields(paper, target);
    }

    /// <summary>Draws the fields of a component.</summary>
    internal static void DrawFields(Paper paper, MonoBehaviour target)
    {
        using var scope = Undo.BeginNumericFields(target, paper);
        string id = "sv_physics_" + scope.Identity;
        string hint = "Ctrl snaps while dragging";
        switch (target)
        {
            case WheelCollider wheel:
                Number("Radius", wheel.Radius, value => wheel.Radius = value);
                Number("Width", wheel.Width, value => wheel.Width = value);
                Number("Travel", wheel.SuspensionDistance, value => wheel.SuspensionDistance = value);
                break;
            case PhysicsConstraint joint:
                DrawJoint(joint);
                break;
            default:
                DrawShape(target);
                if (target is Collider and not MeshCollider) hint = Loc.Get("inspector.collider.symmetric");
                break;
        }
        Origami.Label(paper, id + "_hint", hint).Show();
        Origami.Button(paper, id + "_finish", PhysicsInspector.FinishLabel(target), () =>
        {
            if (PhysicsSceneEditor.Find(target) is not null) PhysicsSceneEditor.Toggle(target);
        }).Show();

        void Row(string label, Action draw) => EditorGUI.Row(paper, id + label, label, draw, labelWidth: 60, compact: true);

        void Number(string label, float value, Action<float> set)
            => Row(label, () => Origami.NumericField(paper, id + label + "_v", value, set).Show());

        void Vector(string label, Float3 value, Action<Float3> set)
            => Row(label, () => Origami.Float3Field(paper, id + label + "_v", value, set).Show());

        void DrawShape(MonoBehaviour component)
        {
            Vector(Loc.Get("inspector.collider.center"), CenterOf(component), value => SetCenter(component, value));
            ShapeGeometry shape = ShapeGeometry.Read(component);
            if (shape.Kind == ShapeKind.Box)
            {
                Vector(Loc.Get("inspector.size"), shape.Size, value => (ShapeGeometry.Read(component) with { Size = value }).Apply(component));
            }
            else if (shape.Kind != ShapeKind.Mesh)
            {
                Number(Loc.Get("inspector.collider.radius"), shape.Size.X * 0.5f, value =>
                {
                    ShapeGeometry now = ShapeGeometry.Read(component);
                    now.Resize(0, 1, value - now.Size.X * 0.5f, symmetric: true).Apply(component);
                });
                if (shape.HasHeight)
                    Number(Loc.Get("build.height"), shape.Size.Y, value =>
                    {
                        ShapeGeometry now = ShapeGeometry.Read(component);
                        if (component is CharacterController)
                        {
                            now.Resize(1, 1, value - now.Size.Y, symmetric: false).Apply(component); // it stands on its centre
                            return;
                        }
                        now.Resize(1, 1, (value - now.Size.Y) * (now.Kind == ShapeKind.Cone ? 0.75f : 0.5f), symmetric: true).Apply(component);
                    });
            }
        }

        void DrawJoint(PhysicsConstraint joint)
        {
            JointLayout layout = JointLayout.Read(joint);
            if (layout.Anchor is { } anchor) Vector("Anchor", anchor, value => (JointLayout.Read(joint) with { Anchor = value }).Apply(joint));
            if (layout.ConnectedAnchor is { } other) Vector("Connected", other, value => (JointLayout.Read(joint) with { ConnectedAnchor = value }).Apply(joint));
            if (layout.Axis is { } axis) Vector("Axis", axis, value => (JointLayout.Read(joint) with { Axis = value }).Apply(joint));
            if (layout.ConnectedAxis is { } second) Vector("Axis 2", second, value => (JointLayout.Read(joint) with { ConnectedAxis = value }).Apply(joint));
            if (layout.Target is { } rest) Number("Target", rest, value => (JointLayout.Read(joint) with { Target = value }).Apply(joint));
            Limit(layout.Limit, static (now, limit) => now with { Limit = limit });
            Limit(layout.SecondLimit, static (now, limit) => now with { SecondLimit = limit });

            void Limit(JointLimit limit, Func<JointLayout, JointLimit, JointLayout> with)
            {
                if (limit.Kind == LimitKind.None) return;
                // As the Inspector shows them: next to a target the limits are relative to it.
                float origin = layout.Target ?? 0f;
                if (!limit.Single)
                    Number("Min", limit.Min - origin, value => with(JointLayout.Read(joint), limit with { Min = value + origin }).Apply(joint));
                string label = !limit.Single ? "Max" : limit.Kind switch { LimitKind.Turn => "Twist", LimitKind.Tilt => "Swing", _ => "Distance" };
                Number(label, limit.Max - origin, value => with(JointLayout.Read(joint), limit with { Max = value + origin }).Apply(joint));
            }
        }
    }

    private static Float3 CenterOf(MonoBehaviour component) => component switch
    {
        Collider collider => collider.Center,
        TriggerVolume volume => volume.Center,
        _ => ((CharacterController)component).Center
    };

    private static void SetCenter(MonoBehaviour component, Float3 value)
    {
        switch (component)
        {
            case Collider collider:
                collider.Center = value;
                collider.OnValidate();
                break;
            case TriggerVolume volume: volume.Center = value; break;
            case CharacterController controller: controller.Center = value; break;
        }
    }
}
