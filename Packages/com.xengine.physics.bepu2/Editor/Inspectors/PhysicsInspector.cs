// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Editor;
using XEngine.Editor.Core;
using XEngine.Editor.GUI;
using XEngine.Editor.GUI.CustomEditors;
using XEngine.Editor.Theming;
using XEngine.OrigamiUI;
using XEngine.PaperUI;
using XEngine.Rosetta;
using XEngine.Runtime;
using XEngine.Runtime.Resources;
using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Inspector of the physics components: a button that shows their Scene view handles, warnings about setups that do
/// nothing, then the normal fields.
/// </summary>
internal abstract class PhysicsInspector : CustomEditor
{
    private static readonly IOrigamiIcon s_fitIcon = (IOrigamiIcon?)EditorRasterIcon.TryLoad("Chrome.FitCollider")
        ?? new EditorGlyphIcon(EditorIcons.Expand);

    /// <summary>Label of the row with the edit button.</summary>
    protected abstract string EditLabel { get; }

    /// <summary>Tooltip of the edit button while the handles are shown.</summary>
    internal static string FinishLabel(MonoBehaviour component)
        => component is Collider ? Loc.Get("inspector.collider.finish") : "Finish Editing";

    public override void OnGUI(Paper paper, string id, object target)
    {
        var component = (MonoBehaviour)target;
        Undo.SnapshotIfInteracting(component, paper);
        if (ComponentHandles.CanEdit(component)) DrawTools(paper, id, component);
        if (FindProblem(component) is { } problem)
            InspectorMetadataBridge.DrawInfoBox(paper, id + "_problem", problem, InfoMessageType.Warning);
        DrawDefaultInspector(paper, id, component);
    }

    /// <summary>What keeps the component from working as set up, or null.</summary>
    protected virtual string? FindProblem(MonoBehaviour component) => null;

    private void DrawTools(Paper paper, string id, MonoBehaviour component)
    {
        bool editing = PhysicsSceneEditor.Find(component) is not null;
        string label = EditLabel;
        EditorGUI.Row(paper, id + "_col_tools", label, () =>
        {
            using var buttons = paper.Row(id + "_col_buttons").Height(22).RowBetween(4).Enter();
            var edit = Origami.IconButton(paper, id + "_col_edit", ColliderEditor.EditIcon, () => PhysicsSceneEditor.Toggle(component))
                .Width(32).Height(22).Rounding(3).Shadow(false)
                .Tooltip(editing ? FinishLabel(component) : label)
                .Disabled(!PhysicsSceneEditor.CanToggle(component));
            if (editing) edit.Primary();
            edit.Show();

            // A mesh collider is its mesh already and has no size.
            if (component is not Collider collider || component is MeshCollider) return;
            Origami.IconButton(paper, id + "_col_fit", s_fitIcon, () =>
            {
                Undo.Snapshot(collider);
                ColliderFitting.FitToMesh(collider);
            }).Width(32).Height(22).Rounding(3).Shadow(false)
                .Tooltip(Loc.Get("inspector.collider.fit_to_mesh"))
                .Disabled(collider.GameObject?.GetComponent<MeshRenderer>()?.Mesh.Res is null).Show();
        }, minHeight: 26);
    }
}

/// <summary>Resizes a collider to what the object shows.</summary>
public static class ColliderFitting
{
    /// <summary>
    /// Sizes the collider to the mesh on the same GameObject. False when there is no mesh to measure or the collider has
    /// no size.
    /// </summary>
    public static bool FitToMesh(Collider collider)
    {
        Mesh? mesh = collider.GameObject?.GetComponent<MeshRenderer>()?.Mesh.Res;
        if (mesh is null) return false;

        AABB bounds = mesh.bounds;
        Float3 meshSize = bounds.Max - bounds.Min;
        if (meshSize.X <= 0f && meshSize.Y <= 0f && meshSize.Z <= 0f) return false;

        // Centre and size are in the turned space of the collider.
        Quaternion turn = Quaternion.Inverse(Quaternion.FromEuler(collider.Rotation));
        var min = new Float3(float.PositiveInfinity);
        var max = new Float3(float.NegativeInfinity);
        for (int i = 0; i < 8; i++)
        {
            Float3 corner = turn * new Float3((i & 1) == 0 ? bounds.Min.X : bounds.Max.X,
                (i & 2) == 0 ? bounds.Min.Y : bounds.Max.Y, (i & 4) == 0 ? bounds.Min.Z : bounds.Max.Z);
            for (int axis = 0; axis < 3; axis++)
            {
                min[axis] = MathF.Min(min[axis], corner[axis]);
                max[axis] = MathF.Max(max[axis], corner[axis]);
            }
        }
        Float3 size = max - min;
        Float3 center = (max + min) * 0.5f;
        if (!collider.Rotation.Equals(Float3.Zero)) (size, center) = (DragMath.Tidy(size), DragMath.Tidy(center));

        float radius = MathF.Max(size.X, size.Z) * 0.5f;
        switch (collider)
        {
            case BoxCollider box:
                box.Center = center;
                box.Size = size;
                return true;
            case SphereCollider sphere:
                sphere.Center = center;
                sphere.Radius = MathF.Max(meshSize.X, MathF.Max(meshSize.Y, meshSize.Z)) * 0.5f;
                return true;
            case CapsuleCollider capsule:
                capsule.Center = center;
                capsule.Radius = radius;
                capsule.Height = size.Y;
                return true;
            case CylinderCollider cylinder:
                cylinder.Center = center;
                cylinder.Radius = radius;
                cylinder.Height = size.Y;
                return true;
            case ConeCollider cone:
                cone.Center = center - Float3.UnitY * (size.Y * 0.25f);
                cone.Radius = radius;
                cone.Height = size.Y;
                return true;
            default:
                return false;
        }
    }
}
