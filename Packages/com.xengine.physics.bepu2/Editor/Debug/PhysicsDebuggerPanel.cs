// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Text.Json.Nodes;

using XEngine.Editor;
using XEngine.Editor.Core;
using XEngine.Editor.GUI;
using XEngine.Editor.Theming;
using XEngine.OrigamiUI;
using XEngine.PaperUI;
using XEngine.Runtime;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Counters and overlay switches of the Bepu physics of the open scene: what the Rendering Debugger shows for the
/// built-in physics. The switches are remembered with the window layout, as there.
/// </summary>
internal sealed class PhysicsDebuggerPanel : DockPanel
{
    private const string Menu = "Window/Analysis/Physics (Bepu2)/";

    public override string Title => "Physics Debugger (Bepu2)";
    public override string Icon => EditorIcons.Bug;

    [MenuItem(Menu + "Physics Debugger", priority: 22)]
    private static void Open() => EditorApplication.Instance?.OpenPanel(typeof(PhysicsDebuggerPanel));

    public override void OnGUI(Paper paper, float width, float height)
    {
        PhysicsDebugSnapshot snapshot = PhysicsDebugger.Capture();
        using (paper.Column("bepu_dbg").Size(width, height).Padding(8, 8, 6, 6).Clip().Enter())
        {
            Line("bodies", $"Bodies {snapshot.Bodies}  active {snapshot.ActiveBodies}  sleeping {snapshot.SleepingBodies}");
            Line("shapes", $"Shapes {snapshot.Shapes}  triggers {snapshot.Triggers}  overlaps {snapshot.SensorOverlaps}");
            Line("contacts", $"Contacts {snapshot.Contacts}");
            foreach (PhysicsOverlay overlay in PhysicsOverlay.All)
                EditorGUI.SettingsToggle(paper, "bepu_dbg_" + overlay.Name, overlay.Name, overlay.IsOn, on => overlay.IsOn = on,
                    separator: false, compact: true);
        }

        void Line(string id, string text)
        {
            if (EditorTheme.DefaultFont is not { } font) return;
            paper.Box("bepu_dbg_" + id).Height(20).Text(text, font).TextColor(EditorTheme.Ink500)
                .FontSize(EditorTheme.FontSize).Alignment(TextAlignment.MiddleLeft);
        }
    }

    public override bool SerializeState(JsonObject state)
    {
        foreach (PhysicsOverlay overlay in PhysicsOverlay.All) state[overlay.Key] = overlay.IsOn;
        return true;
    }

    public override void RestoreState(JsonObject state)
    {
        foreach (PhysicsOverlay overlay in PhysicsOverlay.All)
            if (state[overlay.Key]?.GetValue<bool>() is bool on) overlay.IsOn = on;
    }
}

/// <summary>One overlay of <see cref="PhysicsDebugger"/> with its menu item.</summary>
internal sealed class PhysicsOverlay(string name, string key, Func<bool> get, Action<bool> set)
{
    private const string Menu = "Window/Analysis/Physics (Bepu2)/";
    private const string Colliders = "Draw Colliders", Contacts = "Draw Contacts", Sleeping = "Draw Sleeping", Velocities = "Draw Velocities";

    /// <summary>Every overlay, in the order of the menu.</summary>
    public static readonly PhysicsOverlay[] All =
    [
        new(Colliders, "drawColliders", static () => PhysicsDebugger.DrawColliders, static on => PhysicsDebugger.DrawColliders = on),
        new(Contacts, "drawContacts", static () => PhysicsDebugger.DrawContacts, static on => PhysicsDebugger.DrawContacts = on),
        new(Sleeping, "drawSleeping", static () => PhysicsDebugger.DrawSleeping, static on => PhysicsDebugger.DrawSleeping = on),
        new(Velocities, "drawVelocities", static () => PhysicsDebugger.DrawVelocities, static on => PhysicsDebugger.DrawVelocities = on)
    ];

    /// <summary>Label in the menu and the panel.</summary>
    public string Name { get; } = name;

    /// <summary>Name in the saved layout.</summary>
    public string Key { get; } = key;

    /// <summary>Whether it is drawn. Setting it redraws the Scene view.</summary>
    public bool IsOn
    {
        get => get();
        set
        {
            if (get() == value) return;
            set(value);
            EditorApplication.Instance?.InvalidateSurface(EditorSurfaceDirtyReason.SceneCamera | EditorSurfaceDirtyReason.ExplicitRepaint);
        }
    }

    private void Toggle() => IsOn = !IsOn;

    /// <summary>
    /// A menu attribute cannot have a check mark, so the item gets one when the menu asks for the first time whether it
    /// is enabled, which is just before it draws the marks.
    /// </summary>
    private bool AddCheckMark()
    {
        MenuRegistry.Register(Menu + Name, Toggle, isChecked: get);
        return true;
    }

    [MenuItem(Menu + Colliders, priority: 23, Separator = true)] private static void ToggleColliders() => All[0].Toggle();
    [MenuItem(Menu + Colliders, isValidate: true)] private static bool CheckColliders() => All[0].AddCheckMark();
    [MenuItem(Menu + Contacts, priority: 24)] private static void ToggleContacts() => All[1].Toggle();
    [MenuItem(Menu + Contacts, isValidate: true)] private static bool CheckContacts() => All[1].AddCheckMark();
    [MenuItem(Menu + Sleeping, priority: 25)] private static void ToggleSleeping() => All[2].Toggle();
    [MenuItem(Menu + Sleeping, isValidate: true)] private static bool CheckSleeping() => All[2].AddCheckMark();
    [MenuItem(Menu + Velocities, priority: 26)] private static void ToggleVelocities() => All[3].Toggle();
    [MenuItem(Menu + Velocities, isValidate: true)] private static bool CheckVelocities() => All[3].AddCheckMark();
}
