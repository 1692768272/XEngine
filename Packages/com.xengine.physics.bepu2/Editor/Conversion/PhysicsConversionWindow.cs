// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.IO;
using System.Threading;
using System.Threading.Tasks;

using XEngine.Async;
using XEngine.Editor;
using XEngine.Editor.Core;
using XEngine.Editor.Core.Progress;
using XEngine.Editor.GUI;
using XEngine.Editor.GUI.SceneView;
using XEngine.Editor.Projects;
using XEngine.Editor.Theming;
using XEngine.OrigamiUI;
using XEngine.PaperUI;
using XEngine.PaperUI.LayoutEngine;
using XEngine.Runtime;
using XEngine.Runtime.Resources;
using XEngine.Scribe;

using Color = System.Drawing.Color;
using TextAlignment = XEngine.PaperUI.TextAlignment;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Converts physics components between the built-in physics and this package: shows first what will change and what
/// cannot, then converts the selection, the open scene or prefab, or the whole project.
/// </summary>
internal sealed class PhysicsConversionWindow : DockPanel, IScriptReloadCleanup
{
    private enum Scope { Selection, Scene, Project }

    private const string Menu = "Tools/Physics (Bepu2)/";
    private const int MaximumRows = 200;
    private const string SceneWaits = " The open scene comes back when the scripts have compiled. If they have errors, fix those in the Console first.";

    private static readonly string[] s_scopeHelp =
    [
        "Converts the selected objects with their children, in one undo step. Objects that belong together, such as both ends of a joint or a whole prefab instance, are included.",
        "Converts all objects of the open scene, or the prefab you are editing, in one undo step.",
        "Converts every scene, prefab and other asset in Assets and in packages embedded in the project, and switches the scripts. The originals are kept in Library/PhysicsConversion until you delete that folder.",
    ];

    private ConversionDirection _direction = ConversionDirection.ToBepu2;
    private Scope _scope = Scope.Scene;
    private bool _withPrefabs = true;

    private SceneConversion? _scenePlan;
    private ProjectConversion? _projectPlan;
    private long _planVersion;
    private string _status = "";
    private ConversionBackup? _backup;
    private bool _backupKnown;

    // One background job at a time: a check or a conversion of the project.
    private Task? _job;
    private Action? _whenDone;
    private IDisposable? _writing;
    private CancellationTokenSource? _cancel;
    private ProgressHandle _progress;
    private DialogModal? _dialog;
    private volatile string _step = "";
    private volatile int _current, _total;

    public override string Title => "Convert Physics";
    public override string Icon => EditorIcons.RightLeft;

    // ---- Menu ----

    [MenuItem(Menu + "Convert...", priority: 90, Icon = EditorIcons.RightLeft)]
    private static void Open() => Show(null, null);

    [MenuItem(Menu + "Convert Selection to Bepu2", priority: 91, Separator = true)]
    private static void SelectionToBepu2() => Show(Scope.Selection, ConversionDirection.ToBepu2);

    [MenuItem(Menu + "Convert Selection to Built-in", priority: 92)]
    private static void SelectionToBuiltIn() => Show(Scope.Selection, ConversionDirection.ToBuiltIn);

    [MenuItem(Menu + "Convert Selection to Bepu2", isValidate: true)]
    [MenuItem(Menu + "Convert Selection to Built-in", isValidate: true)]
    private static bool HasSelection() => Selection.GetActiveAs<GameObject>() is not null;

    [MenuItem(Menu + "Convert Open Scene to Bepu2", priority: 93)]
    private static void SceneToBepu2() => Show(Scope.Scene, ConversionDirection.ToBepu2);

    [MenuItem(Menu + "Convert Open Scene to Built-in", priority: 94)]
    private static void SceneToBuiltIn() => Show(Scope.Scene, ConversionDirection.ToBuiltIn);

    [MenuItem(Menu + "Convert Project to Bepu2", priority: 95, Separator = true)]
    private static void ProjectToBepu2() => Show(Scope.Project, ConversionDirection.ToBepu2);

    [MenuItem(Menu + "Convert Project to Built-in", priority: 96)]
    private static void ProjectToBuiltIn() => Show(Scope.Project, ConversionDirection.ToBuiltIn);

    private static void Show(Scope? scope, ConversionDirection? direction)
    {
        if (EditorApplication.Instance is not { } editor) return;
        editor.OpenPanel(typeof(PhysicsConversionWindow));
        if (scope == null || direction == null || editor.FindOpenPanel(typeof(PhysicsConversionWindow)) is not PhysicsConversionWindow window || window._job != null) return;
        (window._scope, window._direction) = (scope.Value, direction.Value);
        window.Check();
    }

    // ---- Jobs ----

    private void Discard() => (_scenePlan, _projectPlan, _status, _backupKnown) = (null, null, "", false);

    private void Check()
    {
        Discard();
        if (_scope == Scope.Project)
        {
            if (Project.Current is not { } project) return;
            var plan = new ProjectConversion(project, _direction);
            Start("Check physics components", cancellation => plan.Check(Report, cancellation), () => _projectPlan = plan);
            return;
        }

        if (Scene.Current is not { } scene) return;
        _scenePlan = SceneConversion.Plan(scene, _scope == Scope.Selection ? Selection.GetSelected<GameObject>() : null, _direction, _withPrefabs);
        _planVersion = EditorSceneManager.ChangeVersion;
    }

    private void Start(string title, Action<CancellationToken> work, Action whenDone)
    {
        _cancel = new CancellationTokenSource();
        CancellationToken cancellation = _cancel.Token;
        (_step, _current, _total) = ("", 0, 0);
        _whenDone = whenDone;
        // The status bar keeps the editor drawing while the job runs.
        _progress = EditorProgress.Start(EditorProgressKind.Custom, title, visibility: EditorProgressVisibility.StatusBarOnly);
        EditorProgress.RegisterCancel(_progress, _cancel.Cancel);
        _job = Task.Run(() => work(cancellation), CancellationToken.None);
        Watch().Forget();
    }

    // Not from drawing: the window may be closed or behind another tab when the job ends.
    private async XTask Watch()
    {
        while (_job != null)
        {
            await XTask.NextFrame();
            Poll();
        }
    }

    // Called from the job's thread.
    private void Report(int current, int total, string step) => (_current, _total, _step) = (current, total, step);

    private void Poll()
    {
        if (_job == null) return;
        if (!_job.IsCompleted)
        {
            EditorProgress.SetTotal(_progress, _total);
            EditorProgress.Report(_progress, _current, _step);
            return;
        }

        Task job = _job;
        _job = null;
        _backupKnown = false;
        _writing?.Dispose();
        _writing = null;
        _cancel?.Dispose();
        _cancel = null;
        if (_dialog != null) Modal.Remove(_dialog);
        _dialog = null;
        EditorProgress.Finish(_progress, job.IsCompletedSuccessfully, _status);
        EditorApplication.Instance?.InvalidateSurface(EditorSurfaceDirtyReason.ExplicitRepaint); // an idle editor draws only on request

        if (job.IsCompletedSuccessfully)
        {
            _whenDone?.Invoke();
            return;
        }
        ShowFailure(job.Exception!.InnerException!);
    }

    private void ShowFailure(Exception exception)
    {
        _status = exception switch
        {
            RollbackException => exception.Message,
            OperationCanceledException => "Cancelled. Nothing was changed.",
            _ => $"Failed, nothing was changed: {exception.Message}",
        };
        if (exception is not OperationCanceledException) Runtime.Debug.LogError($"[Physics conversion] {exception}");
    }

    private void Convert()
    {
        if (_scenePlan is { } scenePlan)
        {
            try
            {
                scenePlan.Run();
                Done(scenePlan.Report);
            }
            catch (Exception exception)
            {
                ShowFailure(exception);
            }
            _scenePlan = null;
            return;
        }

        if (_projectPlan is not { } plan || Project.Current is not { } project) return;
        ConversionReport report = plan.Report;
        List<string> changed = [];
        // Otherwise the editor imports half a conversion.
        _writing = EditorAssetBackend.Instance?.BeginBulkExternalWriteScope();
        Start("Convert physics components", cancellation => changed = plan.Run(Report, cancellation), () =>
        {
            bool waits = ConvertedProject.Reload(project, changed);
            Done(report);
            if (waits) _status += SceneWaits;
        });
        Discard();
        ShowProgressDialog();
    }

    private void Done(ConversionReport report)
    {
        _status = $"Converted {report.ComponentCount} components to {PhysicsTypeMap.TargetName(_direction)}.";
        Runtime.Debug.Log(report.ToString());
        Toasts.Success("Physics conversion", _status);
    }

    private void RestoreLast(ConversionBackup backup)
    {
        if (Project.Current is not { } project) return;
        List<string> changed = [], skipped = [], failed = [];
        using (EditorAssetBackend.Instance?.BeginBulkExternalWriteScope()) backup.Restore(changed, skipped, failed);
        bool waits = ConvertedProject.Reload(project, changed);
        Discard();
        _status = $"Put back {changed.Count} files.";
        if (waits) _status += SceneWaits;
        if (skipped.Count > 0)
        {
            _status += $" {skipped.Count} were changed after the conversion and stay as they are; the console lists them.";
            Runtime.Debug.LogWarning("[Physics conversion] Not put back, because they were changed later:\n" + string.Join('\n', skipped));
        }
        if (failed.Count > 0)
        {
            _status += $" {failed.Count} could not be written and are still converted; the console lists them. Close the programs that use them and put the originals back again.";
            Runtime.Debug.LogError("[Physics conversion] Not put back, because they could not be written:\n" + string.Join('\n', failed));
        }
    }

    // Keeps the user from editing or saving while the files change.
    private void ShowProgressDialog()
    {
        _dialog = Origami.Dialog("Converting physics components", paper => DrawProgress(paper, "bepu_conv_dialog"), 460, 120);
        _dialog.CloseOnEscape = false;
        _dialog.Button("Cancel", () => _cancel?.Cancel());
    }

    public override void OnClosed() => _cancel?.Cancel();

    /// <inheritdoc/>
    public void OnScriptReloadCleanup()
    {
        // The job runs code of the assembly that goes away.
        _cancel?.Cancel();
        try { _job?.Wait(TimeSpan.FromSeconds(5)); }
        catch (AggregateException) { } // the cancellation
        Poll();
        Discard();
    }

    // ---- Drawing ----

    public override void OnGUI(Paper paper, float width, float height)
    {
        if (EditorTheme.DefaultFont is not { } font) return;
        bool busy = _job != null;
        // The scene was edited since the check, by hand or by undo.
        if (_scenePlan != null && _planVersion != EditorSceneManager.ChangeVersion) _scenePlan = null;

        Origami.ScrollView(paper, "bepu_conv", width, height).Body(() =>
        {
            using (paper.Column("bepu_conv_body").Height(UnitValue.Auto).Padding(12, 12, 10, 14).ColBetween(8).Enter())
            {
                Paragraph(paper, "intro", "Replaces physics components by the ones of the other engine. Settings, order, references and prefab overrides stay.", EditorTheme.Ink400);
                Origami.ButtonGroup(paper, "bepu_conv_dir", (int)_direction, i => { _direction = (ConversionDirection)i; Discard(); })
                    .Item("Built-in to Bepu2").Item("Bepu2 to built-in").FullWidth().Disabled(busy).Show();
                Origami.ButtonGroup(paper, "bepu_conv_scope", (int)_scope, i => { _scope = (Scope)i; Discard(); })
                    .Item("Selection").Item(PrefabEditingMode.IsEditing ? "Open prefab" : "Open scene").Item("Whole project").FullWidth().Disabled(busy).Show();
                Paragraph(paper, "scope", s_scopeHelp[(int)_scope], EditorTheme.Ink400);
                if (_scope != Scope.Project)
                    Origami.Checkbox(paper, "bepu_conv_prefabs", _withPrefabs, on => { _withPrefabs = on; Discard(); })
                        .LabelRight("Also convert the prefab assets of converted instances").Show();

                if (busy)
                {
                    DrawProgress(paper, "bepu_conv_progress");
                    Origami.Button(paper, "bepu_conv_cancel", "Cancel", () => _cancel?.Cancel()).Show();
                }
                else
                {
                    Origami.Button(paper, "bepu_conv_check", "Check", Check).LeadingIcon(EditorIcons.MagnifyingGlass)
                        .Disabled(_scope == Scope.Selection && !HasSelection()).Tooltip("Shows what will change. Nothing is written.").Show();
                    if (_projectPlan != null) DrawScripts(paper, font, _projectPlan);
                    if ((_projectPlan?.Report ?? _scenePlan?.Report) is { } report) DrawReport(paper, font, report);
                    DrawConvert(paper);
                }
                if (_status.Length > 0) Paragraph(paper, "status", _status, EditorTheme.Ink500);
                if (!busy && _scope == Scope.Project) DrawRestore(paper);
            }
        });
    }

    private void DrawConvert(Paper paper)
    {
        if (_scenePlan == null && _projectPlan == null) return;
        bool ready = _scenePlan?.CanRun ?? _projectPlan!.CanRun;
        string? obstacle = _projectPlan != null ? ConvertedProject.Obstacle() : Application.IsPlaying ? "Stop playing first." : null;
        ConversionReport report = _scenePlan?.Report ?? _projectPlan!.Report;
        if (!ready)
            obstacle = report.CountNotes(ConversionSeverity.Error) > 0 ? "Solve the errors above first, then check again." : "There is nothing to convert.";
        if (obstacle != null) Paragraph(paper, "obstacle", obstacle, EditorTheme.Amber500);
        Origami.Button(paper, "bepu_conv_run", $"Convert to {PhysicsTypeMap.TargetName(_direction)}", Convert)
            .LeadingIcon(EditorIcons.RightLeft).Primary().Disabled(obstacle != null).Show();
    }

    private void DrawRestore(Paper paper)
    {
        if (!_backupKnown)
        {
            _backup = Project.Current is { } project ? ConversionBackup.FindLast(project) : null;
            _backupKnown = true;
        }
        if (_backup is not { } backup) return;
        EditorGUI.Divider(paper, "bepu_conv_div", 4);
        bool cutOff = backup.Info.State == ConversionBackup.State.Writing;
        Paragraph(paper, "backup", cutOff
            ? $"The conversion of {backup.Info.Time:g} was cut off, and up to {backup.Files.Count} files are still converted. Put the originals back before you go on."
            : $"Last conversion: {backup.Info.Time:g}, to {PhysicsTypeMap.TargetName(backup.Info.Direction)}, {backup.Files.Count} files.",
            cutOff ? EditorTheme.Red400 : EditorTheme.Ink400);
        string? obstacle = ConvertedProject.Obstacle();
        Origami.Button(paper, "bepu_conv_restore", "Put originals back", () => ConfirmRestore(backup))
            .LeadingIcon(EditorIcons.RotateLeft).Disabled(obstacle != null).Tooltip(obstacle ?? "").Show();
    }

    private void ConfirmRestore(ConversionBackup backup)
    {
        DialogModal dialog = Origami.Dialog("Put originals back", paper => Paragraph(paper, "restore_text",
            $"Replaces {backup.Files.Count} files by the ones from before the conversion. Files that were changed since then stay as they are.",
            EditorTheme.Ink400), 440);
        dialog.Button("Cancel", () => Modal.Remove(dialog));
        dialog.Button("Put back", () =>
        {
            Modal.Remove(dialog);
            RestoreLast(backup);
        }, OrigamiVariant.Primary);
    }

    private void DrawProgress(Paper paper, string id)
    {
        int total = _total;
        Origami.ProgressBar(paper, id, total > 0 ? (float)_current / total : 0f).Indeterminate(total == 0).Show();
        Paragraph(paper, id + "_step", total > 0 ? $"{_current} of {total}  {_step}" : _step, EditorTheme.Ink400);
    }

    private void DrawScripts(Paper paper, FontFile font, ProjectConversion plan)
    {
        if (plan.Assemblies.Count == 0) return;
        EditorGUI.SectionHeader(paper, "bepu_conv_scripts", "Scripts", compact: true);
        Paragraph(paper, "scripts_help", _direction == ConversionDirection.ToBepu2
            ? $"Scripts stay as they are. Each assembly below gets one small file, {ScriptAliases.FileName}, whose \"global using\" lines make Rigidbody3D, Physics, RaycastHit and so on mean this package's classes. "
              + "An assembly definition also gets a reference to the package. Without it, fields declared with the built-in classes lose their references."
            : $"The file {ScriptAliases.FileName} of each assembly below is deleted, so the class names mean the built-in ones again.", EditorTheme.Ink400);
        for (int i = 0; i < plan.Assemblies.Count; i++)
        {
            ScriptAssembly assembly = plan.Assemblies[i];
            using (paper.Row($"bepu_conv_asm{i}").Height(26).RowBetween(8).Enter())
            {
                Origami.Checkbox(paper, $"bepu_conv_asm_on{i}", assembly.Included, on => { assembly.Included = on; CheckAgain(plan); }).Disabled(assembly.HasSwitched)
                    .LabelRight(assembly.HasSwitched ? $"{assembly.Name}  (switched already)" : $"{assembly.Name}  ({assembly.Uses} uses)").Show();
                if (_direction == ConversionDirection.ToBepu2 && assembly.Included && assembly.AliasPath == null)
                    Origami.TextField(paper, $"bepu_conv_asm_dir{i}", Path.GetRelativePath(Project.Current!.RootPath, assembly.Folder).Replace('\\', '/'),
                        text => { assembly.Folder = Path.GetFullPath(text, Project.Current!.RootPath); CheckAgain(plan); }).SubmitOnEnter().Width(UnitValue.Stretch()).Show();
            }
        }
    }

    // Which scripts switch decides which references survive, so the whole report depends on it.
    private void CheckAgain(ProjectConversion previous)
    {
        if (Project.Current is not { } project) return;
        var plan = new ProjectConversion(project, _direction);
        plan.KeepChoices(previous);
        Discard();
        Start("Check physics components", cancellation => plan.Check(Report, cancellation), () => _projectPlan = plan);
    }

    private static void DrawReport(Paper paper, FontFile font, ConversionReport report)
    {
        EditorGUI.SectionHeader(paper, "bepu_conv_report", "Report", compact: true);
        using (paper.Row("bepu_conv_sum").Height(26).RowBetween(6).Enter())
        {
            EditorGUI.StatChip(paper, "bepu_conv_n", Plural(report.ComponentCount, "component"), font);
            EditorGUI.StatChip(paper, "bepu_conv_f", Plural(report.Targets.Count, "place"), font);
            EditorGUI.StatChip(paper, "bepu_conv_w", Plural(report.CountNotes(ConversionSeverity.Warning), "warning"), font);
            EditorGUI.StatChip(paper, "bepu_conv_e", Plural(report.CountNotes(ConversionSeverity.Error), "error"), font);
            Origami.Button(paper, "bepu_conv_copy", "Copy", () => Input.Clipboard = report.ToString()).Small().Tooltip("Copies the whole report as text.").Show();
        }

        for (int i = 0; i < report.Notes.Count; i++) DrawNote(paper, $"bepu_conv_note{i}", report.Notes[i]);
        for (int i = 0; i < Math.Min(report.Targets.Count, MaximumRows); i++)
        {
            ConversionTarget target = report.Targets[i];
            string id = $"bepu_conv_t{i}";
            int errors = target.CountNotes(ConversionSeverity.Error), warnings = target.CountNotes(ConversionSeverity.Warning);
            var badge = new List<string>(3);
            if (errors > 0) badge.Add(Plural(errors, "error"));
            if (warnings > 0) badge.Add(Plural(warnings, "warning"));
            if (target.ComponentCount > 0) badge.Add(target.ComponentCount.ToString());
            Origami.Foldout(paper, id, target.Name).Badge(string.Join(", ", badge))
                .DefaultExpanded(report.Targets.Count <= 3 || errors > 0)
                .Body(() =>
                {
                    using (paper.Column(id + "_b").Height(UnitValue.Auto).Padding(8, 8, 6, 8).ColBetween(4).Enter())
                    {
                        foreach ((string component, int count) in target.Components) Paragraph(paper, $"{id}_{component}", $"{count} x {component}", EditorTheme.Ink500);
                        if (target.TypeNames > 0) Paragraph(paper, id + "_names", $"{target.TypeNames} class names in animation curves, presets or graphs", EditorTheme.Ink500);
                        for (int n = 0; n < Math.Min(target.Notes.Count, MaximumRows); n++) DrawNote(paper, $"{id}_n{n}", target.Notes[n]);
                    }
                });
        }
        if (report.Targets.Count > MaximumRows)
            Paragraph(paper, "more", $"{report.Targets.Count - MaximumRows} more. \"Copy\" has all of them.", EditorTheme.Ink400);
    }

    private static string Plural(int count, string noun) => count == 1 ? $"1 {noun}" : $"{count} {noun}s";

    private static void DrawNote(Paper paper, string id, ConversionNote note)
    {
        (string icon, Color color) = note.Severity switch
        {
            ConversionSeverity.Error => (EditorIcons.CircleXmark, EditorTheme.Red400),
            ConversionSeverity.Warning => (EditorIcons.TriangleExclamation, EditorTheme.Amber500),
            _ => (EditorIcons.CircleInfo, EditorTheme.Ink400),
        };
        using (paper.Row(id).Height(UnitValue.Auto).RowBetween(6).Enter())
        {
            paper.Box(id + "_i").Width(16).Height(16).Text(icon, EditorTheme.DefaultFont!).TextColor(color)
                .FontSize(EditorTheme.FontSizeSmall).Alignment(TextAlignment.MiddleCenter).IsNotInteractable();
            Paragraph(paper, id + "_t", note.Where.Length > 0 ? $"{note.Where}: {note.Message}" : note.Message, EditorTheme.Ink400);
        }
    }

    private static void Paragraph(Paper paper, string id, string text, Color color)
        => paper.Box("bepu_conv_p_" + id).Width(UnitValue.Stretch()).Height(UnitValue.Auto).Text(text, EditorTheme.DefaultFont!)
            .TextColor(color).FontSize(EditorTheme.FontSizeSmall).Alignment(TextAlignment.Left).Wrap(TextWrapMode.Wrap).IsNotInteractable();
}
