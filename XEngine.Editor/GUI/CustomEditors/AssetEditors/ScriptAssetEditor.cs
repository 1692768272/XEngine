using System;
using System.IO;
using System.Text.RegularExpressions;

using XEngine.Editor.Core;
using XEngine.Editor.GUI;
using XEngine.Editor.GUI.Panels;
using XEngine.Editor.Importers;
using XEngine.Editor.Projects;
using XEngine.Editor.Theming;
using XEngine.Editor.Utils;
using XEngine.OrigamiUI;
using XEngine.PaperUI;
using XEngine.PaperUI.LayoutEngine;
using XEngine.Runtime;

namespace XEngine.Editor.Inspector;

/// <summary>Read-only Inspector for C# source assets. Scripts are compiled by the project compiler and
/// have no runtime EngineObject; the Inspector therefore keeps the source preview and open action tied
/// to the importer entry instead of drawing a fake serialized component.</summary>
[CustomAssetEditor(typeof(ScriptImporter))]
public sealed class ScriptAssetEditor : AssetImporterEditor
{
    private static readonly Regex s_executionOrderRegex = new(
        @"\[\s*(?:[\w.]+\.)?ExecutionOrder(?:Attribute)?\s*\(\s*(-?\d+)\s*\)\s*\]",
        RegexOptions.Compiled);

    /// <summary>Only this much of a file is read, so selecting a huge one cannot stall the editor.</summary>
    private const int MaxSourceCharacters = 2_000_000;

    private Guid _sourceGuid;
    private long _sourceTicks;
    private string? _preview;
    private string _lines = string.Empty;
    private string _characters = string.Empty;
    private int? _executionOrder;
    private string? _sourceError;

    internal override bool InspectFromMetadata => true;

    public override AssetInspectorCapabilities Capabilities => new(
        CanEdit: false,
        HasImporterSettings: false,
        SupportsSubAssets: false,
        SupportsMultiEdit: false,
        SupportsPreview: false,
        PreviewKind: AssetPreviewKind.None,
        ThumbnailKind: AssetPreviewKind.Script);

    public override void OnGUI(Paper paper, string id, AssetEntry entry, EngineObject? asset)
    {
        if (Project.Current == null || !Project.Current.TryGetEditableAssetPath(entry.Path, out string path)) return;
        LoadSource(entry.Guid, path);

        id = $"{id}_{entry.Guid:N}";
        Origami.Header(paper, $"{id}_header", $"{EditorIcons.FileCode}  C# Script").Show();
        Origami.Label(paper, $"{id}_path", $"Path: {entry.Path}").Show();
        if (_preview == null)
        {
            Origami.Label(paper, $"{id}_error", _sourceError ?? "Script source is unavailable.").Show();
            return;
        }

        EditorGUI.Row(paper, $"{id}_language", "Language", () =>
            paper.Box($"{id}_language_value").Height(EditorTheme.RowHeight).Text("C#", EditorTheme.DefaultFont!)
                .TextColor(EditorTheme.Ink400).FontSize(EditorTheme.FontSizeSmall));
        EditorGUI.Row(paper, $"{id}_lines", "Lines", () =>
            paper.Box($"{id}_lines_value").Height(EditorTheme.RowHeight).Text(_lines, EditorTheme.DefaultFont!)
                .TextColor(EditorTheme.Ink400).FontSize(EditorTheme.FontSizeSmall));
        EditorGUI.Row(paper, $"{id}_characters", "Characters", () =>
            paper.Box($"{id}_characters_value").Height(EditorTheme.RowHeight).Text(_characters, EditorTheme.DefaultFont!)
                .TextColor(EditorTheme.Ink400).FontSize(EditorTheme.FontSizeSmall));
        EditorGUI.Row(paper, $"{id}_exec_order", "Execution Order", () =>
            paper.Box($"{id}_exec_order_value").Height(EditorTheme.RowHeight)
                .Text(_executionOrder.HasValue ? _executionOrder.Value.ToString() : "Default (0)", EditorTheme.DefaultFont!)
                .TextColor(EditorTheme.Ink400).FontSize(EditorTheme.FontSizeSmall));

        using (paper.Row($"{id}_actions").Width(UnitValue.Stretch()).Height(26).Padding(4, 4, 2, 2).RowBetween(6).Enter())
        {
            Origami.Button(paper, $"{id}_open", "Open...",
                () => EditorUtils.OpenFileSystemPath(path)).Height(22).Show();
            Origami.Button(paper, $"{id}_exec_btn", "Execution Order...",
                () => EditorApplication.Instance?.OpenPanel(typeof(ProjectSettingsPanel))).Height(22)
                .Tooltip("Open Project Settings (Script Execution Order via [ExecutionOrder(n)])").Show();
        }

        EditorGUI.SectionHeader(paper, $"{id}_source_header", "Source Preview");
        CodeView.Draw(paper, $"{id}_source", _preview);
    }

    internal static int? ParseExecutionOrder(string source)
    {
        if (string.IsNullOrEmpty(source)) return null;
        Match m = s_executionOrderRegex.Match(source);
        return m.Success && int.TryParse(m.Groups[1].Value, out int order) ? order : null;
    }

    private void LoadSource(Guid guid, string path)
    {
        long ticks = File.Exists(path) ? File.GetLastWriteTimeUtc(path).Ticks : 0;
        if (_sourceGuid == guid && _sourceTicks == ticks && (_preview != null || _sourceError != null)) return;
        _sourceGuid = guid;
        _sourceTicks = ticks;
        _preview = null;
        _sourceError = null;
        try
        {
            if (!File.Exists(path))
            {
                _sourceError = "Script source file is missing.";
                return;
            }
            // Inspected once here, not on every frame the script stays selected.
            string source = ReadSource(path, out bool complete);
            (int lines, int characters) = SourceStats(source);
            _lines = complete ? lines.ToString() : $"{lines}+";
            _characters = complete ? characters.ToString() : $"{characters}+";
            _executionOrder = ParseExecutionOrder(source);
            _preview = CodeView.Preview(source);
        }
        catch (Exception ex) { _sourceError = $"Script source could not be read: {ex.Message}"; }
    }

    private static string ReadSource(string path, out bool complete)
    {
        complete = true;
        if (new FileInfo(path).Length <= MaxSourceCharacters) return File.ReadAllText(path);
        using var reader = new StreamReader(path);
        var buffer = new char[MaxSourceCharacters];
        int length = reader.ReadBlock(buffer, 0, buffer.Length);
        complete = reader.Peek() < 0;
        return new string(buffer, 0, length);
    }

    internal static (int Lines, int Characters) SourceStats(string source)
    {
        if (string.IsNullOrEmpty(source)) return (0, 0);
        int lines = 1;
        for (int i = 0; i < source.Length; i++)
            if (source[i] == '\n') lines++;
        return (lines, source.Length);
    }
}
