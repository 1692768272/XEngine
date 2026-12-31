// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Buffers;
using System.Collections.Generic;
using System.IO;
using System.Threading;

using XEngine.Editor.Presets;
using XEngine.Editor.Projects;
using XEngine.Editor.Projects.Packages;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Converts all scenes, prefabs and other assets of the project on disk, together with the script assemblies. Either
/// everything is written or nothing.
/// </summary>
internal sealed class ProjectConversion
{
    // Text that is not an asset in Echo format, or not to be touched.
    private static readonly HashSet<string> s_otherText = new(StringComparer.OrdinalIgnoreCase)
        { ".meta", ".cs", ".asmdef", ".asmref", ".json", ".txt", ".bytes", ".textasset", ".xml", ".csv", ".md", ".gltf", ".atlas" };

    /// <summary>A file to convert and the fingerprint it had when the report was made.</summary>
    private readonly record struct AssetFile(string Path, string Hash);

    private readonly Project _project;
    private readonly ConversionDirection _direction;
    private readonly List<string> _roots;
    private readonly List<string> _readOnlyRoots = [];
    private readonly string _packageAssemblyPath;
    private readonly List<AssetFile> _files = [];
    private ScriptSwitch _switch = ScriptSwitch.None;

    /// <summary>The project's script assemblies that name physics classes, after <see cref="Check"/>.</summary>
    public List<ScriptAssembly> Assemblies { get; }

    public ConversionReport Report { get; }

    /// <summary>False when there is nothing to do or something in the way.</summary>
    public bool CanRun => (_files.Count > 0 || Assemblies.Exists(a => a.Switches && !a.HasSwitched)) && Report.CountNotes(ConversionSeverity.Error) == 0;

    /// <summary>
    /// Reads the project's structure. Call it on the main thread; <see cref="Check"/> may run on another one.
    /// </summary>
    public ProjectConversion(Project project, ConversionDirection direction)
    {
        _project = project;
        _direction = direction;
        Report = new ConversionReport { Direction = direction };
        Assemblies = ScriptAssembly.LoadAll(project);
        _roots = ScriptAssembly.EditableRoots(project);
        foreach (ResolvedPackage package in PackageManager.Resolve(project))
            if (package.Source != PackageSource.BuiltIn && package.Name != PhysicsTypeMap.PackageName && !_roots.Contains(package.ResolvedRoot)) _readOnlyRoots.Add(package.ResolvedRoot);
        foreach (string type in PresetUtility.AllDefaults.Keys)
            if (PhysicsTypeMap.ConvertTypeName(type, direction) != null)
                Report.Notes.Add(new ConversionNote(ConversionSeverity.Warning,
                    $"The default preset for {type.Split(',')[0]} applies to that class only. Set one for the {PhysicsTypeMap.TargetName(direction)} class in the preferences."));
        string compiled = Path.Combine(project.ScriptAssemblyPath, PhysicsTypeMap.PackageAssembly + ".dll");
        _packageAssemblyPath = File.Exists(compiled) ? compiled : typeof(Rigidbody3D).Assembly.Location;
    }

    /// <summary>Takes over which assemblies change sides and where their alias files go from an earlier check.</summary>
    public void KeepChoices(ProjectConversion previous)
    {
        foreach (ScriptAssembly earlier in previous.Assemblies)
            if (Assemblies.Find(a => a.Name == earlier.Name) is { } assembly)
                (assembly.Included, assembly.Folder) = (earlier.Included, earlier.Folder);
    }

    // ---- Check ----

    /// <summary>Goes through all files and scripts and fills in the report. Nothing is changed.</summary>
    /// <exception cref="OperationCanceledException">When <paramref name="cancellation"/> was requested.</exception>
    public void Check(Action<int, int, string> progress, CancellationToken cancellation)
    {
        progress(0, 0, "Scripts");
        var scripts = new ConversionTarget { Name = "Scripts" };
        _switch = ScriptAnalysis.Run(Assemblies, _direction, _packageAssemblyPath, scripts, cancellation);
        Assemblies.RemoveAll(a => a.Uses == 0);
        CheckAliasFiles(scripts);
        if (scripts.Notes.Count > 0) Report.Targets.Add(scripts);

        SearchValues<string> texts = SearchValues.Create(PhysicsTypeMap.SearchTexts(_direction), StringComparison.Ordinal);
        List<string> files = [];
        foreach (string root in _roots) FindFiles(root, files);
        files.Sort(StringComparer.OrdinalIgnoreCase);
        for (int i = 0; i < files.Count; i++)
        {
            cancellation.ThrowIfCancellationRequested();
            if (i % 16 == 0) progress(i, files.Count, Relative(files[i]));
            CheckFile(files[i], texts);
        }

        int readOnly = 0;
        files.Clear();
        foreach (string root in _readOnlyRoots) FindFiles(root, files);
        foreach (string file in files)
            try
            {
                if (Convert(file, texts, new ConversionTarget(), out _) != null) readOnly++;
            }
            catch (InvalidDataException) { } // the engine cannot read it either
        if (readOnly > 0)
            Report.Notes.Add(new ConversionNote(ConversionSeverity.Warning, $"{readOnly} files of read-only packages have such components too and stay as they are."));
        if (_direction == ConversionDirection.ToBepu2) FindModelColliders();
    }

    private void FindFiles(string root, List<string> into)
    {
        // Folders like Samples~ are ignored in packages only.
        bool isPackage = root != _project.AssetsPath;
        foreach (string file in Directory.EnumerateFiles(root, "*", SearchOption.AllDirectories))
            if (!s_otherText.Contains(Path.GetExtension(file)) && !(isPackage && PackageManager.IsUnderIgnoredPackageDir(file, root))) into.Add(file);
    }

    // Echo assets start with a brace. Everything else, most of it large, is told by its first bytes.
    private static bool MayHoldComponents(string path)
    {
        Span<byte> start = stackalloc byte[64];
        using FileStream stream = File.OpenRead(path);
        foreach (byte value in start[..stream.ReadAtLeast(start, start.Length, throwOnEndOfStream: false)])
        {
            if (value is 0xEF or 0xBB or 0xBF or (byte)' ' or (byte)'\t' or (byte)'\r' or (byte)'\n') continue;
            return value == (byte)'{';
        }
        return false;
    }

    private string? Convert(string path, SearchValues<string> texts, ConversionTarget target, out TextFile? file)
    {
        file = MayHoldComponents(path) ? TextFile.Read(path) : null;
        return file != null && file.Text.AsSpan().ContainsAny(texts) ? PhysicsFileConverter.Convert(file.Text, _direction, _switch, target) : null;
    }

    private void CheckFile(string path, SearchValues<string> texts)
    {
        var target = new ConversionTarget { Name = Relative(path) };
        try
        {
            if (Convert(path, texts, target, out TextFile? file) is { } converted)
            {
                // A second reader with the engine's own rules: what it cannot read must not be written.
                XEngine.Echo.EchoTextFormat.Read(converted, requireEndOfInput: true);
                if ((File.GetAttributes(path) & FileAttributes.ReadOnly) != 0)
                    target.Note(ConversionSeverity.Error, "The file is write-protected. Check it out in your version control first.");
                _files.Add(new AssetFile(path, TextFile.Hash(file!.Encode(file.Text))));
            }
        }
        catch (Exception exception) when (exception is not OperationCanceledException)
        {
            target.Note(ConversionSeverity.Warning, $"The file cannot be read and is left out: {exception.Message}");
        }
        if (target.ComponentCount > 0 || target.TypeNames > 0 || target.Notes.Count > 0) Report.Targets.Add(target);
    }

    private void CheckAliasFiles(ConversionTarget target)
    {
        foreach (ScriptAssembly assembly in Assemblies)
        {
            if (!assembly.Switches) continue;
            try { assembly.HasSwitched = assembly.Changes(_direction).Count == 0; }
            catch (Exception exception) when (exception is IOException or InvalidDataException)
            {
                target.Note(ConversionSeverity.Error, exception.Message, Relative(assembly.AsmdefPath!));
            }
            if (_direction != ConversionDirection.ToBepu2) continue;
            string? home = assembly.AsmdefPath != null ? Path.GetDirectoryName(assembly.AsmdefPath) : _project.AssetsPath;
            if (!_roots.Exists(root => ScriptAssembly.IsWithin(Path.Combine(assembly.Folder, "x"), root))
                || !ScriptAssembly.IsWithin(Path.Combine(assembly.Folder, "x"), home!))
                target.Note(ConversionSeverity.Error, $"The alias file of {assembly.Name} has to be in the folder of its scripts, {Relative(home!)}, or below.", assembly.Name);
        }
    }

    // A model's colliders are made by its importer each time, always with the built-in class.
    private void FindModelColliders()
    {
        var target = new ConversionTarget { Name = "Model import settings" };
        foreach (string root in _roots)
            foreach (string meta in Directory.EnumerateFiles(root, "*.meta", SearchOption.AllDirectories))
            {
                string text = File.ReadAllText(meta);
                int at = text.IndexOf("\"addColliders\"", StringComparison.Ordinal);
                if (at < 0) continue;
                int value = text.IndexOf(':', at);
                if (value > 0 && text.AsSpan(value + 1).TrimStart().StartsWith("true"))
                    target.Note(ConversionSeverity.Warning,
                        "The model generates built-in Mesh Colliders on import. Turn that off and add this package's Mesh Collider to the instances.", Relative(meta)[..^".meta".Length]);
            }
        if (target.Notes.Count > 0) Report.Targets.Add(target);
    }

    private string Relative(string path) => Path.GetRelativePath(_project.RootPath, path).Replace('\\', '/');

    // ---- Run ----

    /// <summary>
    /// Writes all files. When one fails or <paramref name="cancellation"/> is requested, the ones written before are put
    /// back and the exception is passed on.
    /// </summary>
    /// <exception cref="RollbackException">When some of them could not be put back.</exception>
    /// <returns>Project-relative paths of all files that were written or deleted.</returns>
    public List<string> Run(Action<int, int, string> progress, CancellationToken cancellation)
    {
        if (!CanRun) throw new InvalidOperationException("The report has errors or nothing to convert.");

        var backup = ConversionBackup.Create(_project, _direction);
        try
        {
            int total = _files.Count;
            for (int i = 0; i < total; i++)
            {
                cancellation.ThrowIfCancellationRequested();
                AssetFile file = _files[i];
                progress(i, total, Relative(file.Path));
                TextFile? source = TextFile.Read(file.Path);
                if (source == null || TextFile.Hash(source.Encode(source.Text)) != file.Hash)
                    throw new IOException($"{Relative(file.Path)} was changed after the check. Check again.");
                string converted = PhysicsFileConverter.Convert(source.Text, _direction, _switch, new ConversionTarget())!;
                backup.Write(file.Path, source.Encode(converted));
            }
            foreach (ScriptAssembly assembly in Assemblies)
            {
                if (!assembly.Switches) continue;
                foreach ((string path, string? content) in assembly.Changes(_direction))
                    backup.Write(path, content != null ? System.Text.Encoding.UTF8.GetBytes(content) : null);
            }
            backup.Finish();
        }
        catch (Exception exception)
        {
            List<string> skipped = [], failed = [];
            backup.Restore([], skipped, failed);
            if (skipped.Count + failed.Count > 0) throw new RollbackException(exception, [.. failed, .. skipped]);
            throw;
        }
        return backup.Files.ConvertAll(f => f.Path.Replace('\\', '/'));
    }
}
