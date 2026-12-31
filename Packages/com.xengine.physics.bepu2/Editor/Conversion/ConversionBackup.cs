// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json;

using XEngine.Editor.Projects;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// The original files of one project conversion in the project's Library folder. Every original is stored before its file
/// is written, so a conversion that fails, is cancelled or is cut off by a crash can always be taken back.
/// </summary>
internal sealed class ConversionBackup
{
    private const string FolderName = "PhysicsConversion";
    private const string ManifestName = "manifest.json";
    private const string EntriesName = "files.jsonl"; // one line per file, added before the file is written
    private const string FilesName = "files";

    public enum State
    {
        /// <summary>Files are being written. Left over when the editor ended in the middle or not every original could be put back.</summary>
        Writing,

        /// <summary>All files were converted.</summary>
        Done,

        /// <summary>The originals were put back.</summary>
        Restored,
    }

    /// <summary>One file of the conversion.</summary>
    public sealed class Entry
    {
        /// <summary>Path relative to the project folder.</summary>
        public string Path { get; set; } = "";

        /// <summary>False when the conversion created the file.</summary>
        public bool Existed { get; set; }

        /// <summary>Fingerprint of what the conversion wrote, empty when it deleted the file.</summary>
        public string Written { get; set; } = "";
    }

    /// <summary>What is known about the conversion as a whole.</summary>
    public sealed class Manifest
    {
        public State State { get; set; }
        public ConversionDirection Direction { get; set; }
        public DateTime Time { get; set; }
    }

    private readonly string _root;
    private readonly string _folder;

    public Manifest Info { get; }

    /// <summary>The files written so far, in order.</summary>
    public List<Entry> Files { get; } = [];

    private ConversionBackup(string root, string folder, Manifest info) => (_root, _folder, Info) = (root, folder, info);

    public static string BaseFolder(Project project) => Path.Combine(project.LibraryPath, FolderName);

    public static ConversionBackup Create(Project project, ConversionDirection direction)
    {
        DateTime now = DateTime.Now;
        string name = $"{now:yyyyMMdd-HHmmss-fff}-{(direction == ConversionDirection.ToBepu2 ? "to-bepu2" : "to-built-in")}";
        string folder = Path.Combine(BaseFolder(project), name);
        Directory.CreateDirectory(Path.Combine(folder, FilesName));
        var backup = new ConversionBackup(project.RootPath, folder, new Manifest { State = State.Writing, Direction = direction, Time = now });
        backup.Save();
        return backup;
    }

    /// <summary>The newest conversion that has not been taken back, or null.</summary>
    public static ConversionBackup? FindLast(Project project)
    {
        string folder = BaseFolder(project);
        if (!Directory.Exists(folder)) return null;
        string[] all = Directory.GetDirectories(folder);
        Array.Sort(all, StringComparer.Ordinal);
        for (int i = all.Length - 1; i >= 0; i--)
        {
            string manifest = Path.Combine(all[i], ManifestName);
            if (!File.Exists(manifest)) continue;
            try
            {
                if (JsonSerializer.Deserialize<Manifest>(File.ReadAllText(manifest)) is not { } info || info.State == State.Restored) continue;
                var backup = new ConversionBackup(project.RootPath, all[i], info);
                backup.ReadEntries();
                if (backup.Files.Count > 0) return backup;
            }
            catch (JsonException) { } // not one of ours
        }
        return null;
    }

    private void ReadEntries()
    {
        string path = Path.Combine(_folder, EntriesName);
        if (!File.Exists(path)) return;
        foreach (string line in File.ReadLines(path))
            try
            {
                if (JsonSerializer.Deserialize<Entry>(line) is { } entry) Files.Add(entry);
            }
            catch (JsonException) { return; } // the editor ended while it wrote the line, so before it wrote the file
    }

    /// <summary>Stores the original and then writes <paramref name="content"/>, or deletes the file when it is null.</summary>
    public void Write(string path, byte[]? content)
    {
        var entry = new Entry { Path = Path.GetRelativePath(_root, path), Existed = File.Exists(path), Written = content != null ? TextFile.Hash(content) : "" };
        if (entry.Existed)
        {
            string copy = CopyOf(entry);
            Directory.CreateDirectory(Path.GetDirectoryName(copy)!);
            File.Copy(path, copy);
        }
        Files.Add(entry);
        File.AppendAllText(Path.Combine(_folder, EntriesName), JsonSerializer.Serialize(entry) + "\n");

        if (content == null)
        {
            File.Delete(path);
            return;
        }
        Directory.CreateDirectory(Path.GetDirectoryName(path)!);
        TextFile.Write(path, content, _folder);
    }

    public void Finish()
    {
        Info.State = State.Done;
        Save();
    }

    /// <summary>
    /// Puts the originals back. Files that were changed after the conversion stay as they are. A file that cannot be written
    /// does not keep the others from being put back; doing it again takes care of the rest.
    /// </summary>
    /// <param name="changed">Receives the project-relative paths that were written or deleted.</param>
    /// <param name="skipped">Receives the project-relative paths that were changed later and left alone.</param>
    /// <param name="failed">Receives the project-relative paths that could not be written.</param>
    public void Restore(List<string> changed, List<string> skipped, List<string> failed)
    {
        for (int i = Files.Count - 1; i >= 0; i--)
            try
            {
                Restore(Files[i], changed, skipped);
            }
            catch (Exception exception) when (exception is IOException or UnauthorizedAccessException)
            {
                failed.Add(Files[i].Path);
            }
        Info.State = failed.Count > 0 ? State.Writing : State.Restored;
        Save();
    }

    private void Restore(Entry entry, List<string> changed, List<string> skipped)
    {
        string path = Path.Combine(_root, entry.Path);
        string copy = CopyOf(entry);
        string current = File.Exists(path) ? TextFile.Hash(File.ReadAllBytes(path)) : "";
        if (entry.Existed && File.Exists(copy) && current == TextFile.Hash(File.ReadAllBytes(copy))) return; // never written, or put back before
        if (current != entry.Written)
        {
            if (entry.Existed || current.Length > 0) skipped.Add(entry.Path);
            return;
        }

        if (entry.Existed)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(path)!);
            TextFile.Write(path, File.ReadAllBytes(copy), _folder);
        }
        else
        {
            File.Delete(path);
            File.Delete(path + ".meta"); // made by the editor for the new file
        }
        changed.Add(entry.Path);
    }

    private string CopyOf(Entry entry) => Path.Combine(_folder, FilesName, entry.Path);

    private void Save()
        => TextFile.Write(Path.Combine(_folder, ManifestName), JsonSerializer.SerializeToUtf8Bytes(Info), _folder);
}
