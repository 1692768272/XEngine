// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.IO;
using System.Xml.Linq;

using XEngine.Editor.Projects;
using XEngine.Editor.Projects.Packages;
using XEngine.Editor.Projects.Scripting;

namespace XEngine.Bepu2.Editor;

/// <summary>One script assembly of the project, as its generated project file describes it.</summary>
internal sealed class ScriptAssembly
{
    /// <summary>Assembly name.</summary>
    public required string Name { get; init; }

    /// <summary>The assembly definition, or null for the default assemblies.</summary>
    public string? AsmdefPath { get; init; }

    /// <summary>Absolute folder the alias file is written to. Files in it have to belong to this assembly.</summary>
    public required string Folder { get; set; }

    /// <summary>Absolute paths of the scripts, without the alias file.</summary>
    public List<string> Scripts { get; } = [];

    /// <summary>The alias file the assembly has already, or null.</summary>
    public string? AliasPath { get; private set; }

    /// <summary>Referenced assembly files. Other script assemblies are among them.</summary>
    public List<string> References { get; } = [];

    public string[] Defines { get; private set; } = [];

    public bool AllowUnsafe { get; private set; }

    // ---- Filled in by the analysis ----

    /// <summary>Number of places in the scripts that name a class of the side to leave.</summary>
    public int Uses { get; set; }

    /// <summary>Whether the user wants the assembly to change sides. Off at first for engine packages in the project, which are written for one side.</summary>
    public bool Included { get; set; } = true;

    /// <summary>Whether a script overrides a collision or trigger callback.</summary>
    public bool NeedsBehaviour { get; set; }

    /// <summary>Alias names that mean something else in this assembly.</summary>
    public HashSet<string> OtherNames { get; } = [];

    /// <summary>Fields that keep the old class, in the form of <see cref="ScriptSwitch.Key"/>.</summary>
    public HashSet<string> KeptFields { get; } = [];

    /// <summary>Whether the assembly is on the new side after the conversion.</summary>
    public bool Switches => Included && Uses > 0;

    /// <summary>Whether it is there already.</summary>
    public bool HasSwitched { get; set; }

    /// <summary>
    /// The assemblies whose scripts belong to the project: everything in Assets and in packages embedded in the project.
    /// The project files come from the last compile.
    /// </summary>
    public static List<ScriptAssembly> LoadAll(Project project)
    {
        List<string> roots = EditableRoots(project);
        var assemblies = new List<ScriptAssembly>();
        foreach (AsmDefFile file in AssemblyDefinitionDatabase.LoadAll(project))
        {
            string? root = roots.Find(root => IsWithin(file.FilePath, root));
            if (root != null) Add(file.Name, file.Directory, file.FilePath, !Path.GetFileName(root).StartsWith("com.xengine.", StringComparison.OrdinalIgnoreCase));
        }
        Add($"{project.Name}.Game", project.AssetsPath, null);
        Add($"{project.Name}.Editor", Path.Combine(project.AssetsPath, "Editor"), null);
        Add($"{project.Name}.Tests", Path.Combine(project.AssetsPath, "Tests"), null);
        return assemblies;

        void Add(string name, string folder, string? asmdef, bool included = true)
        {
            string path = Path.Combine(project.RootPath, name + ".csproj");
            if (!File.Exists(path)) return;
            var assembly = new ScriptAssembly { Name = name, Folder = folder, AsmdefPath = asmdef, Included = included };
            assembly.Read(path, roots);
            if (assembly.Scripts.Count > 0) assemblies.Add(assembly);
        }
    }

    /// <summary>Folders whose files belong to the project and may be changed.</summary>
    public static List<string> EditableRoots(Project project)
    {
        List<string> roots = [project.AssetsPath];
        foreach (ResolvedPackage package in PackageManager.Resolve(project))
            if (package.Source == PackageSource.Embed && !package.Mount.ReadOnly && package.Name != PhysicsTypeMap.PackageName) roots.Add(package.ResolvedRoot);
        return roots;
    }

    public static bool IsWithin(string path, string folder)
        => path.StartsWith(Path.TrimEndingDirectorySeparator(folder) + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase);

    private void Read(string path, List<string> roots)
    {
        string root = Path.GetDirectoryName(path)!;
        XElement project = XDocument.Load(path).Root!;
        Defines = project.Element("PropertyGroup")?.Element("DefineConstants")?.Value.Split(';', StringSplitOptions.RemoveEmptyEntries) ?? [];
        AllowUnsafe = project.Element("PropertyGroup")?.Element("AllowUnsafeBlocks")?.Value == "true";
        foreach (XElement item in project.Descendants())
            switch (item.Name.LocalName)
            {
                case "HintPath":
                    References.Add(Path.GetFullPath(item.Value, root));
                    break;
                case "Compile" when item.Attribute("Include")?.Value is { } include:
                    string script = Path.GetFullPath(include, root);
                    // The default assemblies also collect loose scripts of installed packages, which are not ours to change.
                    if (!File.Exists(script)) break;
                    if (Path.GetFileName(script) == ScriptAliases.FileName && ScriptAliases.IsAliasFile(File.ReadAllText(script)))
                    {
                        AliasPath = script;
                        Folder = Path.GetDirectoryName(script)!;
                    }
                    else Scripts.Add(script);
                    break;
            }
        if (!Scripts.Exists(script => roots.Exists(root => IsWithin(script, root)))) Scripts.Clear();
    }

    /// <summary>
    /// The files to write so that the assembly changes sides: absolute path and new content, null to delete the file.
    /// </summary>
    /// <exception cref="InvalidDataException">When the assembly definition cannot be read.</exception>
    public List<(string Path, string? Content)> Changes(ConversionDirection direction)
    {
        var changes = new List<(string, string?)>();
        string? asmdef = AsmdefPath != null ? File.ReadAllText(AsmdefPath) : null;
        if (direction == ConversionDirection.ToBepu2)
        {
            string? changed = asmdef != null ? ScriptAliases.AddReference(asmdef) : null;
            string? existing = AliasPath != null ? File.ReadAllText(AliasPath) : null;
            bool added = changed != null || existing != null && ScriptAliases.AddedReference(existing);
            string text = ScriptAliases.Write(OtherNames, NeedsBehaviour, added);
            if (text != existing) changes.Add((Path.Combine(Folder, ScriptAliases.FileName), text));
            if (changed != null) changes.Add((AsmdefPath!, changed));
        }
        else if (AliasPath != null)
        {
            string existing = File.ReadAllText(AliasPath);
            changes.Add((AliasPath, null));
            if (File.Exists(AliasPath + ".meta")) changes.Add((AliasPath + ".meta", null));
            if (asmdef != null && ScriptAliases.AddedReference(existing) && ScriptAliases.RemoveReference(asmdef) is { } changed)
                changes.Add((AsmdefPath!, changed));
        }
        return changes;
    }
}
