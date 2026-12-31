// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.IO;
using System.Threading;

using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;

using XEngine.Runtime.Resources;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Compiles the project's script assemblies in memory with and without the alias file. The difference shows what the
/// switch does to them: which fields change their type, which places keep the old classes, and what no longer compiles.
/// </summary>
internal sealed class ScriptAnalysis
{
    private const int MaximumListedErrors = 40;

    private readonly ConversionDirection _direction;
    private readonly string _packageAssemblyPath;
    private readonly CancellationToken _cancellation;
    private readonly Dictionary<string, ScriptAssembly> _assemblies = new(StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<string, (CSharpCompilation Before, CSharpCompilation After)> _compilations = new(StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<string, MetadataReference?> _files = new(StringComparer.OrdinalIgnoreCase);
    private readonly List<MetadataReference> _framework = [];
    private readonly HashSet<string> _names = [];
    private readonly HashSet<(string Assembly, string Type)> _source = [];
    private readonly ConversionTarget _target;

    private ScriptAnalysis(ConversionDirection direction, string packageAssemblyPath, ConversionTarget target, CancellationToken cancellation)
    {
        (_direction, _packageAssemblyPath, _target, _cancellation) = (direction, packageAssemblyPath, target, cancellation);
        foreach (ScriptAliases.Pair pair in ScriptAliases.Pairs)
        {
            _names.Add(pair.Name);
            _source.Add(direction == ConversionDirection.ToBepu2 ? (pair.EngineAssembly, pair.Engine) : (PhysicsTypeMap.PackageAssembly, pair.Package));
        }
        if (direction == ConversionDirection.ToBuiltIn)
        {
            _names.Add(nameof(PhysicsBehaviour));
            _source.Add((PhysicsTypeMap.PackageAssembly, typeof(PhysicsBehaviour).FullName!));
        }
    }

    /// <summary>
    /// Fills in the analysis results of <paramref name="assemblies"/> and notes what the user has to know. Runs without
    /// the editor's state, so it may run on any thread.
    /// </summary>
    /// <returns>What the switch means for fields of script components.</returns>
    public static ScriptSwitch Run(List<ScriptAssembly> assemblies, ConversionDirection direction, string packageAssemblyPath,
        ConversionTarget target, CancellationToken cancellation)
    {
        var result = new ScriptSwitch();
        if (assemblies.Count == 0) return result;

        var analysis = new ScriptAnalysis(direction, packageAssemblyPath, target, cancellation);
        foreach (ScriptAssembly assembly in assemblies) analysis._assemblies[assembly.Name] = assembly;
        analysis.FindFramework();
        foreach (ScriptAssembly assembly in assemblies) analysis.Compile(assembly, []);
        foreach (ScriptAssembly assembly in assemblies)
        {
            if (!assembly.Switches) continue;
            result.Assemblies[assembly.Name] = assembly.NeedsBehaviour;
            result.KeptFields.UnionWith(assembly.KeptFields);
        }
        return result;
    }

    // ---- Compilations ----

    // Script project files leave the framework out, because the SDK adds it.
    private void FindFramework()
    {
        string list = AppContext.GetData("TRUSTED_PLATFORM_ASSEMBLIES") as string ?? "";
        foreach (string path in list.Split(Path.PathSeparator, StringSplitOptions.RemoveEmptyEntries))
        {
            string name = Path.GetFileNameWithoutExtension(path);
            if (name.StartsWith("System", StringComparison.Ordinal) || name is "mscorlib" or "netstandard" or "Microsoft.CSharp" or "Microsoft.Win32.Primitives")
                _framework.Add(MetadataReference.CreateFromFile(path));
        }
    }

    private (CSharpCompilation Before, CSharpCompilation After) Compile(ScriptAssembly assembly, HashSet<string> chain)
    {
        if (_compilations.TryGetValue(assembly.Name, out var done)) return done;
        _cancellation.ThrowIfCancellationRequested();
        chain.Add(assembly.Name);

        List<MetadataReference> before = [.. _framework], after = [.. _framework];
        bool hasPackage = false;
        foreach (string path in assembly.References)
        {
            string name = Path.GetFileNameWithoutExtension(path);
            if (_assemblies.TryGetValue(name, out ScriptAssembly? script) && !chain.Contains(name))
            {
                (CSharpCompilation old, CSharpCompilation changed) = Compile(script, chain);
                before.Add(old.ToMetadataReference());
                after.Add(changed.ToMetadataReference());
            }
            else if (FromFile(path) is { } reference)
            {
                before.Add(reference);
                after.Add(reference);
                hasPackage |= name.Equals(PhysicsTypeMap.PackageAssembly, StringComparison.OrdinalIgnoreCase);
            }
        }
        if (!hasPackage && FromFile(_packageAssemblyPath) is { } package) after.Add(package);

        var options = new CSharpParseOptions(LanguageVersion.Preview, DocumentationMode.None, preprocessorSymbols: assembly.Defines);
        var trees = new List<SyntaxTree>();
        foreach (string script in assembly.Scripts)
        {
            _cancellation.ThrowIfCancellationRequested();
            trees.Add(CSharpSyntaxTree.ParseText(File.ReadAllText(script), options, script, cancellationToken: _cancellation));
        }

        var settings = new CSharpCompilationOptions(OutputKind.DynamicallyLinkedLibrary, allowUnsafe: assembly.AllowUnsafe, nullableContextOptions: NullableContextOptions.Enable);
        CSharpCompilation current = CSharpCompilation.Create(assembly.Name, trees, before, settings);
        CSharpCompilation switched = CSharpCompilation.Create(assembly.Name, trees, after, settings);
        if (assembly.AliasPath != null)
            current = current.AddSyntaxTrees(CSharpSyntaxTree.ParseText(File.ReadAllText(assembly.AliasPath), options, assembly.AliasPath));

        FindUses(assembly, current, trees);
        if (assembly.Switches)
        {
            if (_direction == ConversionDirection.ToBepu2)
                switched = switched.AddSyntaxTrees(CSharpSyntaxTree.ParseText(
                    ScriptAliases.Write(assembly.OtherNames, assembly.NeedsBehaviour, addedReference: false), options, ScriptAliases.FileName));
            Compare(assembly, current, switched, trees);
        }
        else switched = current;

        chain.Remove(assembly.Name);
        return _compilations[assembly.Name] = (current, switched);
    }

    // Read into memory: an open file would block the next script compile.
    private MetadataReference? FromFile(string path)
    {
        if (_files.TryGetValue(path, out MetadataReference? reference)) return reference;
        try { reference = File.Exists(path) ? MetadataReference.CreateFromImage(File.ReadAllBytes(path)) : null; }
        catch (IOException) { reference = null; }
        return _files[path] = reference;
    }

    // ---- What an assembly uses ----

    private void FindUses(ScriptAssembly assembly, CSharpCompilation compilation, List<SyntaxTree> trees)
    {
        var used = new HashSet<string>();
        foreach (SyntaxTree tree in trees)
        {
            SemanticModel? model = null;
            foreach (SyntaxNode node in tree.GetRoot(_cancellation).DescendantNodes())
            {
                switch (node)
                {
                    case MethodDeclarationSyntax method when method.Modifiers.Any(SyntaxKind.OverrideKeyword) && ScriptAliases.Callbacks.Contains(method.Identifier.ValueText):
                        // Overriding the callbacks needs the right base class, even when no other class is named.
                        assembly.NeedsBehaviour = true;
                        if (_direction == ConversionDirection.ToBepu2 || assembly.AliasPath != null) assembly.Uses++;
                        break;
                    case SimpleNameSyntax name when _names.Contains(name.Identifier.ValueText):
                        model ??= compilation.GetSemanticModel(tree);
                        ISymbol? symbol = model.GetSymbolInfo(name, _cancellation).Symbol;
                        if (symbol is IPropertySymbol { Name: nameof(Scene.Physics), ContainingType: { } owner }
                            && _direction == ConversionDirection.ToBepu2 && FullName(owner) == typeof(Scene).FullName)
                            _target.Note(ConversionSeverity.Warning,
                                "Scene.Physics is the built-in world, which the converted objects are not part of: queries find none of them. Use Physics.World or PhysicsWorld.Of(scene).",
                                Location(name));
                        if (symbol is not INamedTypeSymbol type) break;
                        if (IsSource(type))
                        {
                            assembly.Uses++;
                            used.Add(type.Name);
                        }
                        else if (type.Name == name.Identifier.ValueText && type.ContainingAssembly?.Name != PhysicsTypeMap.PackageAssembly)
                            assembly.OtherNames.Add(type.Name);
                        break;
                }
            }
        }
        assembly.OtherNames.ExceptWith(used);
        if (_direction == ConversionDirection.ToBuiltIn && assembly.AliasPath == null) assembly.Uses = 0;
    }

    private bool IsSource(ITypeSymbol type)
        => type.ContainingType == null && type.ContainingAssembly?.Name is { } assembly && _source.Contains((assembly, FullName(type)));

    private static string FullName(ITypeSymbol type)
    {
        if (type.ContainingType != null) return FullName(type.ContainingType) + "+" + type.MetadataName;
        return type.ContainingNamespace is { IsGlobalNamespace: false } ns ? ns.ToDisplayString() + "." + type.MetadataName : type.MetadataName;
    }

    // ---- What the switch does ----

    private void Compare(ScriptAssembly assembly, CSharpCompilation before, CSharpCompilation after, List<SyntaxTree> trees)
    {
        string target = PhysicsTypeMap.TargetName(_direction);
        foreach (SyntaxTree tree in trees)
        {
            SemanticModel? model = null;
            foreach (SyntaxNode node in tree.GetRoot(_cancellation).DescendantNodes())
            {
                switch (node)
                {
                    case SimpleNameSyntax name when _names.Contains(name.Identifier.ValueText):
                        model ??= after.GetSemanticModel(tree);
                        if (model.GetSymbolInfo(name, _cancellation).Symbol is INamedTypeSymbol type && IsSource(type))
                            _target.Note(ConversionSeverity.Warning,
                                $"Still means {FullName(type)} after the switch, because the name is written in full or its namespace wins over the alias. The {target} class needs the short name in a script outside of the engine's namespaces.",
                                Location(name));
                        break;
                    case IdentifierNameSyntax { Identifier.ValueText: "MonoBehaviour" } name
                        when assembly.NeedsBehaviour && _direction == ConversionDirection.ToBepu2 && name.Parent is not BaseTypeSyntax:
                        model ??= after.GetSemanticModel(tree);
                        if (model.GetSymbolInfo(name, _cancellation).Symbol is INamedTypeSymbol { Name: nameof(PhysicsBehaviour) })
                            _target.Note(ConversionSeverity.Warning,
                                "MonoBehaviour means PhysicsBehaviour here after the switch, which leaves out all components of the engine. Write XEngine.Runtime.MonoBehaviour if any component is meant.",
                                Location(name));
                        break;
                    case BaseTypeDeclarationSyntax declaration:
                        model ??= after.GetSemanticModel(tree);
                        if (model.GetDeclaredSymbol(declaration, _cancellation) is { } declared) FindKeptFields(assembly, declared);
                        break;
                }
            }
        }
        FindErrors(assembly, before, after);
    }

    private void FindKeptFields(ScriptAssembly assembly, INamedTypeSymbol type)
    {
        foreach (ISymbol member in type.GetMembers())
            if (member is IFieldSymbol field && Mentions(field.Type)) assembly.KeptFields.Add(ScriptSwitch.Key(FullName(type), field.MetadataName));

        bool Mentions(ITypeSymbol symbol)
        {
            if (symbol is IArrayTypeSymbol array) return Mentions(array.ElementType);
            if (symbol is not INamedTypeSymbol named) return false;
            foreach (ITypeSymbol argument in named.TypeArguments)
                if (Mentions(argument)) return true;
            return IsSource(named) || FullName(named) == typeof(XEngine.Runtime.MonoBehaviour).FullName;
        }
    }

    private void FindErrors(ScriptAssembly assembly, CSharpCompilation before, CSharpCompilation after)
    {
        // Packages from the project's own build files are unknown here. What they cause fails before and after alike.
        var known = new HashSet<string>();
        foreach (Diagnostic diagnostic in before.GetDiagnostics(_cancellation))
            if (diagnostic.Severity == DiagnosticSeverity.Error) known.Add(Key(diagnostic));

        int count = 0;
        foreach (Diagnostic diagnostic in after.GetDiagnostics(_cancellation))
        {
            if (diagnostic.Severity != DiagnosticSeverity.Error || known.Contains(Key(diagnostic))) continue;
            if (++count > MaximumListedErrors) continue;
            _target.Note(ConversionSeverity.Warning, $"Will not compile: {diagnostic.GetMessage()}", Location(diagnostic.Location));
        }
        if (count > MaximumListedErrors)
            _target.Note(ConversionSeverity.Warning, $"{count - MaximumListedErrors} more places will not compile.", assembly.Name);

        static string Key(Diagnostic diagnostic) => $"{diagnostic.Id}|{diagnostic.Location.SourceTree?.FilePath}|{diagnostic.Location.SourceSpan}";
    }

    private static string Location(SyntaxNode node) => Location(node.GetLocation());

    private static string Location(Location location)
    {
        FileLinePositionSpan span = location.GetLineSpan();
        return $"{Path.GetFileName(span.Path)}:{span.StartLinePosition.Line + 1}";
    }
}
