// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;

using XEngine.Echo;
using XEngine.Runtime;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Converts the text of a scene, prefab or other Echo asset. Both classes of a pair store the same fields under the same
/// names, so only the type names change; identifiers, order, references and overrides stay untouched.
/// </summary>
internal sealed class PhysicsFileConverter
{
    /// <summary>Where a value stands.</summary>
    /// <param name="Field">The field it belongs to.</param>
    /// <param name="Owner">Name of the object.</param>
    /// <param name="IsItem">It is inside a collection or a tuple.</param>
    /// <param name="NamedInFile">The classes inside are the ones a "$type" names, which change with the file and not with the script.</param>
    private readonly record struct Place(FieldInfo Field, string Owner, bool IsItem = false, bool NamedInFile = false);

    private readonly EchoDocument _document;
    private readonly ConversionDirection _direction;
    private readonly ScriptSwitch _scripts;
    private readonly ConversionTarget _target;

    private readonly List<(EchoNode Component, List<EchoNode> Siblings, string Owner)> _components = [];
    private readonly Dictionary<int, Type> _converted = [];              // by $id: the new type
    private readonly Dictionary<int, List<EchoNode>> _convertedNodes = []; // by $id: every place that names it
    private readonly List<(EchoNode Node, int Id, bool IsItem)> _lost = [];
    private readonly Dictionary<string, (int Count, string Example)> _lostFields = [];
    private readonly HashSet<EchoNode> _checked = [];
    private readonly Dictionary<Type, List<(FieldInfo Field, string Name)>> _fields = [];
    private bool _inOverrideValue;
    private readonly List<EchoNode> _overrideLists = [];

    private PhysicsFileConverter(string text, ConversionDirection direction, ScriptSwitch scripts, ConversionTarget target)
    {
        _document = new EchoDocument(text);
        _direction = direction;
        _scripts = scripts;
        _target = target;
    }

    /// <summary>
    /// The converted text, or null when nothing in it changes. What it does and cannot do is noted in <paramref name="target"/>.
    /// </summary>
    /// <exception cref="System.IO.InvalidDataException">When the text is not valid Echo text.</exception>
    public static string? Convert(string text, ConversionDirection direction, ScriptSwitch scripts, ConversionTarget target)
        => new PhysicsFileConverter(text, direction, scripts, target).Run();

    private string? Run()
    {
        Visit(_document.Root, "");
        foreach ((EchoNode component, List<EchoNode> siblings, string owner) in _components) CheckComponent(component, siblings, owner);
        MoveLostReferences();
        if (_direction == ConversionDirection.ToBuiltIn) DropPackageOnlyFields();

        foreach ((string field, (int count, string example)) in _lostFields)
            _target.Note(ConversionSeverity.Warning,
                $"{field} is declared with a class that cannot hold the {PhysicsTypeMap.TargetName(_direction)} component, so "
                + (count == 1 ? "its reference will be empty." : $"{count} references will be empty."), example);
        return _document.Changed ? _document.Render() : null;
    }

    // ---- Type names ----

    private void Visit(EchoNode node, string owner)
    {
        if (node.Items != null)
        {
            foreach (EchoNode item in node.Items) Visit(item, owner);
            return;
        }
        if (node.Members == null) return;

        bool isGameObject = node["Transform"] != null && node["Components"] is { Items: not null };
        if (isGameObject)
        {
            owner = node["Name"]?.Text ?? owner;
            List<EchoNode> components = node["Components"]!.Items!;
            foreach (EchoNode component in components) _components.Add((component, components, owner));
            if (node["PrefabOverrides"] is { } overrides) CollectOverrides(overrides);
        }

        // An override value was serialized on its own, so its identifiers are not those of the file around it.
        bool isOverride = node["Path"] != null && node["Value"] != null;
        foreach (EchoMember member in node.Members)
        {
            bool outer = _inOverrideValue;
            _inOverrideValue |= isOverride && member.Name == "Value";
            if (member.Value.Text is { } text)
                VisitText(node, member, text);
            else
                Visit(member.Value, owner);
            _inOverrideValue = outer;
        }
    }

    private void VisitText(EchoNode node, EchoMember member, string text)
    {
        switch (member.Name)
        {
            case "$type":
                Type? target = ResolveType(text) is { } type ? PhysicsTypeMap.Convert(type, _direction) : null;
                string? converted = PhysicsTypeMap.ConvertTypeName(text, _direction);
                // The engine also reads names without assembly or namespace, as in files written by hand.
                if (converted == null && target != null) converted = TypeNameRegistry.GetFullTypeName(target);
                if (converted == null) return;
                _document.ReplaceString(member.Value, converted);
                if (target == null)
                {
                    _target.TypeNames++;
                    return;
                }
                if (_inOverrideValue || _document.Integer(node["$id"]) is not { } id) return;
                _converted[id] = target;
                if (!_convertedNodes.TryGetValue(id, out List<EchoNode>? nodes)) _convertedNodes[id] = nodes = [];
                nodes.Add(node);
                return;

            // Animation curves store the full name, presets and graph nodes the assembly-qualified one.
            case "TypeName" or "TargetType" or "ComponentTypeName":
                if ((ConvertQualifiedName(text) ?? PhysicsTypeMap.ConvertFullName(text, _direction)) is { } name)
                {
                    _document.ReplaceString(member.Value, name);
                    _target.TypeNames++;
                }
                else if (member.Name == "ComponentTypeName") NoteShortName(text);
                return;

            // A graph variable names the component and its member.
            case "PropertyPath" when text.LastIndexOf('.') is > 0 and var dot:
                string component = text[..dot].Trim();
                if (PhysicsTypeMap.ConvertFullName(component, _direction) is { } full)
                {
                    _document.ReplaceString(member.Value, full + text[dot..]);
                    _target.TypeNames++;
                }
                else NoteShortName(component);
                return;
        }
    }

    // Presets are found by comparing the whole assembly-qualified name, so version and culture have to be right as well.
    private string? ConvertQualifiedName(string text)
        => ResolveType(text) is { } type && type.AssemblyQualifiedName == text && PhysicsTypeMap.Convert(type, _direction) is { } target
            ? target.AssemblyQualifiedName
            : PhysicsTypeMap.ConvertTypeName(text, _direction);

    private void NoteShortName(string text)
    {
        if (_direction == ConversionDirection.ToBepu2 && Array.Exists(PhysicsTypeMap.Components, c => c.Name == text))
            _target.Note(ConversionSeverity.Warning,
                $"A graph finds its component by the short name \"{text}\", which means the built-in class. Write \"{typeof(Rigidbody3D).Namespace}.{text}\" there for this package.");
    }

    // ---- References ----

    private void CheckComponent(EchoNode node, List<EchoNode> siblings, string owner)
    {
        if (node["$type"]?.Text is not { } name) return;
        Type? type = ResolveType(name);
        if (type == null)
        {
            if (_converted.Count > 0) _target.Note(ConversionSeverity.Warning,
                $"The script {name.Split(',')[0]} could not be loaded, so references it holds were not checked.", owner);
            return;
        }

        if (PhysicsTypeMap.Convert(type, _direction) != null)
        {
            _target.Count(type.Name);
            ComponentNotes.AddTwins(_target, type, siblings.Select(s => s["$type"]?.Text is { } sibling ? ResolveType(sibling) : null), _direction, owner);
        }
        else ComponentNotes.Add(_target, type, _direction, _scripts, owner);
        CheckFields(node, type, owner);
    }

    private void CheckFields(EchoNode node, Type type, string owner)
    {
        // The fields of a converted component are declared with its own side.
        if (PhysicsTypeMap.Convert(type, _direction) != null || !_checked.Add(node)) return;
        if (!_fields.TryGetValue(type, out var fields))
        {
            fields = SerializedFields.Of(type);
            // A fixed structure is a list of values in the order of their declaration.
            if (type.IsDefined(typeof(FixedEchoStructureAttribute))) fields = [.. fields.OrderBy(f => f.Field.MetadataToken)];
            _fields[type] = fields;
        }
        for (int i = 0; i < fields.Count; i++)
        {
            (FieldInfo field, string name) = fields[i];
            EchoNode? value = node.Items == null ? FindStored(node, field, name) : i < node.Items.Count ? node.Items[i] : null;
            if (value != null) CheckValue(value, field.FieldType, new Place(field, owner));
        }
    }

    /// <summary>The value of a field by the rules of the serializer: its name, then its name in other case, then its former names.</summary>
    private static EchoNode? FindStored(EchoNode node, FieldInfo field, string name)
    {
        if (node.Members == null) return null;
        if (Named(name) is { } value) return value;
        foreach (FormerlySerializedAsAttribute former in field.GetCustomAttributes<FormerlySerializedAsAttribute>())
            if (Named(former.oldName) is { } old) return old;
        return null;

        EchoNode? Named(string text) => node[text] ?? node.Members.Find(m => m.Name.Equals(text, StringComparison.OrdinalIgnoreCase)).Value;
    }

    private void CheckValue(EchoNode value, Type declared, Place place)
    {
        if (value.Members == null && value.Items == null) return;
        if (_document.Integer(value["$id"]) is { } id && _converted.TryGetValue(id, out Type? target))
        {
            if (TypeAfter(declared, place).IsAssignableFrom(target))
            {
                // A field declared with the exact class writes no type name next to the data it carries.
                if (value["$type"] == null && HasBody(value)) _convertedNodes[id].Add(value);
                return;
            }
            _lost.Add((value, id, place.IsItem));
            string path = $"{place.Field.DeclaringType!.Name}.{place.Field.Name}";
            (int count, string example) = _lostFields.GetValueOrDefault(path, (0, place.Owner));
            _lostFields[path] = (count + 1, example);
            return;
        }

        declared = Nullable.GetUnderlyingType(declared) ?? declared;
        Type actual = value["$type"]?.Text is { } name && ResolveType(name) is { } named && declared.IsAssignableFrom(named) ? named : declared;
        EchoNode content = value["$value"] ?? value;
        if (SerializedFields.PartsOf(actual) is { } parts)
        {
            Type[]? mentioned = SerializedFields.PartsOf(declared);
            place = place with { IsItem = true };
            if (mentioned?.Length == parts.Length) parts = mentioned;
            else place = place with { NamedInFile = true };
            // A collection must not become one the field cannot hold.
            if (value["$type"] is { } typeName && Array.Exists(parts, p => PhysicsTypeMap.IsSource(p, _direction) && TypeAfter(p, place) == p)
                && _document.Keep(typeName)) _target.TypeNames--;
            CheckContents(content, actual, parts, place);
        }
        // Objects written in place are reached through their own component list.
        else if (SerializedFields.IsNested(actual) || typeof(MonoBehaviour).IsAssignableFrom(actual))
            CheckFields(content, actual, place.Owner);
    }

    private void CheckContents(EchoNode node, Type type, Type[] parts, Place place)
    {
        if (typeof(ITuple).IsAssignableFrom(type))
        {
            for (int i = 0; i < parts.Length; i++)
                if (node["items"]?[$"Item{i + 1}"] is { } item) CheckValue(item, parts[i], place);
            return;
        }

        EchoNode? list = node.Items != null ? node : node["$values"] ?? node["array"] ?? node["elements"] ?? node["entries"];
        if (list?.Items != null)
            foreach (EchoNode item in list.Items)
                if (parts.Length == 1) CheckValue(item, parts[0], place);
                else
                {
                    if (item["key"] is { } key) CheckValue(key, parts[0], place);
                    if (item["value"] is { } value) CheckValue(value, parts[1], place);
                }
        else if (parts.Length == 2 && node.Members != null) // the older form of a dictionary: its keys are the names
            foreach (EchoMember member in node.Members) CheckValue(member.Value, parts[1], place);
    }

    /// <summary>What a class mentioned at <paramref name="place"/> means after the conversion.</summary>
    private Type TypeAfter(Type declared, Place place)
        => place.NamedInFile ? PhysicsTypeMap.ConvertDeclared(declared, _direction) : _scripts.Resolve(place.Field, declared, _direction);

    /// <summary>
    /// A file stores an object where it is mentioned first. Reading one there through a field of the old class would
    /// create the old component again, so its data moves to the component list and the reference is cleared.
    /// </summary>
    private void MoveLostReferences()
    {
        bool moved = false;
        foreach ((EchoNode node, int id, _) in _lost)
        {
            if (!HasBody(node)) continue;
            foreach (EchoNode home in _convertedNodes[id])
                if (home != node && !HasBody(home) && _components.Exists(c => c.Component == home))
                {
                    _document.AppendMembers(home, node, name => name is not ("$id" or "$type"));
                    moved = true;
                    break;
                }
        }
        // A field that refers back to the data does no harm: it stays empty until the script can hold the new class. In a
        // collection the engine would drop all other items too. And once data has moved down, references may stand in
        // front of it, where they would create the old class.
        foreach ((EchoNode node, _, bool isItem) in _lost)
            if (moved || isItem || HasBody(node)) _document.Replace(node, "NULL");
    }

    private static bool HasBody(EchoNode node)
    {
        foreach (EchoMember member in node.Members!)
            if (member.Name is not ("$id" or "$type")) return true;
        return false;
    }

    // ---- Fields the built-in class does not have ----

    private void CollectOverrides(EchoNode overrides)
    {
        if (overrides["$value"] is { } wrapped) overrides = wrapped;
        if (overrides.Items != null) _overrideLists.Add(overrides);
        else if (overrides["$values"] is { Items: not null } values) _overrideLists.Add(values);
    }

    private void DropPackageOnlyFields()
    {
        var identifiers = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase); // component identifier -> class name
        foreach ((int id, Type target) in _converted)
        {
            if (!PhysicsTypeMap.PackageOnlyFields.TryGetValue(target.Name, out var fields)) continue;
            foreach (EchoNode node in _convertedNodes[id])
            {
                if (IdentifierOf(node) is { } identifier) identifiers[identifier] = target.Name;
                foreach ((string field, string builtInBehaviour) in fields)
                {
                    if (node[field] is not { } value) continue;
                    if (_document.Source(value) != builtInBehaviour) NoteDropped(target.Name, field, _document.Source(value));
                    _document.RemoveMember(node, field);
                }
            }
        }

        foreach (EchoNode list in _overrideLists)
        {
            var dropped = new List<int>();
            for (int i = 0; i < list.Items!.Count; i++)
            {
                string[] path = list.Items[i]["Path"]?.Text?.Split('.') ?? [];
                if (path.Length >= 2 && identifiers.TryGetValue(path[^2], out string? component)
                    && Array.Exists(PhysicsTypeMap.PackageOnlyFields[component], f => f.Field == path[^1])) dropped.Add(i);
            }
            _document.RemoveItems(list, dropped);
        }
    }

    private void NoteDropped(string component, string field, string value)
        => _target.Note(ConversionSeverity.Warning,
            $"{component}.{field} = {value} has no counterpart in the built-in physics and is dropped.");

    private static string? IdentifierOf(EchoNode node)
    {
        EchoNode? identifier = node["_identifier"];
        return Guid.TryParse(identifier?.Text ?? identifier?["$v"]?.Text, out Guid id) ? id.ToString("N") : null;
    }

    /// <summary>The class a "$type" names, found the way the engine does.</summary>
    private Type? ResolveType(string name)
    {
        Type? type = TypeNameRegistry.ResolveFullTypeName(name);
        if (type == null || PhysicsTypeMap.Convert(type, _direction) == null) return type;
        // While a script does not compile, the engine takes a class of its own that has the same name. The file still means the script.
        string[] parts = name.Split(',');
        return parts.Length == 1 || parts[1].Trim().Equals(type.Assembly.GetName().Name, StringComparison.OrdinalIgnoreCase) ? type : null;
    }
}
