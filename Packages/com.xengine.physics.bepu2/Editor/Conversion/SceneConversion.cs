// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;

using XEngine.Echo;
using XEngine.Editor;
using XEngine.Editor.Core;
using XEngine.Editor.GUI.Panels;
using XEngine.Editor.GUI.SceneView;
using XEngine.Editor.Prefabs;
using XEngine.Editor.Projects;
using XEngine.Runtime;
using XEngine.Runtime.Resources;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Converts the open scene, the prefab being edited or a part of them in memory, as one undo step. Every component is
/// replaced at its place by one of the other class with the same data and identifier, then all references are set again.
/// </summary>
internal sealed class SceneConversion
{
    private readonly record struct Item(SceneKey Component, int Index, Type Source, Type Target, Guid PrefabSource, EchoObject Data);

    /// <summary>A prefab asset that changes together with its instances.</summary>
    private sealed record PrefabFile(Guid Guid, string Path, TextFile Before, string After);

    private readonly ConversionDirection _direction;
    private readonly List<Item> _items = [];
    private readonly List<PrefabFile> _prefabs = [];
    private readonly List<(SceneKey Root, List<PropertyOverride> Before, List<PropertyOverride> After)> _overrides = [];
    private ReferenceSnapshot? _references;

    public ConversionReport Report { get; }

    /// <summary>False when there is nothing to do or something in the way.</summary>
    public bool CanRun => _items.Count > 0 && Report.CountNotes(ConversionSeverity.Error) == 0;

    private SceneConversion(ConversionDirection direction) => (_direction, Report) = (direction, new ConversionReport { Direction = direction });

    // ---- Plan ----

    /// <summary>
    /// Looks at the scene without changing it.
    /// </summary>
    /// <param name="scene">The open scene.</param>
    /// <param name="selection">Objects to convert with their children, or null for the whole scene.</param>
    /// <param name="direction">Which way to convert.</param>
    /// <param name="withPrefabs">Also converts the assets of the prefabs that converted instances come from.</param>
    public static SceneConversion Plan(Scene scene, IEnumerable<GameObject>? selection, ConversionDirection direction, bool withPrefabs)
    {
        var plan = new SceneConversion(direction);
        var target = new ConversionTarget { Name = scene.Name is { Length: > 0 } name ? name : "Untitled scene" };
        plan.Report.Targets.Add(target);

        HashSet<GameObject> objects = [.. scene.AllObjects];
        if (selection != null)
        {
            HashSet<GameObject> chosen = [];
            foreach (GameObject root in selection)
                if (ReferenceEquals(root.Scene, scene)) AddWithChildren(root, chosen);
            int before = chosen.Count;
            plan.Grow(scene, chosen, withPrefabs);
            if (chosen.Count > before)
                target.Note(ConversionSeverity.Info, $"{chosen.Count - before} more objects are included, because they belong to a selected rigidbody, joint or prefab instance.");
            objects = chosen;
        }

        var index = new SceneIndex(scene);
        var replaced = new Dictionary<object, Type>(ReferenceEqualityComparer.Instance);
        int left = 0;
        foreach (GameObject gameObject in scene.AllObjects)
        {
            bool included = objects.Contains(gameObject);
            foreach (MonoBehaviour component in gameObject.GetComponents())
                if (PhysicsTypeMap.Convert(component.GetType(), direction) is not { } type) continue;
                else if (included) replaced.Add(component, type);
                else left++;
        }
        if (left > 0 && replaced.Count > 0)
            target.Note(ConversionSeverity.Info, $"{left} components of this scene are not selected and stay. The two physics engines do not collide with each other.");

        foreach (GameObject gameObject in scene.AllObjects)
            if (objects.Contains(gameObject)) plan.AddObject(gameObject, index, replaced, target);
        IEnumerable<MonoBehaviour> scripts = scene.AllObjects.SelectMany(g => g.GetComponents()).Where(c => !replaced.ContainsKey(c));
        plan._references = ReferenceSnapshot.Take(scripts, index, replaced, (script, field) => target.Note(ConversionSeverity.Warning,
            $"{field.DeclaringType!.Name}.{field.Name} is declared with a class that cannot hold the {PhysicsTypeMap.TargetName(direction)} component, so its reference is cleared. Undo restores it.",
            script.GameObject.Name));

        plan.AddPrefabs(scene, index, objects, target, withPrefabs);
        return plan;
    }

    private void AddObject(GameObject gameObject, SceneIndex index, Dictionary<object, Type> replaced, ConversionTarget target)
    {
        foreach (MonoBehaviour component in gameObject.GetComponents())
        {
            Type type = component.GetType();
            if (!replaced.TryGetValue(component, out Type? targetType))
            {
                if (ComponentNotes.RequiredSource(type, _direction) is { } required && gameObject.GetComponent(required) is not null)
                    target.Note(ConversionSeverity.Error,
                        $"{type.Name} has [RequireComponent] for {required.FullName}, so that component cannot be replaced. Switch the script first.", gameObject.Name);
                ComponentNotes.Add(target, type, _direction, ScriptSwitch.None, gameObject.Name);
                continue;
            }

            ComponentNotes.AddTwins(target, type, gameObject.GetComponents().Select(c => c.GetType()), _direction, gameObject.Name);
            target.Count(type.Name);
            NoteDroppedFields(component, target);
            var context = new SerializationContext { ExternalReferences = new Links(component, index) };
            _items.Add(new Item(index.KeyOf(component)!.Value, component.GetSiblingIndex() ?? 0, type, targetType,
                component.SourceIdentifier, Serializer.Serialize(type, component, context)));
        }
    }

    private void NoteDroppedFields(MonoBehaviour component, ConversionTarget target)
    {
        if (_direction != ConversionDirection.ToBuiltIn || !PhysicsTypeMap.PackageOnlyFields.TryGetValue(component.GetType().Name, out var fields)) return;
        foreach ((FieldInfo field, string name) in SerializedFields.Of(component.GetType()))
            foreach ((string dropped, string builtInBehaviour) in fields)
                if (name == dropped && field.GetValue(component)?.ToString() is { } value && !value.Equals(builtInBehaviour, StringComparison.OrdinalIgnoreCase))
                    target.Note(ConversionSeverity.Warning,
                        $"{component.GetType().Name}.{dropped} = {value.ToLowerInvariant()} has no counterpart in the built-in physics and is dropped.", component.GameObject.Name);
    }

    private static void AddWithChildren(GameObject root, HashSet<GameObject> into)
    {
        into.Add(root);
        foreach (GameObject child in root.Children) AddWithChildren(child, into);
    }

    /// <summary>
    /// Adds what cannot be converted separately: everything below a rigidbody, both ends of a joint, and whole prefab
    /// instances.
    /// </summary>
    private void Grow(Scene scene, HashSet<GameObject> objects, bool withPrefabs)
    {
        Type body = _direction == ConversionDirection.ToBepu2 ? typeof(Runtime.Rigidbody3D) : typeof(Rigidbody3D);
        var whole = new HashSet<GameObject>(); // roots whose children are all in
        var prefabs = new HashSet<Guid>();
        int count;
        do
        {
            count = objects.Count;
            foreach (GameObject gameObject in (GameObject[])[.. objects])
            {
                for (GameObject? parent = gameObject; parent is not null; parent = parent.Parent)
                {
                    if (parent.GetComponent(body) is null) continue;
                    if (whole.Add(parent)) AddWithChildren(parent, objects);
                    break;
                }
                if (PrefabUtility.GetPrefabInstanceRoot(gameObject) is { } instance)
                {
                    if (whole.Add(instance)) AddWithChildren(instance, objects);
                    prefabs.Add(instance.PrefabAssetId);
                }
            }

            foreach (GameObject gameObject in scene.AllObjects)
            {
                if (withPrefabs && gameObject.IsPrefabInstance && prefabs.Contains(gameObject.PrefabAssetId)) objects.Add(gameObject);
                foreach (MonoBehaviour component in gameObject.GetComponents())
                {
                    if (PhysicsTypeMap.Convert(component.GetType(), _direction) == null
                        || ConnectedObject(component, body) is not { } other
                        || objects.Contains(gameObject) == objects.Contains(other)) continue;
                    objects.Add(gameObject);
                    objects.Add(other);
                }
            }
        }
        while (objects.Count != count);
    }

    /// <summary>The object at the other end of a joint, or null for components that are none.</summary>
    private static GameObject? ConnectedObject(MonoBehaviour component, Type body)
    {
        foreach ((FieldInfo field, _) in SerializedFields.Of(component.GetType()))
            if (field.FieldType == body) return (field.GetValue(component) as MonoBehaviour)?.GameObject;
        return null;
    }

    // ---- Prefab assets ----

    private void AddPrefabs(Scene scene, SceneIndex index, HashSet<GameObject> objects, ConversionTarget sceneTarget, bool withPrefabs)
    {
        var pending = new Queue<Guid>();
        var seen = new HashSet<Guid>();
        var converted = new HashSet<GameObject>();
        foreach (Item item in _items) converted.Add(((MonoBehaviour)index.Find(item.Component)!).GameObject);
        foreach (GameObject gameObject in scene.AllObjects)
        {
            if (!gameObject.IsPrefabInstance || !objects.Contains(gameObject)) continue;
            if (converted.Contains(gameObject) && seen.Add(gameObject.PrefabAssetId)) pending.Enqueue(gameObject.PrefabAssetId);
            ConvertOverrides(gameObject, index);
        }

        bool any = false;
        while (pending.TryDequeue(out Guid guid))
        {
            if (PrefabEditingMode.IsEditing && guid == PrefabEditingMode.EditingPrefabGuid) continue;
            if (EditorAssetBackend.Instance?.GetEntry(guid) is not { } entry || Project.Current is not { } project) continue;
            if (!entry.Path.EndsWith(".prefab", StringComparison.OrdinalIgnoreCase) || !project.TryGetEditableAssetPath(entry.Path, out string path))
            {
                sceneTarget.Note(ConversionSeverity.Warning,
                    "The model or read-only prefab this instance comes from keeps its components. The instance goes back to them when it is reverted or refreshed.", entry.Path);
                continue;
            }

            var target = new ConversionTarget { Name = entry.Path };
            try
            {
                TextFile file = TextFile.Read(path) ?? throw new InvalidDataException("The file is not text.");
                if (PhysicsFileConverter.Convert(file.Text, _direction, ScriptSwitch.None, target) is not { } text) continue;
                any = true;
                if (!withPrefabs) continue;
                _prefabs.Add(new PrefabFile(guid, path, file, text));
                foreach (Guid nested in PrefabIds(file.Text))
                    if (seen.Add(nested)) pending.Enqueue(nested);
            }
            catch (Exception exception) when (exception is IOException or InvalidDataException or UnauthorizedAccessException)
            {
                target.Note(ConversionSeverity.Error, exception.Message, entry.Path);
            }
            Report.Targets.Add(target);
        }

        if (any)
            Report.Notes.Add(withPrefabs
                ? new ConversionNote(ConversionSeverity.Info, "The prefab assets change too. Other scenes with instances of them still hold the old components; \"Whole project\" converts everything together.")
                : new ConversionNote(ConversionSeverity.Warning, "The prefab assets of these instances keep the old components, so overrides are no longer tracked and a refresh brings the old components back."));
    }

    private static List<Guid> PrefabIds(string text)
    {
        const string Key = "\"PrefabAssetId\"";
        var ids = new List<Guid>();
        for (int at = text.IndexOf(Key, StringComparison.Ordinal); at >= 0; at = text.IndexOf(Key, at + Key.Length, StringComparison.Ordinal))
        {
            int open = text.IndexOf('"', at + Key.Length);
            int close = open < 0 ? -1 : text.IndexOf('"', open + 1);
            if (close > 0 && Guid.TryParse(text.AsSpan(open + 1, close - open - 1), out Guid id)) ids.Add(id);
        }
        return ids;
    }

    /// <summary>
    /// The overrides of a prefab instance store values as data, which names the classes of the components in it. Those
    /// of fields that the other side does not have go away.
    /// </summary>
    private void ConvertOverrides(GameObject gameObject, SceneIndex index)
    {
        List<PropertyOverride> before = [.. gameObject.PrefabOverrides], after = [];
        bool changed = false;
        foreach (PropertyOverride entry in before)
        {
            if (_direction == ConversionDirection.ToBuiltIn && IsPackageOnly(entry.Path))
            {
                changed = true;
                continue;
            }

            // A reference that the instance clears is stored without a value: loading makes null of it.
            EchoObject? value = entry.Value?.Clone();
            if (value is null || !RenameTypes(value))
            {
                after.Add(entry);
                continue;
            }
            changed = true;
            after.Add(new PropertyOverride { Path = entry.Path, Value = value, Reason = entry.Reason, ModifiedAtUtcTicks = entry.ModifiedAtUtcTicks });
        }
        if (changed) _overrides.Add((index.KeyOf(gameObject)!.Value, before, after));

        bool IsPackageOnly(string path)
        {
            string[] parts = path.Split('.');
            if (parts.Length < 2 || !Guid.TryParseExact(parts[^2], "N", out Guid id)) return false;
            foreach (Item item in _items)
                if (item.Component.Id == id)
                    return PhysicsTypeMap.PackageOnlyFields.TryGetValue(item.Source.Name, out var fields) && Array.Exists(fields, f => f.Field == parts[^1]);
            return false;
        }
    }

    /// <summary>Renames the classes of the other side everywhere in stored data. False when there are none.</summary>
    private bool RenameTypes(EchoObject data)
    {
        bool any = false;
        if (data.TagType == EchoType.List)
        {
            foreach (EchoObject item in data.List)
                any |= RenameTypes(item);
        }
        else if (data.TagType == EchoType.Compound)
        {
            foreach ((string name, EchoObject item) in data.Tags.ToArray())
            {
                if (name != "$type") any |= RenameTypes(item);
                else if (PhysicsTypeMap.ConvertTypeName(item.StringValue, _direction) is { } converted)
                {
                    data[name] = new EchoObject(converted);
                    any = true;
                }
            }
        }
        return any;
    }

    // ---- Run ----

    /// <summary>Converts what the plan found and records one undo step. Nothing is changed when it throws.</summary>
    /// <exception cref="RollbackException">When it failed and a prefab asset could not be put back.</exception>
    public void Run()
    {
        if (!CanRun) throw new InvalidOperationException("The report has errors or nothing to convert.");

        string description = $"Convert Physics to {(_direction == ConversionDirection.ToBepu2 ? "Bepu2" : "Built-in")}";
        Apply(forward: true);
        Undo.RegisterAction(description, () => Apply(forward: false), () => Apply(forward: true));
    }

    private void Apply(bool forward)
    {
        Scene scene = Scene.Current ?? throw new InvalidOperationException("No scene is open.");
        // The handles in the scene view point at one component.
        SceneViewPanel.DeactivateSceneViewEditor();

        int written = 0;
        // The files are imported below; the watcher would do it a second time.
        using IDisposable? quiet = _prefabs.Count > 0 ? EditorAssetBackend.Instance?.BeginBulkExternalWriteScope() : null;
        try
        {
            for (; written < _prefabs.Count; written++) Write(_prefabs[written], forward);
            Swap(scene, forward);
        }
        catch (Exception exception)
        {
            List<string> failed = [];
            while (--written >= 0)
                try
                {
                    Write(_prefabs[written], !forward);
                }
                catch (Exception inner) when (inner is IOException or UnauthorizedAccessException)
                {
                    failed.Add(Path.GetFileName(_prefabs[written].Path));
                }
            if (failed.Count > 0) throw new RollbackException(exception, failed);
            throw;
        }
        foreach (PrefabFile prefab in _prefabs) EditorAssetBackend.Instance?.Reimport(prefab.Guid);
        EditorSceneManager.MarkDirty(); // without a reason, which would be saved in the scene
    }

    private static void Write(PrefabFile prefab, bool forward)
    {
        (string expected, string text) = forward ? (prefab.Before.Text, prefab.After) : (prefab.After, prefab.Before.Text);
        if (TextFile.Read(prefab.Path)?.Text != expected)
            throw new IOException($"{Path.GetFileName(prefab.Path)} was changed by something else in the meantime, so the conversion was left as it is.");
        prefab.Before.WriteAs(text, Project.Current!.LibraryPath);
    }

    private void Swap(Scene scene, bool forward)
    {
        // Other undo steps may have recreated objects, so everything is looked up again.
        var live = new SceneIndex(scene);

        // All new components have to exist before the first reference between them is filled in.
        var swaps = new List<(Item Item, MonoBehaviour Old, MonoBehaviour New)>(_items.Count);
        foreach (Item item in _items)
            if (live.Find(item.Component) is MonoBehaviour old)
                swaps.Add((item, old, (MonoBehaviour)Activator.CreateInstance(forward ? item.Target : item.Source)!));
        foreach ((Item item, _, MonoBehaviour component) in swaps) live.Replace(item.Component, component);
        foreach ((Item item, MonoBehaviour old, MonoBehaviour component) in swaps)
        {
            Serializer.DeserializeInto(item.Data, component, new SerializationContext { ExternalReferences = new Links(null, live) });
            component.Identifier = item.Component.Id; // reading hands out a new one
            component.SetSourceIdentifier(item.PrefabSource);
            component.AttachToGameObject(old.GameObject); // comparers of script collections may ask for it
        }

        // What can fail comes before the first change to the scene.
        foreach ((_, MonoBehaviour old, _) in swaps)
            if (old.GameObject.IsComponentRequired(old, out Type dependent))
                throw new InvalidOperationException($"{old.GetType().Name} on {old.GameObject.Name} is required by {dependent.Name}.");
        Action assignReferences = _references!.Build(live);

        foreach ((Item item, MonoBehaviour old, MonoBehaviour component) in swaps) Replace(old, component, item.Index);
        assignReferences();
        foreach ((SceneKey root, List<PropertyOverride> before, List<PropertyOverride> after) in _overrides)
            if (live.Find(root) is GameObject gameObject) gameObject.PrefabOverrides = [.. forward ? after : before];
    }

    private static void Replace(MonoBehaviour old, MonoBehaviour component, int index)
    {
        GameObject gameObject = old.GameObject;
        gameObject.RemoveComponent(old);
        gameObject.AddComponent(component);
        component.SetSiblingIndex(index);
    }

    /// <summary>Stores references to other scene objects as keys and looks them up again.</summary>
    private sealed class Links(object? root, SceneIndex index) : IExternalReferenceResolver
    {
        public object? GetReferenceKey(object value) => ReferenceEquals(value, root) ? null : index.KeyOf(value)?.ToString();

        public object? ResolveReference(object key, Type targetType)
            => index.Find(SceneKey.Parse((string)key)) is { } found && targetType.IsInstanceOfType(found) ? found : null;
    }
}
