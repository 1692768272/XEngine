// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Remembers what the scripts of a scene hold as far as it is connected with a component that is replaced: every object,
/// collection and tuple once, and the scene objects in them by their keys. From that the values are built again after the
/// replacement, so objects that were shared or pointed back at each other still do. References that a place cannot hold
/// become null.
/// </summary>
internal sealed class ReferenceSnapshot
{
    /// <summary>What stands at one place: a scene object by its key, another remembered object, or a value to keep.</summary>
    private readonly record struct Part(object? Value, Node? Node = null, SceneKey? Key = null)
    {
        public bool IsKept => Node == null && Key == null;
    }

    private readonly record struct ScriptField(SceneKey Script, FieldInfo Field, Part Value);

    /// <summary>One object that a script holds.</summary>
    private sealed class Node(object value, FieldInfo field)
    {
        /// <summary>The object, or a copy of it that keeps what the serializer does not see. Of a collection only the class and the comparer count.</summary>
        public object Value = value;

        /// <summary>The field it was found in.</summary>
        public readonly FieldInfo Field = field;

        /// <summary>The fields of <see cref="Parts"/>, or null when they are the contents of an array or a collection.</summary>
        public FieldInfo[]? Fields;

        /// <summary>For a class that adds fields to a collection, the collection. Its contents follow the fields in <see cref="Parts"/>.</summary>
        public Type? Base;

        /// <summary>Contents in order, for a dictionary each key with its value behind it. Null until they were read.</summary>
        public Part[]? Parts;

        public readonly List<Node> Users = [];
        public bool IsConnected;
    }

    private static readonly MethodInfo s_memberwiseClone =
        typeof(object).GetMethod("MemberwiseClone", BindingFlags.Instance | BindingFlags.NonPublic)!;

    private readonly List<ScriptField> _fields;

    private ReferenceSnapshot(List<ScriptField> fields) => _fields = fields;

    /// <summary>
    /// Goes through all fields of <paramref name="scripts"/>. <paramref name="replaced"/> has the components to be replaced
    /// with the types they turn into; <paramref name="lost"/> hears about references that cannot follow.
    /// </summary>
    public static ReferenceSnapshot Take(IEnumerable<MonoBehaviour> scripts, SceneIndex index, IReadOnlyDictionary<object, Type> replaced, Action<MonoBehaviour, FieldInfo> lost)
    {
        var reader = new Reader(index, replaced, lost);
        foreach (MonoBehaviour script in scripts) reader.Read(script);
        return new ReferenceSnapshot(reader.Finish());
    }

    /// <summary>Builds all values with the objects that <paramref name="live"/> has under the same keys. No script changes yet.</summary>
    /// <returns>Puts the values into the scripts.</returns>
    /// <exception cref="InvalidOperationException">When a value cannot be built.</exception>
    public Action Build(SceneIndex live)
    {
        var built = new Dictionary<Node, object>();
        var begun = new HashSet<Node>();
        var values = new List<(MonoBehaviour Script, FieldInfo Field, object? Value)>(_fields.Count);
        foreach ((SceneKey key, FieldInfo field, Part part) in _fields)
            if (live.Find(key) is MonoBehaviour script)
                try
                {
                    if (part.Node != null) Make(part.Node);
                    values.Add((script, field, Get(part, field.FieldType)));
                }
                catch (Exception exception)
                {
                    throw new InvalidOperationException($"{field.DeclaringType!.Name}.{field.Name} cannot be built again: {exception.GetBaseException().Message}", exception);
                }

        return () =>
        {
            foreach ((MonoBehaviour script, FieldInfo field, object? value) in values) field.SetValue(script, value);
            // Whoever keeps a second form of its fields makes it from them here, as after loading.
            foreach ((Node node, object copy) in built)
                if (node.Fields != null && copy is not ValueType) Notify(copy);
            foreach (MonoBehaviour script in values.Select(v => v.Script).Distinct())
            {
                Guid identifier = script.Identifier;
                Notify(script);
                script.Identifier = identifier; // it hands out a new one
            }
        };

        static void Notify(object copy)
        {
            try
            {
                (copy as ISerializationCallbackReceiver)?.OnAfterDeserialize();
            }
            catch (Exception exception)
            {
                Runtime.Debug.LogError($"[Physics conversion] {copy.GetType().Name}.OnAfterDeserialize: {exception}");
            }
        }

        object? Get(Part part, Type declared)
        {
            if (part.Key is { } key) return live.Find(key) is { } found && declared.IsInstanceOfType(found) ? found : null;
            if (part.Node == null) return part.Value;
            // Only what is made from its items can be missing: one of them leads back to it.
            return built.TryGetValue(part.Node, out object? done) ? done : MakeFromItems(part.Node);
        }

        // Not by recursion: linked objects can be longer than the call stack.
        void Make(Node root)
        {
            var open = new Stack<(Node Node, bool IsReady)>();
            open.Push((root, false));
            while (open.TryPop(out var next))
            {
                Node node = next.Node;
                if (next.IsReady)
                {
                    if (built.TryGetValue(node, out object? copy)) Fill(node, copy);
                    else MakeFromItems(node);
                    continue;
                }
                if (!begun.Add(node)) continue;
                // Before what is in it, which may refer back to it.
                if (CreateCopy(node) is { } empty) built[node] = empty;
                open.Push((node, true));
                for (int i = node.Parts!.Length - 1; i >= 0; i--)
                    if (node.Parts[i].Node is { } child && !begun.Contains(child)) open.Push((child, false));
            }
        }

        object MakeFromItems(Node node)
        {
            Type type = node.Value.GetType(), held = SerializedFields.PartsOf(type)![0];
            var items = (IList)Activator.CreateInstance(typeof(List<>).MakeGenericType(held))!;
            foreach (Part part in node.Parts!) items.Add(Get(part, held));
            if (!built.TryGetValue(node, out object? done)) built[node] = done = CreateFrom(type, items);
            return done;
        }

        void Fill(Node node, object copy)
        {
            Part[] parts = node.Parts!;
            int own = node.Fields?.Length ?? 0;
            for (int i = 0; i < own; i++)
                if (!parts[i].IsKept) node.Fields![i].SetValue(copy, Get(parts[i], node.Fields[i].FieldType));
            if (node.Fields != null && node.Base == null) return;

            Type type = node.Base ?? copy.GetType();
            Type[] held = SerializedFields.PartsOf(type)!;
            if (copy is Array array)
            {
                for (int i = 0; i < parts.Length; i++)
                    if (!parts[i].IsKept) array.SetValue(Get(parts[i], held[0]), IndicesOf(array, i));
                return;
            }
            if (copy is IDictionary dictionary)
            {
                for (int i = own; i < parts.Length; i += 2)
                    if (Get(parts[i], held[0]) is { } key) dictionary[key] = Get(parts[i + 1], held[1]);
                return;
            }
            Type common = typeof(ICollection<>).MakeGenericType(held);
            MethodInfo? add = common.IsAssignableFrom(type) ? common.GetMethod("Add") : type.GetMethod("Enqueue") ?? type.GetMethod("Push");
            if (add == null) throw new NotSupportedException($"{type.Name} has no method to add items.");
            foreach (Part part in parts.AsSpan(own)) add.Invoke(copy, BindingFlags.DoNotWrapExceptions, null, [Get(part, held[0])], null);
        }
    }

    /// <summary>What <see cref="Build"/> fills in: a copy of an object or an array, an empty collection, or null for one that can only be made from its items.</summary>
    private static object? CreateCopy(Node node)
    {
        Type type = node.Value.GetType();
        if (node.Fields == null && node.Value is not Array) return CreateEmpty(type, ComparerOf(type, node.Value));

        object copy = s_memberwiseClone.Invoke(node.Value, null)!;
        if (node.Base == null) return copy;
        // The copy shares the storage of the collection with the original.
        object empty = CreateEmpty(node.Base, ComparerOf(node.Base, node.Value))!;
        foreach (FieldInfo field in AllFieldsOf(node.Base, null)) field.SetValue(copy, field.GetValue(empty));
        return copy;
    }

    private static object? ComparerOf(Type type, object collection) => type.GetProperty("Comparer")?.GetValue(collection);

    /// <summary>All fields of a class, up to the base class <paramref name="end"/>.</summary>
    private static FieldInfo[] AllFieldsOf(Type type, Type? end)
    {
        const BindingFlags Flags = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly;
        var fields = new List<FieldInfo>();
        for (Type? current = type; current != end && current != null && current != typeof(object) && current != typeof(MonoBehaviour); current = current.BaseType)
            fields.AddRange(current.GetFields(Flags));
        return [.. fields];
    }

    private static int[] IndicesOf(Array array, int position)
    {
        int[] indices = new int[array.Rank];
        for (int i = array.Rank - 1; i >= 0; i--) (position, indices[i]) = Math.DivRem(position, array.GetLength(i));
        return indices;
    }

    /// <summary>A collection to be filled, or null when the class can only be made from its items.</summary>
    private static object? CreateEmpty(Type type, object? comparer)
    {
        if (comparer != null)
            foreach (ConstructorInfo constructor in type.GetConstructors())
                if (constructor.GetParameters() is [{ } only] && only.ParameterType.IsInstanceOfType(comparer)) return constructor.Invoke([comparer]);
        return type.GetConstructor(Type.EmptyTypes)?.Invoke(null);
    }

    private static object CreateFrom(Type type, IList items)
    {
        foreach (ConstructorInfo constructor in type.GetConstructors())
            if (constructor.GetParameters() is [{ } only] && only.ParameterType.IsInstanceOfType(items)) return constructor.Invoke([items]);
        throw new NotSupportedException($"{type.Name} has no constructor that takes its items.");
    }

    /// <summary>Finds the objects and what connects them.</summary>
    private sealed class Reader(SceneIndex index, IReadOnlyDictionary<object, Type> replaced, Action<MonoBehaviour, FieldInfo> lost)
    {
        private readonly List<ScriptField> _fields = [];
        private readonly Dictionary<object, Node> _nodes = new(ReferenceEqualityComparer.Instance);
        private readonly Queue<Node> _unread = new();
        private readonly Stack<Node> _connected = new(); // starts with the ones that hold a component to be replaced
        private readonly Dictionary<Type, FieldInfo[]> _fieldsOf = [];
        private readonly Dictionary<Type, bool> _canLead = [];
        private MonoBehaviour? _script;

        public void Read(MonoBehaviour script)
        {
            _script = script;
            ((ISerializationCallbackReceiver)script).OnBeforeSerialize();
            foreach (FieldInfo field in FieldsOf(script.GetType()))
            {
                if (field.GetValue(script) is not { } value) continue;
                Part part = Read(value, field.FieldType, field, null);
                if (part.Node != null || replaced.ContainsKey(value)) _fields.Add(new ScriptField(index.KeyOf(script)!.Value, field, part));
            }
            while (_unread.TryDequeue(out Node? node))
                if (CanLead(node.Value.GetType())) ReadParts(node);
        }

        /// <summary>
        /// Keeps everything that is connected with a component to be replaced, not only what leads to one: another undo step
        /// may change or recreate any of these objects before this one has to put them back.
        /// </summary>
        public List<ScriptField> Finish()
        {
            while (_connected.TryPop(out Node? node))
            {
                if (node.IsConnected) continue;
                node.IsConnected = true;
                if (node.Parts == null) ReadParts(node);
                foreach (Node user in node.Users) _connected.Push(user);
                foreach (Part part in node.Parts!)
                    if (part.Node != null) _connected.Push(part.Node);
                node.Users.Clear();
                if (node.Fields != null || node.Value is Array) node.Value = s_memberwiseClone.Invoke(node.Value, null)!;
            }
            _fields.RemoveAll(f => f.Value.Node is { IsConnected: false });
            return _fields;
        }

        private Part Read(object? value, Type declared, FieldInfo field, Node? user)
        {
            if (value == null) return default;
            if (index.KeyOf(value) is { } key)
            {
                if (replaced.TryGetValue(value, out Type? target))
                {
                    if (!declared.IsAssignableFrom(target)) lost(_script!, field);
                    if (user != null) _connected.Push(user);
                }
                return new Part(null, Key: key);
            }

            Type type = value.GetType();
            if (value is EngineObject or Transform or Array { Length: 0 } || !SerializedFields.IsNested(type) && SerializedFields.PartsOf(type) == null
                || type.IsValueType && !CanLead(type)) return new Part(value);
            if (type.IsValueType || !_nodes.TryGetValue(value, out Node? node))
            {
                node = new Node(value, field);
                if (!type.IsValueType) _nodes[value] = node;
                _unread.Enqueue(node);
            }
            if (user != null) node.Users.Add(user);
            return new Part(value, node);
        }

        private void ReadParts(Node node)
        {
            Type type = node.Value.GetType();
            if (SerializedFields.PartsOf(type) is not { } held || node.Value is ITuple)
            {
                (node.Value as ISerializationCallbackReceiver)?.OnBeforeSerialize();
                node.Fields = FieldsOf(type);
                node.Base = CollectionUnder(type);
                Part[] own = Array.ConvertAll(node.Fields, f => Read(f.GetValue(node.Value), f.FieldType, node.Value is ITuple ? node.Field : f, node));
                node.Parts = node.Base == null ? own : [.. own, .. ReadContents(node, node.Base, SerializedFields.PartsOf(node.Base)!)];
                return;
            }
            node.Parts = [.. ReadContents(node, type, held)];
        }

        private List<Part> ReadContents(Node node, Type type, Type[] held)
        {
            var parts = new List<Part>();
            if (node.Value is IDictionary dictionary)
                foreach (DictionaryEntry entry in dictionary)
                {
                    parts.Add(Read(entry.Key, held[0], node.Field, node));
                    parts.Add(Read(entry.Value, held[1], node.Field, node));
                }
            else if (node.Value is not Array || CanLead(held[0])) // a copy of any other array has it all
                foreach (object? item in (IEnumerable)node.Value) parts.Add(Read(item, held[0], node.Field, node));
            if (type.IsGenericType && type.GetGenericTypeDefinition() == typeof(Stack<>)) parts.Reverse(); // the last one in comes first
            return parts;
        }

        /// <summary>
        /// The collection that a class which stores itself is derived from. The serializer knows nothing about its contents,
        /// so a class that does not store itself does not keep them.
        /// </summary>
        private static Type? CollectionUnder(Type type)
        {
            if (!typeof(ISerializable).IsAssignableFrom(type)) return null;
            for (Type? current = type.BaseType; current != null; current = current.BaseType)
                if (SerializedFields.PartsOf(current) != null) return current.GetConstructor(Type.EmptyTypes) != null ? current : null;
            return null;
        }

        private FieldInfo[] FieldsOf(Type type)
        {
            if (_fieldsOf.TryGetValue(type, out FieldInfo[]? fields)) return fields;
            // A tuple is stored by its items, which are properties of fields that only it can see. Which fields a class
            // writes that stores itself is unknown, so all of them count.
            bool storesItself = typeof(ITuple).IsAssignableFrom(type) || typeof(ISerializable).IsAssignableFrom(type);
            return _fieldsOf[type] = storesItself ? AllFieldsOf(type, CollectionUnder(type)) : [.. SerializedFields.Of(type).Select(f => f.Field)];
        }

        /// <summary>Whether a component can be behind a value declared as <paramref name="type"/>. Keeps large lists of numbers out.</summary>
        private bool CanLead(Type type)
        {
            if (type.IsPrimitive || type.IsEnum || type == typeof(string)) return false;
            if (_canLead.TryGetValue(type, out bool can)) return can;
            _canLead[type] = true; // for a struct with a list of itself
            Type actual = Nullable.GetUnderlyingType(type) ?? type;
            return _canLead[type] = SerializedFields.PartsOf(actual)?.Any(CanLead)
                ?? (!actual.IsValueType || SerializedFields.IsNested(actual) && FieldsOf(actual).Any(f => CanLead(f.FieldType)));
        }
    }
}
