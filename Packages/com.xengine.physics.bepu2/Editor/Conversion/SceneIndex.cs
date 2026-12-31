// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using XEngine.Runtime;
using XEngine.Runtime.Resources;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Name of an object or component that stays valid when it is replaced. Nested prefab instances share the identifiers
/// of their asset until the scene is loaded again, so the identifier alone is not unique.
/// </summary>
/// <param name="Id">Its identifier. A Transform has none and goes by the one of its object.</param>
/// <param name="Occurrence">How many with the same identifier come before it in the scene.</param>
/// <param name="IsTransform">Whether the object's Transform is meant.</param>
internal readonly record struct SceneKey(Guid Id, int Occurrence, bool IsTransform = false)
{
    public override string ToString() => $"{Id:N}{(IsTransform ? 'T' : 'O')}{Occurrence}";

    public static SceneKey Parse(string text)
        => new(Guid.ParseExact(text.AsSpan(0, 32), "N"), int.Parse(text.AsSpan(33)), text[32] == 'T');
}

/// <summary>All objects, Transforms and components of a scene by <see cref="SceneKey"/>.</summary>
internal sealed class SceneIndex
{
    private readonly Dictionary<SceneKey, object> _objects = [];
    private readonly Dictionary<object, SceneKey> _keys = new(ReferenceEqualityComparer.Instance);

    public SceneIndex(Scene scene)
    {
        var seen = new Dictionary<Guid, int>();
        foreach (GameObject gameObject in scene.AllObjects)
        {
            SceneKey key = NextKey(gameObject.Identifier);
            Add(key, gameObject);
            Add(key with { IsTransform = true }, gameObject.Transform);
            foreach (MonoBehaviour component in gameObject.GetComponents()) Add(NextKey(component.Identifier), component);
        }

        SceneKey NextKey(Guid id)
        {
            int occurrence = seen.GetValueOrDefault(id);
            seen[id] = occurrence + 1;
            return new SceneKey(id, occurrence);
        }

        void Add(SceneKey key, object value)
        {
            _objects[key] = value;
            _keys[value] = key;
        }
    }

    /// <summary>The key of an object, or null when it is not in the scene.</summary>
    public SceneKey? KeyOf(object value) => _keys.TryGetValue(value, out SceneKey key) ? key : null;

    public object? Find(SceneKey key) => _objects.GetValueOrDefault(key);

    /// <summary>Lets <paramref name="value"/> take the place of what had the key before.</summary>
    public void Replace(SceneKey key, object value) => _objects[key] = value;
}
