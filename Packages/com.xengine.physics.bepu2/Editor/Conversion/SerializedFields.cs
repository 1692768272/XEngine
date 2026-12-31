// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using System.Runtime.CompilerServices;

using XEngine.Echo;
using XEngine.Runtime;

namespace XEngine.Bepu2.Editor;

/// <summary>Which fields of a class are written to files, by the rules of the serializer.</summary>
internal static class SerializedFields
{
    /// <summary>The fields of <paramref name="type"/> with the name they have in a file, own fields before inherited ones.</summary>
    public static List<(FieldInfo Field, string Name)> Of(Type type)
    {
        var fields = new List<(FieldInfo, string)>();
        var names = new HashSet<string>();
        for (Type? current = type; current != null && current != typeof(object); current = current.BaseType)
            foreach (FieldInfo field in current.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly))
            {
                if (!field.IsPublic && !field.IsDefined(typeof(SerializeFieldAttribute))
                    && !field.IsDefined(typeof(System.Runtime.Serialization.DataMemberAttribute))) continue;
                if (field.IsDefined(typeof(SerializeIgnoreAttribute))
                    || field.IsDefined(typeof(NonSerializedAttribute))) continue;
                fields.Add((field, names.Add(field.Name) ? field.Name : $"{field.Name}@{field.DeclaringType!.FullName}"));
            }
        return fields;
    }

    /// <summary>
    /// What a container holds: the elements of an array or a collection, the keys and the values of a dictionary, the items
    /// of a tuple. Null for every type that is stored by its fields.
    /// </summary>
    public static Type[]? PartsOf(Type type)
    {
        if (type.IsArray) return [type.GetElementType()!];
        if (!type.IsGenericType) return null;
        Type[] arguments = type.GetGenericArguments();
        if (typeof(ITuple).IsAssignableFrom(type)) return arguments;
        if (!typeof(IEnumerable).IsAssignableFrom(type)) return null;
        if (type.IsInterface) return arguments;
        if (typeof(IDictionary).IsAssignableFrom(type)) return arguments.Length > 1 ? arguments[..2] : null;
        Type definition = type.GetGenericTypeDefinition();
        return definition == typeof(Queue<>) || definition == typeof(Stack<>) || type.GetInterface("ICollection`1") != null ? arguments[..1] : null;
    }

    /// <summary>A class or struct whose fields are stored inside the component, not an engine object or a framework type.</summary>
    public static bool IsNested(Type type)
        => !type.IsPrimitive && !type.IsEnum && !type.IsPointer && type != typeof(string) && type != typeof(decimal)
            && !typeof(EngineObject).IsAssignableFrom(type) && !typeof(IAssetRef).IsAssignableFrom(type)
            && !typeof(Delegate).IsAssignableFrom(type) && !typeof(MemberInfo).IsAssignableFrom(type)
            && type.Namespace != "System" && type.Namespace?.StartsWith("System.", StringComparison.Ordinal) != true;
}
