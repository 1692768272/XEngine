// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Reflection;

using XEngine.Runtime;

namespace XEngine.Bepu2.Editor;

/// <summary>
/// Which script assemblies change sides together with the files. A field of theirs is declared with the old class while
/// the conversion runs and with the new one after the next compile, so it can keep its reference.
/// </summary>
internal sealed class ScriptSwitch
{
    /// <summary>No script changes sides.</summary>
    public static readonly ScriptSwitch None = new();

    /// <summary>Names of the assemblies that change sides, and whether their MonoBehaviour does too.</summary>
    public Dictionary<string, bool> Assemblies { get; } = new(StringComparer.OrdinalIgnoreCase);

    /// <summary>Fields of those assemblies that keep their type, as <see cref="Key(string, string)"/>.</summary>
    public HashSet<string> KeptFields { get; } = [];

    public static string Key(string type, string field) => type + "|" + field;

    /// <summary>Whether <paramref name="type"/> itself is declared in an assembly that changes sides.</summary>
    public bool Switches(Type type) => Assemblies.ContainsKey(type.Assembly.GetName().Name!);

    /// <summary>What <paramref name="declared"/>, found in the declaration of <paramref name="field"/>, means after the conversion.</summary>
    public Type Resolve(FieldInfo field, Type declared, ConversionDirection direction)
    {
        Type owner = field.DeclaringType!;
        if (owner.IsConstructedGenericType) owner = owner.GetGenericTypeDefinition();
        if (!Assemblies.TryGetValue(owner.Assembly.GetName().Name!, out bool behaviour)
            || KeptFields.Contains(Key(owner.FullName!, field.Name))) return declared;

        if (behaviour && declared == typeof(MonoBehaviour) && direction == ConversionDirection.ToBepu2) return typeof(PhysicsBehaviour);
        if (declared == typeof(PhysicsBehaviour) && direction == ConversionDirection.ToBuiltIn) return typeof(MonoBehaviour);
        return PhysicsTypeMap.ConvertDeclared(declared, direction);
    }
}
