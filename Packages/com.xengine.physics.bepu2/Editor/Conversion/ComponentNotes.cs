// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Reflection;

using XEngine.Runtime;

namespace XEngine.Bepu2.Editor;

/// <summary>Remarks about components that are not converted but have to do with the ones that are.</summary>
internal static class ComponentNotes
{
    public static void Add(ConversionTarget target, Type type, ConversionDirection direction, ScriptSwitch scripts, string owner)
    {
        if (direction == ConversionDirection.ToBepu2)
        {
            string name = type.FullName ?? "";
            if (PhysicsTypeMap.NotConvertible.TryGetValue(name, out string? reason)) target.Note(ConversionSeverity.Warning, reason, owner);
            if (PhysicsTypeMap.Dependents.TryGetValue(name, out string? message)) target.Note(ConversionSeverity.Warning, message, owner);
        }

        for (Type? parent = type.BaseType; parent != null && parent != typeof(MonoBehaviour); parent = parent.BaseType)
            if (PhysicsTypeMap.IsSource(parent, direction) && !scripts.Switches(type))
            {
                target.Note(ConversionSeverity.Warning,
                    $"{type.Name} derives from {parent.FullName} and stays as it is. Change its base class to convert it.", owner);
                break;
            }

        if (RequiredSource(type, direction) is { } required && !scripts.Switches(type))
            target.Note(ConversionSeverity.Warning,
                $"{type.Name} has [RequireComponent] for {required.FullName}, which adds that class again the next time the script is added.", owner);
    }

    /// <summary>Notes that an object will have two components of a class that makes sense only once.</summary>
    /// <param name="target">Where to note it.</param>
    /// <param name="converted">The class of a component that is converted.</param>
    /// <param name="others">All components of the object.</param>
    /// <param name="direction">Which way it is converted.</param>
    /// <param name="owner">Name of the object.</param>
    public static void AddTwins(ConversionTarget target, Type converted, IEnumerable<Type?> others, ConversionDirection direction, string owner)
    {
        if (converted.Name is not (nameof(Rigidbody3D) or nameof(CharacterController))) return;
        Type? twin = PhysicsTypeMap.Convert(converted, direction);
        foreach (Type? other in others)
            if (other == twin)
                target.Note(ConversionSeverity.Warning, $"The object has a {converted.Name} of both physics engines and will have two of the same class.", owner);
    }

    /// <summary>The class of the source side that <paramref name="type"/> requires next to it, or null.</summary>
    public static Type? RequiredSource(Type type, ConversionDirection direction)
    {
        if (type.GetCustomAttribute<RequireComponentAttribute>() is not { } attribute) return null;
        foreach (Type required in attribute.types)
            if (PhysicsTypeMap.IsSource(required, direction)) return required;
        return null;
    }
}
