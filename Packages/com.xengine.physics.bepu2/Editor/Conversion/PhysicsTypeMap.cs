// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Reflection;
using System.Text.RegularExpressions;

using XEngine.Runtime;

using Engine = XEngine.Runtime;

namespace XEngine.Bepu2.Editor;

/// <summary>Which way physics components are converted.</summary>
public enum ConversionDirection
{
    /// <summary>From the built-in physics to this package.</summary>
    ToBepu2,

    /// <summary>From this package back to the built-in physics.</summary>
    ToBuiltIn,
}

/// <summary>
/// The pairs of component types the converter knows. The classes of a pair have the same name and the same serialized
/// field names, so only the type changes.
/// </summary>
internal static class PhysicsTypeMap
{
    /// <summary>Name of this package. Its own files are never converted.</summary>
    public const string PackageName = "com.xengine.physics.bepu2";

    /// <summary>Name of the assembly with this package's components.</summary>
    public static readonly string PackageAssembly = typeof(Rigidbody3D).Assembly.GetName().Name!;

    private static readonly string s_engineAssembly = typeof(MonoBehaviour).Assembly.GetName().Name!;
    private static readonly string s_engineNamespace = typeof(MonoBehaviour).Namespace!;
    private static readonly string s_packageNamespace = typeof(Rigidbody3D).Namespace!;

    /// <summary>Every built-in component that has a counterpart.</summary>
    public static readonly Type[] Components =
    [
        typeof(Engine.Rigidbody3D),
        typeof(Engine.BoxCollider), typeof(Engine.SphereCollider), typeof(Engine.CapsuleCollider),
        typeof(Engine.CylinderCollider), typeof(Engine.ConeCollider), typeof(Engine.MeshCollider),
        typeof(Engine.CharacterController), typeof(Engine.WheelCollider), typeof(Engine.TriggerVolume),
        typeof(Engine.FixedJoint), typeof(Engine.HingeJoint), typeof(Engine.SpringJoint), typeof(Engine.CharacterJoint),
        typeof(Engine.ConfigurableJoint), typeof(Engine.PrismaticJoint), typeof(Engine.UniversalJoint),
        typeof(Engine.AngularMotorConstraint), typeof(Engine.BallSocketConstraint), typeof(Engine.ConeLimitConstraint),
        typeof(Engine.DistanceLimitConstraint), typeof(Engine.FixedAngleConstraint), typeof(Engine.HingeAngleConstraint),
        typeof(Engine.LinearMotorConstraint), typeof(Engine.PointOnLineConstraint), typeof(Engine.PointOnPlaneConstraint),
        typeof(Engine.TwistAngleConstraint),
    ];

    // Never on an object themselves, but script fields and collections are declared with them.
    private static readonly Type[] s_baseTypes =
        [typeof(Engine.Collider), typeof(Engine.PhysicsConstraint), typeof(Engine.PhysicsJoint)];

    /// <summary>Components of other assemblies that belong to the built-in physics and stay as they are, with the reason.</summary>
    public static readonly IReadOnlyDictionary<string, string> NotConvertible = new Dictionary<string, string>
    {
        ["XEngine.Terrain.TerrainCollider"] =
            "Terrain Collider belongs to the terrain package and only collides in the built-in physics. "
            + "Replace it by hand with \"Physics (Bepu2)/Colliders/Terrain Collider\" on the same object.",
    };

    /// <summary>Components that look for a built-in physics component by class and do not find one of this package.</summary>
    public static readonly IReadOnlyDictionary<string, string> Dependents = new Dictionary<string, string>
    {
        ["XEngine.Runtime.Navigation.NavMeshAgent"] =
            "NavMesh Agent moves a kinematic built-in Rigidbody next to it. It still moves the Transform, but does not find this package's Rigidbody.",
        ["XEngine.AI.Navigation.NavMeshSurface"] =
            "NavMesh Surface collects only built-in Box and Mesh Colliders when it bakes from physics colliders. Bake from render meshes, or bake before converting.",
        ["XEngine.VoxelWorld.VoxelFirstPerson"] = "Voxel First Person needs a built-in Character Controller.",
        ["XEngine.VoxelWorld.VoxelWorld"] = "Voxel World creates built-in Mesh Colliders for its chunks.",
        ["FairyGUI.UIPanel"] = "UI Panel with Hit Test Mode \"Raycast\" asks the built-in physics and finds no collider of this package. The other modes work.",
        ["XEngine.GeometryBuilder.GeometryBuilderMesh"] = "Geometry Builder Mesh adds a built-in Mesh Collider when \"Add Collider\" is on.",
    };

    /// <summary>Serialized fields that only this package's class of that name has, with the value that behaves like the built-in class.</summary>
    public static readonly IReadOnlyDictionary<string, (string Field, string BuiltInBehaviour)[]> PackageOnlyFields =
        new Dictionary<string, (string, string)[]> { [nameof(MeshCollider)] = [("doubleSided", "true")] };

    private static readonly Dictionary<Type, Type> s_toPackage = [];
    private static readonly Dictionary<Type, Type> s_toBuiltIn = [];

    // Matches the type inside a "$type" value: alone, as an array, or as an argument of a generic type. Whatever follows
    // the assembly name (older files carry version and culture) stays as it is.
    private static readonly Regex s_enginePattern, s_packagePattern;

    static PhysicsTypeMap()
    {
        var names = new List<string>();
        foreach (Type[] list in (Type[][])[Components, s_baseTypes])
            foreach (Type type in list)
            {
                if (typeof(Rigidbody3D).Assembly.GetType(s_packageNamespace + "." + type.Name) is not { } target) continue;
                s_toPackage[type] = target;
                s_toBuiltIn[target] = type;
                names.Add(type.Name);
            }

        s_enginePattern = Pattern(s_engineNamespace, s_engineAssembly);
        s_packagePattern = Pattern(s_packageNamespace, PackageAssembly);

        Regex Pattern(string ns, string assembly) => new(
            $@"(?<![\w.+]){Regex.Escape(ns)}\.(?<name>{string.Join('|', names)})(?<array>(\[,*\])*), {Regex.Escape(assembly)}(?![\w.])",
            RegexOptions.CultureInvariant | RegexOptions.ExplicitCapture);
    }

    /// <summary>The component type <paramref name="type"/> turns into, or null when it is not converted in this direction.</summary>
    public static Type? Convert(Type type, ConversionDirection direction)
        => Table(direction).TryGetValue(type, out Type? target) && !type.IsAbstract ? target : null;

    /// <summary>What a field declared as <paramref name="type"/> is declared as once its script has switched sides.</summary>
    public static Type ConvertDeclared(Type type, ConversionDirection direction)
        => Table(direction).TryGetValue(type, out Type? target) ? target : type;

    /// <summary>True for the classes of the side that is left behind, base classes included.</summary>
    public static bool IsSource(Type type, ConversionDirection direction) => Table(direction).ContainsKey(type);

    /// <summary>
    /// Rewrites the class names inside a serialized type name. Returns null when it names none of them.
    /// </summary>
    public static string? ConvertTypeName(string name, ConversionDirection direction)
    {
        (Regex pattern, string ns, string assembly) = direction == ConversionDirection.ToBepu2
            ? (s_enginePattern, s_packageNamespace, PackageAssembly)
            : (s_packagePattern, s_engineNamespace, s_engineAssembly);
        return pattern.IsMatch(name) ? pattern.Replace(name, $"{ns}.${{name}}${{array}}, {assembly}") : null;
    }

    /// <summary>Like <see cref="ConvertTypeName"/> for a name without assembly, as animation curves store it.</summary>
    public static string? ConvertFullName(string name, ConversionDirection direction)
    {
        foreach ((Type source, Type target) in Table(direction))
            if (source.FullName == name) return target.FullName;
        return null;
    }

    /// <summary>
    /// Text that a file must contain to be worth reading: the full name of a class of the source side, or a string with the
    /// short name of a built-in component, which the engine accepts too.
    /// </summary>
    public static string[] SearchTexts(ConversionDirection direction)
    {
        var texts = new List<string>();
        foreach (Type source in Table(direction).Keys) texts.Add(source.FullName!);
        if (direction == ConversionDirection.ToBepu2)
            foreach (Type component in Components) texts.Add("\"" + component.Name);
        return [.. texts];
    }

    /// <summary>Name shown to users for the side a conversion leads to.</summary>
    public static string TargetName(ConversionDirection direction) => direction == ConversionDirection.ToBepu2 ? "Bepu2" : "built-in";

    private static Dictionary<Type, Type> Table(ConversionDirection direction)
        => direction == ConversionDirection.ToBepu2 ? s_toPackage : s_toBuiltIn;
}
