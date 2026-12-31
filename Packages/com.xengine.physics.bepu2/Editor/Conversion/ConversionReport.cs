// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;
using System.Text;

namespace XEngine.Bepu2.Editor;

/// <summary>How much a <see cref="ConversionNote"/> matters.</summary>
public enum ConversionSeverity
{
    /// <summary>Good to know.</summary>
    Info,

    /// <summary>Something is lost or behaves differently afterwards.</summary>
    Warning,

    /// <summary>The object or file named by the note cannot be converted.</summary>
    Error,
}

/// <summary>One remark of a conversion report.</summary>
/// <param name="Severity">How much it matters.</param>
/// <param name="Message">What it says, in one or two sentences.</param>
/// <param name="Where">Object, file or script line it is about. Empty for remarks about everything.</param>
public readonly record struct ConversionNote(ConversionSeverity Severity, string Message, string Where = "");

/// <summary>What a conversion changes in one scene or file.</summary>
public sealed class ConversionTarget
{
    /// <summary>Path of the file relative to the project folder, or the name of the open scene.</summary>
    public string Name { get; init; } = "";

    /// <summary>Number of components to convert by class name.</summary>
    public SortedDictionary<string, int> Components { get; } = new(System.StringComparer.Ordinal);

    /// <summary>Other places that name one of the classes: animation curves, presets, graph nodes, collection types.</summary>
    public int TypeNames { get; internal set; }

    /// <summary>Remarks about this scene or file.</summary>
    public List<ConversionNote> Notes { get; } = [];

    /// <summary>Total of <see cref="Components"/>.</summary>
    public int ComponentCount
    {
        get
        {
            int count = 0;
            foreach (int value in Components.Values) count += value;
            return count;
        }
    }

    /// <summary>Number of remarks of a severity.</summary>
    public int CountNotes(ConversionSeverity severity)
    {
        int count = 0;
        foreach (ConversionNote note in Notes)
            if (note.Severity == severity) count++;
        return count;
    }

    internal void Count(string component) => Components[component] = Components.GetValueOrDefault(component) + 1;

    // The same remark about many objects would bury the others.
    internal void Note(ConversionSeverity severity, string message, string where = "")
    {
        var note = new ConversionNote(severity, message, where);
        if (!Notes.Contains(note)) Notes.Add(note);
    }
}

/// <summary>What a conversion will change and what it cannot, made before anything is touched.</summary>
public sealed class ConversionReport
{
    /// <summary>Which way the report was made for.</summary>
    public ConversionDirection Direction { get; init; }

    /// <summary>The scenes and files with something to convert or to say.</summary>
    public List<ConversionTarget> Targets { get; } = [];

    /// <summary>Remarks that belong to no single file.</summary>
    public List<ConversionNote> Notes { get; } = [];

    /// <summary>Number of components to convert in all targets.</summary>
    public int ComponentCount
    {
        get
        {
            int count = 0;
            foreach (ConversionTarget target in Targets) count += target.ComponentCount;
            return count;
        }
    }

    /// <summary>Number of notes of a severity in the report and all its targets.</summary>
    public int CountNotes(ConversionSeverity severity)
    {
        int count = CountIn(Notes);
        foreach (ConversionTarget target in Targets) count += CountIn(target.Notes);
        return count;

        int CountIn(List<ConversionNote> notes)
        {
            int found = 0;
            foreach (ConversionNote note in notes)
                if (note.Severity == severity) found++;
            return found;
        }
    }

    /// <summary>The whole report as text, for the console and the clipboard.</summary>
    public override string ToString()
    {
        var text = new StringBuilder();
        text.Append("Physics conversion to ").Append(PhysicsTypeMap.TargetName(Direction)).Append(": ")
            .Append(ComponentCount).AppendLine(" components");
        foreach (ConversionNote note in Notes) Append(note, "  ");
        foreach (ConversionTarget target in Targets)
        {
            text.Append("  ").Append(target.Name);
            string separator = ": ";
            foreach ((string component, int count) in target.Components)
            {
                text.Append(separator).Append(count).Append(' ').Append(component);
                separator = ", ";
            }
            if (target.TypeNames > 0) text.Append(separator).Append(target.TypeNames).Append(" type names");
            text.AppendLine();
            foreach (ConversionNote note in target.Notes) Append(note, "    ");
        }
        return text.ToString();

        void Append(ConversionNote note, string indent)
        {
            text.Append(indent).Append(note.Severity).Append(": ").Append(note.Message);
            if (note.Where.Length > 0) text.Append(" [").Append(note.Where).Append(']');
            text.AppendLine();
        }
    }
}
