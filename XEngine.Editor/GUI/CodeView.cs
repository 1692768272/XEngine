// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Text;

using XEngine.Editor.Theming;
using XEngine.PaperUI;
using XEngine.PaperUI.LayoutEngine;

namespace XEngine.Editor.GUI;

/// <summary>Read-only source preview. The view is as tall as its text and scrolls with the scroll view it
/// sits in, so nothing hides behind a fixed height; text can be selected and copied.</summary>
internal static class CodeView
{
    private const int MaxLines = 100;
    private const int MaxCharacters = 10_000;
    private const float Padding = 6f;

    /// <summary>The beginning of a source text, within limits that keep a huge file from stalling the
    /// editor. Build it once per source and pass the same string to <see cref="Draw"/> every frame.</summary>
    public static string Preview(string source)
    {
        int end = 0, lines = 0;
        while (end < source.Length && lines < MaxLines)
        {
            int next = source.IndexOf('\n', end, Math.Min(source.Length, MaxCharacters) - end);
            if (next < 0)
            {
                end = Math.Min(source.Length, MaxCharacters);
                break;
            }
            end = next + 1;
            lines++;
        }

        var text = new StringBuilder(source, 0, end, end + 64).Replace("\r", string.Empty);
        if (end < source.Length)
        {
            if (lines < MaxLines) text.Append('\n');
            text.Append("\n… (preview stops here; open the file for the full source)");
        }
        return text.ToString();
    }

    public static void Draw(Paper paper, string id, string text)
    {
        var settings = ElementBuilder.TextInputSettings.Default;
        settings.Font = EditorTheme.FontMono ?? EditorTheme.DefaultFont;
        settings.TextColor = EditorTheme.Ink500;
        settings.ReadOnly = true;
        settings.HideCaret = true;
        settings.DoWrap = true;

        // TabIndex + HookToParent mirrors Origami's text field: the box takes focus and clicks, while the
        // hooked text keeps its own selection and copy handlers. A focused field ignores new external text,
        // so the text is part of the identity: another source starts a fresh field.
        using (paper.Box(id, text.GetHashCode()).Width(UnitValue.Stretch()).Height(UnitValue.Auto)
            .Padding(Padding, Padding, Padding, Padding)
            .BackgroundColor(EditorTheme.Field).BorderColor(EditorTheme.BorderSoft).BorderWidth(1)
            .TabIndex(0).Enter())
        {
            paper.Box($"{id}_text").Width(UnitValue.Stretch()).Height(UnitValue.Auto)
                .HookToParent().IsNotInteractable()
                .FontSize(EditorTheme.FontSize)
                .TextArea(text, settings);
        }
    }
}
