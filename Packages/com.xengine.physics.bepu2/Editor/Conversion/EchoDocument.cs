// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace XEngine.Bepu2.Editor;

/// <summary>One value of an <see cref="EchoDocument"/> and where it stands in the text.</summary>
internal sealed class EchoNode
{
    public int Start, End;

    /// <summary>The unescaped text of a quoted string, null for everything else.</summary>
    public string? Text;

    /// <summary>The members of a compound in file order, null for everything else.</summary>
    public List<EchoMember>? Members;

    /// <summary>The items of a list, null for everything else.</summary>
    public List<EchoNode>? Items;

    public EchoNode? this[string name]
    {
        get
        {
            if (Members != null)
                foreach (EchoMember member in Members)
                    if (member.Name == name) return member.Value;
            return null;
        }
    }
}

/// <summary>A named value inside a compound. <paramref name="Start"/> is where the name begins.</summary>
internal readonly record struct EchoMember(string Name, int Start, EchoNode Value);

/// <summary>
/// An Echo text file that is changed by replacing pieces of its text. Reading it into an <c>EchoObject</c> and writing
/// that would reformat files with other line endings or hand-made layout; here every untouched character stays.
/// </summary>
internal sealed class EchoDocument
{
    private readonly string _text;
    private readonly List<(int Start, int End, string Text)> _edits = [];
    private int _position;

    public EchoNode Root { get; }

    public bool Changed => _edits.Count > 0;

    /// <exception cref="InvalidDataException">When the text is not one complete Echo value.</exception>
    public EchoDocument(string text)
    {
        _text = text;
        SkipSpace();
        Root = ReadValue();
        SkipSpace();
        if (_position < text.Length) throw Error("unexpected text after the end");
    }

    /// <summary>The number of a value like <c>$id</c>, or null when it is something else.</summary>
    public int? Integer(EchoNode? node)
        => node is { Text: null, Members: null, Items: null }
            && int.TryParse(_text.AsSpan(node.Start, node.End - node.Start), NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out int value)
            ? value : null;

    /// <summary>The text of a value exactly as the file has it.</summary>
    public string Source(EchoNode node) => _text[node.Start..node.End];

    public void Replace(EchoNode node, string text) => _edits.Add((node.Start, node.End, text));

    public void ReplaceString(EchoNode node, string value)
        => Replace(node, "\"" + value.Replace("\\", "\\\\").Replace("\"", "\\\"") + "\"");

    /// <summary>Takes back what <see cref="Replace"/> did to a value. False when nothing did.</summary>
    public bool Keep(EchoNode node) => _edits.RemoveAll(e => e.Start == node.Start && e.End == node.End) > 0;

    /// <summary>Removes a member together with the comma that separated it from its neighbour.</summary>
    public void RemoveMember(EchoNode compound, string name)
    {
        List<EchoMember> members = compound.Members!;
        int index = members.FindIndex(m => m.Name == name);
        if (index > 0) _edits.Add((members[index - 1].Value.End, members[index].Value.End, ""));
        else if (index == 0) _edits.Add((members[0].Start, members.Count > 1 ? members[1].Start : members[0].Value.End, ""));
    }

    /// <summary>Removes list items, given by ascending index, together with their commas.</summary>
    public void RemoveItems(EchoNode list, List<int> indices)
    {
        List<EchoNode> items = list.Items!;
        if (indices.Count == items.Count)
        {
            if (items.Count > 0) _edits.Add((list.Start + 1, items[^1].End, ""));
            return;
        }
        for (int i = 0; i < indices.Count; i++)
        {
            int index = indices[i];
            // Items at the very start take the comma behind them, all others the one in front.
            _edits.Add(index == i ? (items[index].Start, items[index + 1].Start, "") : (items[index - 1].End, items[index].End, ""));
        }
    }

    /// <summary>
    /// Copies the members of <paramref name="from"/> that <paramref name="wanted"/> accepts to the end of
    /// <paramref name="to"/>, with the changes made to them so far.
    /// </summary>
    public void AppendMembers(EchoNode to, EchoNode from, Predicate<string> wanted)
    {
        string newLine = _text.Contains("\r\n") ? "\r\n" : "\n";
        string indent = to.Members is { Count: > 0 } ? Indent(to.Members[0].Start) : "";
        string oldIndent = Indent(from.Members![0].Start);
        var text = new StringBuilder();
        foreach (EchoMember member in from.Members)
        {
            if (!wanted(member.Name)) continue;
            if (text.Length > 0 || to.Members is { Count: > 0 }) text.Append(',');
            // Strings never contain a raw line break, so shifting whole lines only touches the layout.
            text.Append(newLine).Append(indent)
                .Append(Render(member.Start, member.Value.End).Replace("\n" + oldIndent, "\n" + indent));
        }
        int at = to.Members is { Count: > 0 } ? to.Members[^1].Value.End : to.Start + 1;
        _edits.Add((at, at, text.ToString()));
    }

    /// <summary>Adds a member at the end of a compound, laid out like the first one.</summary>
    public void AppendMember(EchoNode compound, string name, string source)
    {
        string member = $"\"{name}\": {source}";
        if (compound.Members!.Count == 0) _edits.Add((compound.Start + 1, compound.Start + 1, member));
        else
        {
            int end = compound.Members[^1].Value.End;
            _edits.Add((end, end, "," + _text[(compound.Start + 1)..compound.Members[0].Start] + member));
        }
    }

    /// <summary>Adds a value as the last item of a list, laid out like the other items.</summary>
    public void AppendItem(EchoNode list, string source)
    {
        if (list.Items!.Count == 0)
        {
            _edits.Add((list.Start + 1, list.Start + 1, source));
            return;
        }
        EchoNode last = list.Items[^1];
        int gapStart = list.Items.Count > 1 ? list.Items[^2].End : list.Start + 1;
        string gap = _text[gapStart..last.Start];
        _edits.Add((last.End, last.End, (list.Items.Count > 1 ? gap : "," + gap) + source));
    }

    /// <summary>The text with all changes.</summary>
    public string Render() => Render(0, _text.Length);

    private string Render(int start, int end)
    {
        _edits.Sort((a, b) => a.Start != b.Start ? a.Start.CompareTo(b.Start) : b.End.CompareTo(a.End));
        var result = new StringBuilder(end - start);
        int position = start;
        foreach ((int editStart, int editEnd, string text) in _edits)
        {
            if (editStart < position || editEnd > end) continue; // outside, or inside something already replaced
            result.Append(_text, position, editStart - position).Append(text);
            position = editEnd;
        }
        return result.Append(_text, position, end - position).ToString();
    }

    private string Indent(int position)
    {
        int lineStart = _text.LastIndexOf('\n', Math.Max(0, position - 1)) + 1;
        int end = lineStart;
        while (end < position && _text[end] is ' ' or '\t') end++;
        return _text[lineStart..end];
    }

    // The grammar of EchoTextFormat: symbols, quoted strings with either quote, bare words, and [B;base64].

    private EchoNode ReadValue()
    {
        if (_position >= _text.Length) throw Error("unexpected end");
        var node = new EchoNode { Start = _position };
        switch (_text[_position])
        {
            case '{': ReadCompound(node); break;
            case '[' when _position + 2 < _text.Length && _text[_position + 2] == ';':
                int close = _text.IndexOf(']', _position);
                if (close < 0) throw Error("unexpected end");
                _position = close + 1;
                break;
            case '[': ReadList(node); break;
            case '"' or '\'': node.Text = ReadString(); break;
            case '}' or ']' or ',' or ':' or ';': throw Error($"unexpected '{_text[_position]}'");
            default: ReadWord(); break;
        }
        node.End = _position;
        return node;
    }

    private void ReadCompound(EchoNode node)
    {
        node.Members = [];
        _position++;
        while (NextIn('}'))
        {
            int start = _position;
            string name = _text[_position] is '"' or '\'' ? ReadString() : ReadWord();
            SkipSpace();
            if (_position >= _text.Length || _text[_position] != ':') throw Error("':' expected");
            _position++;
            SkipSpace();
            if (node[name] != null) throw Error($"'{name}' occurs twice");
            node.Members.Add(new EchoMember(name, start, ReadValue()));
        }
    }

    private void ReadList(EchoNode node)
    {
        node.Items = [];
        _position++;
        while (NextIn(']')) node.Items.Add(ReadValue());
    }

    /// <summary>Moves to the next element, or past the closing symbol and returns false.</summary>
    private bool NextIn(char close)
    {
        while (true)
        {
            SkipSpace();
            if (_position >= _text.Length) throw Error("unexpected end");
            if (_text[_position] == close) { _position++; return false; }
            if (_text[_position] != ',') return true;
            _position++;
        }
    }

    private string ReadWord()
    {
        int start = _position;
        while (_position < _text.Length && !char.IsWhiteSpace(_text[_position])
            && _text[_position] is not ('{' or '}' or '[' or ']' or ',' or ':' or ';' or '"' or '\'')) _position++;
        if (_position == start) throw Error($"unexpected '{_text[_position]}'");
        return _text[start.._position];
    }

    private string ReadString()
    {
        char quote = _text[_position++];
        int start = _position;
        StringBuilder? unescaped = null;
        while (true)
        {
            if (_position >= _text.Length) throw Error("a string does not end");
            char c = _text[_position++];
            if (c == quote) return unescaped?.ToString() ?? _text[start..(_position - 1)];
            if (c != '\\') { unescaped?.Append(c); continue; }

            if (_position >= _text.Length) throw Error("a string does not end");
            unescaped ??= new StringBuilder(_text, start, _position - 1 - start, 64);
            char escaped = _text[_position++];
            unescaped.Append(escaped switch { 'n' => '\n', 'r' => '\r', 't' => '\t', _ => escaped });
        }
    }

    private void SkipSpace()
    {
        while (_position < _text.Length && char.IsWhiteSpace(_text[_position])) _position++;
    }

    private InvalidDataException Error(string what)
    {
        int line = 1 + _text.AsSpan(0, Math.Min(_position, _text.Length)).Count('\n');
        return new InvalidDataException($"Line {line}: {what}.");
    }
}
