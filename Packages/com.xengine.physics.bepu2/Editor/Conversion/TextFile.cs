// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using System.Threading;

namespace XEngine.Bepu2.Editor;

/// <summary>A UTF-8 text file that is written back in one step and keeps its byte order mark.</summary>
internal sealed class TextFile
{
    private static readonly UTF8Encoding s_strict = new(encoderShouldEmitUTF8Identifier: false, throwOnInvalidBytes: true);

    private readonly string _path;
    private readonly bool _byteOrderMark;

    public string Text { get; }

    private TextFile(string path, string text, bool byteOrderMark) => (_path, Text, _byteOrderMark) = (path, text, byteOrderMark);

    /// <summary>Reads a file, or returns null when it is not UTF-8 text.</summary>
    public static TextFile? Read(string path)
    {
        ReadOnlySpan<byte> bytes = File.ReadAllBytes(path);
        bool byteOrderMark = bytes.StartsWith(Encoding.UTF8.Preamble);
        try
        {
            return new TextFile(path, s_strict.GetString(byteOrderMark ? bytes[Encoding.UTF8.Preamble.Length..] : bytes), byteOrderMark);
        }
        catch (DecoderFallbackException)
        {
            return null;
        }
    }

    /// <summary>
    /// Replaces the file's content. A crash or a full disk leaves either the old or the new file, never a part of it.
    /// </summary>
    /// <param name="text">The new content.</param>
    /// <param name="temporaryFolder">Where the new file is prepared: a folder on the same drive that nobody watches.</param>
    public void WriteAs(string text, string temporaryFolder) => Write(_path, Encode(text), temporaryFolder);

    /// <inheritdoc cref="WriteAs"/>
    public static void Write(string path, byte[] content, string temporaryFolder)
    {
        string temporary = Path.Combine(temporaryFolder, Path.GetRandomFileName());
        try
        {
            File.WriteAllBytes(temporary, content);
            for (int attempt = 1; ; attempt++)
                try
                {
                    File.Move(temporary, path, overwrite: true);
                    return;
                }
                catch (Exception exception) when (attempt < 5 && exception is IOException or UnauthorizedAccessException)
                {
                    Thread.Sleep(50 * attempt); // virus scanners and indexers hold a file only for a moment
                }
        }
        catch
        {
            File.Delete(temporary);
            throw;
        }
    }

    public byte[] Encode(string text) => [.. _byteOrderMark ? Encoding.UTF8.Preamble : [], .. s_strict.GetBytes(text)];

    /// <summary>A fingerprint of a file's content.</summary>
    public static string Hash(ReadOnlySpan<byte> bytes) => Convert.ToHexString(SHA256.HashData(bytes));
}
