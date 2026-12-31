// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Linq;

namespace XEngine.Bepu2.Editor;

/// <summary>A conversion stopped and could not take back every file it had written.</summary>
/// <param name="cause">Why it stopped.</param>
/// <param name="files">The files that are still converted.</param>
internal sealed class RollbackException(Exception cause, IReadOnlyList<string> files) : Exception(
    $"{(cause is OperationCanceledException ? "Cancelled" : "Failed")}, but these files could not be put back and are still converted: "
    + string.Join(", ", files.Take(5)) + (files.Count > 5 ? $" and {files.Count - 5} more" : "")
    + (cause is OperationCanceledException ? "." : $". {cause.Message}"), cause);
