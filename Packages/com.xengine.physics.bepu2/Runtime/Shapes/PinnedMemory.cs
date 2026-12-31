// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Runtime.InteropServices;

using BepuUtilities.Memory;

namespace XEngine.Bepu2;

/// <summary>
/// One managed block that never moves, handed out as simulation buffers. Baked shapes live in here rather than in a
/// world's pool, so every collider of every world can share them and the garbage collector decides when they go.
/// </summary>
internal sealed unsafe class PinnedMemory
{
    private const int Alignment = 64;

    private readonly byte[] _block;
    private readonly byte* _start;
    private int _used;

    public PinnedMemory(long byteCount)
    {
        _block = GC.AllocateUninitializedArray<byte>(checked((int)byteCount) + Alignment, pinned: true);
        nint address = Marshal.UnsafeAddrOfPinnedArrayElement(_block, 0);
        _start = (byte*)((address + (Alignment - 1)) & ~(nint)(Alignment - 1));
    }

    /// <summary>The bytes one buffer takes, including the padding before the next one.</summary>
    public static long SizeOf<T>(int count) where T : unmanaged => ((long)count * sizeof(T) + (Alignment - 1)) & ~(long)(Alignment - 1);

    public Buffer<T> Copy<T>(Buffer<T> source, int count) where T : unmanaged
    {
        // Id -1: these buffers must never be returned to a pool.
        var target = new Buffer<T>(_start + _used, count, -1);
        source.CopyTo(0, target, 0, count);
        _used += (int)SizeOf<T>(count);
        return target;
    }
}
