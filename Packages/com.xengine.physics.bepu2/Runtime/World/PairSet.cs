// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Runtime.CompilerServices;

namespace XEngine.Bepu2;

/// <summary>
/// Counted unordered pairs of rigidbody instance ids. Contact callbacks look pairs up from several threads during a
/// step; the main thread changes the set between steps only.
/// </summary>
internal sealed class PairSet
{
    // Open addressing with linear probing. A key of 0 is free: ids start at 1, so no real pair maps to it.
    private ulong[] _keys = [];
    private int[] _counts = [];
    private int _used;

    public int Count => _used;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static ulong Key(int a, int b) => a < b ? ((ulong)(uint)a << 32) | (uint)b : ((ulong)(uint)b << 32) | (uint)a;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool Contains(int a, int b) => _used != 0 && Find(Key(a, b)) >= 0;

    /// <summary>Counts the pair up and returns true when it is new.</summary>
    public bool Add(int a, int b)
    {
        ulong key = Key(a, b);
        int slot = Find(key);
        if (slot >= 0)
        {
            _counts[slot]++;
            return false;
        }

        if ((_used + 1) * 2 > _keys.Length) Grow();
        slot = FirstFree(key);
        _keys[slot] = key;
        _counts[slot] = 1;
        _used++;
        return true;
    }

    /// <summary>Counts the pair down and returns true when that was the last reference.</summary>
    public bool Remove(int a, int b)
    {
        int slot = Find(Key(a, b));
        if (slot < 0 || --_counts[slot] > 0) return false;

        // Close the gap, or later entries of the same probe run would become unreachable.
        int mask = _keys.Length - 1;
        int hole = slot;
        for (int next = (hole + 1) & mask; _keys[next] != 0; next = (next + 1) & mask)
        {
            int home = Hash(_keys[next]) & mask;
            if (((next - home) & mask) < ((next - hole) & mask)) continue;
            _keys[hole] = _keys[next];
            _counts[hole] = _counts[next];
            hole = next;
        }
        _keys[hole] = 0;
        _used--;
        return true;
    }

    public void Clear()
    {
        Array.Clear(_keys);
        _used = 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Hash(ulong key) => (int)((key * 0x9E3779B97F4A7C15ul) >> 33);

    private int Find(ulong key)
    {
        if (_keys.Length == 0) return -1;
        int mask = _keys.Length - 1;
        for (int slot = Hash(key) & mask; ; slot = (slot + 1) & mask)
        {
            ulong candidate = _keys[slot];
            if (candidate == key) return slot;
            if (candidate == 0) return -1;
        }
    }

    private int FirstFree(ulong key)
    {
        int mask = _keys.Length - 1;
        int slot = Hash(key) & mask;
        while (_keys[slot] != 0) slot = (slot + 1) & mask;
        return slot;
    }

    private void Grow()
    {
        ulong[] keys = _keys;
        int[] counts = _counts;
        _keys = new ulong[Math.Max(16, keys.Length * 2)];
        _counts = new int[_keys.Length];
        for (int i = 0; i < keys.Length; i++)
        {
            if (keys[i] == 0) continue;
            int slot = FirstFree(keys[i]);
            _keys[slot] = keys[i];
            _counts[slot] = counts[i];
        }
    }
}
