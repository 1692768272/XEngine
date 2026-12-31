// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Runtime.CompilerServices;
using System.Threading;

namespace XEngine.Bepu2;

/// <summary>
/// Blocks of records that the worker threads of a world share.
/// </summary>
/// <remarks>
/// Which worker finds how much changes from step to step and with the load of the machine. With an array of its own
/// each worker would have to be ready for the whole scene, or would still grow now and then long after it has settled.
/// </remarks>
internal sealed class RecordPool<T> where T : struct
{
    public const int BlockShift = 7;
    public const int BlockSize = 1 << BlockShift;

    private readonly Lock _lock = new();
    private T[][] _free = [];
    private int _freeCount;

    /// <summary>Number of blocks that exist, in use or not.</summary>
    public int BlockCount { get; private set; }

    /// <summary>Takes a block. Called from worker threads.</summary>
    public T[] Take()
    {
        lock (_lock)
        {
            if (_freeCount > 0) return _free[--_freeCount];
            BlockCount++;
        }
        return new T[BlockSize];
    }

    /// <summary>Gives back a block, without references in it. Main thread only.</summary>
    public void Return(T[] block)
    {
        if (_freeCount == _free.Length) Array.Resize(ref _free, Math.Max(BlockCount, _freeCount + 1));
        _free[_freeCount++] = block;
    }

    /// <summary>
    /// Makes sure that <paramref name="records"/> find a place however they are spread over the workers. Called while
    /// no block is in use.
    /// </summary>
    public void Reserve(int records, int workerCount)
    {
        if (records == 0 || BlockCount >= (records >> BlockShift) + workerCount) return;
        // A quarter more, so that a scene that grows slowly does not get here in every step.
        int wanted = ((records + records / 4) >> BlockShift) + workerCount;
        while (BlockCount < wanted)
        {
            BlockCount++;
            Return(new T[BlockSize]);
        }
    }
}

/// <summary>What one worker recorded: a list that grows by blocks, so its records never move.</summary>
internal struct RecordList<T>(RecordPool<T> pool) where T : struct
{
    private T[][] _blocks = [];
    private int _blockCount;

    public readonly RecordPool<T> Pool => pool;

    public int Count { get; private set; }

    public readonly ref T this[int index] => ref _blocks[index >> RecordPool<T>.BlockShift][index & (RecordPool<T>.BlockSize - 1)];

    /// <summary>Appends a record. Its content is whatever was there before.</summary>
    public ref T Add()
    {
        if (Count == _blockCount << RecordPool<T>.BlockShift) AddBlock();
        return ref this[Count++];
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private void AddBlock()
    {
        if (_blockCount == _blocks.Length) Array.Resize(ref _blocks, Math.Max(4, _blockCount * 2));
        _blocks[_blockCount++] = pool.Take();
    }

    /// <summary>Empties the list and gives its blocks back. Main thread only.</summary>
    public void Clear()
    {
        for (int i = 0; i < _blockCount; i++)
        {
            // The records hold references to components, which must not outlive the step.
            if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
                Array.Clear(_blocks[i], 0, Math.Min(Count - (i << RecordPool<T>.BlockShift), RecordPool<T>.BlockSize));
            pool.Return(_blocks[i]);
            _blocks[i] = null!;
        }
        _blockCount = Count = 0;
    }

    /// <summary>Prepares the list to hold every block of the pool, should this worker do all the work.</summary>
    public void ReserveTable()
    {
        if (_blocks.Length < pool.BlockCount) Array.Resize(ref _blocks, pool.BlockCount * 2);
    }
}
