// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Collections.Generic;

using XEngine.Runtime;

namespace XEngine.Bepu2;

/// <summary>Receives what an <see cref="OverlapTracker{T}"/> finds out.</summary>
internal interface IOverlapListener<T>
{
    /// <param name="phase">Whether the overlap began, continues or ended.</param>
    /// <param name="other">The other side. May be destroyed already when the overlap ended.</param>
    void OnOverlap(PhysicsEventPhase phase, T other);
}

/// <summary>
/// Turns the answers of overlap queries, one per step, into enter, stay and exit. Whatever a listener does, clearing
/// the tracker included, every enter is followed by exactly one exit.
/// </summary>
internal sealed class OverlapTracker<T> where T : class
{
    private readonly HashSet<T> _current = [];

    // Those with an enter and no exit yet. Differs from _current while a listener is called.
    private readonly HashSet<T> _reported = [];

    // Listeners may change both sets, so a list is walked instead.
    private readonly List<T> _pending = [];
    private int _clearCount;

    /// <summary>What was found last.</summary>
    public IReadOnlyCollection<T> Current => _current;

    /// <summary>Starts a new answer.</summary>
    public void Begin()
    {
        _current.Clear();
        _pending.Clear();
    }

    /// <summary>Adds to the answer. Adding something twice counts once.</summary>
    public void Add(T item)
    {
        if (_current.Add(item)) _pending.Add(item);
    }

    /// <summary>Ends the answer and tells the listener how it differs from the one before.</summary>
    public void Report(IOverlapListener<T> listener)
    {
        int clearCount = _clearCount;
        for (int i = 0; i < _pending.Count; i++)
        {
            T item = _pending[i];
            listener.OnOverlap(_reported.Add(item) ? PhysicsEventPhase.Enter : PhysicsEventPhase.Stay, item);
            if (clearCount != _clearCount) return;
        }

        _pending.Clear();
        foreach (T item in _reported)
            if (!_current.Contains(item))
                _pending.Add(item);
        for (int i = 0; i < _pending.Count; i++)
        {
            _reported.Remove(_pending[i]);
            listener.OnOverlap(PhysicsEventPhase.Exit, _pending[i]);
            if (clearCount != _clearCount) return;
        }
        _pending.Clear();
    }

    /// <summary>Forgets everything and reports it as left.</summary>
    public void Clear(IOverlapListener<T> listener)
    {
        _clearCount++;
        _current.Clear();
        // Also the case when a listener called below clears once more, and the list is still being walked.
        if (_reported.Count == 0) return;

        _pending.Clear();
        _pending.AddRange(_reported);
        _reported.Clear();
        for (int i = 0; i < _pending.Count; i++)
            listener.OnOverlap(PhysicsEventPhase.Exit, _pending[i]);
        _pending.Clear();
    }
}
