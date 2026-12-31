// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

namespace XEngine.Runtime.Platforms;

/// <summary>
/// Allocation-free vsync frame pacer for mobile hosts driven by platform callbacks
/// (<c>Choreographer</c>, <c>OH_NativeXComponent</c> OnFrame, <c>CADisplayLink</c>).
/// Keeps a small jitter tolerance so a 60 Hz display targeting 60 FPS never drops to 30 FPS
/// on slight vsync variance, while a 120 Hz display targeting 60 or 30 FPS skips excess vsyncs.
/// </summary>
internal struct MobileFramePacer
{
    private const long NanosecondsPerSecond = 1_000_000_000L;
    private const long MaxJitterToleranceNanos = 2_000_000L;

    private int _lastTargetFrameRate;
    private long _lastAcceptedTimeNanos;
    private long _nextFrameTimeNanos;
    private long _lastVsyncTimeNanos;

    /// <summary>Resets phase tracking on pause, surface detach, or resume.</summary>
    public void Reset()
    {
        _lastAcceptedTimeNanos = 0;
        _nextFrameTimeNanos = 0;
        _lastVsyncTimeNanos = 0;
    }

    /// <summary>
    /// Returns true when the current vsync timestamp should produce a rendered frame for
    /// <paramref name="targetFrameRate"/> (zero or negative means native platform pacing).
    /// </summary>
    [HotPath]
    public bool ShouldTick(long frameTimeNanos, int targetFrameRate)
    {
        if (targetFrameRate <= 0)
        {
            _lastTargetFrameRate = 0;
            _lastAcceptedTimeNanos = 0;
            _nextFrameTimeNanos = 0;
            return true;
        }

        long intervalNanos = NanosecondsPerSecond / targetFrameRate;
        if (intervalNanos <= 0)
            return true;

        long vsyncNanos = _lastVsyncTimeNanos > 0 ? frameTimeNanos - _lastVsyncTimeNanos : 0;
        _lastVsyncTimeNanos = frameTimeNanos;

        if (_lastTargetFrameRate != targetFrameRate ||
            _nextFrameTimeNanos == 0 ||
            frameTimeNanos <= _lastAcceptedTimeNanos)
        {
            _lastTargetFrameRate = targetFrameRate;
            _lastAcceptedTimeNanos = frameTimeNanos;
            _nextFrameTimeNanos = frameTimeNanos + intervalNanos;
            return true;
        }

        long toleranceNanos = intervalNanos >> 3;
        if (toleranceNanos > MaxJitterToleranceNanos)
            toleranceNanos = MaxJitterToleranceNanos;

        if (frameTimeNanos + toleranceNanos < _nextFrameTimeNanos)
            return false;

        _lastAcceptedTimeNanos = frameTimeNanos;
        if (IsWholeNumberOfVsyncs(intervalNanos, vsyncNanos))
        {
            // A panel never runs at exactly its nominal rate. Counting on from the ideal deadline would drift
            // past a vsync every few seconds and hold one frame longer than the others; follow the panel.
            _nextFrameTimeNanos = frameTimeNanos + intervalNanos;
            return true;
        }

        long nextDeadline = _nextFrameTimeNanos + intervalNanos;
        // After a stall/hitch, snap forward rather than bursting back-to-back catch-up frames.
        if (nextDeadline <= frameTimeNanos)
            nextDeadline = frameTimeNanos + intervalNanos;
        _nextFrameTimeNanos = nextDeadline;
        return true;
    }

    [HotPath]
    private static bool IsWholeNumberOfVsyncs(long intervalNanos, long vsyncNanos)
    {
        if (vsyncNanos <= 0)
            return false;
        long count = (intervalNanos + vsyncNanos / 2) / vsyncNanos;
        return count >= 1 && Math.Abs(count * vsyncNanos - intervalNanos) <= vsyncNanos / 8;
    }
}
