// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using Stopwatch = System.Diagnostics.Stopwatch;

namespace XEngine.Runtime;

public class TimeData
{
    public float UnscaledDeltaTime;
    public float UnscaledTotalTime;
    public float DeltaTime;
    public float Time;
    public float SmoothUnscaledDeltaTime;
    public float SmoothDeltaTime;

    // How far the totals may stray from the real clock on a host driven by display refreshes. Wider than
    // the time between a refresh and the update that follows it, so ordinary frames are never corrected.
    private const double MaxHostClockError = 0.1;

    private Stopwatch _stopwatch;

    // Kept in double: after a few hours a float total loses part of every frame it is given.
    private long _hostTimestamp;
    private double _hostClockError;
    private double _hostUnscaledTotal;
    private double _hostTotal;

    public TimeData() { }

    public long FrameCount;

    public float TimeScale = 1f;
    public float TimeSmoothFactor = .25f;

    public void Update() => UpdateFromDelta(null);

    /// <summary>Advances time by an explicit delta for deterministic replay and capture.</summary>
    public void Update(float deltaSeconds) => UpdateFromDelta(deltaSeconds);

    /// <summary>
    /// Advances time on a host the platform calls once per display refresh.
    /// </summary>
    /// <param name="deltaSeconds">Time between the refreshes, capped by the host. Zero or less when it has none.</param>
    /// <remarks>
    /// Movement follows the display: <see cref="DeltaTime"/> is exactly <paramref name="deltaSeconds"/>,
    /// free of the jitter in when the update happens to run. The totals and <see cref="UnscaledDeltaTime"/>
    /// follow it too, but stay tied to the real clock: whatever the refreshes leave out, such as a pause or
    /// the part of a long frame the host cut off, is added as soon as it exceeds display latency.
    /// </remarks>
    [HotPath]
    internal void UpdateFromHost(float deltaSeconds)
    {
        long now = Stopwatch.GetTimestamp();
        double elapsed = _hostTimestamp == 0
            ? Math.Max(deltaSeconds, 0f)
            : (now - _hostTimestamp) / (double)Stopwatch.Frequency;
        _hostTimestamp = now;

        float frame = deltaSeconds > 0f ? deltaSeconds : (float)elapsed;

        // Positive while the totals are behind the real clock. Being behind is made up at once; being ahead
        // is only kept from growing, because time must not run backwards.
        double error = _hostClockError + elapsed - frame;
        if (error > MaxHostClockError)
            error = 0;
        else if (error < -MaxHostClockError)
            error = -MaxHostClockError;
        double advance = elapsed + _hostClockError - error;
        _hostClockError = error;

        FrameCount++;

        _hostUnscaledTotal += advance;
        UnscaledDeltaTime = (float)advance;
        UnscaledTotalTime = (float)_hostUnscaledTotal;

        _hostTotal += advance * TimeScale;
        DeltaTime = frame * TimeScale;
        Time = (float)_hostTotal;

        SmoothUnscaledDeltaTime += (frame - SmoothUnscaledDeltaTime) * TimeSmoothFactor;
        SmoothDeltaTime = SmoothUnscaledDeltaTime * TimeScale;
    }

    private void UpdateFromDelta(float? fixedDeltaSeconds)
    {
        float dt;
        if (fixedDeltaSeconds.HasValue)
        {
            if (fixedDeltaSeconds.Value <= 0f || float.IsNaN(fixedDeltaSeconds.Value) || float.IsInfinity(fixedDeltaSeconds.Value))
                throw new ArgumentOutOfRangeException(nameof(fixedDeltaSeconds), "Fixed delta must be finite and greater than zero.");
            dt = fixedDeltaSeconds.Value;
        }
        else
        {
            _stopwatch ??= Stopwatch.StartNew();
            dt = (float)_stopwatch.Elapsed.TotalMilliseconds / 1000.0f;
        }

        FrameCount++;

        UnscaledDeltaTime = dt;
        UnscaledTotalTime += UnscaledDeltaTime;

        DeltaTime = dt * TimeScale;
        Time += DeltaTime;

        SmoothUnscaledDeltaTime += (dt - SmoothUnscaledDeltaTime) * TimeSmoothFactor;
        SmoothDeltaTime = SmoothUnscaledDeltaTime * TimeScale;

        if (!fixedDeltaSeconds.HasValue)
            _stopwatch!.Restart();
    }
}

public static class Time
{
    private static readonly TimeData s_defaultTime = new();

    public static Stack<TimeData> TimeStack { get; } = new();

    public static TimeData CurrentTime => TimeStack.Count > 0 ? TimeStack.Peek() : s_defaultTime;

    public static float UnscaledDeltaTime => CurrentTime.UnscaledDeltaTime;
    public static float UnscaledTotalTime => CurrentTime.UnscaledTotalTime;

    public static float DeltaTime => CurrentTime.DeltaTime;
    public static float FixedDeltaTime = 1.0f / 60.0f;
    public static int MaxFixedIterations = 3;
    public static float TimeSinceStartup => CurrentTime.Time;

    /// <summary>
    /// How far the current frame has advanced past the most recent fixed step, as a fraction of
    /// <see cref="FixedDeltaTime"/> in the range [0, 1).
    /// </summary>
    /// <remarks>
    /// The leftover of the fixed-step accumulator, published once per frame after the fixed loop and
    /// before the update loop. This is the interpolation factor for anything that has to present a
    /// simulation running at a different rate than the display — <see cref="RigidbodyInterpolation"/>
    /// is the one consumer today.
    /// <para>
    /// Zero when nothing drives a fixed loop, which is the case in tests that call
    /// <c>Scene.FixedUpdate</c> directly. Interpolated bodies then read exactly the last stepped pose,
    /// which keeps such tests deterministic.
    /// </para>
    /// </remarks>
    public static float FixedAlpha { get; internal set; }

    public static float SmoothUnscaledDeltaTime => CurrentTime.SmoothUnscaledDeltaTime;
    public static float SmoothDeltaTime => CurrentTime.SmoothDeltaTime;

    public static long FrameCount => CurrentTime.FrameCount;

    public static float TimeScale
    {
        get => CurrentTime.TimeScale;
        set => CurrentTime.TimeScale = value;
    }

    public static float TimeSmoothFactor
    {
        get => CurrentTime.TimeSmoothFactor;
        set => CurrentTime.TimeSmoothFactor = value;
    }
}
