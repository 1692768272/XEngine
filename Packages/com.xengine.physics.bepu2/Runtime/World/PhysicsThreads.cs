// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using BepuUtilities;

using XEngine.Runtime;

namespace XEngine.Bepu2;

/// <summary>
/// The worker threads all worlds of the process step on. Worlds step one after another, so one set is enough.
/// </summary>
/// <remarks>
/// The threads run code of this assembly and never end on their own, so they must be stopped before the editor can
/// reload scripts. They live from the first step that wants them until the last world is gone.
/// </remarks>
internal static class PhysicsThreads
{
    /// <summary>
    /// Below this many awake bodies one thread is faster than waking the others up.
    /// </summary>
    public const int MinimumBodies = 64;

    /// <summary>One core stays free for the render thread and one for everything else.</summary>
    private static readonly int s_threadCount = Math.Clamp(Environment.ProcessorCount - 2, 2, IsMobile ? 4 : 8);

    private static ThreadDispatcher? s_dispatcher;
    private static int s_worlds;

    private static bool IsMobile
        => Application.RuntimePlatform is ApplicationRuntimePlatform.Android or ApplicationRuntimePlatform.iOS or ApplicationRuntimePlatform.HarmonyOS;

    /// <summary>
    /// The solver waits for its workers in a spin loop, so it needs real threads on real cores: browsers have none,
    /// and on two cores the workers would fight with the main thread.
    /// </summary>
    public static bool Available { get; } = !OperatingSystem.IsBrowser() && Environment.ProcessorCount >= 3;

    public static int MaximumThreadCount => Available ? s_threadCount : 1;

    public static bool IsRunning => s_dispatcher != null;

    public static void AddWorld() => s_worlds++;

    public static void RemoveWorld()
    {
        if (--s_worlds == 0) Stop();
    }

    public static IThreadDispatcher Dispatcher => s_dispatcher ??= new ThreadDispatcher(s_threadCount);

    [OnAssemblyUnload]
    internal static void Stop()
    {
        s_dispatcher?.Dispose();
        s_dispatcher = null;
    }
}
