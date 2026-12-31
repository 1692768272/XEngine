// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using XEngine.Runtime.AssetStreaming;

using Scene = XEngine.Runtime.Resources.Scene;

namespace XEngine.Runtime;

/// <summary>
/// Common player-facing contract for loose/pak and AssetBundle backends. Platform hosts use this
/// surface to initialize Resources, load the first build scene, and dispose package state without
/// branching on the selected packaging mode.
/// </summary>
public abstract class PlayerAssetBackendBase : AssetBackendBase, IDisposable
{
    public abstract Dictionary<string, Guid> ResourcesMap { get; }

    public abstract Guid DefaultSceneGuid { get; protected set; }

    public abstract Scene? LoadScene(Guid sceneGuid);

    /// <summary>Start the player without blocking its frame loop. The platform
    /// callback runs after activation or failure, e.g. to dismiss a splash screen.</summary>
    public void LoadInitialSceneAsync(Guid sceneGuid, Action? onFinished = null)
        => StartInitialScene(sceneGuid, onFinished, null);

    /// <summary>Interleave startup settings with background scene I/O.</summary>
    public void LoadInitialSceneWithSettingsAsync(Guid sceneGuid, string settingsDirectory)
    {
        PlayerSettingsLoader.ApplyAssetConfig(settingsDirectory);
        StartInitialScene(sceneGuid, null, PlayerSettingsLoader.PrepareStartup(settingsDirectory));
    }

    /// <summary>Interleave startup settings that stay inside the package, e.g. an APK, with
    /// background scene I/O. The host applies the asset config itself when it mounts the provider.</summary>
    public void LoadInitialSceneWithSettingsAsync(Guid sceneGuid, IAssetStreamProvider settingsProvider)
        => StartInitialScene(sceneGuid, null, PlayerSettingsLoader.PrepareStartup(settingsProvider));

    private void StartInitialScene(Guid sceneGuid, Action? onFinished, IEnumerator<bool>? startupSteps)
    {
        if (AssetDatabase.Current != this)
            throw new InvalidOperationException("Install the player backend before starting a scene.");
        if (sceneGuid == Guid.Empty)
        {
            Debug.LogError("No default scene configured.");
            onFinished?.Invoke();
            return;
        }
        var load = Scene.LoadSceneAsync(sceneGuid);
        load.IsInitialPlayerScene = true;
        load.StartupSteps = startupSteps;
        var awaiter = load.GetAwaiter();
        awaiter.OnCompleted(() =>
        {
            try
            {
                awaiter.GetResult();
                Debug.Log($"Loaded default scene {sceneGuid}.");
            }
            catch (OperationCanceledException) when (load.IsCanceled) { }
            catch (Exception ex) { Debug.LogError($"Failed to load default scene {sceneGuid}: {ex}"); }
            finally { onFinished?.Invoke(); }
        });
    }

    public abstract void Dispose();
}
