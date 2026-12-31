// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.IO;

using XEngine.Async;
using XEngine.Editor;
using XEngine.Editor.Core;
using XEngine.Editor.GUI.SceneView;
using XEngine.Editor.Projects;
using XEngine.Editor.Projects.Scripting;
using XEngine.OrigamiUI;
using XEngine.Runtime;
using XEngine.Runtime.Resources;

namespace XEngine.Bepu2.Editor;

/// <summary>Brings the editor in line with project files that a conversion wrote or put back.</summary>
internal static class ConvertedProject
{
    // Outlives the script reload between writing the files and opening the scene.
    private static string PendingScene(Project project) => Path.Combine(ConversionBackup.BaseFolder(project), "open-after-reload.txt");

    /// <summary>What keeps project files from being changed now, or null.</summary>
    public static string? Obstacle()
    {
        if (Application.IsPlaying) return "Stop playing first.";
        if (ScriptAssemblyManager.IsCompiling || ScriptAssemblyManager.IsReloadPending) return "Wait until the scripts are compiled.";
        if (PrefabEditingMode.IsEditing) return "Leave the prefab editing mode first.";
        if (EditorSceneManager.IsDirty) return "Save the scene first. The conversion changes the files on disk and opens the scene again.";
        return null;
    }

    /// <summary>
    /// Imports the changed files again and opens the scene from disk. When scripts changed that has to wait for the
    /// compile: until then their fields are declared with the old classes and would lose their references.
    /// </summary>
    /// <param name="project">The open project.</param>
    /// <param name="changed">Project-relative paths of the files that were written or deleted.</param>
    /// <returns>Whether the open scene was closed until the scripts have compiled.</returns>
    public static bool Reload(Project project, List<string> changed)
    {
        List<string> written = [], deleted = [];
        bool scripts = false;
        EditorAssetBackend? database = EditorAssetBackend.Instance;
        foreach (string path in changed)
        {
            scripts |= path.EndsWith(".cs", StringComparison.OrdinalIgnoreCase) || path.EndsWith(".asmdef", StringComparison.OrdinalIgnoreCase);
            if (path.EndsWith(".meta", StringComparison.OrdinalIgnoreCase)) continue;
            string name = path.Replace('\\', '/');
            if (!name.StartsWith("Assets/", StringComparison.OrdinalIgnoreCase))
            {
                if (database?.GetEntry(name) is { } entry) database.Reimport(entry.Guid);
                continue;
            }
            (File.Exists(Path.Combine(project.RootPath, path)) ? written : deleted).Add(name["Assets/".Length..]);
        }
        database?.RefreshTargetedPaths(written, deleted);

        string? scene = EditorSceneManager.CurrentScenePath;
        if (!scripts)
        {
            if (scene != null) EditorSceneManager.OpenScene(scene);
            return false;
        }
        if (scene != null)
        {
            File.WriteAllText(PendingScene(project), scene);
            // The old scene must not stay open: saving it would undo the conversion of its file.
            EditorSceneManager.NewScene();
        }
        ScriptAssemblyManager.RequestRecompile();
        return scene != null;
    }

    [InitializeOnLoad]
    private static void OpenPendingScene()
    {
        if (Project.Current is { } project && File.Exists(PendingScene(project))) OpenPendingScene(project).Forget();
    }

    private static async XTask OpenPendingScene(Project project)
    {
        // This runs before the editor puts back the scene it had before the reload.
        do await XTask.NextFrame();
        while (Project.Current == project && (Scene.Current is null || EditorAssetBackend.Instance is not { IsInitializing: false }));
        if (Project.Current != project) return;

        string marker = PendingScene(project);
        if (!File.Exists(marker)) return;
        string scene = File.ReadAllText(marker);
        File.Delete(marker);
        // Somebody may have opened another scene while scripts did not compile.
        if (EditorSceneManager.CurrentScenePath == null && EditorSceneManager.OpenScene(scene))
            Toasts.Success("Physics conversion", $"Scripts are compiled, {Path.GetFileName(scene)} is open again.");
    }
}
