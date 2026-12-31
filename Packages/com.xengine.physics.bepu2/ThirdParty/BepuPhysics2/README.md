# bepuphysics2 (vendored, modified)

The physics kernel of this package. Source: https://github.com/bepu/bepuphysics2
License: Apache-2.0 (`LICENSE.md`, upstream text). See also `THIRD-PARTY-NOTICES.md` in the package root.

- **Vendored at**: version `2.5.0-beta.24` (`CommonSettings.props`), commit
  `29ed466870534c413aba9eeccd813cf15d135d0b` of 2026-10-10
- **Modified**: yes, see [`PATCHES.md`](PATCHES.md)

| Folder | Assembly | Files | Lines | Size |
|---|---|---|---|---|
| `BepuUtilities/` | `XEngine.Physics.Bepu2.BepuUtilities` | 66 | 15,918 | 0.73 MB |
| `BepuPhysics/` | `XEngine.Physics.Bepu2.BepuPhysics` | 222 | 59,873 | 3.62 MB |

(Upstream numbers with CRLF line ends, before our patches.)

## What was left out

- Everything outside the two library projects: demos, renderers, content pipeline, tests, documentation.
- The `.csproj` files and `key.snk`. The editor compiles the sources through the two `.asmdef` files, and
  the assemblies are not signed.
- The three T4 templates (`DepthRefiner.tt`, `ContactConvexTypes.tt`, `ContactNonconvexTypes.tt`). Their
  generated `.cs` files are checked in upstream and are included. Change the template in an upstream
  checkout when one of them has to be regenerated.

## How it is compiled

- Two assemblies, like upstream. One merged assembly does not compile: both projects contain
  `[module: SkipLocalsInit]`.
- The assembly names start with `XEngine.` so that a NativeAOT player can trim them. Namespaces are
  upstream's (`BepuPhysics`, `BepuUtilities`).
- `noEngineReferences`: no engine references and no XEngine analyzers on upstream code.
- Never define `DEBUG` for these sources. It enables upstream's validation asserts, and a failed
  `Debug.Assert` terminates the process. `../../Build~` compiles them the same way as the editor.

## How to update

`UpdateSources.ps1 <checkout>` replaces the sources with those of a local bepuphysics2 checkout and prints
the numbers for this file. It overwrites our patches, so start from a clean work tree and capture them first:

1. `git -C <checkout> checkout 29ed466870534c413aba9eeccd813cf15d135d0b`
2. `powershell -File UpdateSources.ps1 <checkout>`, then `git add -A -- .` (the tree is now pristine
   upstream; staging it gives step 6 the base for a three-way merge)
3. `git diff --cached -R --output=<temp>/xengine.diff -- .` (exactly our patches)
4. `git -C <checkout> checkout <new version>`
5. `powershell -File UpdateSources.ps1 <checkout>`, then `git add -A -- .`
6. `git apply --3way <temp>/xengine.diff`, then go through `PATCHES.md` entry by entry. Drop a patch that
   upstream has fixed.
7. Build `../../Build~/XEngine.Physics.Bepu2.Editor.Check.csproj`, add missing `.meta` files, update the
   version, commit and numbers above and in `THIRD-PARTY-NOTICES.md`.
