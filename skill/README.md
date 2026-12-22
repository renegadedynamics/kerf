# The kerf-cad skill for Claude

`kerf-cad/SKILL.md` teaches Claude to model with Kerf.Modeling. It lives here so it changes with the API it describes;
the documents it refers to (the user guide, the build123d name map, the diagnostics list and the release's renames)
are bundled from their own places when it's built, not copied into this folder.

- `kerf-cad/SKILL.md`: the skill. Its `#:package` lines name the packages' version.
- `plugin.json`: the Claude Code plugin's manifest (plugin `kerf`), its version the packages'.
- `build-skill.ps1`: checks the versions, the links and the frontmatter, then writes
  `kerf-cad-skill-<version>.zip` and, with `-Marketplace`, the plugin into the marketplace repository.

## At a release

After the version bump and the guide's update, with the release's packages:

```powershell
powershell -NoProfile -File skill\build-skill.ps1 -Out ..\nuget-release\<version> -Marketplace ..\kerf-claude
```

Then in `kerf-claude`: commit, tag `v<version>`, and push when the packages are published.

## Installing

- **From the marketplace** (Claude Code): `/plugin marketplace add renegadedynamics/kerf-claude`, then
  `/plugin install kerf@kerf-plugins`. `/plugin marketplace update kerf-plugins` brings a new release.
- **From the zip:** unzip into `~/.claude/skills/` (it holds the folder `kerf-cad/`), or into a project's
  `.claude/skills/`.

## Licence

The bundle is Apache-2.0, as Kerf.Modeling (decision 3143): the skill, the guide and the name map are Kerf.Modeling's;
the renames list documents Kerf.Modeling's API; the diagnostics list, though in the kernel's folder, is released by its
author under Apache-2.0 as well as the kernel's LGPL (its opening note says so).
