# MotorControlHMI Single-Version Policy

- There is exactly one application version: the current project
  `MotorControlHMI.csproj`.
- Modify source files in place. Do not create branches, worktrees, copied
  source trees, backup versions, alternate executables, or separate build
  directories.
- Do not create or use `.codex-build`, artifact snapshots, Git stashes, or
  backup refs for application versions.
- Build only through the current project. The Visual Studio green run button
  is the authoritative launch path.
- Do not replace the current binary with a binary produced from another source
  revision.
- Preserve runtime logs and ordinary source-control history; they are not
  separate application versions.
