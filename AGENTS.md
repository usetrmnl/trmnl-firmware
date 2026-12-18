# Agent instructions

## Pull requests

- When creating a pull request, write its description from `.github/pull_request_template.md`:
  keep its sections, fill each one in, and check only the testing items that were actually done.
- Assign the PR to the milestone of the next upcoming version (the lowest open `v*` milestone;
  `gh api repos/{owner}/{repo}/milestones` lists them).
- Add at least one device label for each affected device (`TRMNL OG`, `TRMNL OG Gen2`,
  `TRMNL BWRY`, `TRMNL X`, `TRMNL Frame`; `BYOD` for any non-TRMNL device), or only
  `all devices` in their place if the PR affects every one of them. Also add at least one label
  describing the change, most commonly `bug` or `enhancement` (others: `performance`,
  `refactor`, `tooling`, `documentation`, `dependencies`, `new device`).

## Building with PlatformIO

- `managed_components/` and `dependencies.lock` (both gitignored, in the project root) are shared
  by every env. Configuring an env runs the IDF component manager, which syncs
  `managed_components/` to that env's chip (C3, S3, C5) and platform. An env built earlier keeps
  its CMake configuration and does not rerun the component manager, so after building an env of
  another chip or platform it can fail with missing component files, typically:
  `Source 'managed_components/espressif__esp_insights/server_certs/https_server.crt' not found`
  (from `board_build.embed_txtfiles`), or missing component headers. Fix: delete that env's
  build directory (`rm -rf .pio/build/<env>`) and build it again; the reconfigure refetches its
  components. Expect this after every switch between envs of different chips, and after
  switching branches that change `dependencies.lock.<chip>`.
- Building can rewrite `dependencies.lock.esp32c3`/`.esp32s3`/`.esp32c5` (component version
  bumps). Don't commit those changes unless the PR is meant to change dependencies.
- The espressif32 6.x envs (`trmnl`, `trmnl_4clr`, ...) and the pioarduino envs (`TRMNL_X`, the
  gen-2 and Frame envs) install different packages under the same names in `~/.platformio`.
  `Error: Missing Arduino framework directory 'None'` means the other platform overwrote them:
  run `pio pkg install -e <env>`.
