---
name: release-notes
description: Write the GitHub release notes for a TRMNL firmware version, grouped by theme with new devices and features first and tooling last. Use when asked to draft, generate, regroup or update release notes or a changelog for a firmware release (e.g. "release notes for v1.8.23").
argument-hint: "[tag] [previous-tag]"
---

# Firmware release notes

Take GitHub's generated notes, sort the entries into a few groups, and order the groups by how
much a device owner cares.

## 1. Pick the range

- Fetch first: `git fetch origin main --tags`.
- **Tag:** the one given; otherwise the newest `v*` tag without a published release; otherwise the
  version in `include/config.h` on `origin/main`, as a preview of unreleased work.
- **Previous tag:** the one given; otherwise the latest published release before the tag
  (`gh release list --exclude-drafts`).

## 2. Collect the changes

Get GitHub's own list. This call only returns text; it does not create a release. If the tag
doesn't exist yet, add `-f target_commitish=main`.

```sh
gh api 'repos/{owner}/{repo}/releases/generate-notes' \
  -f tag_name=<tag> -f previous_tag_name=<previous> --jq .body > <scratch>/generated.md
```

Then read the labels and description of every PR in it. Titles alone often hide which device is
affected, or whether anything changed for users.

```sh
grep -oE 'pull/[0-9]+' <scratch>/generated.md | cut -d/ -f2 | sort -un |
  xargs -I{} gh pr view {} --json number,title,author,labels,body \
  --jq '"#\(.number) @\(.author.login) [\([.labels[].name] | join(", "))] \(.title)\n\(.body)\n---"'
```

Also run `git log --oneline <previous>..<tag>` (or `..origin/main` for a preview) and look for
commits without a PR number. Ignore version bumps; mention any other that matters to the user in
your reply.

## 3. Group and order

Use 3 to 6 `###` groups, in this order, leaving out empty ones:

1. **New devices**: `new device` label. A new TRMNL product gets a group of its own,
   `### New device: <name>`.
2. **Features and improvements**: `enhancement` or `performance` changes a user would notice.
3. **Device or area groups**: when several changes share a device or theme, such as `### TRMNL X`,
   `### Setup and captive portal`, `### Displays`, `### BYOD devices`. Put the groups that reach the
   most users first.
4. **Bug fixes**: remaining `bug` changes, widely felt ones first, narrow ones last. Put this
   group above a BYOD group when its fixes reach more users.
5. **Maintenance**: `tooling`, `refactor`, `documentation`, `dependencies`, `github_actions`,
   specs, CI, and diagnostics or telemetry that change nothing the user sees.

Labels are the starting point; the description decides:

- An `enhancement` that only adds telemetry or server plumbing goes in Maintenance.
- A dependency bump that changes what the screen does goes with the feature or fix it delivers.
- A fix for something introduced in this same release goes in Maintenance, or is
  combined with the PR that added it. Users never had the bug.
- A change and its revert in the same release go next to each other in Maintenance.
- Rate a bug by who hits it: every device failing to update outranks one BYOD board's edge case.

Within a group, put the most important change first and keep related PRs together. Keep
the notes flat: `###` groups with plain bullets, no `####` subgroups and no nested bullets. If a group
gets long, combine more PRs. Don't create a group for one entry unless it is a new device or a
headline feature.

### Combine related PRs

When several PRs deliver one result, write one bullet that sums it up and ends with links to
all of them.
Combine stacked PRs ("Stacked on #955", "follow-up to #944" in the description), a feature built
over several PRs, a library bump with the change that needs it, and small chores of the same kind.

- The test is whether one plain sentence covers them all. Sharing a device or label isn't enough:
  two unrelated fixes for the same board stay separate, even if one is stacked on the other.
- Place the combined bullet by its most important PR. If a PR belongs in another group (a spec
  update for a feature, say), leave it there on its own.

## 4. Write the entries

Keep GitHub's format, with one bullet per PR or per set of combined PRs:

```markdown
## What's Changed

### <Group>
* <Summary> by @<author> in https://github.com/usetrmnl/trmnl-firmware/pull/<number>
* <Summary of the combined result> by @<author> and @<author> in https://github.com/usetrmnl/trmnl-firmware/pull/<number>, https://github.com/usetrmnl/trmnl-firmware/pull/<number>

## New Contributors
<copied from the generated notes, if present>

**Full Changelog**: <copied from the generated notes>
```

- Start from the PR title. Reword it when it is vague, names internals, or doesn't say which device
  is affected. Say what the user gets, in one line, in the past tense ("Fixed", "Added").
- A combined bullet names each author once and links every PR in number order. Its summary must be
  true of the whole set, so drop details that hold for only one PR or device, or name the device.
- Claim only what the PR says. Don't generalize a fix to devices it doesn't list, and keep numbers
  (sleep current, refresh time) exactly as given.
- Use product names, not env names: TRMNL OG, TRMNL OG Gen2, TRMNL BWRY, TRMNL X, TRMNL Frame, Seeed
  reTerminal E1004. Shorten to "the X" or "the Frame" inside that device's own group.
- Keep author handles exactly as GitHub generated them, including `@dependabot[bot]`.
- If the release is only for some devices, say so in a `##` heading at the top and link the release
  the other devices should use. Ask the user if this is unclear; don't infer it from the PR list.

For tone, see a recent release: `gh release view v1.8.22`. Its `####` subgroups are the old style; don't
copy them.

## 5. Check and hand over

Every PR in the generated notes must appear exactly once. This must print nothing:

```sh
prs() { grep '^\* ' "$1" | grep -v 'first contribution' | grep -oE 'pull/[0-9]+' | sort; }
diff <(prs <scratch>/generated.md) <(prs <scratch>/notes.md)
```

Show the user the notes in a Markdown code block, and list any placements or combinations you were unsure about.

Don't create, edit or publish a GitHub release unless the user asks. When they do, make a draft with
`gh release create <tag> --verify-tag --draft --title <tag> --notes-file <scratch>/notes.md`, or
update an existing release with `gh release edit <tag> --notes-file <scratch>/notes.md`. Read the
existing body first, and keep any hand-written parts.
