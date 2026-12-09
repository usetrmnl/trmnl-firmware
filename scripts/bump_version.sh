#!/usr/bin/env bash
# Release the version in include/config.h and start the next one, on main:
#   1. an empty commit "vX.Y.Z" with the current version,
#   2. the tag vX.Y.Z on it (lightweight, like the earlier releases),
#   3. a commit "Bump to vX.Y.Z" setting config.h to the next version.
# Nothing is pushed; the last line says how.
#
#   scripts/bump_version.sh          # next is a patch: 1.8.20 -> 1.8.21
#   scripts/bump_version.sh minor    # 1.8.20 -> 1.9.0
#   scripts/bump_version.sh major    # 1.8.20 -> 2.0.0
set -euo pipefail
cd "$(dirname "$0")/.."

die() { printf 'error: %s\n' "$*" >&2; exit 1; }

part=patch
case "${1:-patch}" in
  patch | minor | major) part="${1:-patch}" ;;
  -h | --help) sed -n '2,11s/^# \{0,1\}//p' "$0"; exit 0 ;;
  *) die "unknown argument: $1 (patch, minor or major)" ;;
esac
[[ $# -le 1 ]] || die "one argument at most (patch, minor or major)"

CONFIG=include/config.h

# From an up-to-date main, with config.h as committed. Other changes in the tree are left alone:
# the commits below take only config.h.
branch=$(git symbolic-ref --short HEAD 2>/dev/null) || die "detached HEAD"
[[ "$branch" == main ]] || die "on branch $branch, not main"
git diff --quiet HEAD -- "$CONFIG" || die "$CONFIG has uncommitted changes"
git diff --cached --quiet || die "changes are staged; commit or unstage them first"
remote=$(git config branch.main.remote || echo origin)
git fetch -q --tags "$remote"
[[ "$(git rev-list --count "HEAD..$remote/main")" == 0 ]] || die "main is behind $remote/main; pull first"

read_part() { awk -v name="FW_$1_VERSION" '$1 == "#define" && $2 == name { print $3 }' "$CONFIG"; }
major=$(read_part MAJOR) minor=$(read_part MINOR) patch=$(read_part PATCH)
[[ "$major" =~ ^[0-9]+$ && "$minor" =~ ^[0-9]+$ && "$patch" =~ ^[0-9]+$ ]] ||
  die "no FW_MAJOR/MINOR/PATCH_VERSION numbers in $CONFIG"
current="$major.$minor.$patch"
case "$part" in
  patch) next="$major.$minor.$((patch + 1))" ;;
  minor) next="$major.$((minor + 1)).0" ;;
  major) next="$((major + 1)).0.0" ;;
esac
git rev-parse -q --verify "refs/tags/v$current" >/dev/null && die "tag v$current already exists"

echo "Releasing v$current, then $CONFIG -> v$next"

git commit -q --allow-empty -m "v$current"
git tag "v$current"

IFS=. read -r next_major next_minor next_patch <<<"$next"
sed -i.bak -E \
  -e "s/^(#define FW_MAJOR_VERSION[[:space:]]+)[0-9]+/\1$next_major/" \
  -e "s/^(#define FW_MINOR_VERSION[[:space:]]+)[0-9]+/\1$next_minor/" \
  -e "s/^(#define FW_PATCH_VERSION[[:space:]]+)[0-9]+/\1$next_patch/" \
  "$CONFIG"
rm "$CONFIG.bak"
[[ "$(read_part MAJOR).$(read_part MINOR).$(read_part PATCH)" == "$next" ]] || die "$CONFIG was not updated to $next"
git commit -q -m "Bump to v$next" -- "$CONFIG"

git log --oneline -2
echo "To publish: git push $remote main v$current"
