#!/usr/bin/env bash
# Publish the static project site (website/) to the gh-pages branch.
#
#   bash website/publish.sh
#
# Environment overrides:
#   REMOTE  git remote to publish to   (default: origin)
#   BRANCH  target branch              (default: gh-pages)
#
# The branch tree is replaced by website/index.html + website/assets/,
# so the published site always matches the repository content exactly.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SITE="$ROOT/website"
REMOTE="${REMOTE:-origin}"
BRANCH="${BRANCH:-gh-pages}"

TMPROOT="$(mktemp -d)"
WORK="$TMPROOT/ghpages"
cleanup() {
  git -C "$ROOT" worktree remove --force "$WORK" >/dev/null 2>&1 || true
  rm -rf "$TMPROOT"
}
trap cleanup EXIT

# Base the publish on the remote branch tip so pushes stay fast-forwards;
# only create the branch as an orphan when it does not exist remotely yet.
# (A stale local branch of the same name must not win over the remote state.)
if git -C "$ROOT" ls-remote --exit-code --heads "$REMOTE" "$BRANCH" >/dev/null 2>&1; then
  git -C "$ROOT" fetch --quiet "$REMOTE" "$BRANCH"
  git -C "$ROOT" worktree add --detach "$WORK" FETCH_HEAD
else
  git -C "$ROOT" worktree add --detach "$WORK" HEAD
  git -C "$WORK" switch --orphan "$BRANCH"
fi

# Replace the branch tree with the site contents.
git -C "$WORK" rm -rq --quiet . || true
mkdir -p "$WORK/assets"
cp "$SITE/index.html" "$WORK/index.html"
cp "$SITE"/assets/* "$WORK/assets/"
touch "$WORK/.nojekyll"

git -C "$WORK" add -A
git -C "$WORK" commit -m "Publish project website ($(date +%F))"
# Push the detached worktree HEAD onto the target branch (works with $REMOTE
# being either a remote name or a full URL, e.g. an SSH URL).
git -C "$WORK" push "$REMOTE" "HEAD:refs/heads/$BRANCH"

echo
echo "Published $BRANCH from $SITE."
echo "GitHub Pages: Settings → Pages → Source 'Deploy from a branch',"
echo "branch '$BRANCH', folder '/ (root)'."