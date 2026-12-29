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

git check-ref-format --branch "$BRANCH" >/dev/null
target="refs/heads/$BRANCH"
parent=""
if git -C "$ROOT" ls-remote --exit-code --heads "$REMOTE" "$target" >/dev/null; then
  git -C "$ROOT" fetch --quiet "$REMOTE" "$target"
  parent=$(git -C "$ROOT" rev-parse FETCH_HEAD)
else
  status=$?
  if [[ "$status" != 2 ]]; then
    exit "$status"
  fi
fi

git -C "$ROOT" worktree add --quiet --detach "$WORK" "${parent:-HEAD}"
git -C "$WORK" rm -rq --quiet --ignore-unmatch .
mkdir -p "$WORK/assets"
cp "$SITE/index.html" "$WORK/index.html"
cp "$SITE"/assets/* "$WORK/assets/"
touch "$WORK/.nojekyll"

git -C "$WORK" add -f -A
tree=$(git -C "$WORK" write-tree)
if [[ -n "$parent" && "$tree" == "$(git -C "$WORK" rev-parse "$parent^{tree}")" ]]; then
  printf 'The site on %s is already up to date.\n' "$BRANCH"
  exit 0
fi

if [[ -n "$parent" ]]; then
  commit=$(git -C "$WORK" commit-tree "$tree" -p "$parent" -m "Publish project website ($(date +%F))")
else
  commit=$(git -C "$WORK" commit-tree "$tree" -m "Publish project website ($(date +%F))")
fi
git -C "$ROOT" push "$REMOTE" "$commit:$target"

echo
echo "Published $BRANCH from $SITE."
echo "GitHub Pages: Settings → Pages → Source 'Deploy from a branch',"
echo "branch '$BRANCH', folder '/ (root)'."
