#!/bin/bash
# Pushes the commits to YOUR repository one at a time. Safe to re-run: it
# continues from wherever the remote branch already is.
# Usage: tools/push_incremental.sh https://github.com/<you>/<repo>.git
set -euo pipefail
cd "$(dirname "$0")/.."
url="${1:?Usage: $0 https://github.com/<you>/<repo>.git}"
case "$url" in
  *[/:]udacity/*) echo "Refusing to push to a Udacity repository."; exit 1 ;;
esac

if git remote get-url origin >/dev/null 2>&1; then
  git remote set-url origin "$url"
else
  git remote add origin "$url"
fi

head_line="$(git ls-remote origin refs/heads/main)"
remote_head="${head_line%%[[:space:]]*}"
if [ -z "$remote_head" ]; then
  range="HEAD"
elif git merge-base --is-ancestor "$remote_head" HEAD 2>/dev/null; then
  range="$remote_head..HEAD"
else
  echo "Remote 'main' has commits this copy does not. Use an EMPTY repository."
  exit 1
fi

for commit in $(git rev-list --reverse "$range"); do
  git log -1 --format='pushing %h %s' "$commit"
  git push origin "$commit:refs/heads/main"
done
echo "Done."
