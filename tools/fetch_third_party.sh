#!/usr/bin/env bash
# 按 third_party.repos 里固定的提交把第三方源码拉到 third_party/ (已经有的不动)
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$root/third_party"
# third_party.repos 的格式固定 (名字缩进两格, 字段缩进四格), 不为它要求装 python3-yaml
awk '/^  [^ #][^ ]*:$/ {name = substr($1, 1, length($1) - 1)} /^    url:/ {url = $2} /^    version:/ {print name, url, $2}' \
  "$root/third_party.repos" |
while read -r name url rev; do
  dir="$root/third_party/$name"
  if [ -d "$dir/.git" ]; then
    echo "$name: 已存在 ($(git -C "$dir" rev-parse --short HEAD))"
    continue
  fi
  git init -q "$dir"
  git -C "$dir" remote add origin "$url"
  git -C "$dir" fetch -q --depth 1 origin "$rev"
  git -C "$dir" checkout -q FETCH_HEAD
  echo "$name: $rev"
done
