#!/usr/bin/env bash
# Downloads the Stanford Bunny to data/bun_zipper.ply (35,947 vertices, 69,451
# triangles, +Y up, five holes in the bottom).
#
# Source: The Stanford 3D Scanning Repository, Stanford Computer Graphics Laboratory,
# https://graphics.stanford.edu/data/3Dscanrep/
# The page allows research use and free redistribution, asks that the Stanford
# Computer Graphics Laboratory be credited, and rules out commercial use without
# permission.
set -euo pipefail

readonly url="https://graphics.stanford.edu/pub/3Dscanrep/bunny.tar.gz"
readonly sha256="a5720bd96d158df403d153381b8411a727a1d73cff2f33dc9b212d6f75455b84"
readonly member="bunny/reconstruction/bun_zipper.ply"

data_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/data"
work_dir="$(mktemp -d)"
trap 'rm -rf "$work_dir"' EXIT

curl --fail --location --retry 3 --output "$work_dir/bunny.tar.gz" "$url"
if ! echo "$sha256  $work_dir/bunny.tar.gz" | sha256sum --check --status; then
  echo "bunny.tar.gz does not match the expected SHA-256; nothing written." >&2
  exit 1
fi
tar -xzf "$work_dir/bunny.tar.gz" -C "$work_dir" "$member"

mkdir -p "$data_dir"
mv "$work_dir/$member" "$data_dir/bun_zipper.ply"
echo "Wrote $data_dir/bun_zipper.ply"
