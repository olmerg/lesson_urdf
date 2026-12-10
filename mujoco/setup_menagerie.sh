#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
destination="${script_dir}/third_party/mujoco_menagerie"

if [[ -d "${destination}/.git" ]]; then
  echo "Menagerie is already available at ${destination}"
  exit 0
fi

mkdir -p "${script_dir}/third_party"
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie.git \
  "${destination}"

echo "Menagerie is ready. The main lesson does not require it."
