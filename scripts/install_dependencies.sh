#!/usr/bin/env bash
# Install missing distribution packages only. Leave user source trees untouched.
set -u
source "$(dirname "${BASH_SOURCE[0]}")/check_dependencies.sh" || exit 1

if (( $# > 1 )) || [[ $# == 1 && $1 != --dry-run ]]; then
  echo "Usage: $0 [--dry-run]" >&2
  exit 2
fi
check_dependencies
status=$?
if (( status != 1 )); then
  exit "$status"
fi

packages=()
for package in "${missing_packages[@]}"; do
  candidate=$(LC_ALL=C apt-cache policy "$package" | awk '/Candidate:/ {print $2}')
  if [[ -z $candidate || $candidate == '(none)' ]] || ! package_version_ok "$package" "$candidate"; then
    echo "[UNAVAILABLE] $package. Check apt sources or use CMAKE_PREFIX_PATH / GTSAM_DIR."
    manual_setup=1
  else
    packages+=("$package")
  fi
done

if (( ${#packages[@]} )); then
  echo "apt-get install ${packages[*]}"
fi
if [[ ${1:-} == --dry-run ]]; then
  exit 0
fi
if (( ${#packages[@]} == 0 )); then
  exit "$manual_setup"
fi

elevate=()
if (( EUID != 0 )); then
  elevate=(sudo)
fi
if ! "${elevate[@]}" apt-get install "${packages[@]}"; then
  echo 'Installation failed. Check permissions or supply a user CMAKE_PREFIX_PATH.' >&2
  exit 1
fi
check_dependencies
