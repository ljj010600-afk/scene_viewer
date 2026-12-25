#!/usr/bin/env bash
set -e
source /home/lenovo/Research/activate.sh
cd "$(dirname "$(realpath "$0")")"
exec python play.py "$@"
