#!/bin/sh
# EXO-633: make solids/.venv with the pinned packages and put solids/ on its path, so
# `solids/.venv/bin/python -m exosolid ...` works from any directory. Touches nothing outside
# solids/.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="${PYTHON:-/opt/homebrew/bin/python3.13}"
"$PY" -m venv "$HERE/.venv"
"$HERE/.venv/bin/python" -m pip install --upgrade pip
"$HERE/.venv/bin/python" -m pip install -r "$HERE/requirements.txt"
SITE="$("$HERE/.venv/bin/python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
echo "$HERE" > "$SITE/exosolid_path.pth"
"$HERE/.venv/bin/python" -c 'import exosolid, build123d; print("exosolid ready, build123d", build123d.__version__)'
