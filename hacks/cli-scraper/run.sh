#!/usr/bin/env bash
set -euo pipefail

DIRECTORY_PATH="$1"

VENV=".venv"
if [ ! -d "$VENV" ]; then
  python3 -m venv "$VENV"
fi
source "$VENV/bin/activate"
source .env

if [ -z "${INORBIT_CLI_API_KEY:-}" ]; then
  echo "INORBIT_CLI_API_KEY not set in .env"
  exit 1
fi

export INORBIT_CLI_API_KEY

# pip install -r requirements.txt
pip install -vvv --index-url https://test.pypi.org/simple/ --extra-index-url https://pypi.org/simple/ inorbit-cli

python3 run.py "$DIRECTORY_PATH"
