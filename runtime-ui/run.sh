#!/usr/bin/env sh
# G27 runtime UI — http://localhost:8727 (override with G27_HOST / G27_PORT)
# Extra args are passed to the server, e.g. ./run.sh --host 0.0.0.0 --no-uart
cd "$(dirname "$0")" || exit 1
exec python3 -u -m g27ui.server "$@"
