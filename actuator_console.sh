#!/usr/bin/env sh
# The kit's own Actuator Console (http://127.0.0.1:8727). Stop the motor app first: only one program can use the adapter.
cd "$(dirname "$0")" || exit 1
[ -f local.env ] && . ./local.env
KIT="${MAKIINA_KIT:-$HOME/makiina-kit}"
cd "$KIT" || { echo "No Makiina kit at $KIT: set MAKIINA_KIT in local.env"; exit 1; }
chflags -R nohidden .venv 2>/dev/null
exec .venv/bin/python -m makiina.actuator_console --interface "${MAKIINA_INTERFACE:-candle}" --exit-on-close "$@"
