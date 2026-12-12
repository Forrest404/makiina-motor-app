#!/usr/bin/env sh
# Start the motor app: http://127.0.0.1:8730 (controls), /dashboard and /recordings.
# Settings for this computer live in local.env next to this file (copy local.env.example). Extra flags pass through
# and win over local.env, e.g. ./start.sh --sim, ./start.sh --max-current 2, ./start.sh --ratio 39.
cd "$(dirname "$0")" || exit 1
[ -f local.env ] && . ./local.env
KIT="${MAKIINA_KIT:-$HOME/makiina-kit}"
if [ ! -x "$KIT/.venv/bin/python" ]; then
  echo "No Makiina kit Python at $KIT/.venv/bin/python."
  echo "Set MAKIINA_KIT in local.env to your unpacked kit folder, and run the kit's setup first (see README.md)."
  exit 1
fi
chflags -R nohidden "$KIT/.venv" 2>/dev/null   # macOS can hide the kit's install file; Python then cannot find it
set -- --interface "${MAKIINA_INTERFACE:-candle}" \
  ${MAKIINA_BITRATE:+--bitrate "$MAKIINA_BITRATE"} \
  ${MAKIINA_BOARD:+--board "$MAKIINA_BOARD"} \
  ${MAKIINA_MAX_CURRENT:+--max-current "$MAKIINA_MAX_CURRENT"} \
  ${MAKIINA_RATIO:+--ratio "$MAKIINA_RATIO"} \
  ${MAKIINA_LOG_DIR:+--log-dir "$MAKIINA_LOG_DIR"} "$@"
exec "$KIT/.venv/bin/python" motor_slider.py "$@"
