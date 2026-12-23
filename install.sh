#!/bin/sh
# FreeTheBeam's installer, from this checkout (docs/install.md):
#   sh install.sh [install]        ask, then install (K1: as root; host: sudo)
#   sh install.sh upgrade          again, with the saved answers
#   sh install.sh uninstall        take back what it did
#   sh install.sh check            what is installed, and whether it answers
#   sh install.sh helper K1_IP     a helper computer for the K1 (sudo)
#   sh install.sh --help           the options (--yes, --dry-run, ...)
# Every argument goes to installer/ftb_install.py (Python 3.8 or newer).
# Exit codes: 0 ok, 1 refused (the reason is printed), 2 an error.
R=$(cd "$(dirname "$0")" && pwd)
PY=$(command -v python3 2> /dev/null)
if [ -z "$PY" ]; then
    echo "install.sh: no python3 here: FreeTheBeam needs Python 3.8 or" \
        "newer (e.g. apt install python3)" >&2
    exit 1
fi
if ! "$PY" -c 'import sys; sys.exit(sys.version_info < (3, 8))' \
        > /dev/null 2>&1; then
    echo "install.sh: $("$PY" -V 2>&1) is too old: FreeTheBeam needs" \
        "Python 3.8 or newer" >&2
    exit 1
fi
exec "$PY" -B "$R/installer/ftb_install.py" "$@"
