#!/bin/sh
# FreeTheBeam without cloning first (docs/install.md):
#   curl -fsSL https://raw.githubusercontent.com/PainfulDirt/FreeTheBeam/main/get.sh | sh
# Options for install.sh go after `sh -s --`, e.g. `... | sh -s -- --dry-run`.
#
# On a K1 with Simple AF (as root) the checkout is /usr/data/FreeTheBeam.
# Anywhere else run it as your normal user, not with sudo: the checkout is
# ~/FreeTheBeam (yours: the services run from it) and install.sh runs
# through sudo. FTB_DIR=DIR picks another place. An existing checkout is
# updated (git pull --ff-only). The questions are read from the terminal:
# with `curl | sh` the script itself comes in on stdin.
#
# FTB_ROOT=DIR (tests) looks for the K1's folders under DIR, and puts the
# K1's checkout there.
#
# All of it is in a function, so sh has read the whole script before it
# runs any of it.
main() {
    URL=https://github.com/PainfulDirt/FreeTheBeam.git
    R=${FTB_ROOT:-}
    if [ -d "$R/usr/data/pellcorp" ]; then
        DIR=${FTB_DIR:-$R/usr/data/FreeTheBeam}
    elif [ -d "$R/usr/data" ] && [ -d "$R/usr/apps" ]; then
        echo "get.sh: this K1 runs Creality's stock firmware: FreeTheBeam" \
            "needs Simple AF (https://pellcorp.github.io/creality-wiki/)" >&2
        exit 1
    elif [ "$(id -u)" = 0 ] && [ -z "${FTB_DIR:-}" ]; then
        echo "get.sh: run it as the user Klipper runs as, not as root or" \
            "with sudo (it asks for sudo itself):" >&2
        echo "  curl -fsSL https://raw.githubusercontent.com/PainfulDirt/FreeTheBeam/main/get.sh | sh" >&2
        exit 1
    else
        DIR=${FTB_DIR:-${HOME:?get.sh: no HOME}/FreeTheBeam}
    fi
    command -v git > /dev/null 2>&1 || {
        echo "get.sh: no git here (e.g. apt install git)" >&2
        exit 1
    }
    if [ -e "$DIR/.git" ]; then
        echo "get.sh: updating $DIR"
        git -C "$DIR" pull --ff-only || exit 2
    else
        echo "get.sh: cloning into $DIR"
        git clone "$URL" "$DIR" || exit 2
    fi
    if [ "$(id -u)" = 0 ]; then
        set -- sh "$DIR/install.sh" "$@"
    elif command -v sudo > /dev/null 2>&1; then
        set -- sudo sh "$DIR/install.sh" "$@"
    else
        echo "get.sh: no sudo here: run sh $DIR/install.sh as root" >&2
        exit 1
    fi
    # stdin is this script when piped: the questions need the terminal
    if [ ! -t 0 ] && (: < /dev/tty) 2> /dev/null; then
        "$@" < /dev/tty
    else
        "$@"
    fi
}
main "$@"
