#!/usr/bin/env bash
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
SCENES_DIR="${SIMOMPL_SCENES_DIR:-$SRC_DIR/../../../Source/scenes/pathPlanning}"

if [ -z "${COPPELIASIM_APP_ROOT:-}" ]; then
    for app in "$SRC_DIR"/../../../Output/CoppeliaSim_*_macOS*/coppeliaSim.app; do
        if [ -x "$app/Contents/MacOS/coppeliaSim" ] && \
           [ -f "$app/Contents/MacOS/libcoppeliaSimHeadless.dylib" ] && \
           [ -f "$app/Contents/Resources/luarocks/share/lua/5.4/ompl.lua" ]; then
            COPPELIASIM_APP_ROOT="$(cd "$(dirname "$app")" && pwd)"
            break
        fi
    done
fi

if [ -z "${COPPELIASIM_APP_ROOT:-}" ]; then
    echo "Could not locate coppeliaSim.app; set COPPELIASIM_APP_ROOT to the directory containing it." >&2
    exit 2
fi

if [[ "$COPPELIASIM_APP_ROOT" == *.app ]]; then
    BIN="$COPPELIASIM_APP_ROOT/Contents/MacOS/coppeliaSim"
    COPPELIASIM_APP_ROOT="$(cd "$(dirname "$COPPELIASIM_APP_ROOT")" && pwd)"
else
    BIN="$COPPELIASIM_APP_ROOT/coppeliaSim.app/Contents/MacOS/coppeliaSim"
fi

if [ ! -x "$BIN" ]; then
    echo "CoppeliaSim executable not found at: $BIN" >&2
    exit 2
fi

if [ ! -d "$SCENES_DIR" ]; then
    echo "Scene directory not found: $SCENES_DIR" >&2
    exit 2
fi

TMPROOT="$(mktemp -d "${TMPDIR:-/tmp}/simompl-tests.XXXXXX")"
trap 'rm -rf "$TMPROOT"' EXIT
mkdir -p "$TMPROOT/home/.CoppeliaSim_test" "$TMPROOT/tmp"
printf 'runAddOns = false\nsandbox2Lang = none\n' > "$TMPROOT/home/.CoppeliaSim_test/usrset.txt"

TESTS=(
    test_base.lua
    test_geometric.lua
    test_callbacks.lua
    test_termination.lua
    test_sim_spaces.lua
    test_sim_collision.lua
    test_sim_joints.lua
)

failures=0
if [ "${SIMOMPL_TEST_FROM_APP:-0}" = "1" ]; then
    # Load simOMPL-2 from the installed app tree instead of the source tree.
    LUA_PREAMBLE=""
else
    LUA_PREAMBLE="package.path = '$SRC_DIR/lua/?.lua;$SRC_DIR/lua/?/init.lua;' .. package.path; "
fi

for name in "${TESTS[@]}"; do
    testfile="$SCRIPT_DIR/lua/$name"
    log="$TMPROOT/$name.log"
    printf '%-26s ' "$name"
    (
        HOME="$TMPROOT/home" TMPDIR="$TMPROOT/tmp" COPPELIASIM_USER_SETTINGS_FOLDER_SUFFIX=_test \
            timeout 120s "$BIN" --true-headless --verbosity=warnings --cmd \
            "${LUA_PREAMBLE}_G.SIMOMPL_TEST_SCENES = '$SCENES_DIR'; local ok,err=xpcall(function() dofile('$testfile') end, debug.traceback); print('CS_TEST_'..(ok and 'PASS' or 'FAIL')); if not ok then print(err) end; os.exit(ok and 0 or 1)" \
            > "$log" 2>&1
    ) 2>/dev/null || true
    if grep -q '^CS_TEST_PASS$' "$log"; then
        echo "PASS"
    else
        echo "FAIL"
        failures=$((failures + 1))
        tail -40 "$log"
    fi
done

if [ "$failures" -eq 0 ]; then
    echo "All tests passed."
    exit 0
fi
echo "$failures test(s) failed. Logs are removed when the temporary directory is cleaned up." >&2
exit 1
