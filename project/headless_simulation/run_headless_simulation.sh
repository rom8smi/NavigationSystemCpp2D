#!/bin/sh
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
CALLER_CWD="$(pwd)"
CONFIGS_DIR="$SCRIPT_DIR/configs"

list_configs() {
    echo "Available headless simulation configs ($CONFIGS_DIR):"
    found_any=0
    if [ -d "$CONFIGS_DIR" ]; then
        for cfg in "$CONFIGS_DIR"/*.json; do
            if [ -f "$cfg" ]; then
                cfg_base="$(basename "$cfg" .json)"
                echo "  - $cfg_base ($cfg)"
                found_any=1
            fi
        done
    fi
    if [ "$found_any" -eq 0 ]; then
        echo "  (none found)"
    fi
}

to_abs_from_caller_cwd() {
    case "$1" in
        /*) printf "%s\n" "$1" ;;
        *) printf "%s/%s\n" "$CALLER_CWD" "$1" ;;
    esac
}

canonicalize_existing_file() {
    dir_part="$(dirname "$1")"
    base_part="$(basename "$1")"
    abs_dir="$(cd "$dir_part" && pwd)"
    printf "%s/%s\n" "$abs_dir" "$base_part"
}

resolve_config_path() {
    raw_name="$1"
    caller_candidate="$(to_abs_from_caller_cwd "$raw_name")"
    if [ -f "$caller_candidate" ]; then
        canonicalize_existing_file "$caller_candidate"
        return 0
    fi
    if [ -f "$SCRIPT_DIR/$raw_name" ]; then
        canonicalize_existing_file "$SCRIPT_DIR/$raw_name"
        return 0
    fi
    if [ -f "$CONFIGS_DIR/$raw_name" ]; then
        canonicalize_existing_file "$CONFIGS_DIR/$raw_name"
        return 0
    fi
    if [ -f "$CONFIGS_DIR/$raw_name.json" ]; then
        canonicalize_existing_file "$CONFIGS_DIR/$raw_name.json"
        return 0
    fi
    return 1
}

requires_value_option() {
    case "$1" in
        --config|--output-dir|--scene|--mode|--crowd-solver|--nav-mesh-builder|--correctness-sample-interval|--steps|--sim-seconds|--delta|--seed|--debug-agents-mover-interval|--report-interval|--cpu-budget|--max-wall-seconds|--parity-summary)
            return 0
            ;;
        *)
            return 1
            ;;
    esac
}

USE_DEBUG=0
FORCE_BUILD=0
LIST_CONFIGS=0
SHOW_HELP=0
CONFIG_SPECIFIED=""
PENDING_VALUE_OPTION=""

count="$#"
index=0
while [ "$index" -lt "$count" ]; do
    arg="$1"
    shift
    index=$((index + 1))

    if [ -n "$PENDING_VALUE_OPTION" ]; then
        opt="$PENDING_VALUE_OPTION"
        PENDING_VALUE_OPTION=""
        if [ "$opt" = "--config" ]; then
            if [ -n "$CONFIG_SPECIFIED" ]; then
                echo "Error: Multiple configs specified ('$CONFIG_SPECIFIED' and '$arg')." >&2
                exit 1
            fi
            CONFIG_SPECIFIED="$arg"
        elif [ "$opt" = "--output-dir" ] || [ "$opt" = "--parity-summary" ]; then
            resolved_path="$(to_abs_from_caller_cwd "$arg")"
            set -- "$@" "$opt" "$resolved_path"
        else
            set -- "$@" "$opt" "$arg"
        fi
        continue
    fi

    if [ "$arg" = "--debug" ]; then
        USE_DEBUG=1
    elif [ "$arg" = "--build" ]; then
        FORCE_BUILD=1
    elif [ "$arg" = "--list-configs" ]; then
        LIST_CONFIGS=1
    elif [ "$arg" = "--help" ] || [ "$arg" = "-h" ]; then
        SHOW_HELP=1
    elif requires_value_option "$arg"; then
        PENDING_VALUE_OPTION="$arg"
    else
        case "$arg" in
            -*)
                set -- "$@" "$arg"
                ;;
            *)
                if [ -n "$CONFIG_SPECIFIED" ]; then
                    echo "Error: Unexpected positional argument '$arg' (config already set to '$CONFIG_SPECIFIED')." >&2
                    exit 1
                fi
                CONFIG_SPECIFIED="$arg"
                ;;
        esac
    fi
done

if [ -n "$PENDING_VALUE_OPTION" ]; then
    echo "Error: Missing value for $PENDING_VALUE_OPTION." >&2
    exit 1
fi

if [ "$LIST_CONFIGS" -eq 1 ]; then
    list_configs
    exit 0
fi

if [ "$USE_DEBUG" -eq 1 ]; then
    BINARY_PATH="$SCRIPT_DIR/build/nav_headless_debug"
    BUILD_SCRIPT="$SCRIPT_DIR/build_headless_debug.sh"
else
    BINARY_PATH="$SCRIPT_DIR/build/nav_headless"
    BUILD_SCRIPT="$SCRIPT_DIR/build_headless.sh"
fi

if [ "$SHOW_HELP" -eq 1 ]; then
    echo "Usage: $(basename "$0") [config_name_or_path] [--debug] [--build] [--list-configs] [override options...]"
    echo ""
    echo "Wrapper options:"
    echo "  [config_name_or_path]             Optional config preset name (e.g. default, all_scenes) or path"
    echo "  --list-configs                    List available preset configs in configs/ and exit"
    echo "  --debug                           Use debug binary with assertions (nav_headless_debug)"
    echo "  --build                           Rebuild the binary before running"
    echo ""
    list_configs
    if [ -x "$BINARY_PATH" ]; then
        echo ""
        "$BINARY_PATH" --help
    fi
    exit 0
fi

if [ -n "$CONFIG_SPECIFIED" ]; then
    RESOLVED_CONFIG="$(resolve_config_path "$CONFIG_SPECIFIED")" || {
        echo "Config not found: $CONFIG_SPECIFIED" >&2
        list_configs >&2
        exit 1
    }
else
    RESOLVED_CONFIG="$(resolve_config_path "default")" || {
        echo "Default config not found in $CONFIGS_DIR/default.json" >&2
        exit 1
    }
fi

if [ "$FORCE_BUILD" -eq 1 ] || [ ! -x "$BINARY_PATH" ]; then
    "$BUILD_SCRIPT"
fi

set -- --config "$RESOLVED_CONFIG" "$@"

cd "$SCRIPT_DIR"
if nice -n 10 true >/dev/null 2>&1; then
    exec nice -n 10 "$BINARY_PATH" "$@"
else
    exec "$BINARY_PATH" "$@"
fi
