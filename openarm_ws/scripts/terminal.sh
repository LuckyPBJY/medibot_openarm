#!/usr/bin/env bash

# Reuse any live tab already opened in the window. A tab can close at any time.
medibot_open_terminal() (
  local previous="$1" title="$2" directory="$3"
  shift 3
  local assignment service="" screen output
  local -a command=(gnome-terminal --print-environment --title="$title" --working-directory="$directory")

  while IFS= read -r assignment; do
    case "$assignment" in
      GNOME_TERMINAL_SERVICE=*) service="${assignment#*=}" ;;
      GNOME_TERMINAL_SCREEN=*)
        screen="${assignment#*=}"
        if [[ "$service" =~ ^:[0-9]+[.][0-9]+$ && "$screen" == /org/gnome/Terminal/screen/* ]] &&
          output="$(GNOME_TERMINAL_SERVICE="$service" GNOME_TERMINAL_SCREEN="$screen" \
            "${command[@]}" --tab -- "$@" 2>&1)" &&
          [[ "$output" == *GNOME_TERMINAL_SCREEN=/org/gnome/Terminal/screen/* ]]; then
          printf '%s\n' "$output"
          return
        fi
        ;;
    esac
  done <<< "$previous"

  unset GNOME_TERMINAL_SERVICE GNOME_TERMINAL_SCREEN
  if ! output="$("${command[@]}" --window -- "$@" 2>&1)" ||
    [[ "$output" != *GNOME_TERMINAL_SCREEN=/org/gnome/Terminal/screen/* ]]; then
    printf '%s\n' "$output" >&2
    return 1
  fi
  printf '%s\n' "$output"
)
