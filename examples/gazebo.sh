#!/bin/bash
# Compatibility entry point for offline images and existing scripts.
exec bash "$(dirname "$0")/../simulation/run.sh" "$@"
