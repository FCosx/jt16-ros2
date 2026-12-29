#!/bin/bash
set -e
cd "$(dirname "$(readlink -f "$0")")"
exec bash ./show-jt16.sh --10hz
