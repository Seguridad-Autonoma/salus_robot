#!/usr/bin/env bash
set -eu
check_job() {
  local expected
  case "$2" in
    true) expected=success ;;
    false) expected=skipped ;;
    *) echo "Missing or invalid selection for $1" >&2; exit 1 ;;
  esac
  echo "$1 expected=$expected actual=$3"
  [[ "$3" == "$expected" ]] || exit 1
}
check_job classify-changes true "$CLASSIFY_RESULT"
check_job build-unit "$RUN_BUILD" "$BUILD_RESULT"
check_job smoke "$RUN_SMOKES" "$SMOKE_RESULT"
