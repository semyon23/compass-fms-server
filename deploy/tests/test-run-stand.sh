#!/usr/bin/env bash
# Offline launch contract. All programs and network probes below are local doubles.
set -euo pipefail

root="$(cd "$(dirname "$0")/../.." && pwd)"
dir="$(mktemp -d)"
trap 'rm -rf -- "$dir"' EXIT
export BUILD_DIR="$dir/build" LOG_DIR="$dir/logs" EVENTS="$dir/events"
export PATH="$dir/bin:$PATH"
mkdir -p "$dir/bin"
touch "$dir/fms test.yaml" "$dir/robot test.yaml"
stand=(bash "$root/deploy/run-stand.sh" --config "$dir/fms test.yaml" --robots "$dir/robot test.yaml")

cat >"$dir/program" <<'STUB'
#!/usr/bin/env bash
set -eu
name="$(basename "$0")"
[[ "$1" == --config ]]
if [[ "$name" == robot_simulation ]]; then
  [[ "$2" == */"robot test.yaml" && "$3" == --fms-config ]]
  shift 2
fi
[[ "$2" == */"fms test.yaml" ]]
if [[ "${3:-}" == --check-config ]]; then
  [[ "${FAIL:-}" != "$name" ]] || exit 3
  case "$name" in
    fleet_database) echo 127.0.0.1:15002 ;;
    fleet_dispatch) echo 127.0.0.1:15001 ;;
    fleet_control) echo 127.0.0.1:18003 127.0.0.1:18080 ;;
    robot_simulation) echo 2 ;;
  esac
  exit 0
fi
touch "$EVENTS.$name"
if [[ "$name" == robot_simulation ]]; then exit 0; fi
exec sleep 20
STUB
chmod +x "$dir/program"
for name in fleet_database fleet_dispatch fleet_control robot_simulation; do
  mkdir -p "$BUILD_DIR/$name"
  ln -s "$dir/program" "$BUILD_DIR/$name/$name"
done

printf '#!/bin/sh\nexit 1\n' >"$dir/bin/pgrep"
cat >"$dir/bin/grpcurl" <<'STUB'
#!/usr/bin/env bash
set -eu
case "$*" in
  *15002*) name=database ;;
  *mqtt*15001*) name=mqtt ;;
  *15001*) name=dispatch ;;
  *) exit 2 ;;
esac
echo "$name" >>"$EVENTS"
if [[ "$name" == mqtt && ! -e "$EVENTS.broker" ]]; then
  touch "$EVENTS.broker"
  echo '{"status":"NOT_SERVING"}'
else
  echo '{"status":"SERVING"}'
fi
STUB
cat >"$dir/bin/curl" <<'STUB'
#!/usr/bin/env bash
set -eu
case "$*" in
  *18003/api/health*) echo control >>"$EVENTS" ;;
  *18080/api/health*) echo gateway >>"$EVENTS" ;;
  *) exit 2 ;;
esac
if [[ ! -e "$EVENTS.degraded" ]]; then
  touch "$EVENTS.degraded"
  echo '{"status":"DEGRADED"}'
else
  echo '{"status":"OK"}'
fi
STUB
chmod +x "$dir/bin/"*
"${stand[@]}" --check-config >"$dir/check"
grep -q '127.0.0.1:18080' "$dir/check"
if FAIL=robot_simulation "${stand[@]}" >/dev/null; then exit 1; fi
[[ ! -e "$LOG_DIR" && ! -e "$EVENTS" && ! -e "$EVENTS.fleet_database" ]]

# The simulator exits immediately. The launcher must terminate its own other children.
rc=0
"${stand[@]}" >"$dir/result" 2>&1 || rc=$?
[[ "$rc" == 1 && -e "$EVENTS.robot_simulation" ]]
diff -u <(printf '%s\n' database dispatch mqtt mqtt control control gateway) "$EVENTS"
while read -r pid; do
  if kill -0 "$pid" 2>/dev/null; then exit 1; fi
done < <(awk '$2 == "PID" {print $3}' "$dir/result")
echo "Offline stand launch checks passed"
