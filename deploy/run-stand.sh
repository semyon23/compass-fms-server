#!/usr/bin/env bash
# Локальный стенд. PostgreSQL, брокер и nginx запускаются отдельно.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
build="${BUILD_DIR:-$root/cmake-build-debug}"
[[ "$build" = /* ]] || build="$root/$build"
logs="${LOG_DIR:-$HOME/fms_logs}"
config="$root/deploy/fms_config.yaml"
robots="$root/robot_simulation/config/robot_simulator.yaml"
check_only=false

usage() {
  echo "Usage: $0 [--config FILE] [--robots FILE] [--check-config]" >&2
  exit 2
}

while (( $# )); do
  case "$1" in
    --config) (( $# > 1 )) || usage; config="$2"; shift 2 ;;
    --robots) (( $# > 1 )) || usage; robots="$2"; shift 2 ;;
    --check-config) check_only=true; shift ;;
    *) usage ;;
  esac
done
config="$(realpath -e -- "$config")"
robots="$(realpath -e -- "$robots")"

names=(database dispatch control simulator)
programs=(fleet_database fleet_dispatch fleet_control robot_simulation)
bins=()
for program in "${programs[@]}"; do
  bin="$build/$program/$program"
  [[ -x "$bin" ]] || { echo "Нет $bin. Проверьте сборку и BUILD_DIR." >&2; exit 1; }
  bins+=("$bin")
done

# Программы сами проверяют настройки и возвращают адреса своих клиентов.
service_args=(--config "$config")
sim_args=(--config "$robots" --fms-config "$config")
check_config() {
  local result
  if ! result="$("$@" --check-config)"; then
    echo "$result" >&2
    return 1
  fi
  printf '%s\n' "$result"
}
database="$(check_config "${bins[0]}" "${service_args[@]}")"
dispatch="$(check_config "${bins[1]}" "${service_args[@]}")"
endpoints="$(check_config "${bins[2]}" "${service_args[@]}")"
read -r control gateway <<< "$endpoints"
count="$(check_config "${bins[3]}" "${sim_args[@]}")"
echo "Роботов в профиле — $count"
echo "Database $database   Dispatch $dispatch   Control $control   Gateway $gateway"
if "$check_only"; then exit 0; fi

for tool in grpcurl curl jq pgrep; do
  command -v "$tool" >/dev/null || { echo "Для стенда нужен $tool" >&2; exit 1; }
done
for program in "${programs[@]}"; do
  if pgrep -f "^([^ ]*/)?$program( |$)" >/dev/null; then
    echo "$program уже запущен" >&2
    exit 1
  fi
done

grpc_ready() {
  local service="${2:-}"
  grpcurl -max-time 1 -plaintext -d "{\"service\":\"$service\"}" "$1" grpc.health.v1.Health/Check 2>/dev/null |
    jq -e '.status == "SERVING"' >/dev/null
}

mqtt_ready() {
  grpc_ready "$1" mqtt
}

http_ready() {
  curl --noproxy '*' -gfs --max-time 3 "http://$1/api/health" |
    jq -e '.status == "OK"' >/dev/null
}

pids=()
stop_all() {
  trap - INT TERM EXIT
  for ((i = ${#pids[@]} - 1; i >= 0; i--)); do
    kill "${pids[i]}" 2>/dev/null || true
  done
  wait || true
}
trap stop_all EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start() {
  local index="$1" log="$logs/${names[$1]}.log"
  shift
  echo "=== start $(date '+%F %T')" >>"$log"
  (cd "$root" && exec "${bins[index]}" "$@") >>"$log" 2>&1 &
  pids+=("$!")
  echo "${names[index]} PID $!  $log"
}

wait_ready() {
  local probe="$1" endpoint="$2" deadline=$((SECONDS + 30))
  while (( SECONDS < deadline )); do
    for pid in "${pids[@]}"; do
      kill -0 "$pid" 2>/dev/null || { echo "Процесс $pid завершился. Проверьте $logs" >&2; return 1; }
    done
    if "$probe" "$endpoint"; then return 0; fi
    sleep 0.2
  done
  echo "Нет готовности $endpoint. Проверьте $logs и настройки шлюза." >&2
  return 1
}

mkdir -p "$logs"
start 0 "${service_args[@]}"
wait_ready grpc_ready "$database"
start 1 "${service_args[@]}"
wait_ready grpc_ready "$dispatch"
wait_ready mqtt_ready "$dispatch"
start 2 "${service_args[@]}"
wait_ready http_ready "$control"
wait_ready http_ready "$gateway"
start 3 "${sim_args[@]}"
echo "UI http://$gateway/   Ctrl+C — остановить"
wait -n || true
echo "Один из процессов завершился. Проверьте $logs" >&2
exit 1
