#!/usr/bin/env bash
# make perception・behaviors・robot-toolsをまとめて起動し、ログの各行に名前を付ける。
# Ctrl+Cか、どれか1つが終わると3つとも止める。
set -u

# 名前|コンテナ|コンテナ内のプロセスを見分けるパターン
targets=(
  "perception|diegobot_perception|ros2 launch amr_perception"
  "behaviors|diegobot_container|ros2 launch amr_behaviors"
  "robot-tools|diegobot_container|amr_robot_tools"
)

for t in "${targets[@]}"; do
  IFS='|' read -r name container pattern <<<"$t"
  if docker exec "$container" pgrep -f "$pattern" >/dev/null 2>&1; then
    echo "make $name がもう動いています。同じノードが二重に立つため先に止めてください。" >&2
    exit 1
  fi
done

# TTY無しのdocker compose execは手元で止めてもコンテナ内のプロセスが残るため、コンテナ内へ直接SIGINTを送る。
stop_all() {
  trap '' INT TERM
  echo "[robot-agent] 止めています..." >&2
  for t in "${targets[@]}"; do
    IFS='|' read -r name container pattern <<<"$t"
    docker exec "$container" pkill -INT -f "$pattern" 2>/dev/null
  done
  for _ in $(seq 20); do
    sleep 0.5
    jobs -r | grep -q . || break
  done
  for t in "${targets[@]}"; do
    IFS='|' read -r name container pattern <<<"$t"
    docker exec "$container" pkill -KILL -f "$pattern" 2>/dev/null
  done
  wait
  exit 0
}
trap stop_all INT TERM

for t in "${targets[@]}"; do
  IFS='|' read -r name container pattern <<<"$t"
  # TTYを3つが取り合うとCtrl+Cが1つにしか届かないため、TTY無しで動かす。
  make --no-print-directory "$name" "EXEC=$EXEC_NO_TTY -e PYTHONUNBUFFERED=1" \
    > >(sed -u "s/^/[$name] /") 2>&1 &
done

wait -n
echo "[robot-agent] 1つが終わったため全部止めます。" >&2
stop_all
