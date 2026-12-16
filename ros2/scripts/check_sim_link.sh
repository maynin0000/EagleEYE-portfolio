#!/usr/bin/env bash
# MORAI SIM <-> ROS 2 연결 진단. WSL 에서 실행한다.
#   bash ros2/scripts/check_sim_link.sh
# 어디가 막혔는지 짚어주고 다음에 뭘 할지 알려준다. 자세한 배경은 ros2/TROUBLESHOOTING.md.

# ROS 의 setup.bash 가 미정의 변수를 참조하므로 set -u 는 쓰지 않는다
PS="/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe"
ok=0; ng=0
say()  { printf '%s\n' "$*"; }
pass() { printf '  [OK]   %s\n' "$*"; ok=$((ok+1)); }
fail() { printf '  [--]   %s\n' "$*"; ng=$((ng+1)); }
info() { printf '         %s\n' "$*"; }

say "=============================================="
say " MORAI SIM <-> ROS 2 연결 진단"
say "=============================================="

# ── 0. WSL 쪽 환경 ───────────────────────────────────────────
say ""
say "[0] WSL ROS 2 환경"
if [ -f "$HOME/.ros_env" ]; then
  . "$HOME/.ros_env"
  pass "~/.ros_env 로드  (RMW=${RMW_IMPLEMENTATION:-?}  DOMAIN=${ROS_DOMAIN_ID:-?})"
else
  fail "~/.ros_env 없음 — ROS 2 환경이 설정되지 않았다"
  exit 1
fi

# ── 1. 시뮬레이터가 떠 있나 ──────────────────────────────────
say ""
say "[1] 시뮬레이터 프로세스"
SIM_PID=$("$PS" -NoProfile -Command \
  '(Get-Process -Name Simulator -ErrorAction SilentlyContinue).Id' 2>/dev/null | tr -d '\r' | head -1)
if [ -n "$SIM_PID" ]; then
  pass "Simulator 실행 중 (PID $SIM_PID)"
else
  fail "Simulator 미실행 — 런처에서 시뮬을 켜고 맵 로드 + 재생까지 할 것"
  exit 1
fi

# ── 2. SIM 의 ROS 2 가 정상 기동했나 ─────────────────────────
say ""
say "[2] SIM 의 ROS 2 기동 (Player.log)"
LOG=$("$PS" -NoProfile -Command \
  'Get-Content "$env:USERPROFILE\AppData\LocalLow\Morai\Simulator\Player.log" -Encoding utf8 -ErrorAction SilentlyContinue |
   Select-String "RMW:|RuntimeError" | Select-Object -Last 2 | ForEach-Object { $_.Line }' 2>/dev/null | tr -d '\r')
if printf '%s' "$LOG" | grep -q "RuntimeError"; then
  fail "ROS 2 노드 생성 실패"
  info "$LOG"
  info "-> CYCLONEDDS_URI 환경변수를 걸었다면 지울 것. 이 빌드는 인터페이스 지정을 못 받는다"
  info "   [Environment]::SetEnvironmentVariable('CYCLONEDDS_URI', \$null, 'User')  후 런처부터 재시작"
  exit 1
elif printf '%s' "$LOG" | grep -q "RMW:"; then
  pass "$(printf '%s' "$LOG" | grep 'RMW:' | tail -1)"
else
  info "Player.log 에 ROS2 관련 줄이 없다 (아직 연결 전일 수 있음)"
fi

# ── 3. SIM 이 어느 랜카드에 물렸나 — 가장 중요 ──────────────
say ""
say "[3] SIM 의 DDS 바인딩 (가장 중요한 지표)"
# PowerShell 출력은 CRLF 라 CR 만 지운다. 줄바꿈은 남겨야 grep 이 줄 단위로 센다.
PORTS=$("$PS" -NoProfile -Command "Get-NetUDPEndpoint -OwningProcess $SIM_PID -ErrorAction SilentlyContinue | ForEach-Object { \$_.LocalAddress }" 2>/dev/null | tr -d "\r" | grep -v '^0.0.0.0$' | grep -v '^127.0.0.1$' | grep -v '^$' | sort -u)
HAS7400=$("$PS" -NoProfile -Command "Get-NetUDPEndpoint -OwningProcess $SIM_PID -ErrorAction SilentlyContinue | ForEach-Object { \$_.LocalPort }" 2>/dev/null | tr -d "\r" | grep -c '^7400$')
GW=$(ip route | awk '/default/{print $3}')
if [ "${HAS7400:-0}" = "0" ]; then
  fail "DDS 포트(7400)가 안 열려 있다 — SIM 의 ROS2 채널이 연결되지 않았다"
  info "-> Network Settings 에서 Load -> Connect"
elif printf '%s' "$PORTS" | grep -q "^${GW}$"; then
  pass "WSL 세그먼트($GW)에 바인딩됨"
else
  fail "다른 랜카드에 바인딩됨: $(printf '%s' "$PORTS" | tr '\n' ' ')"
  info "-> WSL 게이트웨이는 $GW 다. 인터페이스 메트릭을 낮출 것 (관리자 PowerShell):"
  info "   Set-NetIPInterface -InterfaceAlias 'vEthernet (WSL)' -InterfaceMetric 10"
  info "   그 다음 시뮬레이터만 재시작하면 재바인딩된다"
fi

# ── 4. 노드가 보이나 ─────────────────────────────────────────
say ""
say "[4] ROS 2 디스커버리"
ros2 daemon stop >/dev/null 2>&1; sleep 1; ros2 daemon start >/dev/null 2>&1; sleep 3
NODES=$(timeout 20 ros2 node list 2>/dev/null)
if printf '%s' "$NODES" | grep -q "MoraiSimNode"; then
  pass "/MoraiSimNode 발견"
else
  fail "SIM 노드가 안 보인다"
  info "보이는 노드: $(printf '%s' "$NODES" | tr '\n' ' ')"
  info "-> [3] 이 실패했으면 그것부터. 통과했는데 여기서 막히면 TROUBLESHOOTING.md 3-6"
fi

# ── 5. 발행자 수로 판정 (토픽 목록으로 판단하지 말 것) ───────
say ""
say "[5] 토픽별 발행자 수  ※ 토픽 목록에 이름이 뜨는 것만으론 연결이 아니다"
for t in /ego_vehicle_status /object_status /traffic_light_status; do
  N=$(timeout 15 ros2 topic info "$t" 2>/dev/null | awk '/Publisher count/{print $3}')
  if [ "${N:-0}" -ge 1 ] 2>/dev/null; then
    pass "$t  발행자 $N"
  else
    fail "$t  발행자 0 — SIM 이 이 채널을 안 내보내고 있다"
  fi
done

# ── 6. 우리가 보내는 쪽 ─────────────────────────────────────
say ""
say "[6] 제어 명령 채널"
SUB=$(timeout 15 ros2 topic info /ctrl_cmd 2>/dev/null | awk '/Subscription count/{print $3}')
if [ "${SUB:-0}" -ge 1 ] 2>/dev/null; then
  pass "/ctrl_cmd  구독자 $SUB (SIM 이 받는다)"
else
  fail "/ctrl_cmd  구독자 0 — Network Settings 의 Cmd Control 을 확인할 것"
fi

# ── 결과 ────────────────────────────────────────────────────
say ""
say "=============================================="
if [ "$ng" -eq 0 ]; then
  say " 전부 통과 ($ok). 주행 가능하다:  bash ~/drive.sh"
else
  say " 통과 $ok / 실패 $ng — 위의 -> 안내를 따를 것"
  say " 자세한 배경: ros2/TROUBLESHOOTING.md"
fi
say "=============================================="
