#!/usr/bin/env bash
# 같은 와이파이의 다른 컴퓨터에서 웹 화면 열기 (11-13).
# 서버들은 그대로 127.0.0.1 에만 떠 있고, 이 노트북의 와이파이 주소로 들어온 연결을 socat 이 같은 포트의 127.0.0.1 로 넘긴다
# (Tailscale serve 가 하는 것과 같은 방식 — 서버·API 는 건드리지 않고, 돌고 있는 녹화·실행에도 영향 없음).
#   bash scripts/run_lan_share.sh            # 켜기 (와이파이 주소가 바뀌었으면 다시 실행)
#   bash scripts/run_lan_share.sh stop       # 끄기
#   bash scripts/run_lan_share.sh status
#   ALLOW=192.168.0.50 bash scripts/run_lan_share.sh    # 그 컴퓨터 한 대만 허용 (기본: 같은 와이파이 대역 전체)
#   PORTS="8790 8792" bash scripts/run_lan_share.sh     # 일부 화면만
# 주의: 화면에 로그인이 없다. 허용된 컴퓨터는 8780·8781·8790 의 실행·정지 버튼을 누를 수 있다(팔이 실제로 움직인다).
#       여러 팀이 같이 쓰는 와이파이라면 ALLOW 로 한 대만 열고, 다 쓰면 stop.
# 재부팅하면 사라진다(임시 유닛). 8770 은 콘솔 화면이 카메라 영상을 받는 포트라 같이 연다.
set -euo pipefail
cd "$(dirname "$0")/.."
PORTS=${PORTS:-"8780 8781 8790 8792 8770"}
units() { systemctl --user list-units 'weldbot-lan-*' --no-legend --plain 2>/dev/null | awk '{print $1}'; }
lan() {  # "주소/접두사 길이" — Tailscale·도커 같은 가상 장치는 뺀다
  ip -4 -o addr show scope global | awk '$2 !~ /^(tailscale|docker|br-|veth|virbr|zt)/ {print $4; exit}'
}

case ${1:-start} in
  stop)
    for u in $(units); do systemctl --user stop "$u" 2>/dev/null || true; done
    echo "와이파이 공유 끔"; exit 0 ;;
  status)
    u=$(units)
    [[ -n $u ]] || { echo "꺼져 있음"; exit 0; }
    for x in $u; do
      systemctl --user show "$x" -p ExecStart --no-pager | grep -oE "TCP4-LISTEN:[0-9]+,bind=[0-9.]+,range=[0-9./]+" || echo "$x"
    done
    exit 0 ;;
  start) ;;
  *) echo "쓰는 법: $0 [start|stop|status]" >&2; exit 2 ;;
esac

command -v socat > /dev/null || { echo "socat 이 없습니다: sudo apt install socat" >&2; exit 1; }
CIDR=$(lan)
[[ -n $CIDR ]] || { echo "와이파이(또는 유선) 주소를 못 찾음" >&2; exit 1; }
IP=${CIDR%/*}
if [[ -n ${ALLOW:-} ]]; then RANGE=$ALLOW/32
else RANGE=$(python3 -c "import ipaddress, sys; print(ipaddress.ip_interface(sys.argv[1]).network)" "$CIDR"); fi

for u in $(units); do systemctl --user stop "$u" 2>/dev/null || true; done
for p in $PORTS; do
  systemd-run --user --collect --quiet --unit="weldbot-lan-$p" \
    socat "TCP4-LISTEN:$p,bind=$IP,range=$RANGE,fork,reuseaddr" "TCP4:127.0.0.1:$p"
done
sleep 0.5
echo "같은 와이파이에서 열 주소 (허용: $RANGE)"
for p in $PORTS; do
  [[ $p == 8770 ]] && continue
  code=$(curl -s -o /dev/null -w "%{http_code}" --max-time 4 "http://$IP:$p/" || true)
  echo "  http://$IP:$p   (응답 $code)"
done
