# -*- coding: utf-8 -*-
"""차량을 지정 위치로 옮긴다 (gRPC Actor/SetTransform).

    python3 _set_transform.py <x> <y> <z> <yaw_deg> [actor_id]

actor_id 를 주면 그 차량을 옮긴다. 기본은 "Ego" 다. 두 번째 Ego 는 보통 "2" 다.
직접 부르지 말고 place_ego.py 를 통해 쓴다.

WSL 과 Windows 어느 쪽 파이썬에서도 돌아간다. grpcio 만 있으면 된다.
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TESTER = os.path.normpath(os.path.join(HERE, "..", "..", "tools", "morai-grpc-tester"))
sys.path.insert(0, TESTER)

import client as C          # noqa: E402
import catalog as K         # noqa: E402

ACTOR = "morai_sim_api.actor.Actor/"


def sim_targets():
    """시뮬레이터 gRPC 주소 후보를 우선순위대로.

    WSL 에서는 시뮬레이터가 Windows 쪽에 있으므로 localhost 가 아니라
    기본 게이트웨이(= Windows 호스트)로 가야 한다. 그 주소는 WSL 을
    재시작할 때마다 바뀌므로 매번 찾는다.
    """
    targets = []
    if os.path.exists("/proc/version"):
        try:
            with open("/proc/version", encoding="utf-8") as f:
                is_wsl = "microsoft" in f.read().lower()
        except OSError:
            is_wsl = False
        if is_wsl:
            try:
                out = subprocess.run(["ip", "route", "show", "default"],
                                     capture_output=True, text=True, timeout=5)
                for token in out.stdout.split():
                    if token.count(".") == 3:
                        targets.append(token + ":7789")
                        break
            except Exception:
                pass
    # Windows 파이썬이거나 게이트웨이를 못 찾은 경우
    targets += ["127.0.0.1:7789", "[::1]:7789"]
    return targets


def actor(name):
    return {"id": {"value": name}, "objectType": "OBJECT_TYPE_VEHICLE"}


def main():
    if len(sys.argv) not in (5, 6):
        print(__doc__)
        return 2
    x, y, z, yaw = (float(v) for v in sys.argv[1:5])
    ego = actor(sys.argv[5] if len(sys.argv) == 6 else "Ego")

    cat = K.load_descriptor_set(os.path.join(TESTER, "descriptors", "morai.desc"))
    conn = C.Connection()

    req = {"actor_info": ego,
           "transform": {"location": {"x": x, "y": y, "z": z},
                         "rotation": {"x": 0.0, "y": 0.0, "z": yaw}}}

    last = None
    for target in sim_targets():
        res = C.invoke(conn, cat, target, ACTOR + "SetTransform", req, timeout=8.0)
        if res.get("ok") is not False:
            state = C.invoke(conn, cat, target, ACTOR + "GetActorState", ego, timeout=6.0)
            tf = state["responses"][0]["transform"]
            print("이동 완료: [%s] x=%.2f y=%.2f z=%.2f  yaw=%.2f" % (
                ego["id"]["value"],
                tf["location"]["x"], tf["location"]["y"], tf["location"]["z"],
                tf["rotation"]["z"]))
            return 0
        last = (target, res.get("code"), str(res.get("error"))[:160])

    print("시뮬레이터에 닿지 못했다. 마지막 시도: %s  %s %s" % last)
    print("시뮬레이터가 실행 중인지, gRPC 포트 7789 가 열려 있는지 확인할 것")
    return 1


if __name__ == "__main__":
    sys.exit(main())
