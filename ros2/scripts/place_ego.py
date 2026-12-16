# -*- coding: utf-8 -*-
"""차량을 경로 위 출발 지점으로 옮긴다. WSL 에서 실행한다.

    python3 place_ego.py            # 후보 목록을 보여준다
    python3 place_ego.py 1          # 1번 지점으로 이동
    python3 place_ego.py --index 887  # 경로점 번호로 직접 지정
    python3 place_ego.py 1 --actor 2 --offset 60   # 2번 차를 1번 지점 60m 앞에

번호는 경로에서 **직선 구간이 긴 순서**로 자동으로 매겨진다. 경로(config 의
start_node/end_node)를 바꾸면 번호도 그 경로 기준으로 다시 계산된다.

직선에서 출발시키는 이유: 커브 한가운데에 놓으면 텔레포트 직후 물리가
초기화된 상태에서 이미 돌고 있는 상황이 되어 지그재그로 주행한다.

주행 노드가 꺼져 있으면 기어 D 크리핑으로 차가 스스로 굴러가므로,
옮긴 뒤에는 바로 `bash ~/drive.sh` 를 띄우는 것이 좋다.
"""
import argparse
import io
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, "..", "reference", "morai_standard"))
sys.path.insert(0, PKG)

SPOT_COUNT = 5          # 후보 지점 개수
ENTRY_OFFSET_M = 50.0   # 직선 진입 후 이만큼 들어간 곳에서 출발한다


def ground_z(map_dir, x, y):
    """MGeo 링크 점 중 가장 가까운 곳의 고도.

    이전 위치의 z 를 그대로 쓰면 지형과 안 맞아 차가 떨어지거나 파묻힌다.
    """
    links = json.load(io.open(os.path.join(map_dir, "link_set.json"), encoding="utf-8"))
    best = None
    for link in links:
        for pt in link["points"]:
            d = math.hypot(pt[0] - x, pt[1] - y)
            if best is None or d < best[0]:
                best = (d, pt[2])
    return best[1] if best else 0.0


def straight_runs(profile):
    """목표속도가 상한에 붙어 있는 연속 구간 = 곡률 제한이 없는 직선."""
    top = max(profile)
    runs, start, prev = [], None, None
    for i, v in enumerate(profile):
        if v >= top - 1e-6:
            if start is None:
                start = i
            elif i != prev + 1:
                runs.append((prev - start + 1, start, prev))
                start = i
            prev = i
    if start is not None:
        runs.append((prev - start + 1, start, prev))
    runs.sort(reverse=True)
    return runs


def pose_at(path, index):
    size = len(path)
    here, ahead = path[index % size], path[(index + 10) % size]
    yaw = math.degrees(math.atan2(ahead.y - here.y, ahead.x - here.x))
    return here, yaw


def main():
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument("spot", nargs="?", type=int, help="후보 번호 (1~%d)" % SPOT_COUNT)
    ap.add_argument("--index", type=int, help="경로점 번호로 직접 지정")
    ap.add_argument("--actor", default="Ego",
                    help='옮길 차량 id. 두 번째 Ego 는 보통 "2" (기본 Ego)')
    ap.add_argument("--offset", type=float, default=0.0,
                    help="고른 지점에서 경로를 따라 이만큼 더 간 곳에 놓는다 (m, 음수면 뒤)")
    args = ap.parse_args()

    from morai_standard.autonomous_driving.autonomous_driving import AutonomousDriving
    from morai_standard.autonomous_driving.config.config import Config

    config = Config()
    driving = AutonomousDriving()
    path = driving.path
    profile = driving.path_manager.velocity_profile
    size = len(path)
    n = min(200, size - 1)
    spacing = sum(math.dist((path[i].x, path[i].y), (path[i + 1].x, path[i + 1].y))
                  for i in range(n)) / n

    step = int(ENTRY_OFFSET_M / spacing)
    # 진입 50 m 를 쓰고도 200 m 는 남아야 가속·주행을 볼 수 있다
    min_len = (ENTRY_OFFSET_M + 200.0) / spacing
    runs = [r for r in straight_runs(profile) if r[0] >= min_len][:SPOT_COUNT]
    spots = []
    for length, a, b in runs:
        idx = (a + step) % size
        here, yaw = pose_at(path, idx)
        spots.append({"index": idx, "length_m": length * spacing,
                      "x": here.x, "y": here.y, "yaw": yaw})

    print("경로 %d점 / %.0f m / 점 간격 %.2f m  (%s)"
          % (size, size * spacing, spacing, config["map"]["name"]))
    print()
    print(" 번호  경로점    직선길이          x           y     heading")
    print(" ----  ------  --------  ---------  ----------  --------")
    for i, s in enumerate(spots, 1):
        print(" %4d  %6d  %6.0f m  %9.2f  %10.2f  %8.2f"
              % (i, s["index"], s["length_m"], s["x"], s["y"], s["yaw"]))

    if args.index is not None:
        idx = args.index % size
        here, yaw = pose_at(path, idx)
        chosen = {"index": idx, "x": here.x, "y": here.y, "yaw": yaw}
    elif args.spot is not None:
        if not 1 <= args.spot <= len(spots):
            print()
            print("번호는 1~%d 중에서 고를 것" % len(spots))
            return 2
        chosen = spots[args.spot - 1]
    else:
        print()
        print("이동하려면 번호를 줄 것:  bash ~/place-ego 1")
        return 0

    if args.offset:
        idx = (chosen["index"] + int(round(args.offset / spacing))) % size
        here, yaw = pose_at(path, idx)
        chosen = {"index": idx, "x": here.x, "y": here.y, "yaw": yaw}
        print()
        print("경로를 따라 %+.0f m 이동한 지점을 쓴다" % args.offset)

    map_dir = os.path.join(PKG, "morai_standard", "autonomous_driving",
                           "mgeo", "lib", "mgeo_data", config["map"]["name"])
    z = ground_z(map_dir, chosen["x"], chosen["y"]) + 0.3

    print()
    print("이동 -> [%s] 경로점 #%d  x=%.2f y=%.2f z=%.2f heading=%.2f"
          % (args.actor, chosen["index"], chosen["x"], chosen["y"], z, chosen["yaw"]))

    # 같은 파이썬에서 직접 부른다. 예전에는 Windows venv 의 python.exe 를
    # subprocess 로 띄웠는데, VS Code 의 WSL 터미널에서 interop 이 끊겨
    # "Exec format error" 가 반복됐다. WSL 에 grpcio 를 넣어 의존을 없앴다.
    sys.argv = ["_set_transform",
                "%.4f" % chosen["x"], "%.4f" % chosen["y"],
                "%.4f" % z, "%.4f" % chosen["yaw"], args.actor]
    import _set_transform
    rc = _set_transform.main()
    if rc != 0:
        return rc

    print()
    print("이제 주행:  bash ~/drive.sh")
    return 0


if __name__ == "__main__":
    sys.exit(main())
