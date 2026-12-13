"""기기 A 얇은 판: 테두리와 두께를 줄인 판 + 뒷면에 접혀 들어가는 다리.

기존 판(device_a.py)과 달라진 점
- 바깥 크기 186 × 128 × 18 → 175.4 × 119.4 × 16.2. 케이스가 패널보다 한쪽 2.6mm(여유 0.4 + 벽 2.2)만 크다.
  아래쪽만 패널 선(FPC)이 꺾여 나갈 3mm를 더 둔다.
- 다리 칸 대신 뒷면에 돌림판(s5_turntable)과 다리(s3_leg)가 있다. 다리는 뒷판 홈에 납작하게 접혀 들어가
  뒷면이 평평하고, 문에 붙일 때도 떼지 않는다. 세울 때는 다리를 펴고(58.5°에서 멈춤) 돌림판째 돌려
  아래(가로) 또는 보드 쪽 변(세로)을 향하게 한다. 돌림판은 두 아래 변에서 똑같이 66mm라 가로, 세로 모두 20°로 선다.
  돌림판은 자석 한 쌍이 뒷판 쪽으로 당겨 잡고, 뒷판 쪽 자석 3개가 접는 쪽, 가로, 세로 자리에서 딸깍 맞게 한다.
  다리 꼬리는 돌림판 깊이 들어가 축에서 3~4.8mm 떨어진 곳에서 멈춘다 (꼬리가 길수록 멈춤면과 핀에 걸리는 힘이 작다).
  다리 밑면 혹에 자석이 하나 있어, 접으면 돌림판 자석과 붙어 다리를 잡는다 (경첩에서 8.6mm라 다리 끝에서는 약 1.2N이면 열림).
  다리 길이 80은 편 다리를 자석이 닫는 쪽으로 당기는 힘을 줄이려는 것 (같은 20°에 더 많이 펴져 자석이 멀어짐).
- 자석은 실물 두께 2.5mm. 뒷판 = 자석 2.5 + 바깥 막 0.5 = 3.0mm.
- 보드 부품 끝과 뒷판 사이 여유 1.0mm, 보드 밑 연결 부품(2.1mm)과 보드 사이 여유 0.9mm.
- 패널 옆에 턱이 없어 보드를 앞틀 기둥에 나사로 고정할 수 없다. 뒷판의 핀 두 개가 보드 왼쪽 두 구멍에 들어가 잡고,
  USB-C를 꽂을 때 미는 힘은 보드 위 변 뒤의 턱이 받는다.
- 뒷판 나사 기둥은 패널 뒤 벽에 붙은 까치발 모양 (서포트 없이 뽑힌다).

설계 좌표: 기존 판과 같다. 앞에서 봤을 때 X 오른쪽, Y 위, Z 뒤쪽. 앞면이 Z=0, 뒷면이 Z=DEPTH.
원점은 패널 가운데 (케이스 가운데는 Y로 CY만큼 아래). 실제 공간의 거울상이라 STL로 저장할 때 X를 뒤집는다.

실행: python device_a_slim.py  →  stl/device-a-slim/*.stl
"""
import math
from pathlib import Path

import numpy as np
from manifold3d import Manifold

from cadlib import (EPS, along_x, along_y, box, check, circle, cyl_z, extrude,
                    overlap_volume, poly, rect, roofed_rect, rounded_slab, rrect,
                    save_stl, teardrop_cs, to_bed, union)

OUT = Path(__file__).parent / "stl" / "device-a-slim"

# ───────────── 패널: GDEP073E01 (기존 판과 같음) ─────────────
PANEL_W, PANEL_H, PANEL_T = 170.2, 111.2, 0.91
PANEL_CLR = 0.4
AA_W, AA_H = 160.0, 96.0
AA_LEFT, AA_TOP = 5.1, 4.7
WIN_MARGIN = 1.0
WIN_CHAMFER = 1.0
FPC_X, FPC_W = 0.5, 26.5
FPC_NOTCH_W = 34.0
FPC_ROOM = 3.0               # 패널 아래 변에서 FPC가 꺾여 나갈 자리

# ───────────── 바깥 크기 ─────────────
WALL = 2.2
FRONT_T = 1.2                # 앞면(창 테두리) 두께 (기존 판 1.6)
CORNER_R = 4.0               # 벽 모서리가 패널 모서리에 붙어 있어 기존 판(6)보다 작게 해야 벽이 남는다
EDGE_CHAMFER = 1.0
IN_X = PANEL_W / 2 + PANEL_CLR                 # 85.5 (옆벽 안쪽 = 패널 자리)
IN_TOP = PANEL_H / 2 + PANEL_CLR               # 56.0
IN_BOT = -(PANEL_H / 2 + PANEL_CLR + FPC_ROOM)  # -59.0
W = 2 * (IN_X + WALL)                          # 175.4
Y_TOP, Y_BOT = IN_TOP + WALL, IN_BOT - WALL    # 58.2, -61.2
H = Y_TOP - Y_BOT                              # 119.4
CY = (Y_TOP + Y_BOT) / 2                       # -1.5
RIM_TOP = FRONT_T + PANEL_T + 0.5              # 패널 자리 깊이 (양면테이프 0.5 포함) 2.61

# ───────────── EN04 보드 ─────────────
BOARD_W, BOARD_H, BOARD_T = 80.0, 41.23, 1.6
BOARD_GAP = 3.0
BX0 = -IN_X + 0.3
BY0 = IN_BOT + BOARD_GAP
CONN_T, CONN_MARGIN = 2.1, 0.9                 # 보드 밑 FPC 연결 부품과 여유
BOARD_Z = FRONT_T + PANEL_T + CONN_T + CONN_MARGIN   # 패널 뒤 3mm 폼테이프 (기존 판과 같은 틈)
PARTS_H = 5.5                                  # 부품면 최고 높이 (설계 파일 값, 실측 아님)
PARTS_MARGIN = 1.0
BOARD_HOLES_LEFT = [(2.54, 2.47), (2.54, 38.68)]
EDGE_PARTS = [
    ("switch", 10.34, 9.5, 4.0, 1.75),
    ("reset", 20.41, 2.0, 2.0, 1.75),
    ("key3", 29.74, 5.0, 5.0, 1.75),
    ("key2", 39.07, 5.0, 5.0, 1.75),
    ("key1", 48.41, 5.0, 5.0, 1.75),
]
BUTTON_TIP = 1.45
USB_BX, USB_W, USB_H, USB_DZ = 65.62, 12.4, 7.4, 3.2

# ───────────── 두께 ─────────────
MAG_D, MAG_T, MAG_CLR, MAG_SKIN = 10.0, 2.5, 0.2, 0.5
MAG_H = MAG_T + 0.1                            # 돌림판, 다리, 통 바닥 자석 홈 깊이 2.6 (층 0.2의 경계라 슬라이서마다 갈리지 않음.
                                               # 자석은 끝까지 밀어 넣어 0.1 들어가 앉게: 튀어나와 돌림판을 띄우지 않음)
BACK_T = MAG_T + MAG_SKIN                                           # 3.0
FRAME_D = round(BOARD_Z + BOARD_T + PARTS_H + PARTS_MARGIN, 2)      # 13.21
DEPTH = FRAME_D + BACK_T                                            # 16.21

# ───────────── 배터리 (다리 칸이 없어져 안쪽 위로 옮김) ─────────────
BAT_L, BAT_WID, BAT_T = 52.0, 34.0, 5.2
BAT_CLR = 0.8
FENCE_T = 1.2
BAT_CX = IN_X - FENCE_T - BAT_CLR - BAT_L / 2 - 0.5                # 57.0
BAT_CY = -32.0
BAT_Z0 = RIM_TOP + 0.5
WIRE_GAP = 10.0

# ───────────── 자석, 나사 ─────────────
# 문에 붙는 자석. 위쪽 둘은 위 모서리 나사와 띄우려고 49 → 47,
# 아래쪽 둘은 오른쪽 것이 배터리 울타리 벽을 파먹지 않고 울타리 안(배터리 밑)에 들어가게 -44
MAG_POS = [(sx * 78.0, y) for sx in (-1, 1) for y in (-44.0, 0.0, 47.0)]
POST_R = 2.8
POST_IN = IN_X - POST_R + 0.6                  # 기둥 가운데가 벽에서 2.2mm
CORBEL_H = 5.0                                 # 까치발: 벽에서 기둥 끝까지 5mm를 5mm 높이에 걸쳐 45°로
SCREW_POS = [(-POST_IN, IN_TOP - POST_R + 0.6), (POST_IN, IN_TOP - POST_R + 0.6),
             (-POST_IN, -8.0), (POST_IN, -8.0), (POST_IN, IN_BOT + POST_R - 0.6)]
PILOT_D, PILOT_DEPTH = 1.6, 5.0
SCREW_D, HEAD_D, HEAD_DEPTH = 2.4, 4.4, 1.8
# 보드 핀: 뒷판에서 내려와 보드 왼쪽 두 구멍에 들어간다
PIN_POST_R, PIN_R, PIN_LEN, PIN_PRESS = 2.2, 0.85, 2.0, 0.2

# ───────────── 돌림판과 접는 다리 ─────────────
# 돌림판 자기 좌표: 가운데가 원점, 뒷면이 z=0, z+가 바깥. x+가 다리를 접는 방향, y는 다리 폭 방향.
SPOT_D = 66.0                                  # 두 아래 변에서 돌림판 가운데까지
SPOT = (-W / 2 + SPOT_D, Y_BOT + SPOT_D)       # (-21.7, 4.8). 통이 보드 위 변과 2.6mm 떨어짐
TILT = 20.0                                    # 뒤로 기우는 각도
LEG_L, LEG_W, LEG_T = 80.0, 14.0, 2.0          # 경첩 축에서 다리 끝까지, 폭, 두께. 길수록 같은 20°에 더 많이 펴져
                                               # 다리 자석이 돌림판 자석에서 멀어진다 (편 다리를 닫는 쪽으로 당기는 힘이 작아짐)
LEG_REC = 0.2                                  # 접었을 때 다리 바깥면이 뒷면보다 들어간 깊이
AX_D = 2.0                                     # 경첩 축 깊이 (뒷면에서)
KN_R = 1.8                                     # 경첩 마디 반지름 (윗면이 다리 바깥면과 같고, 홈 바닥과 0.2 띄움)
PIN_HOLE_LEG, PIN_HOLE_TT = 2.0, 2.0           # 1.75mm 필라멘트 핀 구멍. 옆으로 누운 구멍은 층 계단 때문에 0.1~0.2 작게 뽑혀
                                               # 1.9면 핀이 안 들어감. 핀은 돌림판 테두리의 구멍 양 끝을 에폭시로 막아 고정하고 다리 구멍에서 돈다
SLOT_D = 2.0                                   # 다리 몸통 쪽 홈 바닥: 축에서 이만큼 안쪽 (그 밑에 돌림판 자석)
STOP_DEPTH = 4.4                               # 꼬리 멈춤면이 닿는 홈 바닥: 축에서 이만큼 안쪽. 깊을수록 꼬리가 길어져
                                               # 축에서 먼 곳에서 멈추므로 멈춤면과 핀에 걸리는 힘이 작다 (2.0이면 2배)
STOP_RELIEF = 3.0                              # 축에서 이 거리 안쪽은 바닥을 0.2 더 파서 멈춤면이 먼 쪽(3mm 바깥)에서만 닿게
BAY_CLR = 0.3                                  # 다리 홈 옆 틈
FINGER = 8.0                                   # 다리 끝 너머 손톱 홈 길이
FINGER_D = 4.0                                 # 손톱 홈 깊이: 다리 홈(2.8)보다 1.2 깊고, 다리 끝 2mm 밑부터 시작해 손톱이 다리 끝 밑으로 들어감
TT_R, TT_CLR, TT_WALL = 15.0, 0.35, 1.6        # 돌림판 반지름, 둘레 틈, 뒷판 쪽 통 벽.
                                               # 둘레 틈 0.25는 시험 출력에서 잘 돌다가 어느 각도에서 걸려 넓힘
TT_TOP = 0.2                                   # 돌림판 윗면이 뒷면보다 들어간 깊이 (출력 높이 7.2, 층 경계)
TT_MAG_R = 8.6                                 # 돌림판 자석 자리 (가운데에서). 뒷판 쪽 3개도 같은 반지름. 돌림판 테두리까지 벽 1.2
TT_SKIN = 0.8                                  # 돌림판 자석, 통 바닥 자석 앞 막. 허공에 실을 걸쳐 뽑는 막이라 0.5보다 두껍게
TT_T = AX_D + SLOT_D + TT_SKIN + MAG_H         # 뒷면에서 돌림판 바닥까지 7.4 (돌림판 높이는 TT_TOP을 빼 7.2).
                                               # 출력 높이: 홈 바닥 3.4, 멈춤 바닥 1.0 (모두 층 경계)
TT_MAG_DEEP = 0.2                              # 돌림판 자석 홈만 0.2 더 깊게 (2.8): 홈 천장이 건너 뽑혀 처져도 자석이 바닥 밖으로 안 나옴.
                                               # 자석 위 막은 0.6, 다리 자석과 틈 0.9
TT_FLOOR = DEPTH - TT_T - 0.2                  # 돌림판 통 바닥 (Z). 뒷판 출력 높이 7.6, 통 자석 홈 바닥 8.4, 통 끝 11.0
TT_BOTTOM = TT_FLOOR - TT_SKIN - MAG_H         # 통 아래 끝 (Z) 5.21
TT_CHAMFER = 0.5                               # 돌림판 자리 입구 모따기 (첫 층 퍼짐에 돌림판이 걸리지 않게)
GROOVE_CHAMFER = 0.3                           # 다리 홈, 손톱 홈 입구 모따기 (같은 이유로 다리가 걸리지 않게)
SUP_GAP, SUP_T = 0.2, 1.0                      # 떼어 내는 받침: 천장과 띄우는 틈 (층 0.1, 0.2 모두 경계), 벽 두께
# 다리를 접는 방향 (설계 좌표 각도): 보관 +X, 가로로 세울 때 -Y, 세로로 세울 때 -X
DIR_STOW, DIR_LAND, DIR_PORT = 0.0, -90.0, 180.0


# ═════════════ 앞틀 ═════════════
def cavity_cs(shrink=0.0):
    """앞틀 안쪽 (옆, 위는 패널 자리와 같고 아래는 FPC 자리만큼 더 내려감)."""
    return rrect(2 * (IN_X - shrink), IN_TOP - IN_BOT - 2 * shrink, 0.8, 0, (IN_TOP + IN_BOT) / 2)


def screw_posts():
    """패널 뒤 벽에 붙은 까치발 기둥. 아랫면은 벽 쪽에서 45°로 올라와 서포트가 필요 없다."""
    # 아랫면은 패널 뒷면보다 0.4 위에서 시작: 모서리의 평평한 삼각형이 건너 뽑히며 처져도 패널 모서리를 누르지 않게
    z0 = RIM_TOP + 0.4
    wall_ring = extrude(rrect(W, H, CORNER_R, 0, CY), z0, z0 + 0.01) - extrude(cavity_cs(), z0 - 1, z0 + 1)
    posts = []
    for x, y in SCREW_POS:
        z1 = z0 + CORBEL_H
        foot = wall_ring ^ cyl_z(x, y, z0 - 1, z0 + 1, POST_R + 3.0)
        corbel = Manifold.batch_hull([cyl_z(x, y, z1, z1 + 0.01, POST_R), foot])
        posts.append(corbel + cyl_z(x, y, z1, FRAME_D, POST_R))
    return union(posts)


def front_frame():
    shell = rounded_slab(W, H, CORNER_R, 0, FRAME_D, cham_bottom=EDGE_CHAMFER, cy=CY)
    cavity = extrude(cavity_cs(), RIM_TOP, FRAME_D + EPS)
    pocket = extrude(rrect(PANEL_W + 2 * PANEL_CLR, PANEL_H + 2 * PANEL_CLR, 0.8), FRONT_T, RIM_TOP + EPS)
    aa_cx = -PANEL_W / 2 + AA_LEFT + AA_W / 2
    aa_cy = PANEL_H / 2 - AA_TOP - AA_H / 2
    ww, wh = AA_W + 2 * WIN_MARGIN, AA_H + 2 * WIN_MARGIN
    window = Manifold.batch_hull([
        extrude(rrect(ww + 2 * WIN_CHAMFER, wh + 2 * WIN_CHAMFER, 1.0 + WIN_CHAMFER, aa_cx, aa_cy), -EPS, 0),
        extrude(rrect(ww, wh, 1.0, aa_cx, aa_cy), WIN_CHAMFER, FRONT_T + EPS),
    ])
    py0 = -PANEL_H / 2 - PANEL_CLR
    fpc_notch = box(FPC_X - FPC_NOTCH_W / 2, IN_BOT - EPS, FRONT_T,
                    FPC_X + FPC_NOTCH_W / 2, py0 + EPS, RIM_TOP + EPS)
    body = shell - cavity - pocket - window - fpc_notch

    inner = extrude(rrect(W - 0.4, H - 0.4, CORNER_R - 0.2, 0, CY), 0, FRAME_D)
    body = body + (screw_posts() ^ inner)
    cuts = [cyl_z(x, y, FRAME_D - PILOT_DEPTH, FRAME_D + EPS, PILOT_D / 2) for x, y in SCREW_POS]

    top = BOARD_Z + BOARD_T
    for name, bx, w_, h_, dz in EDGE_PARTS:
        # 키 구멍은 지붕을 1.0까지만 올려 위 살 1.05를 남김 (1.5면 0.55)
        cs = roofed_rect(w_ + 0.4, h_ + 0.4, up=(0, 1), cx=BX0 + bx, cy=top + dz,
                         roof_max=1.0 if name.startswith("key") else 1.5)
        cuts.append(along_y(cs, Y_BOT - 1, IN_BOT + 1))
    zc = top + USB_DZ
    cuts.append(box(BX0 + USB_BX - USB_W / 2, Y_BOT - 1, zc - USB_H / 2,
                    BX0 + USB_BX + USB_W / 2, IN_BOT + 1, FRAME_D + EPS))
    return body - union(cuts) - labels()


def labels():
    """버튼 아래 앞 테두리에 ◀ ↻ ▶ 표시를 0.4mm 새긴다."""
    y = Y_BOT + 4.5
    marks = []
    for name, bx, *_ in EDGE_PARTS:
        x = BX0 + bx
        if name == "key3":
            cs = poly([(x + 1.6, y - 1.8), (x + 1.6, y + 1.8), (x - 1.6, y)])
        elif name == "key1":
            cs = poly([(x - 1.6, y - 1.8), (x + 1.6, y), (x - 1.6, y + 1.8)])
        elif name == "key2":
            ring = circle(1.9, x, y) - circle(1.2, x, y)
            gap = poly([(x, y), (x + 3, y + 3), (x + 3, y)])
            head = poly([(x + 0.9, y + 0.3), (x + 2.9, y + 0.3), (x + 1.9, y - 1.0)])
            cs = ring - gap + head
        else:
            continue
        marks.append(extrude(cs, -EPS, 0.4))
    return union(marks)


# ═════════════ 뒷판 ═════════════
def mag_holes():
    """문 자석 홈 6개 (안쪽에서 열림, 바깥에 0.5mm 막)."""
    return union([cyl_z(x, y, FRAME_D - 1.6, DEPTH - MAG_SKIN, MAG_D / 2 + MAG_CLR) for x, y in MAG_POS])


def tt_place(deg, theta=0.0):
    """돌림판 자기 좌표 → 설계 좌표. deg: 접는 방향 각도, theta: 다리를 편 각도 (다리에만 씀)."""
    a, t = math.radians(deg), math.radians(theta)
    ca, sa, ct, st = math.cos(a), math.sin(a), math.cos(t), math.sin(t)
    hinge = np.array([[ct, 0, -st, -st * AX_D], [0, 1, 0, 0], [st, 0, ct, ct * AX_D - AX_D]])
    place = np.array([[ca, -sa, 0, SPOT[0]], [sa, ca, 0, SPOT[1]], [0, 0, 1, DEPTH]])
    return np.hstack([place[:, :3] @ hinge[:, :3], (place[:, :3] @ hinge[:, 3] + place[:, 3])[:, None]])


def plate_solid():
    """깎기 전 뒷판: 판, 턱, 보드 핀, 배터리 울타리."""
    plate = rounded_slab(W, H, CORNER_R, FRAME_D, DEPTH, cham_top=EDGE_CHAMFER, cy=CY)

    # 위치 맞춤 턱 (앞틀 안쪽 벽에 닿음, 아래 변은 버튼과 USB 때문에 뺌)
    lip_h, lip_t, clr = 1.5, 1.2, 0.25
    xi, yt = IN_X - clr, IN_TOP - clr
    lips = union([
        box(-60, yt - lip_t, FRAME_D - lip_h, 60, yt, FRAME_D + EPS),
        box(-xi, -40, FRAME_D - lip_h, -xi + lip_t, 45, FRAME_D + EPS),
        box(xi - lip_t, -40, FRAME_D - lip_h, xi, 45, FRAME_D + EPS),
    ]) - union([cyl_z(x, y, 0, 20, POST_R + 0.4) for x, y in SCREW_POS])
    plate = plate + lips

    # 보드 핀: 보드 뒷면을 0.2mm 눌러 폼테이프에 붙여 두고, 핀이 구멍에 들어가 옆으로 못 움직이게 한다
    board_back = BOARD_Z + BOARD_T
    for bx, by in BOARD_HOLES_LEFT:
        x, y = BX0 + bx, BY0 + by
        plate = plate + cyl_z(x, y, board_back - PIN_PRESS, FRAME_D + EPS, PIN_POST_R)
        tip = board_back - PIN_PRESS - PIN_LEN
        plate = plate + cyl_z(x, y, tip + 0.5, board_back - PIN_PRESS + EPS, PIN_R)
        plate = plate + cyl_z(x, y, tip, tip + 0.5 + EPS, PIN_R - 0.4, PIN_R)

    # 배터리 칸 울타리 (왼쪽 위 모서리에 전선 틈)
    bw, bh = BAT_L + 2 * BAT_CLR, BAT_WID + 2 * BAT_CLR
    z_fence = BAT_Z0 + BAT_T - 2.0
    xl, yt2 = BAT_CX - bw / 2, BAT_CY + bh / 2
    fence = (extrude(rrect(bw + 2 * FENCE_T, bh + 2 * FENCE_T, 1.5, BAT_CX, BAT_CY), z_fence, FRAME_D + EPS)
             - extrude(rrect(bw, bh, 0.5, BAT_CX, BAT_CY), z_fence - 1, FRAME_D + 1)
             - box(xl - 3, yt2 - WIRE_GAP, z_fence - 1, xl + WIRE_GAP, yt2 + 3, FRAME_D + 1))
    plate = plate + fence

    # 돌림판 통: 뒷판 안쪽으로 나온 원통 (보드 위 변과 2.6mm, 부품 상자와 7.6mm 떨어짐)
    sx, sy = SPOT
    ro = TT_R + TT_CLR + TT_WALL
    plate = plate + cyl_z(sx, sy, TT_BOTTOM, FRAME_D + EPS, ro)
    # 다리 홈 바닥 보강 (홈 깊이 2.8이라 판이 0.2만 남아서 안쪽에 1.0 덧댐, 바닥 1.2)
    hw = LEG_W / 2 + BAY_CLR + 1.2
    plate = plate + box(sx, sy - hw, FRAME_D - 1.0, sx + LEG_L + FINGER + 1.2, sy + hw, FRAME_D + EPS)
    # 손톱 홈이 깊은 자리는 덧댐을 2.2로 (남는 막 1.2)
    plate = plate + box(sx + LEG_L - 3, sy - hw, FRAME_D - 2.2, sx + LEG_L + FINGER + 1.2, sy + hw, FRAME_D + EPS)
    # USB-C 받침턱: 플러그를 꽂을 때 보드가 위로 밀리지 않게 보드 위 변 바로 뒤에서 받는다 (틈 0.25)
    ux = BX0 + USB_BX
    plate = plate + box(ux - 4, BY0 + BOARD_H + 0.25, BOARD_Z + 0.3, ux + 4, sy - ro + 1, FRAME_D + EPS)
    return plate


def plate_cuts():
    """돌림판 자리, 다리 홈, 손톱 홈, 통 바닥 자석 3개 (접는 쪽, 가로, 세로).
    뒤집은 가로(+90°, 버튼이 위)로는 약 10°로 얕게 서고, 그 근처(55~125°)에서는 통 자석이 돌림판 자석을 밀어내므로
    그쪽으로는 세우지 않는다 (자석을 넣으면 얕게 서는 자리에 딸깍이 생겨 권하지 않음)."""
    sx, sy = SPOT
    # 다리 밑 0.6 여유: 자석이 돌림판을 0.2 끌어내리고 핀 구멍 여유만큼 경첩이 더 내려가도
    # 접은 다리가 홈 바닥(통 가장자리)을 받침점 삼아 끝이 들리지 않게. 출력 높이 2.8은 층 경계
    depth = LEG_REC + LEG_T + 0.6
    hw = LEG_W / 2 + BAY_CLR
    ro = TT_R + TT_CLR
    end = sx + LEG_L + FINGER - hw
    finger = (box(sx, sy - hw, DEPTH - FINGER_D, end, sy + hw, DEPTH + EPS)
              + cyl_z(end, sy, DEPTH - FINGER_D, DEPTH + EPS, hw)) ^ box(sx + LEG_L - 2, -H, 0, W, H, DEPTH + 1)
    g = GROOVE_CHAMFER
    mouth = Manifold.batch_hull([box(sx, sy - hw, DEPTH - g, end, sy + hw, DEPTH - g + 0.01),
                                 cyl_z(end, sy, DEPTH - g, DEPTH - g + 0.01, hw),
                                 box(sx, sy - hw - g - EPS, DEPTH, end, sy + hw + g + EPS, DEPTH + EPS),
                                 cyl_z(end, sy, DEPTH, DEPTH + EPS, hw + g + EPS)])
    cuts = [cyl_z(sx, sy, TT_FLOOR, DEPTH + EPS, ro),
            cyl_z(sx, sy, DEPTH - TT_CHAMFER, DEPTH + EPS, ro, ro + TT_CHAMFER + EPS),
            box(sx, sy - hw, DEPTH - depth, end, sy + hw, DEPTH + EPS),
            cyl_z(end, sy, DEPTH - depth, DEPTH + EPS, hw), finger, mouth]
    for deg in (DIR_STOW, DIR_LAND, DIR_PORT):
        a = math.radians(deg)
        cuts.append(cyl_z(sx + TT_MAG_R * math.cos(a), sy + TT_MAG_R * math.sin(a),
                          TT_BOTTOM - EPS, TT_FLOOR - TT_SKIN, MAG_D / 2 + MAG_CLR))   # 깊이 MAG_H
    return union(cuts)


def bridge_supports():
    """돌림판 자리와 다리 홈 천장 밑에 같이 뽑고 떼어 내는 받침 (출력할 때 뒷면이 바닥).
    꼭대기가 천장보다 SUP_GAP 낮아 붙지 않고, 건너 뽑는 실이 처지다 여기에 얹혀 천장이 SUP_GAP보다 더 내려오지 않는다.
    시험 조각을 층 0.1로 뽑았더니 지름 30.5(당시) 천장 가운데가 약 0.6 처져 돌림판이 뒷면 밖으로 나오고 끼었다.
    판의 벽과는 2mm 넘게 떨어져 따로 뽑히고, 조립 계산에는 넣지 않고 s2, s6 STL에만 넣는다."""
    sx, sy = SPOT
    t = SUP_T / 2
    z0 = TT_FLOOR + SUP_GAP                       # 출력 높이 7.4
    parts = [cyl_z(sx, sy, z0, DEPTH, r + t) - cyl_z(sx, sy, z0 - 1, DEPTH + 1, r - t) for r in (3.0, 7.5, 12.0)]
    parts += [box(sx - 12, sy - t, z0, sx + 12, sy + t, DEPTH), box(sx - t, sy - 12, z0, sx + t, sy + 12, DEPTH)]
    # 다리 홈 (plate_cuts의 깊이 2.8과 같음): 길이 방향 살 3줄과 가로 살 5개, 출력 높이 2.6. 손톱 홈 앞에서 끝남
    zg = DEPTH - (LEG_REC + LEG_T + 0.6) + SUP_GAP
    x0, x1 = sx + TT_R + TT_CLR - 0.5, sx + LEG_L - 2.6
    parts += [box(x0, sy + y - t, zg, x1, sy + y + t, DEPTH) for y in (-4.6, 0.0, 4.6)]
    parts += [box(x, sy - 4.6 - t, zg, x + SUP_T, sy + 4.6 + t, DEPTH) for x in np.linspace(x0, x1 - SUP_T, 5)]
    return union(parts)


def back_plate():
    cuts = [mag_holes(), plate_cuts()]
    # USB-C 플러그 몸통 윗단(앞틀 끝보다 0.2mm 높음)이 지나가게 안쪽 면을 0.6mm 판다
    cuts.append(box(BX0 + USB_BX - USB_W / 2, Y_BOT - 1, FRAME_D - EPS,
                    BX0 + USB_BX + USB_W / 2, IN_BOT + 2, FRAME_D + 0.6))
    for x, y in SCREW_POS:
        cuts.append(cyl_z(x, y, FRAME_D - 2, DEPTH + EPS, SCREW_D / 2))
        cuts.append(cyl_z(x, y, DEPTH - HEAD_DEPTH, DEPTH + EPS, HEAD_D / 2))
    return plate_solid() - union(cuts)


# ═════════════ 접는 다리와 돌림판 ═════════════
def tip_center(theta, portrait):
    """다리 끝 둥근 부분 가운데의 세계 좌표 (기기가 TILT만큼 기대 섰을 때)."""
    deg = DIR_PORT if portrait else DIR_LAND
    p = tt_place(deg, theta) @ np.array([LEG_L - LEG_T / 2, 0, -LEG_REC - LEG_T / 2, 1.0])
    R = np.array(standing(portrait), float)
    return R[:, :3] @ p + R[:, 3]


def stop_angle(portrait=False):
    """다리 끝이 탁자에 닿는 편 각도. 다리가 탁자에 수직(TILT)일 때 끝이 가장 낮으니 그보다 벌어진 쪽에서 찾는다."""
    lo, hi = TILT, 89.0
    assert tip_center(lo, portrait)[2] < LEG_T / 2, "다리가 짧아 탁자에 닿지 않음"
    for _ in range(60):
        mid = (lo + hi) / 2
        if tip_center(mid, portrait)[2] > LEG_T / 2:
            hi = mid
        else:
            lo = mid
    return mid


def tail_cs(stop):
    """경첩 너머 꼬리. 다리를 stop만큼 펴면 비스듬한 끝면이 돌림판 홈 바닥(축에서 STOP_DEPTH 안쪽)에 평평하게 닿는다."""
    t = math.radians(stop)
    nrm = (math.sin(t), math.cos(t))                    # (x, n) 평면에서 멈춤면의 법선
    along = (math.cos(t), -math.sin(t))
    p0 = (-STOP_DEPTH * nrm[0], -STOP_DEPTH * nrm[1] - AX_D)
    big = 30.0
    half = [(p0[0] - big * along[0], p0[1] - big * along[1]),
            (p0[0] + big * along[0], p0[1] + big * along[1]),
            (p0[0] + big * along[0] + big * nrm[0], p0[1] + big * along[1] + big * nrm[1]),
            (p0[0] - big * along[0] + big * nrm[0], p0[1] - big * along[1] + big * nrm[1])]
    # 멈춤면 중 펴는 도중 축 바로 아래를 지나는 부분은 바닥을 긁으므로, stop에서 축보다 x- 쪽에 있는 부분만 남긴다
    keep = [(0.0, -AX_D), (-big * math.sin(t), -AX_D - big * math.cos(t)),
            (-big, -AX_D - big), (-big, -AX_D + big), (0.0, -AX_D + big)]
    def ccw(pts):
        area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
        return pts if area > 0 else pts[::-1]
    return rect(-12.0, -AX_D - KN_R, 0.0, -LEG_REC) ^ poly(ccw(half)) ^ poly(ccw(keep))


def pin_hole_cs(dia, up):
    """핀 구멍 단면. 출력할 때 위쪽 지붕 끝을 반지름의 1.25배에서 평평하게 잘라 그 위 살을 남긴다 (다리 0.55, 돌림판 0.55)
    (자른 폭은 0.3mm라 그냥 건너 뽑힌다)."""
    r = dia / 2
    return teardrop_cs(r, up=(0.0, up), cx=0.0, cy=-AX_D) ^ rect(-5.0, -AX_D - 1.25 * r, 5.0, -AX_D + 1.25 * r)


def leg(stop):
    """다리 (돌림판 자기 좌표, 접힌 모습). 바깥면이 z=-0.2."""
    zt, zb = -LEG_REC, -LEG_REC - LEG_T
    cs = (rect(0.0, zb, LEG_L - LEG_T / 2, zt) + circle(LEG_T / 2, LEG_L - LEG_T / 2, (zt + zb) / 2)
          + circle(KN_R, 0.0, -AX_D) + tail_cs(stop))
    cs = cs - pin_hole_cs(PIN_HOLE_LEG, -1.0)       # 바깥면을 바닥에 두고 뽑음
    body = along_y(cs, -LEG_W / 2, LEG_W / 2)
    # 다리 잠금 자석: 접으면 돌림판 자석 바로 위에 오는 혹 (홈 바닥과 0.2 띄움). 혹 밑에서 넣고 바깥 막 1.0
    zb, zl = -AX_D - SLOT_D + 0.2, -LEG_REC - LEG_T
    boss = cyl_z(TT_MAG_R, 0, zb, zl + EPS, MAG_D / 2 + MAG_CLR + 0.8)
    pocket = cyl_z(TT_MAG_R, 0, zb - EPS, zb + MAG_H, MAG_D / 2 + MAG_CLR)   # 깊이 2.6 (출력 높이 1.0)
    return body + boss - pocket


def tail_reach(stop):
    """편 각도 0~stop에서 꼬리가 접는 방향 반대쪽(x-)으로 가장 멀리 가는 거리."""
    pts = tail_cs(stop).to_polygons()[0]
    reach = 0.0
    for k in range(0, 101):
        t = math.radians(stop * k / 100)
        for x, z in pts:
            n = z + AX_D
            reach = max(reach, -(x * math.cos(t) - n * math.sin(t)))
    return reach


def turntable(stop):
    """돌림판 (자기 좌표). 바닥에 자석 하나 (바닥에서 넣음), 가운데로 다리 홈과 핀 구멍.
    홈 바닥은 다리 몸통 쪽(x+, 밑에 자석)은 축에서 SLOT_D, 꼬리 쪽(x-)은 STOP_DEPTH로 깊다."""
    c = 0.4                                        # 바닥 모서리 모따기 (첫 층 퍼짐이 통 벽에 걸리지 않게)
    disc = cyl_z(0, 0, -TT_T, -TT_T + c, TT_R - c, TT_R) + cyl_z(0, 0, -TT_T + c - EPS, -TT_TOP, TT_R)
    slot_w = LEG_W / 2 + BAY_CLR
    floor = -AX_D - STOP_DEPTH
    slot = union([box(-0.5, -slot_w, -AX_D - SLOT_D, TT_R + 1, slot_w, 1.0),
                  box(-tail_reach(stop) - 0.4, -slot_w, floor, 0.5, slot_w, 1.0),
                  box(-STOP_RELIEF, -slot_w, floor - 0.2, 0.5, slot_w, 1.0)])
    pin = along_y(pin_hole_cs(PIN_HOLE_TT, 1.0), -TT_R - 1, TT_R + 1)
    r = MAG_D / 2 + MAG_CLR
    mag = (cyl_z(TT_MAG_R, 0, -TT_T - EPS, -TT_T + MAG_H + TT_MAG_DEEP, r)
           + cyl_z(TT_MAG_R, 0, -TT_T - EPS, -TT_T + 0.2, r + 0.2 + EPS, r))   # 입구 0.2 모따기 (첫 층 퍼짐)
    return disc - slot - pin - mag


def mag_support():
    """돌림판 자석 홈(지름 10.4, 깊이 2.8) 천장 밑에 같이 뽑고 떼어 내는 받침 (돌림판 자기 좌표).
    층 0.1로 뽑은 돌림판에서 이 천장이 처져 자석이 바닥 밖으로 나왔다. 꼭대기는 천장보다 SUP_GAP 낮고(출력 높이 2.6),
    홈 벽과 1.5 떨어진다. 조립 계산에는 넣지 않고 s5 STL에만 넣는다."""
    t, z0 = SUP_T / 2, -TT_T
    z1 = z0 + MAG_H + TT_MAG_DEEP - SUP_GAP
    ring = cyl_z(TT_MAG_R, 0, z0, z1, 2.5 + t) - cyl_z(TT_MAG_R, 0, z0 - 1, z1 + 1, 2.5 - t)
    return union([ring, box(TT_MAG_R - 3.7, -t, z0, TT_MAG_R + 3.7, t, z1),
                  box(TT_MAG_R - t, -3.7, z0, TT_MAG_R + t, 3.7, z1)])


def standing(portrait):
    """설계 좌표 → 탁자 위 세계 좌표 (기기가 TILT만큼 뒤로 기대 섬). 아래 변의 뒷면 쪽 모따기 끝이 원점."""
    s, c = math.sin(math.radians(TILT)), math.cos(math.radians(TILT))
    k = DEPTH - EDGE_CHAMFER          # 회전 중심의 Z
    if portrait:   # 아래 변 X=-W/2, 옆 방향은 Y
        return [[0, 1, 0, 0], [s, 0, c, W / 2 * s - k * c], [c, 0, -s, W / 2 * c + k * s]]
    return [[-1, 0, 0, 0], [0, s, c, -Y_BOT * s - k * c], [0, c, -s, -Y_BOT * c + k * s]]


def button_cap():
    flange_t = BOARD_GAP - BUTTON_TIP - 0.3
    stem_len = WALL + 0.8
    return (cyl_z(0, 0, 0, flange_t, 3.5)
            + cyl_z(0, 0, flange_t - EPS, flange_t + stem_len, 2.5, 2.3))


# ═════════════ 확인용 부품 모형 ═════════════
def dummies():
    panel = box(-PANEL_W / 2, -PANEL_H / 2, FRONT_T, PANEL_W / 2, PANEL_H / 2, FRONT_T + PANEL_T)
    board = box(BX0, BY0, BOARD_Z, BX0 + BOARD_W, BY0 + BOARD_H, BOARD_Z + BOARD_T)
    parts_top = box(BX0 + 5, BY0 + 0.5, BOARD_Z + BOARD_T, BX0 + BOARD_W - 5, BY0 + BOARD_H - 5,
                    BOARD_Z + BOARD_T + PARTS_H)
    battery = box(BAT_CX - BAT_L / 2, BAT_CY - BAT_WID / 2, BAT_Z0,
                  BAT_CX + BAT_L / 2, BAT_CY + BAT_WID / 2, BAT_Z0 + BAT_T)
    conn = box(-15.25, -PANEL_H / 2, FRONT_T + PANEL_T, 16.25, -PANEL_H / 2 + 9.6, FRONT_T + PANEL_T + CONN_T)
    holes = union([cyl_z(BX0 + bx, BY0 + by, BOARD_Z - 1, BOARD_Z + BOARD_T + 1, 1.1) for bx, by in BOARD_HOLES_LEFT])
    return {"패널": panel, "EN04 판 (핀이 0.2mm 누름)": board - holes, "EN04 부품": parts_top,
            "배터리": battery, "FPC 연결 부품": conn}


# 무게 중심 어림 (설계 좌표). 패널 45g, EN04 12g, 배터리 28g, 자석 16g, 나사와 테이프 6g, 앞틀, 뒷판은 부피의 85% 가정.
# 배터리와 보드 때문에 가운데보다 아래, 배터리 쪽에 있다
COM = (4.0, -8.5, 9.0)


def margins(portrait, foot):
    """넘어지지 않는 여유: 무게 중심(COM)에서 받치는 삼각형 변까지 가장 짧은 거리."""
    R = np.array(standing(portrait), float)
    com = R[:, :3] @ np.array(COM) + R[:, 3]
    half = (H if portrait else W) / 2
    lat = CY if portrait else 0.0
    tri = [np.array([lat - half, 0.0]), np.array([lat + half, 0.0]), foot]
    def dist(a, b, p):
        e = b - a
        nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        return abs(np.dot(p - a, nrm))
    return min(dist(tri[i], tri[(i + 1) % 3], com[:2]) for i in range(3))


def main():
    stop = stop_angle()
    assert abs(stop - stop_angle(portrait=True)) < 0.01, "가로, 세로 편 각도가 다름 (돌림판 자리 확인)"
    frame, plate, cap = front_frame(), back_plate(), button_cap()
    lg, tt = leg(stop), turntable(stop)
    sup = bridge_supports()

    def phys(m):            # 설계 좌표(거울상) → 실제 공간
        return m.mirror((1, 0, 0))

    parts = {
        "s1_front_frame": phys(frame),                                 # 앞면이 바닥
        "s2_back_plate": phys(plate + sup).rotate((0, 180, 0)),        # 바깥면이 바닥. 받침은 뽑은 뒤 떼어 냄
        "s3_leg": lg.rotate((180, 0, 0)),                              # 바깥면이 바닥
        "s4_button_cap_x3": union([cap.translate((i * 10.0, 0, 0)) for i in range(3)]),
        "s5_turntable": tt + mag_support(),                            # 자석 넣는 면이 바닥. 자석 홈 받침은 떼어 냄
        "s0_test_bottom_left": phys(frame ^ box(-W / 2 - 1, Y_BOT - 1, -1, -10, Y_BOT + 14, FRAME_D + 1)),
        # 뒷판 돌림판 자리만 떼어 낸 시험 조각: 천장(지름 30.7 허공 다리) 처짐, 경첩, 멈춤, 딸깍을 먼저 본다
        "s6_test_turntable": phys((plate + sup) ^ box(SPOT[0] - 20, SPOT[1] - 20, 0, SPOT[0] + 24, SPOT[1] + 20,
                                              DEPTH + 1)).rotate((0, 180, 0)),
    }
    for name, m in parts.items():
        m = to_bed(m)
        print(check(m, name))
        save_stl(m, OUT / f"{name}.stl")

    print(f"\n바깥 크기 {W:.1f} × {H:.1f} × {DEPTH:.2f} mm, 돌림판 자리 {SPOT[0]:.1f}, {SPOT[1]:.1f}, "
          f"다리 멈춤 {stop:.1f}°, 핀 길이 {2 * TT_R - 1:.0f} mm")
    print("\n[간섭 검사] 0이면 겹치지 않음 (mm³)")
    print("  앞틀 × 뒷판:", round(overlap_volume(frame, plate), 3))
    for name, d in dummies().items():
        print(f"  {name} × 앞틀: {round(overlap_volume(d, frame), 3)}, × 뒷판: {round(overlap_volume(d, plate), 3)}")
    inner_bits = plate_solid() ^ box(-W, -H, 0, W, H, FRAME_D)   # 뒷판 안쪽으로 나온 울타리, 핀, 턱
    print("  자석 홈 × 울타리, 핀, 턱:", round(overlap_volume(mag_holes(), inner_bits), 3))
    parts_1mm = box(BX0 + 4, BY0 - 0.5, BOARD_Z + BOARD_T - 1, BX0 + BOARD_W - 4, BY0 + BOARD_H - 4,
                    BOARD_Z + BOARD_T + PARTS_H + 1)
    print("  EN04 부품을 1mm 키운 상자 × 뒷판 (핀 빼고):",
          round(overlap_volume(parts_1mm, plate - box(BX0, BY0, 0, BX0 + 6, BY0 + BOARD_H, FRAME_D)), 3))
    stowed, disc = lg.transform(tt_place(DIR_STOW)), tt.transform(tt_place(DIR_STOW))
    print("  떼어 내는 받침 × 뒷판:", round(overlap_volume(sup, plate), 3),
          ", 받침과 판 사이 가장 좁은 틈:", round(sup.min_gap(plate, 3.0), 2))
    ms = mag_support()
    print("  자석 홈 받침 × 돌림판:", round(overlap_volume(ms, tt), 3), ", 가장 좁은 틈:", round(ms.min_gap(tt, 3.0), 2))
    print("  접은 다리 × 뒷판:", round(overlap_volume(stowed, plate), 3), ", 돌림판 × 뒷판:", round(overlap_volume(disc, plate), 3))
    rows = [(a, round(overlap_volume(lg.transform(tt_place(DIR_STOW, a)), disc), 3))
            for a in (0, 15, 30, 40, round(stop - 1, 1), round(stop + 2, 1), round(stop + 5, 1))]
    print("  편 각도별 다리 × 돌림판 (각도, mm³):", rows)
    rows = [(a, round(overlap_volume(lg.transform(tt_place(DIR_STOW, a)), plate), 3)) for a in (5, 15, 30, 40, round(stop, 1))]
    print("  편 각도별 다리 × 뒷판 (각도, mm³):", rows)
    t = math.radians(stop)
    face = [(x * math.cos(t) - (z + AX_D) * math.sin(t)) for x, z in tail_cs(stop).to_polygons()[0]
            if abs(x * math.sin(t) + (z + AX_D) * math.cos(t) + STOP_DEPTH) < 1e-6]
    print(f"  멈춤면이 바닥에 닿는 곳: 축에서 {STOP_RELIEF:.1f}~{-min(face):.1f} mm (꼬리 길이 {tail_reach(stop):.1f})")
    parts_top = BOARD_Z + BOARD_T + PARTS_H
    print(f"  보드 부품 끝 → 뒷판 안쪽: {FRAME_D - parts_top:.2f} mm, 연결 부품 → 보드: {BOARD_Z - FRONT_T - PANEL_T - CONN_T:.2f} mm")

    print("\n[세워 보기] 다리를 편 채 돌림판을 돌려 세움")
    device = frame + plate
    for portrait in (False, True):
        R = np.array(standing(portrait), float)
        deg = DIR_PORT if portrait else DIR_LAND
        place = tt_place(deg, stop)
        lw = lg.transform(np.vstack([np.hstack([R[:, :3] @ place[:, :3], (R[:, :3] @ place[:, 3] + R[:, 3])[:, None]])]))
        disc_w = tt.transform(np.hstack([R[:, :3] @ tt_place(deg)[:, :3], (R[:, :3] @ tt_place(deg)[:, 3] + R[:, 3])[:, None]]))
        dev_w = device.transform(R)
        foot = tip_center(stop, portrait)[:2]
        print(f"  {'세로' if portrait else '가로'}: 기기 가장 낮은 곳 {dev_w.bounding_box()[2]:.2f}, "
              f"다리 가장 낮은 곳 {lw.bounding_box()[2]:.2f}, 다리 × 기기 {overlap_volume(lw, dev_w):.3f}, "
              f"다리 × 돌림판 {overlap_volume(lw, disc_w):.3f}, 돌림판 × 기기 {overlap_volume(disc_w, dev_w):.3f}, "
              f"발이 아래 변 뒤로 {foot[1]:.1f} mm, 넘어지지 않는 여유 {margins(portrait, foot):.1f} mm")


if __name__ == "__main__":
    main()
