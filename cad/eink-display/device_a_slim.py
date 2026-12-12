"""기기 A 얇은 판: 테두리와 두께를 줄인 판 + 자석으로 붙였다 떼는 받침.

기존 판(device_a.py)과 달라진 점
- 바깥 크기 186 × 128 × 18 → 175.4 × 119.4 × 16.2. 케이스가 패널보다 한쪽 2.6mm(여유 0.4 + 벽 2.2)만 크다.
  아래쪽만 패널 선(FPC)이 꺾여 나갈 3mm를 더 둔다.
- 접는 다리와 다리 칸을 없애고, 뒷면 한 자리에 자석으로 붙는 받침(s3_stand)을 따로 둔다.
  받침 자리는 가로로 세울 때 아래 변과 세로로 세울 때 아래 변(보드 쪽 변) 양쪽에서 똑같이 60mm라서,
  받침을 90° 돌려 붙이면 가로, 세로 모두 같은 20°로 선다. 자석끼리 붙는다 (철판 없음).
- 자석은 실물 두께 2.5mm. 뒷판 = 자석 2.5 + 바깥 막 0.5 = 3.0mm.
- 보드 부품 끝과 뒷판 사이 여유 1.0mm, 보드 밑 연결 부품(2.1mm)과 보드 사이 여유 0.9mm.
- 패널 옆에 턱이 없어 보드를 앞틀 기둥에 나사로 고정할 수 없다. 뒷판의 핀 두 개가 보드 왼쪽 두 구멍에 들어가 잡는다.
- 뒷판 나사 기둥은 패널 뒤 벽에 붙은 까치발 모양 (서포트 없이 뽑힌다).

설계 좌표: 기존 판과 같다. 앞에서 봤을 때 X 오른쪽, Y 위, Z 뒤쪽. 앞면이 Z=0, 뒷면이 Z=DEPTH.
원점은 패널 가운데 (케이스 가운데는 Y로 CY만큼 아래). 실제 공간의 거울상이라 STL로 저장할 때 X를 뒤집는다.

실행: python device_a_slim.py  →  stl/device-a-slim/*.stl
"""
import math
from pathlib import Path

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

# ───────────── 받침 ─────────────
SPOT_D = 60.0                                  # 두 아래 변에서 받침 가운데까지
SPOT = (-W / 2 + SPOT_D, Y_BOT + SPOT_D)       # (-27.7, -1.2)
SPOT_MAG_R = 16.0                              # 자석 4개를 대각선에 (90° 돌려도 겹친다)
SPOT_MAGS = [(sx * SPOT_MAG_R / math.sqrt(2), sy * SPOT_MAG_R / math.sqrt(2))
             for sx in (-1, 1) for sy in (-1, 1)]
STAND_R = 28.0                                 # 받침 판 지름 56
STAND_T = 3.5                                  # 판 두께 (기기 쪽 막 0.5 + 자석 홈 3.0, 자석은 뒤에서 넣음)
TILT = 20.0                                    # 뒤로 기우는 각도
FOOT_BACK, FOOT_R = 45.0, 3.0                  # 발 가운데: 기기 뒤 모서리에서 45mm 뒤, 반지름 3
FIN_W = 12.0
FIN_TOP_V, FIN_BOT_V = -8.0, -26.0             # 지느러미가 판에 붙는 범위 (받침 가운데 기준)


# ═════════════ 앞틀 ═════════════
def cavity_cs(shrink=0.0):
    """앞틀 안쪽 (옆, 위는 패널 자리와 같고 아래는 FPC 자리만큼 더 내려감)."""
    return rrect(2 * (IN_X - shrink), IN_TOP - IN_BOT - 2 * shrink, 0.8, 0, (IN_TOP + IN_BOT) / 2)


def screw_posts():
    """패널 뒤 벽에 붙은 까치발 기둥. 아랫면은 벽 쪽에서 45°로 올라와 서포트가 필요 없다."""
    wall_ring = extrude(rrect(W, H, CORNER_R, 0, CY), RIM_TOP, RIM_TOP + 0.01) - extrude(cavity_cs(), RIM_TOP - 1, RIM_TOP + 1)
    posts = []
    for x, y in SCREW_POS:
        z1 = RIM_TOP + CORBEL_H
        foot = wall_ring ^ cyl_z(x, y, RIM_TOP - 1, RIM_TOP + 1, POST_R + 3.0)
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
        cs = roofed_rect(w_ + 0.4, h_ + 0.4, up=(0, 1), cx=BX0 + bx, cy=top + dz)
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
    """자석 홈 (안쪽에서 열림, 바깥에 0.5mm 막): 문 자석 6 + 받침 자리 4."""
    sx, sy = SPOT
    return union([cyl_z(x, y, FRAME_D - 1.6, DEPTH - MAG_SKIN, MAG_D / 2 + MAG_CLR)
                  for x, y in MAG_POS + [(sx + u, sy + v) for u, v in SPOT_MAGS]])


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
    return plate + fence


def back_plate():
    cuts = [mag_holes()]
    # USB-C 플러그 몸통 윗단(앞틀 끝보다 0.2mm 높음)이 지나가게 안쪽 면을 0.6mm 판다
    cuts.append(box(BX0 + USB_BX - USB_W / 2, Y_BOT - 1, FRAME_D - EPS,
                    BX0 + USB_BX + USB_W / 2, IN_BOT + 2, FRAME_D + 0.6))
    for x, y in SCREW_POS:
        cuts.append(cyl_z(x, y, FRAME_D - 2, DEPTH + EPS, SCREW_D / 2))
        cuts.append(cyl_z(x, y, DEPTH - HEAD_DEPTH, DEPTH + EPS, HEAD_D / 2))
    return plate_solid() - union(cuts)


# ═════════════ 받침 (자기 좌표: u 옆, v 위, n 기기에서 멀어지는 쪽. 기기에 닿는 면 n=0) ═════════════
def foot_center():
    """발 가운데의 받침 좌표 (v, n). 기기는 뒷판 아래 모따기 끝(뒷면에서 1mm 앞)으로 탁자에 선다."""
    s, c = math.sin(math.radians(TILT)), math.cos(math.radians(TILT))
    y, z = FOOT_BACK, FOOT_R
    a = y * s + z * c                 # 뒷면을 따라 아래 변에서 잰 거리
    n = y * c - z * s - EDGE_CHAMFER  # 뒷면에서 바깥으로 잰 거리
    return a - SPOT_D, n


def stand():
    plate = cyl_z(0, 0, 0, STAND_T, STAND_R)
    fv, fn = foot_center()
    fin_cs = (poly([(FIN_BOT_V, STAND_T - 0.5), (FIN_TOP_V, STAND_T - 0.5), (fv, fn)])   # 반시계 방향
              + circle(FOOT_R, fv, fn))
    fin = along_x(fin_cs.hull(), -FIN_W / 2, FIN_W / 2)
    body = plate + fin
    # 기기 쪽 면에 0.5mm 막을 남기고 뒤에서 넣는다. 붙어 있을 때 기기 자석이 받침 자석을 막 쪽으로 당긴다
    pockets = union([cyl_z(u, v, MAG_SKIN, STAND_T + EPS, MAG_D / 2 + MAG_CLR) for u, v in SPOT_MAGS])
    return body - pockets


def stand_on(portrait):
    """받침 좌표 → 설계 좌표. 가로: v가 +Y. 세로: 보드 쪽 변(-X)이 아래라 v가 +X."""
    sx, sy = SPOT
    if portrait:
        rows = [[0, 1, 0, sx], [-1, 0, 0, sy], [0, 0, 1, DEPTH]]
    else:
        rows = [[1, 0, 0, sx], [0, 1, 0, sy], [0, 0, 1, DEPTH]]
    return rows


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


def margins(portrait, dev_world_rows, stand_world_rows, st):
    """넘어지지 않는 여유: 무게 중심(기기 가운데)에서 받치는 삼각형 변까지 가장 짧은 거리."""
    import numpy as np
    R = np.array(dev_world_rows, float)
    com = R[:, :3] @ np.array([0, CY, DEPTH / 2]) + R[:, 3]
    v = np.asarray(st.transform(np.array(stand_world_rows, float)).to_mesh().vert_properties)[:, :3]
    foot = v[v[:, 2] < v[:, 2].min() + 0.3][:, :2].mean(0)
    half = (H if portrait else W) / 2
    lat = CY if portrait else 0.0
    tri = [np.array([lat - half, 0.0]), np.array([lat + half, 0.0]), foot]
    def dist(a, b, p):
        e = b - a
        nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        return abs(np.dot(p - a, nrm))
    return foot, min(dist(tri[i], tri[(i + 1) % 3], com[:2]) for i in range(3))


def main():
    frame, plate, st, cap = front_frame(), back_plate(), stand(), button_cap()

    def phys(m):            # 설계 좌표(거울상) → 실제 공간
        return m.mirror((1, 0, 0))

    parts = {
        "s1_front_frame": phys(frame),                                 # 앞면이 바닥
        "s2_back_plate": phys(plate).rotate((0, 180, 0)),              # 바깥면이 바닥
        "s3_stand": st,                                                # 기기에 닿는 면이 바닥
        "s4_button_cap_x3": union([cap.translate((i * 10.0, 0, 0)) for i in range(3)]),
        "s0_test_bottom_left": phys(frame ^ box(-W / 2 - 1, Y_BOT - 1, -1, -10, Y_BOT + 14, FRAME_D + 1)),
    }
    for name, m in parts.items():
        m = to_bed(m)
        print(check(m, name))
        save_stl(m, OUT / f"{name}.stl")

    print(f"\n바깥 크기 {W:.1f} × {H:.1f} × {DEPTH:.2f} mm, 받침 자리 {SPOT[0]:.1f}, {SPOT[1]:.1f}")
    print("\n[간섭 검사] 0이면 겹치지 않음 (mm³)")
    print("  앞틀 × 뒷판:", round(overlap_volume(frame, plate), 3))
    for name, d in dummies().items():
        print(f"  {name} × 앞틀: {round(overlap_volume(d, frame), 3)}, × 뒷판: {round(overlap_volume(d, plate), 3)}")
    inner_bits = plate_solid() ^ box(-W, -H, 0, W, H, FRAME_D)   # 뒷판 안쪽으로 나온 울타리, 핀, 턱
    print("  자석 홈 × 울타리, 핀, 턱:", round(overlap_volume(mag_holes(), inner_bits), 3))
    parts_top = BOARD_Z + BOARD_T + PARTS_H
    print(f"  보드 부품 끝 → 뒷판 안쪽: {FRAME_D - parts_top:.2f} mm, 연결 부품 → 보드: {BOARD_Z - FRONT_T - PANEL_T - CONN_T:.2f} mm")

    print("\n[세워 보기]")
    device = frame + plate
    for portrait in (False, True):
        dev_rows = standing(portrait)
        import numpy as np
        on = np.array(stand_on(portrait), float)
        dr = np.array(dev_rows, float)
        st_rows = np.hstack([dr[:, :3] @ on[:, :3], (dr[:, :3] @ on[:, 3] + dr[:, 3])[:, None]])
        dev_w = device.transform(dr)
        st_w = st.transform(st_rows)
        foot, m = margins(portrait, dev_rows, st_rows, st)
        print(f"  {'세로' if portrait else '가로'}: 기기 가장 낮은 곳 {dev_w.bounding_box()[2]:.2f}, "
              f"받침 가장 낮은 곳 {st_w.bounding_box()[2]:.2f}, 받침 × 기기 겹침 {overlap_volume(dev_w, st_w):.3f}, "
              f"발 위치 {foot.round(1)}, 넘어지지 않는 여유 {m:.1f} mm")


if __name__ == "__main__":
    main()
