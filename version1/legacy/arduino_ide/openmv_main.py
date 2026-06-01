import sensor
import image
import time
from pyb import UART, LED

# ============================================================
# OpenMV node detector for TDPS track
#
# Detect only:
#   - T junction
#   - Cross junction
#   - Arc + straight intersection
#
# Ignore:
#   - normal bend / curve
#   - plain 90-degree corner
#
# UART output:
#   $E,START#
#   $E,FINISH#
#   $C,HH:MM:SS#
#   $N,idx,conf#
# ============================================================

UART_PORT = 3
UART_BAUD = 115200

# -----------------------------
# Camera / debug config
# -----------------------------
USE_QVGA = False                  # False=QQVGA 160x120, faster
ENABLE_GREEN_START_DETECTION = True
ENABLE_STATUS_LED = False
ENABLE_DEBUG_DRAW = True          # 调试开，正式跑车建议关
ENABLE_USB_DEBUG_PRINT = True

# -----------------------------
# Color thresholds (LAB)
# -----------------------------
GREEN_THRESH = (20, 95, -80, -15, -10, 80)
RED_THRESH   = (15, 95,  18, 80,   8, 80)

GREEN_PIXELS_MIN = 700
GREEN_AREA_MIN   = 500
RED_PIXELS_MIN   = 700
RED_AREA_MIN     = 500

# -----------------------------
# Node detection params
# -----------------------------
NODE_MAX_INDEX = 12
NODE_STABLE_FRAMES = 3
NODE_CLEAR_FRAMES = 2
NODE_COOLDOWN_MS = 900
NODE_LIGHT_JUMP_TH = 18
NODE_LIGHT_HOLD_MS = 500
LUMA_SAMPLE_STEP = 8

BLACK_LUMA_MAX = 56

GRID_COLS = 7
GRID_ROWS = 7
CELL_DARK_RATIO_TH = 0.18
CELL_SAMPLE_STEP = 3

CLOCK_PERIOD_MS = 1000

led_red = LED(1)
led_green = LED(2)
led_blue = LED(3)

uart = UART(UART_PORT, UART_BAUD, timeout_char=20)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA if not USE_QVGA else sensor.QVGA)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

sensor.set_auto_exposure(True)
sensor.skip_frames(time=800)

try:
    exp_us = sensor.get_exposure_us()
    sensor.set_auto_exposure(False, exposure_us=exp_us)
except Exception:
    sensor.set_auto_exposure(False)

sensor.skip_frames(time=500)
clock = time.clock()

IMG_W = sensor.width()
IMG_H = sensor.height()

# 只分析中下区域，减少远处曲线干扰
SCAN_ROI = (0, int(IMG_H * 0.18), IMG_W, int(IMG_H * 0.72))

node_index = 0
node_stable = 0
node_clear = 0
node_wait_clear = False
node_block_until_ms = 0

start_seen_green = False
start_sent = False
green_lost_count = 0

finish_sent = False
finish_stable = 0

last_clock_ms = 0
last_roi_luma = -1
node_light_block_until_ms = 0

last_candidate = False
last_conf = 0
last_grid = None
last_geom = None


# ============================================================
# Utility
# ============================================================
def clamp_u8(v):
    if v < 0:
        return 0
    if v > 99:
        return 99
    return int(v)


def send_frame(frame):
    uart.write(frame)
    usb_debug("UART TX: %s" % frame)


def usb_debug(msg):
    if ENABLE_USB_DEBUG_PRINT:
        print(msg)


usb_debug("OpenMV boot OK, UART=%d baud=%d" % (UART_PORT, UART_BAUD))


def send_event(name):
    usb_debug("EVENT: %s" % name)
    send_frame("$E,%s#" % name)


def send_clock():
    t = time.localtime()
    hh = int(t[3]) % 24
    mm = int(t[4]) % 60
    ss = int(t[5]) % 60
    send_frame("$C,%02d:%02d:%02d#" % (hh, mm, ss))


def send_node(idx, conf):
    usb_debug("NODE ACCEPTED: idx=%d conf=%d" % (idx, clamp_u8(conf)))
    send_frame("$N,%d,%d#" % (idx, clamp_u8(conf)))


def largest_blob_or_none(blobs):
    if not blobs:
        return None
    best = blobs[0]
    best_pixels = best.pixels()
    for b in blobs:
        p = b.pixels()
        if p > best_pixels:
            best = b
            best_pixels = p
    return best


def detect_color_blob(img, threshold, pix_min, area_min):
    blobs = img.find_blobs([threshold], pixels_threshold=pix_min, area_threshold=area_min, merge=True)
    return largest_blob_or_none(blobs)


def luma_of_pixel(p):
    if isinstance(p, tuple):
        if len(p) >= 3:
            r = int(p[0])
            g = int(p[1])
            b = int(p[2])
            return (30 * r + 59 * g + 11 * b) // 100
    try:
        v = int(p)
        if v > 255:
            r = ((v >> 11) & 0x1F) * 255 // 31
            g = ((v >> 5) & 0x3F) * 255 // 63
            b = (v & 0x1F) * 255 // 31
            return (30 * r + 59 * g + 11 * b) // 100
        return v
    except Exception:
        return 255


def dark_pixel(img, x, y):
    x = max(0, min(IMG_W - 1, int(x)))
    y = max(0, min(IMG_H - 1, int(y)))
    return luma_of_pixel(img.get_pixel(x, y)) <= BLACK_LUMA_MAX


def average_roi_luma(img, roi, step):
    rx, ry, rw, rh = roi
    total = 0
    count = 0

    yy = ry
    while yy < ry + rh:
        xx = rx
        while xx < rx + rw:
            total += luma_of_pixel(img.get_pixel(xx, yy))
            count += 1
            xx += step
        yy += step

    if count <= 0:
        return 255
    return total // count


def build_occupancy_grid(img, roi, cols, rows):
    rx, ry, rw, rh = roi
    cell_w = rw // cols
    cell_h = rh // rows

    grid = []
    ratios = []

    for r in range(rows):
        grow = []
        ratio_row = []
        for c in range(cols):
            x0 = rx + c * cell_w
            y0 = ry + r * cell_h

            if c == cols - 1:
                w = rx + rw - x0
            else:
                w = cell_w

            if r == rows - 1:
                h = ry + rh - y0
            else:
                h = cell_h

            dark_cnt = 0
            total_cnt = 0

            yy = y0
            while yy < y0 + h:
                xx = x0
                while xx < x0 + w:
                    total_cnt += 1
                    if dark_pixel(img, xx, yy):
                        dark_cnt += 1
                    xx += CELL_SAMPLE_STEP
                yy += CELL_SAMPLE_STEP

            ratio = 0.0
            if total_cnt > 0:
                ratio = float(dark_cnt) / float(total_cnt)

            occupied = 1 if ratio >= CELL_DARK_RATIO_TH else 0
            grow.append(occupied)
            ratio_row.append(ratio)

        grid.append(grow)
        ratios.append(ratio_row)

    return grid, ratios


def contiguous_groups(row):
    groups = []
    in_run = False
    start = 0
    for i in range(len(row)):
        if row[i]:
            if not in_run:
                start = i
                in_run = True
        else:
            if in_run:
                groups.append((start, i - 1))
                in_run = False
    if in_run:
        groups.append((start, len(row) - 1))
    return groups


def row_has_mid3(row):
    mid = len(row) // 2
    for k in (mid - 1, mid, mid + 1):
        if 0 <= k < len(row) and row[k]:
            return True
    return False


def row_center_of_mass(row):
    total = 0
    weighted = 0
    for i in range(len(row)):
        if row[i]:
            total += 1
            weighted += i
    if total == 0:
        return -1.0
    return float(weighted) / float(total)


# ============================================================
# Geometry-based node detector
# ============================================================
def detect_node_candidate(img):
    global last_grid, last_geom

    grid, ratios = build_occupancy_grid(img, SCAN_ROI, GRID_COLS, GRID_ROWS)

    # row 0 = top, row 6 = bottom
    r0 = grid[0]
    r1 = grid[1]
    r2 = grid[2]
    r3 = grid[3]
    r4 = grid[4]
    r5 = grid[5]
    r6 = grid[6]

    # 1) 底部进入通路
    bottom_entry = row_has_mid3(r6) or row_has_mid3(r5)

    # 2) 连通组数
    g6 = contiguous_groups(r6)
    g5 = contiguous_groups(r5)
    g4 = contiguous_groups(r4)
    g3 = contiguous_groups(r3)
    g2 = contiguous_groups(r2)
    g1 = contiguous_groups(r1)

    if len(g6) > 0 and len(g5) > 0:
        bottom_groups = min(len(g6), len(g5))
    else:
        bottom_groups = max(len(g6), len(g5))

    mid_groups = max(len(g4), len(g3))
    upper_groups = max(len(g2), len(g1))

    complexity_up = (mid_groups >= bottom_groups + 1) or (upper_groups >= bottom_groups + 1)

    # 3) 左右分支
    left_mid = r3[0] or r3[1] or r4[0] or r4[1]
    right_mid = r3[5] or r3[6] or r4[5] or r4[6]

    left_upper = r1[0] or r1[1] or r2[0] or r2[1]
    right_upper = r1[5] or r1[6] or r2[5] or r2[6]

    left_branch = left_mid or left_upper
    right_branch = right_mid or right_upper

    # 4) 中央主通路
    center_alive = (
        r3[2] or r3[3] or r3[4] or
        r4[2] or r4[3] or r4[4] or
        r5[2] or r5[3] or r5[4]
    )

    # 5) 节点候选条件放松
    # 只要底部有进入，中上部复杂化，且至少一侧出现分支
    normal_candidate = False
    if bottom_entry and complexity_up and (left_branch or right_branch):
        if center_alive or (mid_groups >= 2):
            normal_candidate = True

    # 6) 弯道漂移抑制
    c6 = row_center_of_mass(r6)
    c5 = row_center_of_mass(r5)
    c4 = row_center_of_mass(r4)

    drift_like = False
    if c6 >= 0 and c5 >= 0 and c4 >= 0:
        d1 = c5 - c6
        d2 = c4 - c5
        same_sign = ((d1 >= 0 and d2 >= 0) or (d1 <= 0 and d2 <= 0))
        one_side_only = (left_branch and not right_branch) or (right_branch and not left_branch)
        simple_structure = (mid_groups <= 1 and upper_groups <= 1)
        if same_sign and one_side_only and simple_structure:
            if abs(d1) >= 0.35 or abs(d2) >= 0.35:
                drift_like = True

    # 7) 单边普通弯道抑制
    bend_like = False
    one_side_only = (left_branch and not right_branch) or (right_branch and not left_branch)
    if one_side_only and (mid_groups <= 1) and (upper_groups <= 1):
        bend_like = True

    candidate = normal_candidate
    if bend_like or drift_like:
        candidate = False

    conf = 0
    if candidate:
        conf = 30
        if bottom_entry:
            conf += 12
        if center_alive:
            conf += 8
        if complexity_up:
            conf += 18
        if left_branch:
            conf += 10
        if right_branch:
            conf += 10
        conf = clamp_u8(conf)

    last_grid = grid
    last_geom = {
        "bottom_entry": bottom_entry,
        "center_alive": center_alive,
        "bottom_groups": bottom_groups,
        "mid_groups": mid_groups,
        "upper_groups": upper_groups,
        "complexity_up": complexity_up,
        "left_branch": left_branch,
        "right_branch": right_branch,
        "bend_like": bend_like,
        "drift_like": drift_like,
        "c6": c6,
        "c5": c5,
        "c4": c4,
        "candidate": candidate,
        "conf": conf,
        "ratios": ratios
    }

    return candidate, conf


# ============================================================
# Main loop
# ============================================================
while True:
    clock.tick()
    img = sensor.snapshot()
    now = time.ticks_ms()
    roi_luma = average_roi_luma(img, SCAN_ROI, LUMA_SAMPLE_STEP)

    if last_roi_luma >= 0:
        if abs(roi_luma - last_roi_luma) >= NODE_LIGHT_JUMP_TH:
            node_light_block_until_ms = time.ticks_add(now, NODE_LIGHT_HOLD_MS)
            node_stable = 0
            node_clear = 0

    last_roi_luma = roi_luma
    light_hold_active = time.ticks_diff(node_light_block_until_ms, now) > 0

    # current time for LoRa assembly
    if time.ticks_diff(now, last_clock_ms) >= CLOCK_PERIOD_MS:
        last_clock_ms = now
        send_clock()

    # Start/finish color events
    green_blob = None
    if ENABLE_GREEN_START_DETECTION:
        green_blob = detect_color_blob(img, GREEN_THRESH, GREEN_PIXELS_MIN, GREEN_AREA_MIN)
    red_blob = detect_color_blob(img, RED_THRESH, RED_PIXELS_MIN, RED_AREA_MIN)

    green_seen = (green_blob is not None)
    red_seen = (red_blob is not None)

    if ENABLE_GREEN_START_DETECTION:
        if green_seen and not start_sent:
            start_seen_green = True
            green_lost_count = 0
        elif start_seen_green and not start_sent:
            green_lost_count += 1
            if green_lost_count >= 2:
                send_event("START")
                start_sent = True

    if red_seen and not finish_sent:
        finish_stable += 1
        if finish_stable >= 2:
            send_event("FINISH")
            finish_sent = True
    else:
        finish_stable = 0

    # Node detection
    node_candidate, node_conf = detect_node_candidate(img)
    if light_hold_active:
        node_candidate = False
        node_conf = 0

    if node_wait_clear:
        if node_candidate:
            node_clear = 0
        else:
            node_clear += 1
            if node_clear >= NODE_CLEAR_FRAMES:
                node_wait_clear = False
                node_clear = 0
                node_stable = 0
    else:
        if time.ticks_diff(now, node_block_until_ms) >= 0:
            if node_candidate:
                node_stable += 1
                if node_stable >= NODE_STABLE_FRAMES and node_index < NODE_MAX_INDEX:
                    node_index += 1
                    if not start_sent:
                        send_event("START")
                        start_sent = True
                    send_node(node_index, node_conf)
                    node_block_until_ms = time.ticks_add(now, NODE_COOLDOWN_MS)
                    node_wait_clear = True
                    node_stable = 0
            else:
                node_stable = 0

    # Debug draw
    if ENABLE_DEBUG_DRAW:
        img.draw_rectangle(SCAN_ROI, color=(0, 180, 255))

        if green_blob:
            img.draw_rectangle(green_blob.rect(), color=(0, 255, 0))
        if red_blob:
            img.draw_rectangle(red_blob.rect(), color=(255, 0, 0))

        rx, ry, rw, rh = SCAN_ROI
        cw = rw // GRID_COLS
        ch = rh // GRID_ROWS

        for c in range(1, GRID_COLS):
            x = rx + c * cw
            img.draw_line(x, ry, x, ry + rh, color=(60, 60, 60))
        for r in range(1, GRID_ROWS):
            y = ry + r * ch
            img.draw_line(rx, y, rx + rw, y, color=(60, 60, 60))

        if last_grid is not None:
            for r in range(GRID_ROWS):
                for c in range(GRID_COLS):
                    if last_grid[r][c]:
                        x0 = rx + c * cw
                        y0 = ry + r * ch
                        img.draw_rectangle(x0, y0, cw, ch, color=(255, 255, 0))

        img.draw_string(2, 2, "FPS:%d" % int(clock.fps()), color=(255, 255, 255))
        img.draw_string(2, 16, "N:%d C:%d" % (node_index, node_conf), color=(255, 255, 255))

        if last_geom:
            img.draw_string(2, 30, "BE:%d CE:%d" % (
                1 if last_geom["bottom_entry"] else 0,
                1 if last_geom["center_alive"] else 0
            ), color=(255, 255, 255))

            img.draw_string(2, 44, "BG:%d MG:%d UG:%d" % (
                last_geom["bottom_groups"],
                last_geom["mid_groups"],
                last_geom["upper_groups"]
            ), color=(255, 255, 255))

            img.draw_string(2, 58, "L:%d R:%d" % (
                1 if last_geom["left_branch"] else 0,
                1 if last_geom["right_branch"] else 0
            ), color=(255, 255, 255))

            img.draw_string(2, 72, "B:%d D:%d N:%d" % (
                1 if last_geom["bend_like"] else 0,
                1 if last_geom["drift_like"] else 0,
                1 if last_geom["candidate"] else 0
            ), color=(255, 255, 255))

        img.draw_string(2, 86, "L:%d H:%d" % (
            int(roi_luma),
            1 if light_hold_active else 0
        ), color=(255, 255, 255))
    else:
        usb_debug("fps=%.1f node=%d conf=%d idx=%d" % (
            clock.fps(),
            1 if node_candidate else 0,
            node_conf,
            node_index
        ))

    # LED status
    if ENABLE_STATUS_LED:
        if (now // 500) % 2 == 0:
            led_red.on()
        else:
            led_red.off()

        if node_candidate:
            led_green.on()
        else:
            led_green.off()

        if finish_sent:
            led_blue.on()
        else:
            led_blue.off()
    else:
        led_red.off()
        led_green.off()
        led_blue.off()
