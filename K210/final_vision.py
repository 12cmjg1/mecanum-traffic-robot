# MaixPy v1 / K210. UART1 TX -> C10B USART3 RX (PC11), common GND.
import sensor, time, lcd, struct
import gc
import sys
from fpioa_manager import fm
from machine import UART

SIGN_CROSSWALK = 1
SIGN_DETOUR = 2
SIGN_SNAKE = 3
SIGN_SPEED_SLOW = 4
SIGN_LEFT = 5
SIGN_RIGHT = 6
SIGN_LANE_LEFT = 7
SIGN_PARK = 8
SIGN_SPEED_NORMAL = 9
SIGN_STOP = 10
SIGN_STRAIGHT = 11
SIGN_YIELD = 12

LIGHT_NONE = 0
LIGHT_RED = 1
LIGHT_YELLOW = 2
LIGHT_GREEN = 3

BLACK = [(0, 32, -128, 127, -128, 127)]
RED = [(20, 80, 30, 127, 5, 127)]
YELLOW = [(35, 95, -20, 40, 25, 127)]
GREEN = [(20, 85, -100, -15, -20, 80)]
ROAD_BOTTOM_HEIGHT = 55
ROAD_BLACK = [(0, 42, -128, 127, -128, 127)]
BLACK_CANDIDATE_L_MAX = 42
BLACK_CANDIDATE_MIN_PIXELS = 60
LINE_DARK_MAX = 105
LINE_MIN_CONTRAST = 22
LINE_MIN_WIDTH = 4
LINE_MAX_WIDTH = 34
LINE_SAMPLE_STEP = 2
LINE_FIT_ERROR = 4
RECT_EDGE_ERROR = 4.0
RECT_MIN_COVERAGE = 0.75
RECT_MIN_ASPECT = 4.0
PARALLEL_SUPPORT_RATIO = 0.60
LEFT_ROI = (0, 240 - ROAD_BOTTOM_HEIGHT, 160, ROAD_BOTTOM_HEIGHT)
RIGHT_ROI = (160, 240 - ROAD_BOTTOM_HEIGHT, 160, ROAD_BOTTOM_HEIGHT)
LIGHT_ROI = (220, 15, 90, 110)
SIGN_REGION_HEIGHT = 120  # Adjustable, capped at the lower half of QVGA.
SIGN_ROI = (0, 240 - min(120, max(1, SIGN_REGION_HEIGHT)),
            320, min(120, max(1, SIGN_REGION_HEIGHT)))
SIGN_SCAN_PADDING = 44
SIGN_DARK_LEVELS = (37, 48)
SIGN_MAX_ERRORS = 58
SIGN_MIN_MARGIN = 9
SIGN_MIN_CONTRAST = 45
SIGN_MIN_SIZE = 20
SIGN_MAX_SIZE = 130
BIT_COUNTS = (0, 1, 1, 2, 1, 2, 2, 3, 1, 2, 2, 3, 2, 3, 3, 4)
# BEGIN SIGN PATTERNS
SIGN_PATTERNS = (
    (5, (
        (0x0BD0, 0x0FF0, 0x1FF8, 0x7FFE, 0x7FFE, 0xFFFF, 0x79FE, 0xF3FF, 0xF01F, 0xF00F, 0xF3CF, 0xF9EF, 0xFFEF, 0xFFEF, 0x7FEE, 0xFFEE),
        (0x03C0, 0x1FF8, 0x1FF8, 0x1FF8, 0x7FFE, 0x7DFE, 0x79FE, 0x701E, 0x700E, 0x73CE, 0xF9CF, 0xFFCF, 0xFFCF, 0x7FCE, 0x7FEE, 0x7FEE),
        (0x07E0, 0x07E0, 0x0FF0, 0x3FFC, 0x3DFC, 0x39FC, 0x383C, 0x701E, 0x7BCE, 0x79CE, 0x7DCE, 0x7FCE, 0x7FCE, 0x7FCE, 0x7FCE, 0x7FEE),
        (0x0068, 0x01F8, 0x07FC, 0x0FFE, 0x0FFF, 0x3EFE, 0x3DFF, 0x381F, 0x700F, 0x73CF, 0x79CF, 0x79CF, 0x7FCF, 0x7FCF, 0x7FCE, 0x7FCF),
        (0x1600, 0x1F80, 0x3FE0, 0x7FF0, 0xFFF0, 0x79FC, 0xF3FC, 0xF03C, 0xF01E, 0xF3CE, 0xF9CE, 0xFFEE, 0xFFEE, 0xFFEE, 0x7FE6, 0xFFE6),
        (0x0280, 0x07F0, 0x1FF8, 0x0FF8, 0x1FFC, 0x3EFC, 0x3CFE, 0x380E, 0x780E, 0x7CE6, 0x7CE7, 0x7FE7, 0x7FE7, 0x7FE7, 0x7FE6, 0x7FE6),
        (0x0140, 0x0FE0, 0x1FF8, 0x1FF0, 0x3FF8, 0x3BFC, 0x77FC, 0x603C, 0x601E, 0x779E, 0xF39E, 0xFF9E, 0xFFDE, 0xFFDE, 0x7FCE, 0x7FCE),
        (0x0400, 0x07F0, 0x2FF8, 0x1FFC, 0x7FFC, 0x3E7C, 0x7CFE, 0x783E, 0x780E, 0x7C06, 0x7CF7, 0x7F77, 0x7FF7, 0x7FF7, 0x7FF7, 0xFFF6),
        (0x0020, 0x0FE0, 0x1FF4, 0x3FF8, 0x3FFE, 0x3FFC, 0x73FE, 0x743E, 0x601E, 0x609E, 0xF79E, 0xF39E, 0xFF9E, 0xFF9E, 0xFF9E, 0x7F9F),
    )),
    (6, (
        (0x0420, 0x17E8, 0x3FFC, 0x7FFE, 0x3E3C, 0xFF9F, 0x781E, 0x733E, 0x727E, 0x73FE, 0xF3FF, 0x33FC, 0x7FFE, 0x3FFC, 0x17E8, 0x0420),
        (0x0420, 0x17E8, 0x3FFC, 0x7E7E, 0x3F3C, 0xF81F, 0x731E, 0x727E, 0x73FE, 0x73FE, 0xF3FF, 0x3FFC, 0x7FFA, 0x3FF4, 0x17E8, 0x0420),
        (0x0400, 0x1FF8, 0x1FFC, 0x7F3E, 0x381C, 0xF33E, 0x737F, 0x73FE, 0x73FE, 0x73FF, 0xFFFE, 0x3FFC, 0x5FFA, 0x2FF4, 0x17C8, 0x0460),
        (0x0000, 0x03F8, 0x0FFC, 0x3F7E, 0x3F1E, 0x381E, 0x733E, 0x76FE, 0x77FF, 0x77FE, 0x77FC, 0x7FF8, 0x7FF4, 0x3FE8, 0x0F80, 0x0880),
        (0x0800, 0x3FC0, 0x3FF8, 0x7EFC, 0x7F3C, 0x781C, 0x799E, 0x793E, 0xF9FE, 0x79FE, 0x39FE, 0x1FFE, 0x2FFE, 0x17FC, 0x01F4, 0x0110),
        (0x0400, 0x0FF0, 0x1FFC, 0x3FBE, 0x3C1E, 0xF80F, 0x799E, 0x79FE, 0x79FE, 0x79FE, 0xBBFE, 0x3FFE, 0x1FFC, 0x2FF8, 0x03E0, 0x0620),
        (0x0020, 0x0FF0, 0x3FF8, 0x3C7C, 0x3E3C, 0xF03E, 0x767E, 0x77FE, 0x77FE, 0x77FE, 0x77FD, 0x7FFC, 0x3FF8, 0x1FF4, 0x07C0, 0x0440),
        (0x0840, 0x2FE0, 0x5FF0, 0x3FF8, 0xFF9E, 0x780E, 0x798F, 0x799E, 0xF9FE, 0x79FE, 0x39FE, 0x5FFF, 0x3FFC, 0x17FA, 0x0BF0, 0x0210),
        (0x0210, 0x0FF4, 0x0FFA, 0x1FFC, 0x7E3F, 0x783E, 0xF07E, 0x76FE, 0x67FF, 0x67FC, 0x67FC, 0xEFFA, 0x3FFC, 0x5FE8, 0x2FD0, 0x0800),
    )),
    (10, (
        (0x0000, 0x0FF0, 0x1FF8, 0x3FFC, 0x7F7E, 0x777E, 0x75FE, 0x65DE, 0x649E, 0x700E, 0x722E, 0x777E, 0x367C, 0x1FF8, 0x0FF0, 0x0000),
        (0x0000, 0x0FF0, 0x3FFC, 0x3FFC, 0x7B7E, 0x741E, 0x743F, 0x643E, 0x740E, 0x722E, 0x777E, 0x377C, 0x1678, 0x3FFC, 0x0FF0, 0x0000),
        (0x03C0, 0x0FF0, 0x1FF8, 0x3B7C, 0x381C, 0x343C, 0x643E, 0x741E, 0x722E, 0x777E, 0x777E, 0x367C, 0x1FF8, 0x0FF0, 0x0FF0, 0x0000),
        (0x0000, 0x03F0, 0x07FC, 0x0FFE, 0x1B7E, 0x381E, 0x343E, 0x643E, 0x601E, 0x701E, 0x77FE, 0x6EFC, 0x2EF8, 0x1FF0, 0x1FE0, 0x0000),
        (0x0000, 0x0FC0, 0x3FE0, 0x7FF0, 0x7278, 0x741C, 0x643C, 0x663E, 0x740E, 0x740E, 0x73BE, 0x3BBE, 0x1B3C, 0x0FF8, 0x07F8, 0x0000),
        (0x0000, 0x07F0, 0x1FF8, 0x3FF8, 0x3DBC, 0x3B8E, 0x329E, 0xF1DE, 0x790E, 0x7A0E, 0xBBBE, 0x333F, 0x1FFC, 0x0FF8, 0x17F0, 0x0000),
        (0x0000, 0x0FE0, 0x1FF8, 0x1FFC, 0x36BC, 0x71FC, 0x69FC, 0x6B9F, 0x68DE, 0x683E, 0x6EFD, 0xEEFE, 0x2FF8, 0x1FF0, 0x0FE0, 0x0010),
        (0x0000, 0x07C0, 0x5FF0, 0x3FFC, 0x3DBC, 0x7A3E, 0xF36E, 0x722E, 0x7A3E, 0x7AE6, 0xBB86, 0x1BBE, 0x1BBE, 0x0FFC, 0x07F8, 0x0000),
        (0x0000, 0x03E8, 0x0FFA, 0x3FFC, 0x3FFC, 0x743E, 0x6E7F, 0x687E, 0x4C1E, 0x675E, 0x62FD, 0x6EF8, 0x2CF8, 0x3FF0, 0x1FE0, 0x0000),
    )),
    (11, (
        (0x0660, 0x13C8, 0x2FF4, 0x5E7A, 0x3C3C, 0xB81D, 0xFA5F, 0xFE7F, 0xFE7F, 0xFE7F, 0xBE7D, 0x3E7C, 0x5E7A, 0x2E74, 0x13C8, 0x0660),
        (0x0660, 0x17E8, 0x2E74, 0x5C3A, 0x3C3C, 0xBA3D, 0xFE7F, 0xFE7F, 0xFE7F, 0xFE7F, 0xBE7D, 0x3E7C, 0x5E7A, 0x2FF4, 0x13C8, 0x07E0),
        (0x0400, 0x17E8, 0x3E74, 0x7C3A, 0x3C3C, 0xFE7C, 0xFE7F, 0x7E7F, 0x7E7F, 0xFE7D, 0xBE7C, 0x3E7A, 0x5E7A, 0x27E4, 0x1018, 0x07E0),
        (0x0110, 0x03F4, 0x177A, 0x3E3C, 0x1C3D, 0x3ABF, 0x3EFF, 0xFEFF, 0x7EFD, 0x7CFC, 0x7CFA, 0xFCF8, 0x3CF4, 0x5FC8, 0x2720, 0x0F80),
        (0x0880, 0x2FC0, 0x5EE0, 0x3C74, 0xBC38, 0xFD5C, 0xFF7C, 0xFF7F, 0xBF7E, 0x3F3E, 0x5F3E, 0x1F3F, 0x2F3C, 0x13FA, 0x04E4, 0x01F0),
        (0x0460, 0x17E0, 0x2F34, 0x5E1A, 0x3C1C, 0xBD3F, 0xFF3E, 0xFF3E, 0xFF3E, 0xBF7E, 0xBF7F, 0x5F7C, 0x4F7A, 0x27F4, 0x0888, 0x07E0),
        (0x0220, 0x07E8, 0x2CF4, 0x587A, 0x387C, 0xFCBD, 0x7CFF, 0x7CFF, 0x7CFD, 0x7CFD, 0xFEFD, 0x3EFA, 0x5EF0, 0x2FE4, 0x1110, 0x07C0),
        (0x0E80, 0x07D0, 0x0FF8, 0x5F3C, 0xBE1E, 0xBE1C, 0xBF2F, 0xBF3F, 0xBF3E, 0xBF3E, 0x1F3F, 0x5F3F, 0x2F3C, 0x17BA, 0x09E4, 0x03F0),
        (0x0230, 0x0BE4, 0x0DFA, 0x3C78, 0x787D, 0x307D, 0xF4FD, 0xFCFD, 0x7CFD, 0x7CFC, 0xFCFA, 0xFCFA, 0x3CF4, 0x5DE8, 0x2710, 0x0F80),
    )),
    (12, (
        (0xFFFF, 0xC003, 0x4002, 0x6286, 0x26C4, 0x328C, 0x1288, 0x1A98, 0x09F0, 0x0C30, 0x0420, 0x0660, 0x0240, 0x03C0, 0x0180, 0x0180),
        (0xFFFF, 0xC003, 0x4282, 0x6086, 0x2284, 0x328C, 0x1288, 0x19F8, 0x0830, 0x0C30, 0x0460, 0x0660, 0x02C0, 0x03C0, 0x0180, 0x0180),
        (0xFFFF, 0x4003, 0x4282, 0x66E6, 0x328C, 0x338C, 0x19F8, 0x1818, 0x0C30, 0x0C30, 0x0660, 0x0660, 0x03C0, 0x03C0, 0x0180, 0x0180),
        (0x000F, 0x0FFB, 0xF006, 0xC504, 0x41C8, 0x4518, 0x6130, 0x2FA0, 0x3060, 0x30C0, 0x1080, 0x1980, 0x1B00, 0x0E00, 0x0E00, 0x0400),
        (0xF000, 0xDFF0, 0x600F, 0x2143, 0x1342, 0x1942, 0x0D86, 0x05E4, 0x060C, 0x030C, 0x0108, 0x0198, 0x00D0, 0x0070, 0x0070, 0x0020),
        (0xF800, 0x47F0, 0x600F, 0x2143, 0x3262, 0x3244, 0x1B4C, 0x19E8, 0x0C18, 0x0C30, 0x0620, 0x0660, 0x03C0, 0x03C0, 0x0180, 0x0100),
        (0x001F, 0x0FE2, 0xF006, 0xC484, 0x448C, 0x208C, 0x3298, 0x15F8, 0x1830, 0x0C30, 0x0460, 0x0660, 0x03C0, 0x03C0, 0x0180, 0x0180),
        (0xE000, 0xFE00, 0x61E0, 0x201E, 0x3141, 0x1162, 0x1946, 0x0DC4, 0x0CEC, 0x0608, 0x0218, 0x0330, 0x0120, 0x01E0, 0x00C0, 0x00C0),
        (0x0007, 0x007F, 0x0786, 0x7804, 0x850C, 0x4188, 0x6518, 0x2730, 0x37F0, 0x1060, 0x1840, 0x0CC0, 0x0480, 0x0780, 0x0300, 0x0300),
    )),
)
# END SIGN PATTERNS
SIGN_BLUE = (0, 191, 255)
SELECTED_BLUE = (25, 65, 220)
REGION_PINK = (255, 105, 185)
OBJECT_INK = (255, 210, 45)
OBJECT_ROI = (22, 40, 276, 136)
OBJECT_COLORS = [(8, 48, -128, 127, -128, 127),
                 (24, 82, 8, 54, 15, 72)]
LINE_RED = (255, 0, 0)
SIGN_NAMES = ('', 'CROSSWALK', 'DETOUR', 'WINDING', 'SPEED LIMIT',
              'LEFT', 'RIGHT', 'CHANGE LANE', 'PARK', 'NORMAL SPEED',
              'STOP', 'STRAIGHT', 'YIELD')
STOP_BAR_ROI = (0, 240 - ROAD_BOTTOM_HEIGHT, 320, ROAD_BOTTOM_HEIGHT)
STOP_BAR_MIN_WIDTH = 180
STOP_BAR_MAX_SLOPE = 0.38
STOP_BAR_MAX_THICKNESS = 22
EDGE_HOLD_FRAMES = 4
MIN_LANE_WIDTH_PX = 60
LEFT_DANGER_X = 140
RIGHT_DANGER_X = 180
DASH_MIN_HITS = 6
DASH_MAX_HITS = 12

lcd.init()
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.skip_frames(time=1000)
fm.register(1, fm.fpioa.UART1_TX)
fm.register(0, fm.fpioa.UART1_RX)
uart = UART(UART.UART1, 115200, timeout=1, read_buf_len=64)
clock = time.clock()
last_left = 0
last_right = 319
left_age = 20
right_age = 20
left_history = 0
right_history = 0
history_frames = 0
bar_frames = 0
command = bytearray(5)
command_pos = 0
screen_mode = 0  # 0 formal, 1 test
last_mode_ms = 0
vision_serial = 0
maintenance_frames = 0
display_history = []
runtime_stage = 0
runtime_failures = 0
health_last_ms = 0

def largest(blobs):
    best = None
    for blob in blobs:
        if best is None or blob.pixels() > best.pixels():
            best = blob
    return best

def light_from(img):
    # Fixed camera view: traffic light is on the right, sign card on the left.
    candidates = ((LIGHT_RED, RED), (LIGHT_YELLOW, YELLOW),
                  (LIGHT_GREEN, GREEN))
    choice = LIGHT_NONE
    area = 0
    for ident, threshold in candidates:
        blob = largest(img.find_blobs(threshold, roi=LIGHT_ROI,
                                      pixels_threshold=80,
                                      area_threshold=80, merge=True))
        if blob and blob.pixels() > area:
            area = blob.pixels()
            choice = ident
    return choice

def sign_grid(img, box, scan_top=0):
    x, y, w, h = box
    values = bytearray(256)
    valid = [0] * 16
    lo, hi, count = 255, 0, 0
    for j in range(16):
        py = y + (2*j + 1)*h//32
        if py < scan_top or py >= 240:
            continue
        for i in range(16):
            px = x + (2*i + 1)*w//32
            if 0 <= px < 320:
                r, g, b = img.get_pixel(px, py)
                value = (77*r + 150*g + 29*b) >> 8
                values[j*16+i] = value
                valid[j] |= 1 << (15-i)
                lo, hi = min(lo, value), max(hi, value)
                count += 1
    if count < 168 or hi - lo < SIGN_MIN_CONTRAST:
        return None
    cutoff = (lo + hi) // 2
    result = []
    for j in range(16):
        row = 0
        for i in range(16):
            row = (row << 1) | (values[j*16+i] < cutoff)
        result.append(row)
    return result, valid, count

def arrow_offset(grid, valid):
    sums, counts = [0, 0], [0, 0]
    for band, start in enumerate((4, 9)):
        for j in range(start, start+4):
            for i in range(3, 13):
                bit = 1 << (15-i)
                if (valid[j] & bit) and not (grid[j] & bit):
                    sums[band] += i
                    counts[band] += 1
    if min(counts) < 3:
        return 0.0
    return sums[0]/counts[0] - sums[1]/counts[1]

def classify_sign(sample):
    grid, valid, count = sample
    winner, best, second = 0, 257, 257
    for ident, patterns in SIGN_PATTERNS:
        group = 257
        for pattern in patterns:
            distance = 0
            for i in range(16):
                diff = (grid[i] ^ pattern[i]) & valid[i]
                distance += (BIT_COUNTS[diff & 15] + BIT_COUNTS[(diff >> 4) & 15] +
                             BIT_COUNTS[(diff >> 8) & 15] + BIT_COUNTS[diff >> 12])
                if distance >= group:
                    break
            group = min(group, distance)
        group = group * 256 // count
        if group < best:
            winner, best, second = ident, group, best
        elif group < second:
            second = group
    limit = 76 if winner == SIGN_YIELD else SIGN_MAX_ERRORS
    margin = 16 if winner == SIGN_YIELD else SIGN_MIN_MARGIN
    if count < 256:
        limit += 4
        margin += 3
    if winner == SIGN_LEFT or winner == SIGN_RIGHT:
        offset = arrow_offset(grid, valid)
        if (winner == SIGN_LEFT and offset > -0.5) or (winner == SIGN_RIGHT and offset < 0.5):
            return 0, best
    if best <= limit and second - best >= margin:
        return winner, best
    return 0, best

def match_sign(img, box, scan_top):
    x, y, w, h = box
    cuts = (x == 0, x+w >= 320, y <= scan_top, y+h >= 240)
    if not any(cuts):
        sample = sign_grid(img, box, scan_top)
        return classify_sign(sample) if sample else (0, 257)
    if sum(cuts) != 1:
        return 0, 257
    winner, best = 0, 257
    for fraction in (3, 6):
        dx, dy = w*fraction//20, h*fraction//20
        estimate = (x-dx if cuts[0] else x, y-dy if cuts[2] else y,
                    w+dx if cuts[0] or cuts[1] else w,
                    h+dy if cuts[2] or cuts[3] else h)
        sample = sign_grid(img, estimate, scan_top)
        if sample:
            ident, distance = classify_sign(sample)
            if ident and winner and ident != winner:
                return 0, 257
            if ident and distance < best:
                winner, best = ident, distance
    return winner, best

def sign_from(img, whole_screen=False, lane_bounds=None):
    scan_top = 0 if whole_screen else max(0, SIGN_ROI[1] - SIGN_SCAN_PADDING)
    roi = (0, scan_top, 320, 240 - scan_top)
    selected, selected_box, selected_y, selected_score = 0, None, -1, 257
    found = []
    for level in SIGN_DARK_LEVELS:
        candidates = img.find_blobs([(0, level, -128, 127, -128, 127)], roi=roi,
                                    x_stride=2, y_stride=2,
                                    pixels_threshold=95, area_threshold=300)
        for blob in candidates:
            x, y, w, h = box = blob.rect()
            cy = y + h // 2
            if ((not whole_screen and cy < SIGN_ROI[1]) or
                    min(w, h) < SIGN_MIN_SIZE or max(w, h) > SIGN_MAX_SIZE or
                    w*2 < h or w > 3*h):
                continue
            if lane_bounds and not lane_bounds[0] <= x + w//2 <= lane_bounds[1]:
                continue
            ident, score = match_sign(img, box, scan_top)
            if ident and not any(abs(old[1][0]-x) <= 5 and abs(old[1][1]-y) <= 5
                                 for old in found):
                found.append((ident, box))
            if ident and (cy > selected_y + 3 or score < selected_score):
                if selected_box is None or cy >= selected_y - 3:
                    selected, selected_box, selected_y, selected_score = ident, box, cy, score
    return selected, selected_box, found

def line_luma(img, x, y):
    pixel = img.get_pixel(x, y)
    if isinstance(pixel, int):
        return pixel
    return (77*pixel[0] + 150*pixel[1] + 29*pixel[2]) >> 8


def scan_dark_runs(img, fixed, start, end, vertical, max_width):
    values = []
    for pos in range(start, end, LINE_SAMPLE_STEP):
        values.append(line_luma(img, fixed, pos) if vertical else line_luma(img, pos, fixed))
    if not values:
        return []
    low, high = min(values), max(values)
    if high-low < LINE_MIN_CONTRAST:
        return []
    threshold = min(LINE_DARK_MAX, (low+high)//2)
    runs = []
    index = 0
    while index < len(values):
        if values[index] > threshold:
            index += 1
            continue
        first = index
        while index < len(values) and values[index] <= threshold:
            index += 1
        width = (index-first)*LINE_SAMPLE_STEP
        if first == 0 or index == len(values) or not LINE_MIN_WIDTH <= width <= max_width:
            continue
        inside = sum(values[first:index])//(index-first)
        if min(values[first-1], values[index])-inside < LINE_MIN_CONTRAST:
            continue
        center = start+(first+index-1)*LINE_SAMPLE_STEP/2
        runs.append((fixed, center, width))
        if len(runs) >= 6:
            break
    return runs


def fit_road_points(groups, required, max_slope):
    best = []
    best_error = 1e9
    for first in groups[0] + groups[1]:
        for last in groups[-2] + groups[-1]:
            if last[0] == first[0]:
                continue
            slope = (last[1]-first[1])/(last[0]-first[0])
            if abs(slope) > max_slope:
                continue
            offset = first[1]-slope*first[0]
            chosen, error = [], 0
            for group in groups:
                if not group:
                    continue
                point = min(group, key=lambda p: abs(p[1]-slope*p[0]-offset))
                residual = abs(point[1]-slope*point[0]-offset)
                if residual <= LINE_FIT_ERROR:
                    chosen.append(point)
                    error += residual
            if len(chosen) >= required and (len(chosen) > len(best) or
                    (len(chosen) == len(best) and error < best_error)):
                best, best_error = chosen, error
    if not best:
        return None
    n = len(best)
    mt = sum(p[0] for p in best)/n
    mc = sum(p[1] for p in best)/n
    denominator = sum((p[0]-mt)**2 for p in best)
    if denominator == 0:
        return None
    slope = sum((p[0]-mt)*(p[1]-mc) for p in best)/denominator
    offset = mc-slope*mt
    # Width may change with perspective, but should do so smoothly.
    mw = sum(p[2] for p in best)/n
    width_slope = sum((p[0]-mt)*(p[2]-mw) for p in best)/denominator
    best = [p for p in best
            if abs(p[2]-(mw+width_slope*(p[0]-mt))) <= max(3, mw*0.45)]
    if len(best) < required:
        return None
    return best, slope, offset


class RoadLine:
    def __init__(self, axis, width=8, outline=None):
        self.axis = axis
        self.width = width
        self.outline = outline
    def cx(self):
        return (self.axis[0]+self.axis[2])//2
    def major_axis_line(self):
        return self.axis


def side_line(img, roi):
    x, y, w, h = roi
    groups = []
    for i in range(7):
        row = y+3+i*(h-7)//6
        groups.append(scan_dark_runs(img, row, x, x+w, False, LINE_MAX_WIDTH))
    fit = fit_road_points(groups, 5, 2.0)
    if not fit:
        return None
    points, slope, offset = fit
    if points[-1][0]-points[0][0] < h*0.55:
        return None
    return RoadLine((int(slope*points[0][0]+offset), points[0][0],
                     int(slope*points[-1][0]+offset), points[-1][0]),
                    sum(p[2] for p in points)/len(points))

def screen_lines(img):
    # Display detections have no access to the bottom-zone control history.
    result = []
    for top in (0, 75, 150):
        height = min(90, 240-top)
        for x in (0, 160):
            line = side_line(img, (x, top, 160, height))
            if line:
                result.append(line)
        groups = []
        for i in range(9):
            col = 12+i*295//8
            groups.append(scan_dark_runs(img, col, top, top+height, True, LINE_MAX_WIDTH))
        fit = fit_road_points(groups, 7, 0.7)
        if fit:
            points, slope, offset = fit
            first, last = points[0][0], points[-1][0]
            if last-first >= STOP_BAR_MIN_WIDTH:
                result.append(RoadLine((first, int(slope*first+offset),
                                        last, int(slope*last+offset)),
                                       sum(p[2] for p in points)/len(points)))
    return result


def black_candidates(img):
    blobs = img.find_blobs([(0, BLACK_CANDIDATE_L_MAX, -128, 127, -128, 127)],
                           roi=(0,0,320,240), x_stride=1, y_stride=1,
                           pixels_threshold=BLACK_CANDIDATE_MIN_PIXELS,
                           area_threshold=BLACK_CANDIDATE_MIN_PIXELS, merge=False)
    blobs = sorted(blobs, key=lambda b: b.pixels(), reverse=True)[:16]
    seeds = []
    for blob in blobs:
        x,y,w,h = box = blob.rect()
        if hasattr(blob, 'major_axis_line'):
            axis = blob.major_axis_line()
        else:
            continue
        length = ((axis[2]-axis[0])**2+(axis[3]-axis[1])**2)**0.5
        if length < 35:
            continue
        width = blob.pixels()/length
        if not LINE_MIN_WIDTH <= width <= LINE_MAX_WIDTH or length < width*3:
            continue
        seeds.append(RoadLine(axis, width))
    return seeds


def merge_display_lines(lines):
    merged = []
    for line in lines:
        if not line:
            continue
        current = line
        index = 0
        while index < len(merged):
            old = merged[index]
            ax, ay, bx, by = current.axis
            cx, cy, dx, dy = old.axis
            vx, vy, wx, wy = bx-ax, by-ay, dx-cx, dy-cy
            length = (vx*vx+vy*vy)**0.5
            other_length = (wx*wx+wy*wy)**0.5
            if min(length, other_length) < 1:
                index += 1
                continue
            angle_error = abs(vx*wy-vy*wx)/(length*other_length)
            gap_limit = max(5, min(current.width, old.width)*0.65)
            distances = (abs(vx*(cy-ay)-vy*(cx-ax))/length,
                         abs(vx*(dy-ay)-vy*(dx-ax))/length)
            projections = (((cx-ax)*vx+(cy-ay)*vy)/length,
                           ((dx-ax)*vx+(dy-ay)*vy)/length)
            if (angle_error > 0.12 or max(distances) > gap_limit or
                    min(projections) > length+16 or max(projections) < -16):
                index += 1
                continue
            points = [(ax,ay), (bx,by), (cx,cy), (dx,dy)]
            points.sort(key=lambda p: p[0]*vx+p[1]*vy)
            current = RoadLine(points[0]+points[-1], max(current.width, old.width))
            merged.pop(index)
            index = 0
        merged.append(current)
    return merged


def fit_parallel_boundaries(points):
    # Each scan provides two sides: center-width/2 and center+width/2.
    width = sorted(p[2] for p in points)[len(points)//2]
    best, best_error = [], 1e9
    step = max(1, len(points)//7)
    for i in range(0,len(points)-1,step):
        for j in range(i+1,len(points),step):
            ta,ca,_ = points[i]
            tb,cb,_ = points[j]
            if tb-ta < 28:
                continue
            slope = (cb-ca)/(tb-ta)
            offset = ca-slope*ta
            scale = (1+slope*slope)**0.5
            support, error = [], 0
            for point in points:
                t,c,w = point
                # Both sides must support one common direction, independently.
                edge_error = (abs(c-(slope*t+offset))+abs(w-width)/2)/scale
                if edge_error <= RECT_EDGE_ERROR:
                    support.append(point)
                    error += edge_error
            if len(support) > len(best) or (len(support) == len(best) and error < best_error):
                best,best_error = support,error
    if len(best) < max(5,len(points)*PARALLEL_SUPPORT_RATIO):
        return None
    mt = sum(p[0] for p in best)/len(best)
    mc = sum(p[1] for p in best)/len(best)
    denominator = sum((p[0]-mt)**2 for p in best)
    if denominator == 0:
        return None
    slope = sum((p[0]-mt)*(p[1]-mc) for p in best)/denominator
    width = sorted(p[2] for p in best)[len(best)//2]
    offset = mc-slope*mt
    scale = (1+slope*slope)**0.5
    best = [p for p in best if (abs(p[1]-(slope*p[0]+offset))+abs(p[2]-width)/2)/scale <= RECT_EDGE_ERROR]
    if len(best) < max(5,len(points)*PARALLEL_SUPPORT_RATIO):
        return None
    return best,slope,offset,width


def trace_line_outline(img, line):
    x0, y0, x1, y1 = line.axis
    vertical = abs(y1-y0) >= abs(x1-x0)
    t0, t1 = (y0, y1) if vertical else (x0, x1)
    c0, c1 = (x0, x1) if vertical else (y0, y1)
    if t0 == t1:
        return None
    slope = (c1-c0)/(t1-t0)
    offset = c0-slope*t0
    max_t, max_c = (240, 320) if vertical else (320, 240)
    points = []
    radius = max(12, int(line.width*2))
    # Read both boundaries, including beyond the original tile endpoints.
    for t in range(1, max_t-1, 4):
        predicted = slope*t+offset
        start, end = max(0, int(predicted-radius)), min(max_c, int(predicted+radius+1))
        if end-start < LINE_MIN_WIDTH+4:
            continue
        runs = scan_dark_runs(img, t, start, end, not vertical, LINE_MAX_WIDTH)
        if not runs:
            continue
        point = min(runs, key=lambda p: abs(p[1]-predicted))
        if abs(point[1]-predicted) <= max(5, line.width):
            points.append(point)
    if len(points) < 5:
        return None
    # Keep the connected span nearest this detection, never bridge distant stripes.
    spans, span = [], []
    for point in points:
        if span and point[0]-span[-1][0] > 16:
            spans.append(span)
            span = []
        span.append(point)
    if span:
        spans.append(span)
    points = max(spans, key=lambda s: max(0, min(s[-1][0], max(t0,t1))-max(s[0][0], min(t0,t1))))
    if len(points) < 5:
        return None
    fit = fit_parallel_boundaries(points)
    if not fit:
        return None
    points,slope,offset,width = fit
    # A missing corner or occluder is excluded; display only supported span.
    sections, section = [], []
    for point in points:
        if section and point[0]-section[-1][0] > 16:
            sections.append(section)
            section=[]
        section.append(point)
    if section:
        sections.append(section)
    points=max(sections,key=len)
    if len(points) < 5:
        return None
    first,last=points[0][0],points[-1][0]
    if len(points)*4 < (last-first)*PARALLEL_SUPPORT_RATIO:
        return None
    scale = (1+slope*slope)**0.5
    normal_width = width/scale
    if (last-first)*scale < max(35, normal_width*RECT_MIN_ASPECT):
        return None
    a = (slope*first+offset, first) if vertical else (first, slope*first+offset)
    b = (slope*last+offset, last) if vertical else (last, slope*last+offset)
    vx, vy = b[0]-a[0], b[1]-a[1]
    length = (vx*vx+vy*vy)**0.5
    half = normal_width/2+1
    nx, ny = -vy*half/length, vx*half/length
    corners = [(a[0]+nx,a[1]+ny),(b[0]+nx,b[1]+ny),
               (b[0]-nx,b[1]-ny),(a[0]-nx,a[1]-ny)]
    # Verify that the fitted rectangle contains dark material along its length.
    dark = 0
    for i in range(12):
        t = (i+0.5)/12
        for j in (-0.6, 0, 0.6):
            px = int(a[0]+vx*t+nx*j)
            py = int(a[1]+vy*t+ny*j)
            if 0 <= px < 320 and 0 <= py < 240 and line_luma(img,px,py) <= LINE_DARK_MAX:
                dark += 1
    if dark < 36*RECT_MIN_COVERAGE:
        return None
    return RoadLine((int(a[0]),int(a[1]),int(b[0]),int(b[1])), normal_width, corners)


def smooth_line_frames(lines):
    global display_history
    history = []
    visible = []
    used = set()
    for line in lines:
        if line is None:
            continue
        matched = None
        for index, (old, streak) in enumerate(display_history):
            if index in used:
                continue
            error = sum((a[0]-b[0])**2+(a[1]-b[1])**2
                        for a,b in zip(line.outline,old.outline))/4
            if error < 100 and (matched is None or error < matched[0]):
                matched = (error,index,old,streak)
        streak = 1
        if matched:
            _, index, old, streak = matched
            used.add(index)
            line.outline = [(0.65*a[0]+0.35*b[0],0.65*a[1]+0.35*b[1])
                            for a,b in zip(line.outline,old.outline)]
            streak = min(streak+1,3)
        history.append((line,streak))
        visible.append(line)
    display_history = history
    return visible

def stop_bar_from(img):
    global bar_frames
    x, y, w, h = STOP_BAR_ROI
    groups = []
    for i in range(9):
        col = x+12+i*(w-25)//8
        groups.append(scan_dark_runs(img, col, y, y+h, True, STOP_BAR_MAX_THICKNESS))
    fit = fit_road_points(groups, 7, STOP_BAR_MAX_SLOPE)
    found = None
    if fit:
        points, slope, offset = fit
        first, last = points[0][0], points[-1][0]
        if last-first >= STOP_BAR_MIN_WIDTH and first < 150 < last:
            found = (first, int(slope*first+offset), last, int(slope*last+offset))
    bar_frames = min(bar_frames + 1, 3) if found else max(bar_frames - 1, 0)
    return found, bar_frames >= 2

def count_bits(value):
    count = 0
    while value:
        count += value & 1
        value >>= 1
    return count

def road_from(img, ignore_edges=False):
    global last_left, last_right, left_age, right_age
    global left_history, right_history, history_frames
    left = None if ignore_edges else side_line(img, LEFT_ROI)
    right = None if ignore_edges else side_line(img, RIGHT_ROI)
    left_history = ((left_history << 1) | (1 if left else 0)) & 0xFFFF
    right_history = ((right_history << 1) | (1 if right else 0)) & 0xFFFF
    history_frames = min(history_frames + 1, 16)
    if left:
        last_left = left.cx()
        left_age = 0
    else:
        left_age += 1
    if right:
        last_right = right.cx()
        right_age = 0
    else:
        right_age += 1
    flags = 0
    if left_age <= EDGE_HOLD_FRAMES:
        flags |= 1
    if right_age <= EDGE_HOLD_FRAMES:
        flags |= 2
    if history_frames >= 12:
        nleft = count_bits(left_history)
        nright = count_bits(right_history)
        if DASH_MIN_HITS <= nleft <= DASH_MAX_HITS:
            flags |= 4  # left boundary has repeated gaps: dashed
        if DASH_MIN_HITS <= nright <= DASH_MAX_HITS:
            flags |= 8  # right boundary has repeated gaps: dashed
    width = last_right - last_left
    # 20-pixel margin from camera center to either border.
    if width < MIN_LANE_WIDTH_PX or last_left >= LEFT_DANGER_X or last_right <= RIGHT_DANGER_X:
        flags &= ~3
    cx = (last_left + last_right) // 2
    encoded = ((flags & 15) << 12) | min(max(width, 0), 511)
    if left:
        encoded |= 0x0200
    if right:
        encoded |= 0x0400
    return cx, encoded, left, right

def read_mode():
    global command_pos, screen_mode, last_mode_ms
    now = time.ticks_ms()
    for _ in range(24):
        if not uart.any():
            break
        incoming = uart.read(1)
        if not incoming:
            break
        value = incoming[0]
        if command_pos == 0 and value != 0xA6:
            continue
        command[command_pos] = value
        command_pos += 1
        if command_pos < 5:
            continue
        command_pos = 0
        token, mode, target = command[1], command[2], command[3]
        if (0xA6 ^ token ^ mode ^ target) != command[4] or token > 31 or mode > 1:
            if value == 0xA6:
                command_pos = 1
            continue
        last_mode_ms = now
        screen_mode = mode
    if screen_mode and time.ticks_diff(now, last_mode_ms) > 800:
        screen_mode = 0

def send(cx, cy, size, sign, light):
    # The 16-bit size field is reused: high nibble = boundary flags,
    # Bit 11 = stop line, bits 9/10 = current left/right detection, low 9 = width.
    global vision_serial
    vision_serial = (vision_serial + 1) & 31
    camera_state = 0x4000 | (vision_serial << 9) | (screen_mode << 7) | (cx // 4)
    payload = struct.pack('<B5H2B', 0xCC, 320, 240, camera_state, cy, size,
                          sign, light)
    bcc = 0
    for byte in payload:
        bcc ^= byte
    uart.write(payload + bytes((bcc, 0xDD)))

def draw_sign(img, sign, box, selected):
    ink = SELECTED_BLUE if selected else SIGN_BLUE
    img.draw_rectangle(box, color=ink, thickness=3 if selected else 2)
    img.draw_string(max(4, min(box[0], 185)), max(24, box[1]-16),
                    SIGN_NAMES[sign], color=ink, scale=2 if selected else 1)


def object_boxes(img, signs):
    candidates = img.find_blobs(OBJECT_COLORS, roi=OBJECT_ROI,
                                pixels_threshold=340, area_threshold=450, merge=True)
    boxes = []
    for blob in candidates:
        x, y, w, h = box = blob.rect()
        if (w < 20 or h < 24 or w > 210 or h > 130 or
                w > 3*h or h > 4*w or blob.pixels()*100 < w*h*42):
            continue
        # A diagonal strip can have a nearly square bounding box.
        # Compare its principal axes before calling it an object.
        if hasattr(blob, 'major_axis_line') and hasattr(blob, 'minor_axis_line'):
            ax, ay, bx, by = blob.major_axis_line()
            cx, cy, dx, dy = blob.minor_axis_line()
            major2 = (bx-ax)**2 + (by-ay)**2
            minor2 = (dx-cx)**2 + (dy-cy)**2
            if minor2 == 0 or major2 > 9*minor2:
                continue
        if y+h >= 240-ROAD_BOTTOM_HEIGHT-10:
            continue
        overlaps = False
        for _, (sx, sy, sw, sh) in signs:
            overlap_w = max(0, min(x+w, sx+sw)-max(x, sx))
            overlap_h = max(0, min(y+h, sy+sh)-max(y, sy))
            if overlap_w*overlap_h*2 >= min(w*h, sw*sh):
                overlaps = True
                break
        if not overlaps:
            boxes.append(box)
            if len(boxes) == 4:
                break
    return boxes


def draw_line_frame(img, axis, width):
    x0, y0, x1, y1 = axis
    vx, vy = x1-x0, y1-y0
    length = (vx*vx+vy*vy)**0.5
    if length < 1:
        return
    half = max(3, width/2+2)
    nx, ny = -vy*half/length, vx*half/length
    corners = [(max(0, min(319, int(x0+nx))), max(0, min(239, int(y0+ny)))),
               (max(0, min(319, int(x1+nx))), max(0, min(239, int(y1+ny)))),
               (max(0, min(319, int(x1-nx))), max(0, min(239, int(y1-ny)))),
               (max(0, min(319, int(x0-nx))), max(0, min(239, int(y0-ny))))]
    for i in range(4):
        a, b = corners[i], corners[(i+1)%4]
        img.draw_line(a[0], a[1], b[0], b[1], color=LINE_RED, thickness=2)


def draw_road(img, edges, bar):
    for edge in edges:
        if edge:
            if getattr(edge, 'outline', None):
                points = edge.outline
                for index, a in enumerate(points):
                    b = points[(index+1)%len(points)]
                    coords = (max(0,min(319,int(a[0]))), max(0,min(239,int(a[1]))),
                              max(0,min(319,int(b[0]))), max(0,min(239,int(b[1]))))
                    img.draw_line(coords, color=LINE_RED, thickness=2)
            elif hasattr(edge, 'major_axis_line'):
                draw_line_frame(img, edge.major_axis_line(), getattr(edge, 'width', 8))
            else:
                img.draw_rectangle(edge.rect(), color=LINE_RED, thickness=2)
    if bar:
        draw_line_frame(img, bar, 8)


def draw_objects(img, objects):
    for obstacle in objects:
        img.draw_rectangle(obstacle, color=OBJECT_INK, thickness=2)
        img.draw_string(obstacle[0], max(24, obstacle[1]-9), 'OBJECT?', color=OBJECT_INK)


def render_run(img, sign, box, objects, edges, bar, bits):
    draw_objects(img, objects)
    draw_road(img, edges, bar)
    if box:
        draw_sign(img, sign, box, False)
    img.draw_rectangle((3, 3, 162, 18), color=(0, 50, 46), fill=True)
    img.draw_string(7, 7, 'V5.12 RUN S:%02d B:%d' % (sign, bits),
                    color=(220, 255, 240))


def render_test(img, sign, box, others, objects, edges, bar):
    img.draw_rectangle((4, 4, 312, 114), color=REGION_PINK, thickness=4)
    img.draw_rectangle((4, 122, 312, 114), color=LINE_RED, thickness=4)
    draw_objects(img, objects)
    draw_road(img, edges, bar)
    for other_sign, other_box in others:
        if other_box != box:
            draw_sign(img, other_sign, other_box, False)
    if box:
        draw_sign(img, sign, box, True)
    img.draw_rectangle((9, 9, 178, 20), color=(50, 17, 52), fill=True)
    img.draw_string(13, 14, 'V5.12 TEST FULL SCAN', color=(255, 230, 249))
    img.draw_string(11, 222, 'LOWER ZONE', color=(255, 180, 180))


def process_frame():
    global maintenance_frames, runtime_stage, health_last_ms
    started = time.ticks_ms()
    maintenance_frames += 1
    if maintenance_frames >= 16:
        gc.collect()
        maintenance_frames = 0
    runtime_stage = 1
    read_mode()
    clock.tick()
    runtime_stage = 2
    img = sensor.snapshot()
    runtime_stage = 3
    bar, bar_confirmed = stop_bar_from(img)
    cx, lane_data, left, right = road_from(img, bool(bar) or bar_confirmed)
    if bar_confirmed:
        lane_data |= 0x0800
    bounds = None
    if screen_mode == 0 and left and right and right.cx()-left.cx() >= 60:
        bounds = (left.cx()-12, right.cx()+12)
    runtime_stage = 4
    sign, box, others = sign_from(img, screen_mode == 1, bounds)
    light = light_from(img)
    send(cx, 210, lane_data, sign, light)
    visible_bar = bar if bar_confirmed else None
    runtime_stage = 5
    objects = object_boxes(img, others)
    runtime_stage = 6
    display_lines = black_candidates(img)
    display_lines.extend(screen_lines(img))
    display_lines.extend(line for line in (left, right) if line)
    if visible_bar:
        display_lines.append(RoadLine(visible_bar, 8))
    runtime_stage = 7
    display_lines = [trace_line_outline(img, line)
                     for line in merge_display_lines(display_lines)]
    display_lines = smooth_line_frames(display_lines)
    runtime_stage = 8
    if screen_mode == 1:
        render_test(img, sign, box, others, objects, display_lines, None)
    else:
        render_run(img, sign, box, objects, display_lines, None, (lane_data >> 9) & 7)
    elapsed = time.ticks_diff(time.ticks_ms(), started)
    img.draw_string(7, 30, '%dms F:%dK' % (elapsed,gc.mem_free()//1024), color=(255,255,255))
    runtime_stage = 9
    lcd.display(img)
    now = time.ticks_ms()
    if time.ticks_diff(now, health_last_ms) >= 3000:
        print('[CAM HEALTH] frame_ms=%d free=%d' % (elapsed,gc.mem_free()))
        health_last_ms = now
    runtime_stage = 0


def report_camera_error(error):
    print('[CAM ERROR] stage=%d type=%s' % (runtime_stage,type(error).__name__))
    sys.print_exception(error)
    gc.collect()
    try:
        lcd.clear((40,0,0))
        lcd.draw_string(5,10,'CAM ERROR E%d' % runtime_stage,(255,255,255),(40,0,0))
        lcd.draw_string(5,32,type(error).__name__,(255,255,255),(40,0,0))
    except Exception:
        pass


while True:
    try:
        process_frame()
        runtime_failures = 0
    except Exception as error:
        runtime_failures += 1
        report_camera_error(error)
        if runtime_failures >= 3:
            print('[CAM STOP] Three consecutive errors; see traceback above.')
            break
        time.sleep_ms(150)
    time.sleep_ms(1)
