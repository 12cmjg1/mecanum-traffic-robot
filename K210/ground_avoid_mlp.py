# Original proven road detector + five-sign MLP + original/tilted color arrows.
import sensor,image,lcd,time,gc,struct
GROUND_TOP_RATIO = 0.45

GROUND_TOP = int(240*GROUND_TOP_RATIO)

CARD_RED = (15, 90, 18, 127, -10, 100)

CARD_GREEN = (12, 90, -100, -10, -20, 90)

SHAPE_MAX_ERROR = 0.28

display_history = []

card_tracks = []

line_tracks = []

LINE_DISPLAY_HOLD_MS = 300

def stable_lines(lines, now):
    global line_tracks
    remaining = list(line_tracks)
    updated = []
    for line in lines:
        a=line.axis
        dx,dy=a[2]-a[0],a[3]-a[1]
        length=(dx*dx+dy*dy)**0.5
        best=None
        best_distance=30
        for old in remaining:
            b=old[0].axis
            bx,by=b[2]-b[0],b[3]-b[1]
            bl=(bx*bx+by*by)**0.5
            if length<=0 or bl<=0 or abs(dx*bx+dy*by)/(length*bl)<0.94:
                continue
            distance=(((a[0]+a[2]-b[0]-b[2])/2.0)**2+((a[1]+a[3]-b[1]-b[3])/2.0)**2)**0.5
            if distance<best_distance:
                best,best_distance=old,distance
        hits=1
        if best is not None:
            remaining.remove(best)
            hits=best[2]+1
        updated.append((line,now,hits))
    for old in remaining:
        if time.ticks_diff(now,old[1])<=LINE_DISPLAY_HOLD_MS:
            updated.append(old)
    line_tracks=updated[:16]
    # Display persistence only; held lines are not fresh measurements for driving.
    return [t[0] for t in line_tracks if t[2]>=2]

def stable_cards(cards, now):
    global card_tracks
    remaining = list(card_tracks)
    updated = []
    for name,box,error in cards:
        best = None
        distance = 0.65
        for old in remaining:
            if old[0] != name:
                continue
            b=old[1]
            d=((box[0]+box[2]/2-b[0]-b[2]/2)**2+(box[1]+box[3]/2-b[1]-b[3]/2)**2)**0.5/max(15,box[2],box[3],b[2],b[3])
            if d<distance:
                best,distance=old,d
        hits=1
        if best is not None:
            remaining.remove(best)
            hits=best[4]+1
            box=tuple(int(box[i]*0.7+best[1][i]*0.3) for i in range(4))
        updated.append((name,box,error,now,hits))
    for old in remaining:
        if time.ticks_diff(now,old[3])<=200:
            updated.append(old)
    updated=updated[:16]
    card_tracks=updated
    return [(t[0],t[1],t[2]) for t in updated if t[4]>=2]

def verified_black_line(img,line):
    x0,y0,x1,y1=line.axis
    dx,dy=x1-x0,y1-y0
    length=(dx*dx+dy*dy)**0.5
    if length<50 or length<line.width*5:
        return False
    nx,ny=-dy/length,dx/length
    good=0
    valid=0
    for i in range(12):
        x,y=x0+dx*(i+0.5)/12,y0+dy*(i+0.5)/12
        points=[(int(x+nx*d),int(y+ny*d)) for d in (0,-line.width*.75-3,line.width*.75+3)]
        if not all(0<=px<320 and 0<=py<240 for px,py in points):
            continue
        valid+=1
        center=img.get_pixel(points[0][0],points[0][1])
        neutral=not isinstance(center,tuple) or max(center)-min(center)<=45
        dark=line_luma(img,points[0][0],points[0][1])
        sides=[line_luma(img,px,py) for px,py in points[1:]]
        if neutral and dark<=85 and min(sides)-dark>=28:
            good+=1
    return valid>=8 and good>=valid*.8

def arrow_match(img, box, threshold):
    x,y,w,h = box
    errors = 0
    for row in range(9):
        for col in range(9):
            px = min(319, x+int((col+0.5)*w/9))
            py = min(239, y+int((row+0.5)*h/9))
            pixel = img.get_pixel(px,py)
            lab = image.rgb_to_lab(pixel)
            lit = threshold[0]<=lab[0]<=threshold[1] and threshold[2]<=lab[1]<=threshold[3] and threshold[4]<=lab[2]<=threshold[5]
            expected = abs(col-4) <= row if row < 5 else abs(col-4) <= 1
            errors += lit != expected
    return errors/81.0

def cards_from(img):
    cards = []
    for name,threshold in [('RED', CARD_RED),('GREEN', CARD_GREEN)]:
        blobs = img.find_blobs([threshold], pixels_threshold=60, area_threshold=100, merge=False)
        for blob in sorted(blobs,key=lambda b:b.pixels(),reverse=True)[:8]:
            x,y,w,h=blob.rect()
            if w<10 or h<12 or not 0.45<=w/float(h)<=1.65:
                continue
            if not 0.25<=blob.pixels()/float(w*h)<=0.85:
                continue
            error=arrow_match(img,blob.rect(),threshold)
            if error<=SHAPE_MAX_ERROR:
                cards.append((name,blob.rect(),error))
    return cards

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

SIGN_REGION_HEIGHT = 120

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
    for top in (GROUND_TOP, GROUND_TOP+(240-GROUND_TOP)//2):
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
                           roi=(0,GROUND_TOP,320,240-GROUND_TOP), x_stride=1, y_stride=1,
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
    for t in range(GROUND_TOP if vertical else 1, max_t-1, 4):
        predicted = slope*t+offset
        start, end = max(0, int(predicted-radius)), min(max_c, int(predicted+radius+1))
        if not vertical:
            start=max(GROUND_TOP,start)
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

CONTROL_BOTTOM_RATIO = 55.0/240.0

vision_serial=0

def edge_flags(lines):
    cutoff=240*(1.0-CONTROL_BOTTOM_RATIO)
    left=right=False
    for line in lines:
        outline=line.outline
        if not outline or max(p[1] for p in outline)<cutoff:
            continue
        # Only the portion intersecting the decision zone contributes.
        xs=[p[0] for p in outline if p[1]>=cutoff]
        for i in range(len(outline)):
            a,b=outline[i],outline[(i+1)%len(outline)]
            if (a[1]<cutoff<=b[1]) or (b[1]<cutoff<=a[1]):
                xs.append(a[0]+(b[0]-a[0])*(cutoff-a[1])/(b[1]-a[1]))
        if xs:
            left=left or min(xs)<160
            right=right or max(xs)>=160
    return int(left)|(int(right)<<1)
"""Shared K210 logic. No desktop dependencies and no drawing during detection."""
import math
import struct

GRID=16
FEATURES=256
HIDDEN=32
NAMES=('LEFT','RIGHT','YIELD','STOP','STRAIGHT','BACKGROUND')
LEVELS=(18,30,42,54,66,78,88)
MAX_CANDIDATES=12
THRESHOLD=.85
MARGIN=.30

def iou(a,b):
    s=max(0,min(a[0]+a[2],b[0]+b[2])-max(a[0],b[0]))*max(0,min(a[1]+a[3],b[1]+b[3])-max(a[1],b[1]))
    return s/float(max(1,a[2]*a[3]+b[2]*b[3]-s))

def luminance(img,x,y):
    p=img.get_pixel(max(0,min(img.width()-1,int(x))),max(0,min(img.height()-1,int(y))))
    return p if isinstance(p,int) else (77*p[0]+150*p[1]+29*p[2])>>8

def extract_features(img,box):
    x,y,w,h=box
    vals=[]
    for r in range(GRID):
        for c in range(GRID):
            vals.append(luminance(img,x+(c+.5)*w/GRID,y+(r+.5)*h/GRID))
    mean=sum(vals)/float(FEATURES)
    scale=max(20.,math.sqrt(sum((v-mean)**2 for v in vals)/FEATURES))
    return [max(-3.,min(3.,(v-mean)/scale)) for v in vals]

def candidates(img):
    result=[]
    for level in LEVELS:
        blobs=img.find_blobs([(0,level,-128,127,-128,127)],x_stride=2,y_stride=2,
                             pixels_threshold=25,area_threshold=80,merge=False)
        for b in blobs:
            x,y,w,h=b.rect()
            if w<10 or h<8 or not .45<=w/float(h)<=4.0 or w*h>img.width()*img.height()*.5:continue
            if x<1 or y<1 or x+w>=img.width()-1 or y+h>=img.height()-1:continue
            if not .08<=b.pixels()/float(w*h)<=.96:continue
            box=(x,y,w,h)
            # A sign normally has a light paper ring around its dark outer shape.
            outer=[];inner=[]
            px=max(2,int(w*.08));py=max(2,int(h*.08))
            for f in (.15,.35,.65,.85):
                outer.extend((luminance(img,x+f*w,y-py),luminance(img,x+f*w,y+h+py),
                              luminance(img,x-px,y+f*h),luminance(img,x+w+px,y+f*h)))
            for fy in (.2,.5,.8):
                for fx in (.2,.5,.8):inner.append(luminance(img,x+fx*w,y+fy*h))
            contrast=sum(outer)/16.-min(inner)
            if contrast<22:continue
            score=contrast+min(w*h,10000)*.002
            old=None
            for i in range(len(result)):
                if iou(box,result[i][1])>.82:
                    old=i
                    break
            if old is None:result.append((score,box))
            elif score>result[old][0]:result[old]=(score,box)
    result.sort(reverse=True)
    return [v[1] for v in result[:MAX_CANDIDATES]]

def predict_features(features,weights):
    biases=struct.unpack('<32f',weights[FEATURES*HIDDEN*4:FEATURES*HIDDEN*4+128])
    hidden=[]
    for i in range(HIDDEN):
        row=struct.unpack('<256f',weights[i*FEATURES*4:(i+1)*FEATURES*4])
        value=biases[i]
        for j in range(FEATURES):value+=features[j]*row[j]
        hidden.append(max(0.,value))
    offset=(FEATURES*HIDDEN+HIDDEN)*4
    biases=struct.unpack('<6f',weights[offset+6*HIDDEN*4:])
    logits=[]
    for i in range(6):
        row=struct.unpack('<32f',weights[offset+i*HIDDEN*4:offset+(i+1)*HIDDEN*4])
        value=biases[i]
        for j in range(HIDDEN):value+=hidden[j]*row[j]
        logits.append(value)
    peak=max(logits);p=[math.exp(v-peak) for v in logits];total=sum(p)
    return [v/total for v in p]

def accept(p):
    cls=max(range(6),key=lambda i:p[i]);margin=p[cls]-max(p[i] for i in range(6) if i!=cls)
    return cls if cls<5 and p[cls]>=THRESHOLD and margin>=MARGIN else -1

def select_detection(found):
    # Prefer complete nearby signs over a tiny letter fragment with a high score.
    if not found:return None
    return max(found,key=lambda v:v[0]*(v[2][2]*v[2][3])**.35)

_POP = bytes(bin(i).count('1') for i in range(256))

def overlap(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    w = min(ax + aw, bx + bw) - max(ax, bx)
    h = min(ay + ah, by + bh) - max(ay, by)
    if w <= 0 or h <= 0:
        return 0.0
    shared = w * h
    return shared / (aw * ah + bw * bh - shared)

_ARROW_ROWS = (
    (0x06, 0x7e, 0x3f, 0x3f, 0x7f, 0xf9, 0x78, 0x10),
    (0x04, 0x3e, 0xfe, 0x3e, 0x3f, 0x78, 0x78, 0x10),
    (0x08, 0x1c, 0x7c, 0x7e, 0x3f, 0x3c, 0x38, 0x18),
    (0x00, 0x18, 0x3c, 0x7e, 0x3c, 0x3c, 0x3c, 0x3c),
    (0x10, 0x38, 0x3e, 0x7e, 0xfc, 0x3c, 0x1c, 0x18),
    (0x20, 0x7c, 0x7f, 0x7c, 0xfc, 0x1e, 0x1e, 0x08),
    (0x60, 0x7e, 0xfc, 0xfc, 0xfe, 0x9f, 0x1e, 0x08),
)

_SIGNAL_THRESHOLDS = (
    ("red_light", (5, 98, 16, 127, -2, 127)),
    ("green_light", (5, 98, -128, -10, 7, 127)),
)

def _signal_color(r, g, b):
    if r - g >= 20 and r - b >= 18:
        return 1
    if g - r >= 12 and g - b >= 13:
        return 2
    return 0

def signal_at(rgb, rect, expected=None):
    """Return a signal label and shape agreement for one tight ink box."""
    x, y, w, h = rect
    if min(w, h) < 11 or w > 2.1*h or h > 2.1*w:
        return None, 0
    get = rgb.get_pixel
    if expected is None:
        # The central shaft is inked across the supported upright poses.
        # Avoid a full grid on grayscale candidate boxes without colored ink.
        red = green = 0
        for i, j in ((4, 3), (4, 4), (3, 5), (4, 5), (3, 4)):
            k = _signal_color(*get(x+i*w//8, y+j*h//8))
            red += k == 1
            green += k == 2
        if max(red, green) < 2:
            return None, 0
        expected = "red_light" if red > green else "green_light"
    ink_id = 1 if expected == "red_light" else 2
    # Sample ink, neutral paper, and ink/paper brightness separately. This
    # rejects a red or green rectangular patch and e.g. a solid colored shirt.
    xs = [x + ((2*i+1)*w)//16 for i in range(8)]
    rows = []
    colored = neutral = 0
    paper_sum = ink_sum = 0
    for j in range(8):
        py = y + ((2*j+1)*h)//16
        row = 0
        for i in range(8):
            r, g, b = get(xs[i], py)
            bright = r + 2*g + b
            if _signal_color(r, g, b) == ink_id:
                row |= 1 << i
                colored += 1
                ink_sum += bright
            elif max(r, g, b) - min(r, g, b) <= 47 and max(r, g, b) >= 48:
                neutral += 1
                paper_sum += bright
        rows.append(row)
    if not 17 <= colored <= 49 or neutral * 100 < (64-colored)*54:
        return None, 0
    if paper_sum*colored < (ink_sum + 30*colored)*neutral:
        return None, 0

    best = 64
    for reference in _ARROW_ROWS:
        errors = 0
        for j in range(8):
            errors += _POP[rows[j] ^ reference[j]]
        if errors < best:
            best = errors
    if best > 12:
        return None, 0
    return expected, (64-best)/64.0

def signal_hits(rgb):
    """Find colored arrow signs independently of black-sign candidate ranking."""
    hits = []
    for name, threshold in _SIGNAL_THRESHOLDS:
        for blob in rgb.find_blobs([threshold], x_stride=2, y_stride=2,
                                   area_threshold=70, pixels_threshold=30, merge=False):
            rect = blob.rect()
            area = rect[2]*rect[3]
            pixels = blob.pixels()
            if 22*area <= pixels*100 <= 80*area:
                label, fit = signal_at(rgb, rect, expected=name)
                if label:
                    hits.append((label, rect, fit))
    return hits

class CameraLink:
    """Existing K210 -> C10B frame and C50C -> K210 mode command."""
    def __init__(self, uart):
        self.uart = uart
        self.serial = 0
        self.mode = 0
        self.last_command = 0
        self.task_id=0
        self.task_changed_ms=0
        self.completed_sign=0
        self.seen_command=False
        self.last_token=None
        self.buffer = bytearray(5)
        self.used = 0

    def read_mode(self, now):
        chunk = self.uart.read(64) if self.uart.any() else None
        buf = self.buffer
        for value in chunk or ():
            if self.used == 0 and value != 0xA6:
                continue
            buf[self.used] = value
            self.used += 1
            if self.used < 5:
                continue
            head, token, mode, target, checksum = buf
            self.used = 0
            if token <= 31 and mode <= 1 and (head ^ token ^ mode ^ target) == checksum:
                if not self.seen_command or target!=self.task_id or mode!=self.mode or token!=self.last_token:
                    if self.task_id and not target:self.completed_sign=self.task_id
                    if token!=self.last_token:self.completed_sign=0
                    self.task_changed_ms=now
                self.seen_command=True
                self.last_token=token
                self.task_id=target
                self.mode = mode
                self.last_command = now
            else:
                # Retain a possible next frame header after a dropped byte.
                for i in range(1, 5):
                    if buf[i] == 0xA6:
                        self.used = 5 - i
                        buf[:self.used] = buf[i:]
                        break
        if self.mode and time.ticks_diff(now, self.last_command) > 800:
            self.mode = 0

    def send(self, edges, sign, light, sign_visible=False):
        self.serial = (self.serial + 1) & 31
        state = 0x4000 | (self.serial << 9) | (self.mode << 7) | 41
        payload = struct.pack('<B5H2B', 0xCC, 320, 240, state, 210,
                              (edges << 9) | (0x0100 if sign_visible else 0), sign, light)
        bcc = 0
        for value in payload:
            bcc ^= value
        self.uart.write(payload + bytes((bcc, 0xDD)))
import ubinascii
WEIGHTS=ubinascii.a2b_base64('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')

# All recognition is completed before any overlay changes the image.
# Only fresh measurements go to the chassis; held boxes are display-only.
SIGN_MIN_CENTER_Y=120  # RUN: sign centers must enter the lower half. TEST: full screen.
CONFIRM_FRAMES=3
SIGN_CONFIRM_MS=1000
SIGN_GAP_MS=200
COLOR_SOURCE='green_fallback'  # 'green_fallback', 'original', 'received', 'combined'
MODEL_IDS=(5,6,12,10,11)

def original_green_cards(img):
    # Identical green thresholds, geometry and arrow test to proven original.
    cards=[]
    blobs=img.find_blobs([CARD_GREEN],pixels_threshold=60,area_threshold=100,merge=False)
    for blob in sorted(blobs,key=lambda b:b.pixels(),reverse=True)[:8]:
        x,y,w,h=blob.rect()
        if w<10 or h<12 or not .45<=w/float(h)<=1.65:continue
        if not .25<=blob.pixels()/float(w*h)<=.85:continue
        error=arrow_match(img,blob.rect(),CARD_GREEN)
        if error<=SHAPE_MAX_ERROR:cards.append(('GREEN',blob.rect(),error))
    return cards

def merged_cards(img):
    if COLOR_SOURCE=='original':return cards_from(img)
    added=[('RED' if name=='red_light' else 'GREEN',box,1.0-fit)
           for name,box,fit in signal_hits(img)]
    if COLOR_SOURCE=='received':return added
    if COLOR_SOURCE=='green_fallback':
        for card in original_green_cards(img):
            if not any(old[0]=='GREEN' and iou(card[1],old[1])>.45 for old in added):added.append(card)
        return added
    # Preserve successful upright detections and add tilted arrow support.
    result=cards_from(img)
    for card in added:
        if not any(card[0]==old[0] and iou(card[1],old[1])>.45 for old in result):result.append(card)
    return result

def measure_original_road(img):
    seeds=black_candidates(img)
    seeds.extend(screen_lines(img))
    lines=[]
    for seed in seeds:
        line=trace_line_outline(img,seed)
        if line:lines.append(line)
    lines=merge_display_lines(lines)
    del seeds
    gc.collect()
    lines=[trace_line_outline(img,line) for line in lines]
    return [line for line in lines if line and line.outline and verified_black_line(img,line)]

def merged_frame(img,link,tracker,now):
    link.read_mode(now)
    if len(tracker)<5:tracker.extend((False,link.mode))
    if len(tracker)<6:tracker.append(now)
    if tracker[4]!=link.mode:
        tracker[:]=[None,0,0,False,link.mode,now]
    fresh_cards=merged_cards(img)
    cards=stable_cards(fresh_cards,now)
    lines=measure_original_road(img)
    edges=edge_flags(lines)
    light=LIGHT_RED if any(c[0]=='RED' for c in cards) else LIGHT_GREEN if any(c[0]=='GREEN' for c in cards) else LIGHT_NONE
    found=[]
    # Never let a colored arrow become a black/white maneuver command.
    for box in candidates(img):
        if not link.mode and box[1]+box[3]/2.0<SIGN_MIN_CENTER_Y:continue
        if any(iou(box,c[1])>.25 for c in fresh_cards+cards):continue
        p=predict_features(extract_features(img,box),WEIGHTS)
        cls=accept(p)
        if cls>=0:found.append((p[cls],cls,box))
    winner=select_detection(found)
    if winner:
        gap_expired=tracker[3] and time.ticks_diff(now,tracker[2])>SIGN_GAP_MS
        if tracker[0] is None or winner[1]!=tracker[0][1] or iou(winner[2],tracker[0][2])<.2 or gap_expired:
            tracker[1]=1;tracker[5]=now
        else:tracker[1]+=1
        tracker[0]=winner;tracker[2]=now;tracker[3]=False
    else:
        tracker[3]=True
        if tracker[0] is not None and time.ticks_diff(now,tracker[2])>SIGN_GAP_MS:
            tracker[0]=None;tracker[1]=0
    # The blue confirmation box and transmitted command share the same gate.
    # A held display box alone must never send an old command.
    display_confirmed=tracker[0] is not None and tracker[1]>=CONFIRM_FRAMES and time.ticks_diff(now,tracker[5])>=SIGN_CONFIRM_MS
    confirmed=winner is not None and display_confirmed
    link.send(edges,MODEL_IDS[winner[1]] if confirmed else 0,light,bool(found))
    return cards,lines,edges,tracker[0],tracker[1],display_confirmed

def draw_merged(img,result,mode,fps,link=None):
    cards,lines,edges,sign,hits,confirmed=result
    for line in stable_lines(lines,time.ticks_ms()):
        for i in range(4):
            a,b=line.outline[i],line.outline[(i+1)%4]
            img.draw_line(int(a[0]),max(GROUND_TOP,int(a[1])),int(b[0]),max(GROUND_TOP,int(b[1])),color=(255,0,0),thickness=2)
    for name,box,error in cards:
        color=(255,48,48) if name=='RED' else (0,210,70)
        img.draw_rectangle(box,color=color,thickness=2)
        img.draw_string(box[0],max(14,box[1]-12),name,color=color)
    if sign:
        prob,cls,box=sign;color=(0,60,220) if confirmed else (0,180,255)
        img.draw_rectangle(box,color=color,thickness=2)
        img.draw_string(box[0],max(14,box[1]-12),'%s %.2f'%(NAMES[cls],prob),color=color)
    img.draw_rectangle(0,185,320,55,color=(255,105,185))
    img.draw_line(0,GROUND_TOP,319,GROUND_TOP,color=(0,255,255))
    img.draw_string(2,2,'%s %.1ffps E%d'%('TEST' if mode else 'RUN',fps,edges),color=(255,255,0))
    # Large central text follows the chassis's current task acknowledgement.
    now=time.ticks_ms();banner=None
    labels={5:'LEFT',6:'RIGHT',10:'STOP',11:'STRAIGHT',12:'YIELD'}
    if link is not None and link.task_id in labels:banner=labels[link.task_id]
    elif link is not None and link.seen_command and time.ticks_diff(now,link.task_changed_ms)<1000:banner='GO'
    elif sign and confirmed and (link is None or link.completed_sign!=MODEL_IDS[sign[1]]):banner=NAMES[sign[1]]
    if banner:
        x=max(0,(320-len(banner)*24)//2)
        img.draw_string(x,108,banner,color=(0,80,255),scale=3)

def run_camera():
    from fpioa_manager import fm
    from machine import UART
    fm.register(1,fm.fpioa.UART1_TX)
    fm.register(0,fm.fpioa.UART1_RX)
    link=CameraLink(UART(UART.UART1,115200,timeout=1,read_buf_len=64))
    lcd.init();sensor.reset();sensor.set_pixformat(sensor.RGB565);sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=1500)
    clock=time.clock();tracker=[None,0,0];last_log=0
    while True:
        clock.tick();img=sensor.snapshot();now=time.ticks_ms()
        result=merged_frame(img,link,tracker,now)
        draw_merged(img,result,link.mode,clock.fps(),link);lcd.display(img)
        if time.ticks_diff(now,last_log)>=1000:
            print('MERGED fps',clock.fps(),'edges',result[2],'sign',NAMES[result[3][1]] if result[3] else '-', 'heap',gc.mem_free())
            last_log=now
        result=None;img=None;gc.collect()

if __name__=='__main__':run_camera()
