import sensor, image, lcd, time, gc

# Adjust these LAB thresholds for the actual lighting.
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


"""Small-memory proportional scan geometry, shared with the board script."""
LINE_SCAN_COUNT = 20
LINE_SUPPORT_RATIO = 0.60
LINE_GAP_RATIO = 0.22
LINE_STRAIGHT_ERROR_RATIO = 0.015
LINE_MAX_HYPOTHESES = 96

def adaptive_runs(img, fixed, vertical):
    size = img.width() if vertical else img.height()
    step = 1  # Avoid sampling over thin distant lines; not a size acceptance rule.
    values = [line_luma(img, p, fixed) if vertical else line_luma(img, fixed, p)
              for p in range(0,size,step)]
    low,high=min(values),max(values)
    # Relative contrast, rather than an absolute black brightness limit.
    if high-low < max(1, high)*0.12:
        return []
    threshold=low+(high-low)*0.38
    result=[]
    i=0
    while i<len(values):
        if values[i]>threshold:
            i+=1
            continue
        start=i
        while i<len(values) and values[i]<=threshold:
            i+=1
        center=(start+i-1)*step/2.0
        # No minimum or maximum tape width. Screen sampling is only a speed limit.
        result.append((fixed,center,(i-start)*step))
    return result

def adaptive_line_fit(groups, cross_size, scan_size):
    # Keep candidate positions spread across each scan, with bounded work.
    groups=[g if len(g)<=6 else [g[i*(len(g)-1)//5] for i in range(6)] for g in groups]
    populated=[g for g in groups if g]
    if len(populated)<2:
        return None
    best=[]
    best_score=0
    # Sample anchors throughout populated rows, including short local segments.
    anchors=populated[::max(1,(len(populated)+3)//4)]
    if anchors[-1] is not populated[-1]:
        anchors.append(populated[-1])
    total=sum(len(anchors[i])*len(anchors[j]) for i in range(len(anchors)-1) for j in range(i+1,len(anchors)))
    stride=max(1,(total+LINE_MAX_HYPOTHESES-1)//LINE_MAX_HYPOTHESES)
    serial=0
    for ai in range(len(anchors)-1):
        for bi in range(ai+1,len(anchors)):
            for a in anchors[ai]:
                for b in anchors[bi]:
                    serial+=1
                    if (serial-1)%stride:
                        continue
                    if b[0]-a[0]<scan_size*.12:
                        continue
                    slope=(b[1]-a[1])/(b[0]-a[0]); offset=a[1]-slope*a[0]
                    support=[]
                    for group in groups:
                        if not group:
                            continue
                        p=min(group,key=lambda p:abs(p[1]-slope*p[0]-offset))
                        if abs(p[1]-slope*p[0]-offset)<=cross_size*LINE_STRAIGHT_ERROR_RATIO:
                            support.append(p)
                    if len(support)<4:
                        continue
                    span=support[-1][0]-support[0][0]
                    expected=1+span/(scan_size/LINE_SCAN_COUNT)
                    if len(support)<expected*LINE_SUPPORT_RATIO:
                        continue
                    if span<=0 or max(support[i+1][0]-support[i][0] for i in range(len(support)-1))>span*LINE_GAP_RATIO:
                        continue
                    avg_width=sum(p[2] for p in support)/len(support)
                    # Dimensionless slenderness rejects large dark surfaces.
                    score=len(support)*span/(avg_width+cross_size*.01)
                    if span*(1+slope*slope)**.5>=avg_width*3 and score>best_score:
                        best,best_score=support,score
    if not best:
        return None
    mt=sum(p[0] for p in best)/len(best); mc=sum(p[1] for p in best)/len(best)
    den=sum((p[0]-mt)**2 for p in best)
    if not den:
        return None
    slope=sum((p[0]-mt)*(p[1]-mc) for p in best)/den
    mw=sum(p[2] for p in best)/len(best)
    ws=sum((p[0]-mt)*(p[2]-mw) for p in best)/den
    # Fit perspective width growth instead of requiring parallel sides.
    consistent=[p for p in best if abs(p[2]-(mw+ws*(p[0]-mt)))<=max(cross_size*.01,p[2]*.5)]
    if len(consistent)<max(4,len(best)*LINE_SUPPORT_RATIO):
        return None
    return consistent,slope,mc-slope*mt,mw,ws,mt

def adaptive_dark_lines(img):
    result=[]
    for vertical in (True,False):
        scan_size=img.height() if vertical else img.width()
        cross_size=img.width() if vertical else img.height()
        groups=[adaptive_runs(img,int((i+.5)*scan_size/LINE_SCAN_COUNT),vertical)
                for i in range(LINE_SCAN_COUNT)]
        for attempt in range(4):
            fit=adaptive_line_fit(groups,cross_size,scan_size)
            if not fit:
                break
            points,slope,offset,mw,ws,mt=fit
            first,last=points[0][0],points[-1][0]
            c0,c1=slope*first+offset,slope*last+offset
            w0,w1=max(cross_size*.005,mw+ws*(first-mt)),max(cross_size*.005,mw+ws*(last-mt))
            outline=[(c0-w0/2,first),(c1-w1/2,last),(c1+w1/2,last),(c0+w0/2,first)]
            axis=(c0,first,c1,last)
            if not vertical:
                outline=[(y,x) for x,y in outline]
                axis=(first,c0,last,c1)
            line=RoadLine(tuple(int(v) for v in axis),mw,outline)
            result.append(line)
            for group in groups:
                group[:]=[p for p in group if p not in points]
    return result

GROUND_TOP_RATIO = 0.45
GROUND_MIN_ASPECT = 2.5
ground_debug = (0,0)

def fast_ground_lines(img):
    global ground_debug
    top=int(img.height()*GROUND_TOP_RATIO)
    roi=(0,top,img.width(),img.height()-top)
    w,h=roi[2],roi[3]
    regions=[roi,(0,top,w//2,h),(w//2,top,w-w//2,h),
             (0,top,w,h//2),(0,top+h//2,w,h-h//2)]
    candidates=[]
    for region in regions:
        mean=img.get_statistics(roi=region).l_mean()
        dark_limit=max(1,min(90,int(mean*.90)))
        area=region[2]*region[3]
        blobs=img.find_blobs([(0,dark_limit,-128,127,-128,127)],roi=region,
                             x_stride=1,y_stride=1,pixels_threshold=max(1,int(area*.0005)),
                             area_threshold=max(1,int(area*.0005)),merge=False)
        candidates.extend(sorted(blobs,key=lambda b:b.pixels(),reverse=True)[:4])
    result=[]
    shape_count=0
    for blob in candidates:
        if not hasattr(blob,'major_axis_line'):
            continue
        axis=blob.major_axis_line()
        dx,dy=axis[2]-axis[0],axis[3]-axis[1]
        length=(dx*dx+dy*dy)**.5
        if not length:
            continue
        width=blob.pixels()/length
        if length<width*GROUND_MIN_ASPECT:
            continue
        shape_count+=1
        nx,ny=-dy/length,dx/length
        support=valid=0
        for i in range(8):
            x=axis[0]+dx*(i+.5)/8
            y=axis[1]+dy*(i+.5)/8
            d=width*1.2
            samples=[(int(x),int(y)),(int(x+nx*d),int(y+ny*d)),(int(x-nx*d),int(y-ny*d))]
            if not all(0<=px<img.width() and top<=py<img.height() for px,py in samples):
                continue
            valid+=1
            center=line_luma(img,samples[0][0],samples[0][1])
            outside=[line_luma(img,px,py) for px,py in samples[1:]]
            if max(outside)-center>=max(1,max(outside))*.08:
                support+=1
        if valid==0 or support<valid*.35:
            continue
        outline=[(axis[0]+nx*width/2,axis[1]+ny*width/2),
                 (axis[2]+nx*width/2,axis[3]+ny*width/2),
                 (axis[2]-nx*width/2,axis[3]-ny*width/2),
                 (axis[0]-nx*width/2,axis[1]-ny*width/2)]
        if hasattr(blob,'min_corners'):
            outline=blob.min_corners()
        result.append(RoadLine(axis,width,outline))
    ground_debug=(len(candidates),shape_count)
    return result

lcd.init()
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=1500)
clock=time.clock()
frame_counter=0
while True:
    clock.tick()
    img=sensor.snapshot()
    cards=stable_cards(cards_from(img),time.ticks_ms())
    lines=fast_ground_lines(img)
    lines=stable_lines(lines,time.ticks_ms())
    for line in lines:
        points=line.outline
        for i in range(4):
            a,b=points[i],points[(i+1)%4]
            img.draw_line(int(a[0]),int(a[1]),int(b[0]),int(b[1]),color=(255,0,0),thickness=2)
    for name,box,error in cards:
        img.draw_rectangle(box,color=(0,180,255),thickness=2)
        img.draw_string(box[0],max(0,box[1]-12),name,color=(0,180,255),scale=1)
    img.draw_rectangle(0,185,320,55,color=(255,105,185))
    img.draw_string(2,2,'%.1ffps B%d S%d L%d'%(clock.fps(),ground_debug[0],ground_debug[1],len(lines)),color=(255,255,0))
    img.draw_line(0,int(img.height()*GROUND_TOP_RATIO),319,int(img.height()*GROUND_TOP_RATIO),color=(0,255,255))
    lcd.display(img)
    img=None
    lines=None
    cards=None
    frame_counter+=1
    if frame_counter%8==0:
        gc.collect()
