import sensor, image, lcd, time, gc, sys
from maix import KPU

LABELS = ('STOP', 'LEFT', 'RIGHT', 'YIELD')
# Model index -> chassis sign ID; never send the model index directly.
CHASSIS_SIGN_IDS = (10, 5, 6, 12)
ANCHORS = (1.34, 0.78, 1.12, 0.53, 1.56, 1.03, 0.94, 0.47, 1.06, 0.59)
MODEL = '/sd/model-334570.kmodel'
THRESHOLD = 0.30  # Reject weak detections before duplicate filtering and tracking.

LABELS = ('STOP', 'LEFT', 'RIGHT', 'YIELD')
CONFIRM_FRAMES = 3
DISPLAY_HOLD_MS = 200
TRACK_FRAME_GAP_MS = 1000
ARROW_DIRECTION_MARGIN = 0.012
tracks = []

def luminance(pixel):
    if isinstance(pixel,int): return pixel
    return (77*pixel[0]+150*pixel[1]+29*pixel[2])>>8

ARROW_GRID = ((0.26923, 0.11538), (0.34615, 0.11538), (0.42308, 0.11538), (0.5, 0.11538), (0.57692, 0.11538), (0.65385, 0.11538), (0.73077, 0.11538), (0.19231, 0.19231), (0.26923, 0.19231), (0.34615, 0.19231), (0.42308, 0.19231), (0.5, 0.19231), (0.57692, 0.19231), (0.65385, 0.19231), (0.73077, 0.19231), (0.80769, 0.19231), (0.11538, 0.26923), (0.19231, 0.26923), (0.26923, 0.26923), (0.34615, 0.26923), (0.42308, 0.26923), (0.5, 0.26923), (0.57692, 0.26923), (0.65385, 0.26923), (0.73077, 0.26923), (0.80769, 0.26923), (0.88462, 0.26923), (0.11538, 0.34615), (0.19231, 0.34615), (0.26923, 0.34615), (0.34615, 0.34615), (0.42308, 0.34615), (0.5, 0.34615), (0.57692, 0.34615), (0.65385, 0.34615), (0.73077, 0.34615), (0.80769, 0.34615), (0.88462, 0.34615), (0.11538, 0.42308), (0.19231, 0.42308), (0.26923, 0.42308), (0.34615, 0.42308), (0.42308, 0.42308), (0.5, 0.42308), (0.57692, 0.42308), (0.65385, 0.42308), (0.73077, 0.42308), (0.80769, 0.42308), (0.88462, 0.42308), (0.11538, 0.5), (0.19231, 0.5), (0.26923, 0.5), (0.34615, 0.5), (0.42308, 0.5), (0.5, 0.5), (0.57692, 0.5), (0.65385, 0.5), (0.73077, 0.5), (0.80769, 0.5), (0.88462, 0.5), (0.11538, 0.57692), (0.19231, 0.57692), (0.26923, 0.57692), (0.34615, 0.57692), (0.42308, 0.57692), (0.5, 0.57692), (0.57692, 0.57692), (0.65385, 0.57692), (0.73077, 0.57692), (0.80769, 0.57692), (0.88462, 0.57692), (0.11538, 0.65385), (0.19231, 0.65385), (0.26923, 0.65385), (0.34615, 0.65385), (0.42308, 0.65385), (0.5, 0.65385), (0.57692, 0.65385), (0.65385, 0.65385), (0.73077, 0.65385), (0.80769, 0.65385), (0.88462, 0.65385), (0.11538, 0.73077), (0.19231, 0.73077), (0.26923, 0.73077), (0.34615, 0.73077), (0.42308, 0.73077), (0.5, 0.73077), (0.57692, 0.73077), (0.65385, 0.73077), (0.73077, 0.73077), (0.80769, 0.73077), (0.88462, 0.73077), (0.19231, 0.80769), (0.26923, 0.80769), (0.34615, 0.80769), (0.42308, 0.80769), (0.5, 0.80769), (0.57692, 0.80769), (0.65385, 0.80769), (0.73077, 0.80769), (0.80769, 0.80769), (0.26923, 0.88462), (0.34615, 0.88462), (0.42308, 0.88462), (0.5, 0.88462), (0.57692, 0.88462), (0.65385, 0.88462), (0.73077, 0.88462))
ARROW_REFERENCES = ((0.29318, 0.25579, 0.25946, 0.27266, 0.30939, 0.45988, 0.62903, 0.22944, 0.21133, 0.21963, 0.19706, 0.19396, 0.18934, 0.1847, 0.20777, 0.49625, 0.24344, 0.19269, 0.17567, 0.52588, 0.5685, 0.34739, 0.22799, 0.20439, 0.17084, 0.18168, 0.4948, 0.2057, 0.18184, 0.658, 0.86345, 0.71502, 0.52132, 0.34358, 0.31125, 0.16531, 0.14769, 0.22199, 0.21778, 0.17941, 0.53105, 0.90076, 0.81781, 0.91306, 0.82124, 0.83212, 0.3631, 0.12378, 0.12346, 0.21304, 0.20586, 0.307, 0.66293, 0.72986, 0.2755, 0.32787, 0.75745, 0.79699, 0.13986, 0.12829, 0.19606, 0.17656, 0.20877, 0.2514, 0.23701, 0.20995, 0.20634, 0.67364, 0.81869, 0.23784, 0.13918, 0.25991, 0.1676, 0.17677, 0.18769, 0.16762, 0.1722, 0.19812, 0.62142, 0.61042, 0.162, 0.15768, 0.5514, 0.20499, 0.17562, 0.17586, 0.16613, 0.15819, 0.24637, 0.50029, 0.34628, 0.15345, 0.23168, 0.49827, 0.24232, 0.21327, 0.20309, 0.20066, 0.22769, 0.20756, 0.1737, 0.21619, 0.60309, 0.41627, 0.2862, 0.26022, 0.26823, 0.29313, 0.35626), (0.4699, 0.27855, 0.23307, 0.2328, 0.25534, 0.32883, 0.59111, 0.35121, 0.18006, 0.19212, 0.20371, 0.18219, 0.18593, 0.19484, 0.20696, 0.39114, 0.42834, 0.18012, 0.1761, 0.22378, 0.25714, 0.51975, 0.70657, 0.27276, 0.16034, 0.13695, 0.37067, 0.25795, 0.19612, 0.24369, 0.76911, 0.82165, 0.7778, 0.83436, 0.81475, 0.24288, 0.14491, 0.14891, 0.20424, 0.18067, 0.5971, 0.88503, 0.51789, 0.55773, 0.89332, 0.78948, 0.42995, 0.14732, 0.13782, 0.18502, 0.20877, 0.8422, 0.81142, 0.15387, 0.67668, 0.71011, 0.35278, 0.24273, 0.14199, 0.12604, 0.19907, 0.20466, 0.81778, 0.67797, 0.15253, 0.1659, 0.17228, 0.16458, 0.16035, 0.12409, 0.12378, 0.24976, 0.22101, 0.67306, 0.47655, 0.19351, 0.18796, 0.18912, 0.20786, 0.18994, 0.15328, 0.21448, 0.48014, 0.20049, 0.27606, 0.32489, 0.19329, 0.18847, 0.20523, 0.2177, 0.19037, 0.17382, 0.49431, 0.47578, 0.21035, 0.16271, 0.15227, 0.15932, 0.17809, 0.18195, 0.20631, 0.40795, 0.64568, 0.34045, 0.16377, 0.15171, 0.15969, 0.26764, 0.53124))

def arrow_direction(img,box):
    x,y,w,h=box[:4]
    values=[]
    for fx,fy in ARROW_GRID:
        px=max(0,min(img.width()-1,int(x+fx*w)))
        py=max(0,min(img.height()-1,int(y+fy*h)))
        values.append(luminance(img.get_pixel(px,py)))
    low,high=min(values),max(values)
    if high-low<max(1,high)*.20:return -1,0
    values=[(v-low)/float(high-low) for v in values]
    distances=[sum((a-b)**2 for a,b in zip(values,ref))/len(values) for ref in ARROW_REFERENCES]
    margin=abs(distances[0]-distances[1])
    if margin<ARROW_DIRECTION_MARGIN:return -1,margin
    return (1 if distances[0]<distances[1] else 2),margin

def overlap(a,b):
    inter=max(0,min(a[0]+a[2],b[0]+b[2])-max(a[0],b[0]))*max(0,min(a[1]+a[3],b[1]+b[3])-max(a[1],b[1]))
    aa,bb=a[2]*a[3],b[2]*b[3]
    if not aa or not bb:return 0,0
    return inter/float(aa+bb-inter),inter/float(min(aa,bb))

def refine_objects(img,objects):
    candidates=[]
    uncertain=0
    for original in objects or []:
        if len(original)<5 or original[2]<=0 or original[3]<=0:continue
        obj=list(original);cls=int(obj[4])
        if not 0<=cls<4:continue
        if len(obj)>5 and float(obj[5])<(0.30 if cls==3 else 0.45):continue
        if cls in (1,2):
            direction,score=arrow_direction(img,obj)
            if direction<0:
                uncertain+=1
                continue
            obj[4]=direction
        candidates.append(obj)
    candidates.sort(key=lambda o:float(o[5]) if len(o)>5 else o[2]*o[3],reverse=True)
    kept=[]
    for obj in candidates:
        if any(overlap(obj,b)[0]>.25 or overlap(obj,b)[1]>.75 for b in kept):continue
        kept.append(obj)
        if len(kept)>=8:break
    return kept,uncertain

def confirmed_objects(objects,now):
    global tracks
    remaining=[t for t in tracks if time.ticks_diff(now,t[1])<=TRACK_FRAME_GAP_MS]
    updated=[]
    visible=[]
    for obj in objects:
        best=None;distance=.6
        for old in remaining:
            b=old[0]
            d=(((obj[0]+obj[2]/2)-(b[0]+b[2]/2))**2+((obj[1]+obj[3]/2)-(b[1]+b[3]/2))**2)**.5/max(1,obj[2],obj[3],b[2],b[3])
            if d<distance:best,distance=old,d
        hits=1;box=list(obj)
        if best is not None:
            remaining.remove(best)
            if int(best[0][4])==int(obj[4]) and best[3]:
                hits=best[2]+1
                for i in range(4):box[i]=int(.7*obj[i]+.3*best[0][i])
        updated.append((box,now,hits,True))
        if hits>=CONFIRM_FRAMES:visible.append(box)
    for old in remaining:
        if time.ticks_diff(now,old[1])>DISPLAY_HOLD_MS:
            continue
        # A missing frame breaks confirmation, but a previously confirmed box may be held for display.
        updated.append((old[0],old[1],old[2],False))
        if old[2]>=CONFIRM_FRAMES:visible.append(old[0])
    tracks=updated[:16]
    return visible

task = None
try:
    lcd.init(type=1)
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.run(1)
    sensor.skip_frames(time=1000)
    model_image = image.Image(size=(224, 224), copy_to_fb=False)
    task = KPU()
    task.load_kmodel(MODEL)
    task.init_yolo2(ANCHORS, anchor_num=5, img_w=224, img_h=224,
                    net_w=224, net_h=224, layer_w=7, layer_h=7,
                    threshold=THRESHOLD, nms_value=0.2, classes=4)
    clock = time.clock()
    last_log = time.ticks_ms()
    while True:
        clock.tick()
        source = sensor.snapshot()
        scaled = source.resize(224, 168)
        model_image.draw_rectangle(0, 0, 224, 224, color=(114, 114, 114), fill=True)
        model_image.draw_image(scaled, 0, 28)
        del scaled
        del source
        frame = model_image
        frame.pix_to_ai()
        task.run_with_output(frame)
        raw_objects = task.regionlayer_yolo2()
        raw_count = len(raw_objects) if raw_objects else 0
        candidates, uncertain = refine_objects(frame, raw_objects)
        objects = confirmed_objects(candidates, time.ticks_ms())
        if time.ticks_diff(time.ticks_ms(), last_log) >= 1000:
            print('YOLO objects:', objects)
            last_log = time.ticks_ms()
        if objects:
            for obj in objects:
                idx = int(obj[4])
                if 0 <= idx < len(LABELS):
                    x, y, w, h = obj[0:4]
                    frame.draw_rectangle((x, y, w, h), color=(0, 180, 255), thickness=2)
                    frame.draw_string(x, max(0, y - 14), LABELS[idx], color=(0, 180, 255), scale=1)
        frame.draw_string(2, 2, '%.1ff R%d C%d OK%d' % (clock.fps(), raw_count, len(candidates), len(objects)), color=(255, 255, 0), scale=1)
        lcd.display(frame)
        gc.collect()
except Exception as e:
    sys.print_exception(e)
    try:
        screen = image.Image(size=(224, 224))
        screen.draw_string(0, 10, 'MODEL ERROR: see IDE', color=(255, 0, 0))
        lcd.display(screen)
    except Exception:
        pass
finally:
    if task is not None:
        task.deinit()
    gc.collect()
