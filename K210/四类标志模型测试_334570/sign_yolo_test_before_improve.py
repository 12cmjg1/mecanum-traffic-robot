import sensor, image, lcd, time, gc, sys
from maix import KPU

LABELS = ('STOP', 'LEFT', 'RIGHT', 'YIELD')
# Model index -> chassis sign ID; never send the model index directly.
CHASSIS_SIGN_IDS = (10, 5, 6, 12)
ANCHORS = (1.34, 0.78, 1.12, 0.53, 1.56, 1.03, 0.94, 0.47, 1.06, 0.59)
MODEL = '/sd/model-334570.kmodel'
THRESHOLD = 0.50  # Reject weak detections before duplicate filtering and tracking.

def remove_duplicate_boxes(objects):
    # CanMV detections: x, y, width, height, class_id[, confidence].
    candidates = [o for o in (objects or []) if o[2] > 0 and o[3] > 0]
    candidates.sort(key=lambda o: float(o[5]) if len(o) > 5 else o[2]*o[3], reverse=True)
    kept = []
    for box in candidates:
        duplicate = False
        for old in kept:
            if int(box[4]) != int(old[4]):
                continue
            overlap = max(0, min(box[0]+box[2], old[0]+old[2])-max(box[0], old[0])) * max(0, min(box[1]+box[3], old[1]+old[3])-max(box[1], old[1]))
            a, b = box[2]*box[3], old[2]*old[3]
            if overlap / float(a+b-overlap) > 0.20 or overlap / float(min(a,b)) > 0.75:
                duplicate = True
                break
        if not duplicate:
            kept.append(box)
    return kept
tracks = []

def stable_boxes(objects, now):
    global tracks
    remaining = list(tracks)
    updated = []
    for obj in objects:
        best = None
        best_distance = 0.7
        for old in remaining:
            b = old[0]
            if int(b[4]) != int(obj[4]):
                continue
            dx = (b[0]+b[2]/2.0)-(obj[0]+obj[2]/2.0)
            dy = (b[1]+b[3]/2.0)-(obj[1]+obj[3]/2.0)
            distance = (dx*dx+dy*dy)**0.5/max(12, b[2], b[3], obj[2], obj[3])
            if distance < best_distance:
                best, best_distance = old, distance
        box = list(obj)
        if best is not None:
            remaining.remove(best)
            for i in range(4):
                box[i] = int(best[0][i]*0.35 + obj[i]*0.65 + 0.5)
        updated.append((box, now))
    # Display-only hold; these predicted boxes must not become fresh driving commands.
    for old in remaining:
        if time.ticks_diff(now, old[1]) <= 150:
            updated.append(old)
    tracks = updated
    return [old[0] for old in tracks]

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
        objects = remove_duplicate_boxes(task.regionlayer_yolo2())
        raw_count = len(objects)
        objects = stable_boxes(objects, time.ticks_ms())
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
        frame.draw_string(2, 2, '%.1ffps N%d' % (clock.fps(), raw_count), color=(255, 255, 0), scale=1)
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
