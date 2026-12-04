import sensor, image, lcd, time, gc, sys
from maix import KPU

LABELS = ('RED', 'GREEN')
ANCHORS = (1.03, 0.95, 1.16, 1.13, 0.88, 0.87, 0.66, 0.69, 1.47, 1.44)
MODEL = '/sd/model-334531.kmodel'
THRESHOLD = 0.25  # Diagnostic threshold; raise after confirming detections.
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
                    threshold=THRESHOLD, nms_value=0.3, classes=2)
    last_log = time.ticks_ms()
    while True:
        source = sensor.snapshot()
        scaled = source.resize(224, 168)
        model_image.draw_rectangle(0, 0, 224, 224, color=(114, 114, 114), fill=True)
        model_image.draw_image(scaled, 0, 28)
        frame = model_image
        frame.pix_to_ai()
        task.run_with_output(frame)
        objects = task.regionlayer_yolo2()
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
        frame.draw_string(2, 2, 'YOLO %d T25' % (len(objects) if objects else 0), color=(255, 255, 0), scale=1)
        lcd.display(frame)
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
