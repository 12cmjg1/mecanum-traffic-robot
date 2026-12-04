# K210 / CanMV. Run from IDE first, then optionally save as main.py.
# Select the subject before running. Press the camera's BOOT key to save.
SUBJECT = 1  # 1 red, 2 green, 3 forward-right, 4 forward-left, 5 stop, 6 yield, 7 straight
AUTO_CAPTURE = False
CAPTURE_INTERVAL_MS = 1500
MAX_PHOTOS_PER_RUN = 200
DATASET_ROOT = '/sd/traffic_dataset'

# Align ONE complete target tightly inside this guide.
# True writes a fixed-box YOLO PRELABEL. Inspect/adjust these boxes on a PC.
WRITE_BOX_PRELABEL = True
GUIDE_BOX = (80, 55, 160, 145)  # x, y, width, height in a 320x240 frame
JPEG_QUALITY = 90
HORIZONTAL_MIRROR = False
VERTICAL_FLIP = False

CLASSES = ('red_light', 'green_light', 'forward_right', 'forward_left',
           'stop', 'yield', 'straight')

import os
import gc
import time
import sensor
import lcd
import sys
from fpioa_manager import fm
from board import board_info
from maix import GPIO


def label_line(subject, box, width=320, height=240):
    if subject < 1 or subject > len(CLASSES):
        raise ValueError('SUBJECT must be 1..7')
    x,y,w,h = box
    if w <= 0 or h <= 0 or x < 0 or y < 0 or x+w > width or y+h > height:
        raise ValueError('GUIDE_BOX is outside the frame')
    return '%d %.6f %.6f %.6f %.6f\n' % (
        subject-1, (x+w/2)/width, (y+h/2)/height, w/width, h/height)


def ensure_directory(path):
    try:
        os.stat(path)
    except OSError:
        os.mkdir(path)


def prepare_storage():
    os.stat('/sd')
    ensure_directory(DATASET_ROOT)
    for part in ('images', 'labels', 'metadata'):
        ensure_directory(DATASET_ROOT+'/'+part)
    for part in ('images', 'labels'):
        ensure_directory(DATASET_ROOT+'/'+part+'/'+CLASSES[SUBJECT-1])
    classes_path = DATASET_ROOT+'/classes.txt'
    expected = '\n'.join(CLASSES)+'\n'
    try:
        with open(classes_path,'r') as stream:
            existing = stream.read()
        if existing != expected:
            raise ValueError('Existing classes.txt differs; use a new DATASET_ROOT')
    except OSError:
        with open(classes_path,'w') as stream:
            stream.write(expected)


def next_number():
    prefix = CLASSES[SUBJECT-1]+'_'
    last = 0
    folder = DATASET_ROOT+'/images/'+CLASSES[SUBJECT-1]
    for name in os.listdir(folder):
        if name.startswith(prefix) and name.endswith('.jpg'):
            try:
                last = max(last,int(name[len(prefix):-4]))
            except ValueError:
                pass
    return last+1


def save_capture(img, number):
    stem = '%s_%06d' % (CLASSES[SUBJECT-1],number)
    image_path = DATASET_ROOT+'/images/'+CLASSES[SUBJECT-1]+'/'+stem+'.jpg'
    label_path = DATASET_ROOT+'/labels/'+CLASSES[SUBJECT-1]+'/'+stem+'.txt'
    marker_path = DATASET_ROOT+'/metadata/'+stem+'.pending'
    # A pending marker identifies a partial save after card removal/power loss.
    with open(marker_path,'w') as stream:
        stream.write('Capture in progress\n')
    img.save(image_path,quality=JPEG_QUALITY)
    if WRITE_BOX_PRELABEL:
        with open(label_path,'w') as stream:
            stream.write(label_line(SUBJECT,GUIDE_BOX))
    manifest_path = DATASET_ROOT+'/captures.csv'
    with open(manifest_path,'a') as stream:
        stream.write('%s,%d,%s,%s,%d,%d,%d,%d\n' % (
            stem,SUBJECT-1,CLASSES[SUBJECT-1],
            'fixed_box_review_required' if WRITE_BOX_PRELABEL else 'needs_box',
            GUIDE_BOX[0],GUIDE_BOX[1],GUIDE_BOX[2],GUIDE_BOX[3]))
    os.remove(marker_path)
    return stem


def run():
    label_line(SUBJECT,GUIDE_BOX)
    if CAPTURE_INTERVAL_MS < 250 or MAX_PHOTOS_PER_RUN < 1:
        raise ValueError('Invalid capture interval or photo limit')
    prepare_storage()
    number = next_number()
    fm.register(board_info.BOOT_KEY,fm.fpioa.GPIOHS0,force=True)
    button = GPIO(GPIO.GPIOHS0,GPIO.IN,GPIO.PULL_NONE)
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.set_hmirror(HORIZONTAL_MIRROR)
    sensor.set_vflip(VERTICAL_FLIP)
    sensor.skip_frames(time=1800)
    # Freeze the settled gains, matching fixed-lighting color calibration.
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)
    sensor.skip_frames(time=200)
    clock = time.clock()
    saved = 0
    stable = button.value()
    raw_previous = stable
    changed_ms = time.ticks_ms()
    last_save = changed_ms
    flash_ms = changed_ms-1000
    while True:
        clock.tick()
        img = sensor.snapshot()
        now = time.ticks_ms()
        raw = button.value()
        if raw != raw_previous:
            changed_ms = now
            raw_previous = raw
        pressed = False
        if raw != stable and time.ticks_diff(now,changed_ms) >= 35:
            stable = raw
            pressed = stable == 0
        should_save = (time.ticks_diff(now,last_save) >= CAPTURE_INTERVAL_MS
                       if AUTO_CAPTURE else pressed)
        if should_save and saved < MAX_PHOTOS_PER_RUN:
            # Save the clean sensor image BEFORE drawing the overlay.
            stem = save_capture(img,number)
            print('[SAVED]',stem)
            number += 1
            saved += 1
            last_save = time.ticks_ms()
            flash_ms = last_save
            gc.collect()
        ink = (0,255,100) if time.ticks_diff(now,flash_ms) < 400 else (0,190,255)
        img.draw_rectangle(GUIDE_BOX,color=ink,thickness=2)
        img.draw_string(3,3,'%d %s' % (SUBJECT,CLASSES[SUBJECT-1]),
                        color=(255,255,255),scale=2)
        img.draw_string(3,25,'SAVED %d/%d' % (saved,MAX_PHOTOS_PER_RUN),color=(255,255,255))
        message = 'LIMIT REACHED' if saved >= MAX_PHOTOS_PER_RUN else (
            'AUTO CAPTURE' if AUTO_CAPTURE else 'BOOT: SAVE ONE')
        img.draw_string(3,222,message,color=(255,255,255))
        lcd.display(img)
        time.sleep_ms(5)


lcd.init()
try:
    run()
except Exception as error:
    print('[CAPTURE ERROR]')
    sys.print_exception(error)
    try:
        lcd.clear((40,0,0))
        lcd.draw_string(3,10,'CAPTURE ERROR - CHECK IDE',(255,255,255),(40,0,0))
        lcd.draw_string(3,35,type(error).__name__,(255,255,255),(40,0,0))
    except Exception:
        pass
