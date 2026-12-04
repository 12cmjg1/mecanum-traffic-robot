# K210 / CanMV. BOOT short press: next class; hold: start/stop frame recording.
START_SUBJECT = 1
HOLD_MS = 600
DEBOUNCE_MS = 35
JPEG_QUALITY = 85
MAX_SESSION_FRAMES = 2000
DATASET_ROOT = '/sd/traffic_recordings'
WRITE_BOX_PRELABEL = False
GUIDE_BOX = (80, 55, 160, 145)
HORIZONTAL_MIRROR = False
VERTICAL_FLIP = False

CLASSES = ('red_light', 'green_light', 'forward_right', 'forward_left',
           'stop', 'yield', 'straight')
DISPLAY_NAMES = ('RED LIGHT', 'GREEN LIGHT', 'FORWARD RIGHT', 'FORWARD LEFT',
                 'STOP', 'YIELD', 'STRAIGHT')

import os
import gc
import time
import sensor
import lcd
import sys
from board import board_info
from fpioa_manager import fm
from maix import GPIO


class CaptureKey:
    def __init__(self, raw, now):
        self.raw = self.stable = raw
        self.changed = now
        self.pressed = now if raw == 0 else None
        self.long_sent = raw == 0

    def update(self, raw, now):
        if raw != self.raw:
            self.raw = raw
            self.changed = now
        if raw != self.stable and time.ticks_diff(now,self.changed) >= DEBOUNCE_MS:
            self.stable = raw
            if raw == 0:
                self.pressed = now
                self.long_sent = False
            else:
                duration = time.ticks_diff(now,self.pressed) if self.pressed is not None else 0
                self.pressed = None
                if not self.long_sent:
                    return 'toggle' if duration >= HOLD_MS else 'next'
        if self.stable == 0 and self.raw == 0 and self.pressed is not None:
            if not self.long_sent and time.ticks_diff(now,self.pressed) >= HOLD_MS:
                self.long_sent = True
                return 'toggle'
        return None


def directory(path):
    try:
        os.stat(path)
    except OSError:
        os.mkdir(path)


def setup_storage():
    os.stat('/sd')
    directory(DATASET_ROOT)
    text = '\n'.join(CLASSES)+'\n'
    try:
        with open(DATASET_ROOT+'/classes.txt','r') as stream:
            if stream.read() != text:
                raise ValueError('Existing dataset has different classes')
    except OSError:
        with open(DATASET_ROOT+'/classes.txt','w') as stream:
            stream.write(text)
    directory(DATASET_ROOT+'/sessions')
    last = 0
    for name in os.listdir(DATASET_ROOT+'/sessions'):
        if name.startswith('session_'):
            try:
                last = max(last,int(name[8:]))
            except ValueError:
                pass
    return last+1


def start_session(number,subject):
    path = DATASET_ROOT+'/sessions/session_%06d' % number
    # mkdir deliberately fails on an existing session, preventing overwrites.
    os.mkdir(path)
    os.mkdir(path+'/images')
    if WRITE_BOX_PRELABEL:
        os.mkdir(path+'/labels')
    with open(path+'/session.txt','w') as stream:
        stream.write('class_id=%d\nclass_name=%s\nbox_prelabel=%d\n' % (
            subject,CLASSES[subject],int(WRITE_BOX_PRELABEL)))
    with open(path+'/.recording','w') as stream:
        stream.write('Recording unfinished\n')
    return path


def save_frame(img,path,index,subject):
    stem = 'frame_%06d' % index
    # Raw frame is saved before screen decoration. Atomic final name on completion.
    pending = path+'/images/'+stem+'.part.jpg'
    final = path+'/images/'+stem+'.jpg'
    img.save(pending,quality=JPEG_QUALITY)
    if WRITE_BOX_PRELABEL:
        x,y,w,h = GUIDE_BOX
        with open(path+'/labels/'+stem+'.txt','w') as stream:
            stream.write('%d %.6f %.6f %.6f %.6f\n' % (
                subject,(x+w/2)/320,(y+h/2)/240,w/320,h/240))
    os.rename(pending,final)


def finish_session(path,count):
    with open(path+'/complete.txt','w') as stream:
        stream.write('frames=%d\n' % count)
    os.remove(path+'/.recording')
    if hasattr(os,'sync'):
        os.sync()


def run():
    if not 1 <= START_SUBJECT <= 7 or HOLD_MS < 300:
        raise ValueError('Invalid subject or hold duration')
    x,y,w,h = GUIDE_BOX
    if x < 0 or y < 0 or w <= 0 or h <= 0 or x+w > 320 or y+h > 240:
        raise ValueError('Invalid GUIDE_BOX')
    next_session = setup_storage()
    fm.register(board_info.BOOT_KEY,fm.fpioa.GPIOHS0,force=True)
    button = GPIO(GPIO.GPIOHS0,GPIO.IN,GPIO.PULL_NONE)
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.set_hmirror(HORIZONTAL_MIRROR)
    sensor.set_vflip(VERTICAL_FLIP)
    sensor.skip_frames(time=1800)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)
    sensor.skip_frames(time=200)
    subject = START_SUBJECT-1
    key = CaptureKey(button.value(),time.ticks_ms())
    recording = False
    count = 0
    session = None
    clock = time.clock()
    while True:
        clock.tick()
        event = key.update(button.value(),time.ticks_ms())
        if event == 'next' and not recording:
            subject = (subject+1)%len(CLASSES)
        if event == 'toggle':
            if recording:
                finish_session(session,count)
                recording = False
                print('[RECORD END]',session,count)
            else:
                session = start_session(next_session,subject)
                next_session += 1
                count = 0
                recording = True
                print('[RECORD START]',session,CLASSES[subject])
        img = sensor.snapshot()
        if recording:
            save_frame(img,session,count+1,subject)
            count += 1
            if count%16 == 0:
                gc.collect()
            if count >= MAX_SESSION_FRAMES:
                finish_session(session,count)
                recording = False
                print('[RECORD LIMIT]',session,count)
        ink = (255,70,70) if recording else (0,190,255)
        img.draw_rectangle(GUIDE_BOX,color=ink,thickness=2)
        img.draw_string(3,3,'%d %s' % (subject+1,DISPLAY_NAMES[subject]),
                        color=(255,255,255),scale=2)
        img.draw_string(3,27,'%s %d FRAMES' % ('REC' if recording else 'READY',count),
                        color=ink,scale=2)
        img.draw_string(3,211,'HOLD: STOP' if recording else 'SHORT: NEXT  HOLD: RECORD',
                        color=(255,255,255))
        img.draw_string(3,225,'%.1f FPS' % clock.fps(),color=(255,255,255))
        lcd.display(img)
        time.sleep_ms(5)


lcd.init()
try:
    run()
except Exception as error:
    print('[RECORD ERROR]')
    sys.print_exception(error)
    gc.collect()
    try:
        lcd.clear((40,0,0))
        lcd.draw_string(3,10,'RECORD ERROR - CHECK IDE',(255,255,255),(40,0,0))
        lcd.draw_string(3,35,type(error).__name__,(255,255,255),(40,0,0))
    except Exception:
        pass
