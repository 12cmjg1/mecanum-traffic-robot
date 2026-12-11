from pathlib import Path
import ast,base64,hashlib,json,py_compile

BASE=Path(r'D:\Documents\个人资料\方案设计与作业提交\自动化实训\最终设计\K210')
GROUND=BASE/'颜色形状视觉测试/ground_avoid_drive.py'
RECEIVED=Path(r'D:\Documents\xwechat_files\wxid_eavrfwxy49o422_4d7f\msg\file\2026-12\k210识别')
MODEL=BASE/'五标志MLP改进版_20261207/sign_mlp_v2.bin'

def prefix(path):
    source=path.read_text(encoding='utf-8-sig');nodes=ast.parse(source).body;pieces=[]
    for n in nodes:
        if isinstance(n,ast.Expr) and isinstance(n.value,ast.Call) and ast.unparse(n.value.func)=='fm.register':break
        if isinstance(n,(ast.Import,ast.ImportFrom)):continue
        if isinstance(n,ast.FunctionDef) and n.name=='send_road':continue
        pieces.append(ast.get_source_segment(source,n))
    return '\n\n'.join(pieces)

RUNTIME='''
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
'''

def main():
    original=prefix(GROUND);received=RECEIVED.read_text(encoding='utf8');nodes=ast.parse(received).body
    wanted={'_ARROW_ROWS','_SIGNAL_THRESHOLDS','_POP','_signal_color','signal_at','signal_hits','CameraLink','overlap'}
    parts=[]
    for n in nodes:
        name=n.name if isinstance(n,(ast.FunctionDef,ast.ClassDef)) else n.targets[0].id if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) else ''
        if name in wanted:
            segment=ast.get_source_segment(received,n)
            if name=='CameraLink':
                segment=segment.replace('self.last_command = 0','self.last_command = 0\n        self.task_id=0\n        self.task_changed_ms=0\n        self.completed_sign=0\n        self.seen_command=False\n        self.last_token=None')
                segment=segment.replace('self.mode = mode','''if not self.seen_command or target!=self.task_id or mode!=self.mode or token!=self.last_token:
                    if self.task_id and not target:self.completed_sign=self.task_id
                    if token!=self.last_token:self.completed_sign=0
                    self.task_changed_ms=now
                self.seen_command=True
                self.last_token=token
                self.task_id=target
                self.mode = mode''')
                segment=segment.replace('def send(self, edges, sign, light):','def send(self, edges, sign, light, sign_visible=False):')
                segment=segment.replace('(self.mode << 7) | 40','(self.mode << 7) | 41')
                segment=segment.replace('edges << 9, sign, light','(edges << 9) | (0x0100 if sign_visible else 0), sign, light')
            parts.append(segment)
    core=Path('sign_mlp_v2_core.py').read_text(encoding='utf8')
    weights="\nimport ubinascii\nWEIGHTS=ubinascii.a2b_base64("+repr(base64.b64encode(MODEL.read_bytes()).decode('ascii'))+")\n"
    header='# Original proven road detector + five-sign MLP + original/tilted color arrows.\nimport sensor,image,lcd,time,gc,struct\n'
    target=BASE/'ground_avoid_mlp.py'
    source=header+original+'\n'+core+'\n'+'\n\n'.join(parts)+weights+RUNTIME
    target.write_text(source,encoding='utf8');py_compile.compile(str(target),doraise=True)
    manifest=dict(sources={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (GROUND,RECEIVED,MODEL)},output_sha256=hashlib.sha256(target.read_bytes()).hexdigest(),note='New independent root file. Original files unchanged. Road behavior preserved, no new horizontal-stop behavior.')
    (BASE/'ground_avoid_mlp_来源.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf8')
    print(target)
if __name__=='__main__':main()
