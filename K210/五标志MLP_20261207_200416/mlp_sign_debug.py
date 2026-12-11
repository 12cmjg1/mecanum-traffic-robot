# Independent IDE test source. Does not write boot.py/main.py or send motor commands.
"""Five printed signs, native candidate detection + grey-grid MLP. No motor commands."""
import sensor,image,lcd,time,gc,math,struct,sys
import math

GRID = 12
FEATURES = GRID * GRID

def extract_features(img, box):
    x,y,w,h=box
    values=[]
    for row in range(GRID):
        py=max(0,min(img.height()-1,int(y+(row+.5)*h/GRID)))
        for col in range(GRID):
            px=max(0,min(img.width()-1,int(x+(col+.5)*w/GRID)))
            pixel=img.get_pixel(px,py)
            v=pixel if isinstance(pixel,int) else (77*pixel[0]+150*pixel[1]+29*pixel[2])>>8
            values.append(v)
    mean=sum(values)/FEATURES
    deviation=math.sqrt(sum((v-mean)**2 for v in values)/FEATURES)
    scale=max(20.0,deviation)
    return [max(-3.0,min(3.0,(v-mean)/scale)) for v in values]


NAMES=('LEFT','RIGHT','YIELD','STOP','STRAIGHT','BACKGROUND')
HIDDEN=24
OUTPUTS=6
THRESHOLD=.80
MARGIN=.20
import ubinascii
WEIGHTS=ubinascii.a2b_base64(b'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')
assert len(WEIGHTS)==(FEATURES*HIDDEN+HIDDEN+HIDDEN*OUTPUTS+OUTPUTS)*4,'Wrong MLP weights'

def classify(img,box):
    features=extract_features(img,box)
    hidden=[]
    bias_offset=FEATURES*HIDDEN*4
    biases=struct.unpack('<24f',WEIGHTS[bias_offset:bias_offset+96])
    for i in range(HIDDEN):
        offset=i*FEATURES*4
        row=struct.unpack('<144f',WEIGHTS[offset:offset+FEATURES*4])
        value=biases[i]
        for j in range(FEATURES):value+=features[j]*row[j]
        hidden.append(max(0,value))
    offset=bias_offset+96
    output_bias=struct.unpack('<6f',WEIGHTS[offset+OUTPUTS*HIDDEN*4:])
    logits=[]
    for i in range(OUTPUTS):
        start=offset+i*HIDDEN*4
        row=struct.unpack('<24f',WEIGHTS[start:start+HIDDEN*4])
        value=output_bias[i]
        for j in range(HIDDEN):value+=row[j]*hidden[j]
        logits.append(value)
    peak=max(logits);probs=[math.exp(v-peak) for v in logits];total=sum(probs)
    probs=[v/total for v in probs]
    winner=max(range(OUTPUTS),key=lambda i:probs[i])
    second=max(probs[i] for i in range(OUTPUTS) if i!=winner)
    if winner==5 or probs[winner]<THRESHOLD or probs[winner]-second<MARGIN:
        return winner,probs[winner],probs[winner]-second,False
    return winner,probs[winner],probs[winner]-second,True

def overlap(a,b):
    inter=max(0,min(a[0]+a[2],b[0]+b[2])-max(a[0],b[0]))*max(0,min(a[1]+a[3],b[1]+b[3])-max(a[1],b[1]))
    return inter/float(max(1,min(a[2]*a[3],b[2]*b[3])))

def candidates(img):
    mean=img.get_statistics().l_mean()
    result=[]
    for dark in (max(1,int(mean*.65)),max(1,int(mean*.90))):
        blobs=img.find_blobs([(0,min(90,dark),-128,127,-128,127)],x_stride=2,y_stride=2,
                             pixels_threshold=35,area_threshold=75,merge=False)
        for blob in sorted(blobs,key=lambda b:b.pixels(),reverse=True)[:16]:
            x,y,w,h=blob.rect()
            if not .4<=w/float(max(1,h))<=4.5 or w*h>img.width()*img.height()*.5:continue
            box=(max(0,x-2),max(0,y-2),min(img.width(),x+w+2)-max(0,x-2),min(img.height(),y+h+2)-max(0,y-2))
            if any(overlap(box,old)>.90 for old in result):continue
            result.append(box)
    # Large shadows used to displace small printed markers from the top six.
    ranked=[]
    for box in result:
        contrast=img.get_statistics(roi=box).l_stdev()
        ranked.append((contrast,box))
    ranked.sort(reverse=True)
    return [item[1] for item in ranked[:8]]

lcd.init()
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=1500)
clock=time.clock()
previous=None
hits=0
last_log=time.ticks_ms()
while True:
    clock.tick()
    img=sensor.snapshot()
    boxes=candidates(img)
    found=[]
    diagnostics=[]
    for box in boxes:
        cls,prob,margin,accepted=classify(img,box)
        diagnostics.append((box,cls,prob,margin,accepted))
        if accepted:found.append((prob,cls,box))
    # Always expose the localization stage, including rejected/background results.
    for box,cls,prob,margin,accepted in diagnostics:
        img.draw_rectangle(box,color=(180,180,180),thickness=1)
        img.draw_string(box[0],max(12,box[1]-12),'%s %.2f'%(NAMES[cls],prob),color=(255,180,0))
    if not boxes:
        img.draw_string(4,30,'NO CANDIDATE REGION',color=(255,100,0))
    if time.ticks_diff(time.ticks_ms(),last_log)>=1000:
        print('MLP DEBUG',[(c,round(p,3),round(m,3),a) for _,c,p,m,a in diagnostics])
        last_log=time.ticks_ms()
    found.sort(reverse=True)
    winner=found[0] if found else None
    if winner and previous and winner[1]==previous[1] and overlap(winner[2],previous[2])>.2:
        hits+=1
    else:hits=1 if winner else 0
    previous=winner
    if winner:
        prob,cls,box=winner
        color=(25,65,220) if hits>=3 else (255,200,0)
        img.draw_rectangle(box,color=color,thickness=2)
        img.draw_string(box[0],max(0,box[1]-12),'%s %.2f %d'%(NAMES[cls],prob,hits),color=color)
    img.draw_string(0,0,'MLP %.1ffps C%d'%(clock.fps(),len(boxes)),color=(0,255,255))
    lcd.display(img)
    img=None
    gc.collect()
