"""Five printed signs, native candidate detection + grey-grid MLP. No motor commands."""
import sensor,image,lcd,time,gc,math,struct,sys
if '/sd' not in sys.path:sys.path.append('/sd')
from mlp_features import extract_features,FEATURES

NAMES=('LEFT','RIGHT','YIELD','STOP','STRAIGHT','BACKGROUND')
HIDDEN=24
OUTPUTS=6
THRESHOLD=.80
MARGIN=.20
with open('/sd/sign_mlp.bin','rb') as file:
    WEIGHTS=file.read()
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
        return -1,probs[winner]
    return winner,probs[winner]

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
    return sorted(result,key=lambda b:b[2]*b[3],reverse=True)[:6]

lcd.init()
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=1500)
clock=time.clock()
previous=None
hits=0
while True:
    clock.tick()
    img=sensor.snapshot()
    boxes=candidates(img)
    found=[]
    for box in boxes:
        cls,prob=classify(img,box)
        if cls>=0:found.append((prob,cls,box))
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
