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
