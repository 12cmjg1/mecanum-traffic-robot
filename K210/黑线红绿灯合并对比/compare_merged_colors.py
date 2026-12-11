from pathlib import Path
import ast,types,sys,json,hashlib
from collections import Counter
from functools import lru_cache
import numpy as np,cv2
from PIL import Image
from merge_ground_mlp import BASE,GROUND,RECEIVED,prefix

@lru_cache(maxsize=8192)
def rgb_to_lab(p):
    v=cv2.cvtColor(np.array([[p]],dtype=np.uint8),cv2.COLOR_RGB2LAB)[0,0]
    return (float(v[0])*100/255,int(v[1])-128,int(v[2])-128)

class Blob:
    def __init__(self,s):self.s=s
    def rect(self):return tuple(map(int,self.s[:4]))
    def pixels(self):return int(self.s[4])

class RGB:
    def __init__(self,im):
        self.a=np.asarray(im.convert('RGB'));v=cv2.cvtColor(self.a,cv2.COLOR_RGB2LAB).astype(float)
        v[:,:,0]*=100/255;v[:,:,1:]-=128;self.lab=v
    def width(self):return 320
    def height(self):return 240
    def get_pixel(self,x,y):return tuple(map(int,self.a[y,x]))
    def find_blobs(self,thresholds,**kw):
        mask=np.zeros((240,320),bool)
        for t in thresholds:
            m=np.ones((240,320),bool)
            for i in range(3):m&=(self.lab[:,:,i]>=t[i*2])&(self.lab[:,:,i]<=t[i*2+1])
            mask|=m
        _,_,stats,_=cv2.connectedComponentsWithStats(mask.astype('uint8'),8)
        return [Blob(s) for s in stats[1:] if s[4]>=kw.get('pixels_threshold',10) and s[2]*s[3]>=kw.get('area_threshold',10)]

def iou(a,b):
    s=max(0,min(a[0]+a[2],b[0]+b[2])-max(a[0],b[0]))*max(0,min(a[1]+a[3],b[1]+b[3])-max(a[1],b[1]))
    return s/max(1,a[2]*a[3]+b[2]*b[3]-s)

def load_namespaces():
    import time,gc,struct,math,runpy
    original=dict(time=time,gc=gc,struct=struct,image=types.SimpleNamespace(rgb_to_lab=rgb_to_lab))
    exec(compile(prefix(GROUND),str(GROUND),'exec'),original)
    received=runpy.run_path(str(RECEIVED),run_name='comparison')
    return original,received

def main():
    original,received=load_namespaces();stats={n:dict(targets=Counter(),matched=Counter(),wrong=0,detected=0) for n in ('original','received','combined','green_fallback')};rows=[];seen=set()
    merged_source=(BASE/'ground_avoid_mlp.py').read_text(encoding='utf8')
    merged=dict(original);merged.update(signal_hits=received['signal_hits'],iou=iou,COLOR_SOURCE='green_fallback')
    for node in ast.parse(merged_source).body:
        if isinstance(node,ast.FunctionDef) and node.name in ('original_green_cards','merged_cards'):
            exec(compile(ast.Module(body=[node],type_ignores=[]),'delivered_green_fix','exec'),merged)
    for folder in ('红绿灯训练准备_20261204','红绿灯第二批预标注_20261204_v2'):
        root=BASE/folder/'待修正标注';names=(root/'labels/classes.txt').read_text(encoding='utf-8-sig').splitlines()
        for p in sorted((root/'images').glob('*.jpg')):
            digest=hashlib.sha256(p.read_bytes()).hexdigest()
            if digest in seen:continue
            seen.add(digest);lp=root/'labels'/p.with_suffix('.txt').name
            if not lp.exists():continue
            gt=[]
            for line in lp.read_text(encoding='utf-8-sig').splitlines():
                if not line.strip():continue
                c,x,y,w,h=map(float,line.split());name=names[int(c)].lower();name='RED' if 'red' in name else 'GREEN' if 'green' in name else name
                gt.append((name,((x-w/2)*320,(y-h/2)*240,w*320,h*240)))
            image=RGB(Image.open(p));a=original['cards_from'](image)
            b=[('RED' if n=='red_light' else 'GREEN',box,1-fit) for n,box,fit in received['signal_hits'](image)]
            combined=list(a)
            for card in b:
                if not any(card[0]==old[0] and iou(card[1],old[1])>.45 for old in combined):combined.append(card)
            results={}
            fixed=merged['merged_cards'](image)
            assert merged['original_green_cards'](image)==[h for h in a if h[0]=='GREEN']
            assert [h for h in fixed if h[0]=='RED']==[h for h in b if h[0]=='RED']
            for name,hits in [('original',a),('received',b),('combined',combined),('green_fallback',fixed)]:
                s=stats[name]
                for c,box in gt:s['targets'][c]+=1;s['matched'][c]+=any(c==h[0] and iou(box,h[1])>=.5 for h in hits)
                bad=sum(not any(c==h[0] and iou(box,h[1])>=.5 for c,box in gt) for h in hits)
                s['wrong']+=bad;s['detected']+=len(hits);results[name]=dict(hits=hits,wrong=bad)
            rows.append(dict(image=p.name,folder=folder,results=results))
    out=BASE/'黑线红绿灯合并对比';out.mkdir(exist_ok=True)
    report=dict(frames=len(rows),methods=stats,note='Desktop LAB/component approximation against existing labels. Single-frame raw recognition only; no temporal tracking or hardware timing. Annotation quality affects results.')
    (out/'红绿灯照片对比.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
    (out/'逐帧红绿灯对比.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(report,ensure_ascii=False))
if __name__=='__main__':main()
