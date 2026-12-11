import os
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
from pathlib import Path
from collections import Counter
import json,csv,hashlib,shutil,base64
import cv2,numpy as np
from PIL import Image,ImageDraw
from sklearn.neural_network import MLPClassifier
import sign_mlp_v2_core as core
from evaluate_mlp_detection import approximate_candidates,probability,Frame as OldFrame

BASE=Path(r'D:\Documents\个人资料\方案设计与作业提交\自动化实训\最终设计\K210')
DATA=BASE/'五类全量标注_20261207/data'
OLD=Path((BASE/'latest_mlp_signs.txt').read_text(encoding='utf8'))
OUT=BASE/'五标志MLP改进版_20261207'

class Blob:
    def __init__(self,stats):self.stats=stats
    def rect(self):return tuple(map(int,self.stats[:4]))
    def pixels(self):return int(self.stats[4])

class Frame:
    def __init__(self,im):
        a=np.asarray(im).copy()
        # Sensor uses RGB565. Apply its channel precision before feature extraction.
        a[:,:,0]=(a[:,:,0]>>3)*8;a[:,:,1]=(a[:,:,1]>>2)*4;a[:,:,2]=(a[:,:,2]>>3)*8
        self.a=a;self.lab=cv2.cvtColor(a,cv2.COLOR_RGB2LAB)[:,:,0].astype(float)*100/255
    def width(self):return self.a.shape[1]
    def height(self):return self.a.shape[0]
    def get_pixel(self,x,y):return tuple(map(int,self.a[y,x]))
    def find_blobs(self,thresholds,**kwargs):
        n,_,stats,_=cv2.connectedComponentsWithStats((self.lab<=thresholds[0][1]).astype('uint8'),8)
        return [Blob(s) for s in stats[1:] if s[4]>=kwargs['pixels_threshold'] and s[2]*s[3]>=kwargs['area_threshold']]

def labels(path):
    result=[]
    for l in path.read_text(encoding='utf-8-sig').splitlines():
        if not l.strip():continue
        c,x,y,w,h=map(float,l.split());result.append((int(c),((x-w/2)*320,(y-h/2)*240,w*320,h*240)))
    return result

def batch_prob(model,features):return model.predict_proba(np.asarray(features,dtype=np.float32))

def evaluate(records,model,old=False):
    counts=Counter();located=Counter();correct=Counter();wrong=Counter();missed=Counter();rows=[]
    for rec in records:
        if rec['split']!='test':continue
        boxes=rec['old_boxes'] if old else rec['boxes']
        p=rec['old_probs'] if old else batch_prob(model,rec['features']) if boxes else []
        selected=[]
        for box,prob in zip(boxes,p):
            cls=core.accept(prob) if not old else (int(np.argmax(prob)) if np.argmax(prob)<5 and max(prob)>=.8 and sorted(prob)[-1]-sorted(prob)[-2]>=.2 else -1)
            if cls>=0:selected.append((float(max(prob)),cls,box))
        selected.sort(reverse=True)
        # Exactly the same one-winner rule as the camera source, no GT-assisted selection.
        winner=(selected[0] if selected else None) if old else core.select_detection(selected)
        for c,gt in rec['labels']:
            counts[c]+=1
            located[c]+=any(core.iou(gt,b)>=.5 for b in boxes)
            ok=winner is not None and winner[1]==c and core.iou(gt,winner[2])>=.5
            correct[c]+=ok
            if not ok:missed[c]+=1
        bad=winner is not None and not any(winner[1]==c and core.iou(gt,winner[2])>=.5 for c,gt in rec['labels'])
        if bad:wrong[winner[1]]+=1
        rows.append(dict(image=rec['name'],candidates=len(boxes),winner=list(winner) if winner else None,wrong=bool(bad)))
    return dict(targets=dict(counts),located=dict(located),correct=dict(correct),wrong_outputs=dict(wrong),total_targets=sum(counts.values()),total_correct=sum(correct.values()),wrong_frames=sum(wrong.values()),frames=len(rows)),rows

def main():
    OUT.mkdir(exist_ok=True);(OUT/'修正标签副本').mkdir(exist_ok=True)
    shutil.copyfile('sign_mlp_v2_core.py',OUT/'sign_mlp_v2_core.py')
    shutil.copyfile(__file__,OUT/'improve_sign_mlp.py')
    manifest=json.loads((OLD/'split_manifest.json').read_text());rng=np.random.default_rng(20261207)
    records=[];train_x=[];train_y=[];repair_count=0;hashes=[]
    for i,item in enumerate(manifest):
        name=item['image'];source=DATA/'labels'/Path(name).with_suffix('.txt').name
        repaired=BASE/'MLP标注复查_20261207/修正候选标签'/source.name
        label=repaired if repaired.exists() else source
        repair_count+=repaired.exists();shutil.copyfile(label,OUT/'修正标签副本'/source.name)
        im=Image.open(DATA/'images'/name).convert('RGB');frame=Frame(im);gt=labels(label)
        boxes=core.candidates(frame);features=[core.extract_features(frame,b) for b in boxes]
        rec=dict(name=name,split=item['split'],labels=gt,boxes=boxes,features=features)
        if item['split']=='test':
            old_boxes=approximate_candidates(im);old_frame=OldFrame(im)
            rec.update(old_boxes=old_boxes,old_probs=[probability(old_frame,b) for b in old_boxes])
        records.append(rec)
        hashes.append(dict(image=name,split=item['split'],image_sha256=hashlib.sha256((DATA/'images'/name).read_bytes()).hexdigest(),label_sha256=hashlib.sha256(label.read_bytes()).hexdigest(),repaired=bool(repaired.exists())))
        if item['split']=='train':
            for b,feat in zip(boxes,features):
                matches=sorted(((core.iou(b,g),c) for c,g in gt),reverse=True)
                best,c=matches[0] if matches else (0,5)
                if best>=.55:train_x.append(feat);train_y.append(c)
                elif best<.15:train_x.append(feat);train_y.append(5)
            for c,(x,y,w,h) in gt:
                train_x.append(core.extract_features(frame,(x,y,w,h)));train_y.append(c)
                for j in range(24):
                    dx,dy=rng.uniform(-.12,.12,2);sx,sy=rng.uniform(.82,1.18,2)
                    train_x.append(core.extract_features(frame,(x+dx*w,y+dy*h,w*sx,h*sy)));train_y.append(c)
                crop=im.crop((int(x),int(y),int(x+w),int(y+h)))
                if crop.width>1 and crop.height>1:
                    for angle in (-25,-15,0,15,25):
                        rotated=crop.rotate(angle,resample=Image.Resampling.BILINEAR)
                        f=Frame(rotated);train_x.append(core.extract_features(f,(0,0,f.width(),f.height())));train_y.append(c)
                        if c in (0,1):
                            f=Frame(rotated.transpose(Image.Transpose.FLIP_LEFT_RIGHT));train_x.append(core.extract_features(f,(0,0,f.width(),f.height())));train_y.append(1-c)
                    # Match handheld vs floor views and different apparent sign sizes.
                    patch=np.asarray(crop.resize((96,96),Image.Resampling.BILINEAR))
                    src=np.float32([[0,0],[95,0],[95,95],[0,95]])
                    for j in range(32):
                        dst=src+rng.uniform(-17,17,(4,2)).astype(np.float32)
                        transform=cv2.getPerspectiveTransform(src,dst)
                        warped=cv2.warpPerspective(patch,transform,(96,96),borderMode=cv2.BORDER_REPLICATE)
                        size=int(rng.integers(18,100));warped=cv2.resize(warped,(size,size),interpolation=cv2.INTER_AREA)
                        warped=cv2.resize(warped,(96,96),interpolation=cv2.INTER_LINEAR)
                        f=Frame(Image.fromarray(warped));train_x.append(core.extract_features(f,(0,0,96,96)));train_y.append(c)
                        if c in (0,1):
                            f=Frame(Image.fromarray(warped[:,::-1].copy()));train_x.append(core.extract_features(f,(0,0,96,96)));train_y.append(1-c)
            for j in range(5):
                w=float(rng.integers(25,100));h=w*rng.uniform(.5,1.4);x=rng.uniform(0,320-w);y=rng.uniform(0,240-h);b=(x,y,w,h)
                if any(core.iou(b,g)>.05 for c,g in gt):continue
                train_x.append(core.extract_features(frame,b));train_y.append(5)
        if i%100==0:print('PREPARED',i,flush=True)
    print('TRAIN',Counter(train_y),flush=True)
    x=np.asarray(train_x,dtype=np.float32);y=np.asarray(train_y)
    # Balance source classes without putting any test recording into training.
    weights=np.array([1/Counter(train_y)[c] for c in train_y]);weights*=len(weights)/weights.sum()
    model=MLPClassifier(hidden_layer_sizes=(32,),alpha=.02,batch_size=128,max_iter=250,random_state=43,early_stopping=False,n_iter_no_change=25)
    model.fit(x,y,sample_weight=weights)
    print('TRAIN LOSS',model.loss_,'TRAIN ACC',model.score(x,y),flush=True)
    old,oldrows=evaluate(records,model,True);new,newrows=evaluate(records,model)
    w1=model.coefs_[0].T.astype('<f4');b1=model.intercepts_[0].astype('<f4');w2=model.coefs_[1].T.astype('<f4');b2=model.intercepts_[1].astype('<f4')
    blob=w1.tobytes()+b1.tobytes()+w2.tobytes()+b2.tobytes();(OUT/'sign_mlp_v2.bin').write_bytes(blob)
    np.savez(OUT/'trained_weights.npz',w1=w1,b1=b1,w2=w2,b2=b2)
    error=0.
    for f in x[::max(1,len(x)//20)]:error=max(error,float(max(abs(np.asarray(core.predict_features(f.tolist(),blob))-model.predict_proba(f[None])[0]))))
    assert error<1e-4,error
    report=dict(baseline=old,improved=new,repaired_images=repair_count,export_error=error,training_counts=dict(Counter(map(int,y))),iterations=int(model.n_iter_),evaluation='Desktop LAB connected-component approximation, identical shared filtering/features/classifier and one-winner decision. Not a hardware test. Same repaired labels for baseline and revision. Development comparison, not untouched independent validation.')
    (OUT/'comparison.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    (OUT/'replay_predictions.json').write_text(json.dumps(newrows,indent=2),encoding='utf8')
    (OUT/'split_manifest.json').write_text(json.dumps(hashes,indent=2),encoding='utf8')
    print(json.dumps(report),flush=True)
    print('OUTPUT',OUT,flush=True)

if __name__=='__main__':main()
