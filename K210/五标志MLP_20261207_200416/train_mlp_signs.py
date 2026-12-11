import os
os.environ['OMP_NUM_THREADS']='1'
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['MKL_NUM_THREADS']='1'
from pathlib import Path
from datetime import datetime
from collections import Counter
import json,csv,hashlib,sys,time,struct,shutil
import numpy as np
from PIL import Image
from sklearn.neural_network import MLPClassifier
from sklearn.metrics import classification_report,confusion_matrix
from mlp_sign_features import extract_features,FEATURES

DATA=Path(r'D:\Documents\个人资料\方案设计与作业提交\自动化实训\最终设计\K210\五类全量标注_20261207')
BASE=DATA.parent
OUT=BASE/('五标志MLP_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
NAMES=['forward_left','forward_right','yield','stop','straight','background']
TEST_SESSIONS={11,12,14,15,17}
SEED=43
class Frame:
    def __init__(self,im):self.im=im
    def width(self):return self.im.width
    def height(self):return self.im.height
    def get_pixel(self,x,y):return self.im.getpixel((x,y))

def main():
    started=time.monotonic();OUT.mkdir()
    config=dict(seed=SEED,features='12x12 luminance samples, mean/std normalized; bbox alignment',classes=NAMES,hidden=24,max_iter=250,test_sessions=sorted(TEST_SESSIONS),augmentation='training only: crop jitter and rotation; no mirroring',data=str(DATA))
    (OUT/'plan.json').write_text(json.dumps(config,indent=2),encoding='utf8')
    shutil.copyfile(__file__,OUT/'train_mlp_signs.py');shutil.copyfile(Path(__file__).with_name('mlp_sign_features.py'),OUT/'mlp_features.py')
    (OUT/'environment.json').write_text(json.dumps({'python':sys.version,'numpy':np.__version__},indent=2),encoding='utf8')
    rng=np.random.default_rng(SEED);train_x=[];train_y=[];test_x=[];test_y=[];test_names=[];manifest=[]
    assert (DATA/'data/labels/classes.txt').read_text().split()==NAMES[:5]
    task={r['image']:r for r in csv.DictReader((DATA/'标注任务清单.csv').open(encoding='utf-8-sig'))}
    for path in sorted((DATA/'data/images').glob('*.jpg')):
        label=DATA/'data/labels'/path.with_suffix('.txt').name
        sid=int(path.stem.split('_')[1]);test=sid in TEST_SESSIONS
        boxes=[]
        for line in label.read_text(encoding='utf-8-sig').splitlines():
            if not line.strip():continue
            cls,cx,cy,w,h=line.split();cls=int(cls);cx,cy,w,h=map(float,(cx,cy,w,h));assert 0<=cls<5
            boxes.append((cls,(cx-w/2)*320,(cy-h/2)*240,w*320,h*240))
        # Exclude unresolved/poor-quality auto labels; retain human corrections.
        audit=task[path.name]
        changed=label.read_bytes()!=(DATA/'初始标注备份'/label.name).read_bytes()
        if audit['clean_status']!='kept' and not changed and not audit['label_origin'].startswith('manual_'):continue
        with Image.open(path) as src:im=src.convert('RGB')
        frame=Frame(im)
        manifest.append(dict(image=path.name,split='test' if test else 'train',image_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),label_sha256=hashlib.sha256(label.read_bytes()).hexdigest()))
        def add(feat,cls,name):
            if test:test_x.append(feat);test_y.append(cls);test_names.append(name)
            else:train_x.append(feat);train_y.append(cls)
        for bi,(cls,x,y,w,h) in enumerate(boxes):
            if w<2 or h<2:continue
            add(extract_features(frame,(x,y,w,h)),cls,path.name+'#'+str(bi))
            if not test:
                for j in range(7):
                    dx,dy=rng.uniform(-.05,.05,2);sx,sy=rng.uniform(.92,1.08,2)
                    add(extract_features(frame,(x+dx*w,y+dy*h,w*sx,h*sy)),cls,'')
                crop=im.crop((int(x),int(y),int(x+w),int(y+h)))
                if crop.width>0 and crop.height>0:
                    for angle in (-10,10):
                        rotated=crop.rotate(angle,resample=Image.Resampling.BILINEAR,expand=False)
                        add(extract_features(Frame(rotated),(0,0,rotated.width,rotated.height)),cls,'')
        # Negative crops are kept away from every labelled sign, and split by recording too.
        added=0
        for attempt in range(30):
            w=float(rng.integers(25,100));h=w*float(rng.uniform(.4,1.3));x=float(rng.uniform(0,320-w));y=float(rng.uniform(0,240-h))
            if any(not(x+w<bx-bw*.1 or x>bx+bw*1.1 or y+h<by-bh*.1 or y>by+bh*1.1) for _,bx,by,bw,bh in boxes):continue
            add(extract_features(frame,(x,y,w,h)),5,path.name+'#background'+str(added));added+=1
            if added>=2:break
    x=np.asarray(train_x,dtype=np.float32);y=np.asarray(train_y);tx=np.asarray(test_x,dtype=np.float32);ty=np.asarray(test_y)
    assert set(y)==set(range(6)) and set(ty)==set(range(6))
    (OUT/'split_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf8')
    print('SAMPLES',dict(Counter(y.tolist())),dict(Counter(ty.tolist())),flush=True)
    # One fixed, bounded training attempt; test recordings never used by fit or early stopping.
    model=MLPClassifier(hidden_layer_sizes=(24,),activation='relu',solver='adam',alpha=.005,batch_size=128,learning_rate_init=.001,max_iter=250,random_state=SEED,early_stopping=False,tol=1e-5,n_iter_no_change=30)
    model.fit(x,y)
    probabilities=model.predict_proba(tx);pred=probabilities.argmax(axis=1)
    report=classification_report(ty,pred,target_names=NAMES,output_dict=True,zero_division=0)
    report.update(confusion_matrix=confusion_matrix(ty,pred).tolist(),train_samples=dict(Counter(y.tolist())),test_samples=dict(Counter(ty.tolist())),iterations=int(model.n_iter_),seconds=time.monotonic()-started,loss_curve=[float(v) for v in model.loss_curve_],evaluation='classification using annotated crops; not end-to-end detection; held-out recording sessions, auto labels may contain errors')
    (OUT/'metrics.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    with (OUT/'predictions.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(['image','true','predicted','probability'])
        for name,true,guess,prob in zip(test_names,ty,pred,probabilities):writer.writerow([name,NAMES[true],NAMES[guess],float(max(prob))])
    # Runtime stores flat float32 weights in a compact binary, not thousands of Python float literals.
    w1=model.coefs_[0].T.astype('<f4');b1=model.intercepts_[0].astype('<f4');w2=model.coefs_[1].T.astype('<f4');b2=model.intercepts_[1].astype('<f4')
    blob=w1.tobytes()+b1.tobytes()+w2.tobytes()+b2.tobytes();(OUT/'sign_mlp.bin').write_bytes(blob)
    np.savez(OUT/'trained_weights.npz',w1=w1,b1=b1,w2=w2,b2=b2)
    # Check exported float32 weights independently against the trained model.
    hidden=np.maximum(0,tx@w1.T+b1);scores=hidden@w2.T+b2
    scores-=scores.max(axis=1,keepdims=True);exported=np.exp(scores);exported/=exported.sum(axis=1,keepdims=True)
    error=float(np.max(np.abs(exported-probabilities)));assert error<1e-4,error
    report['export_max_probability_error']=error;report['weight_bytes']=len(blob)
    (OUT/'metrics.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    (BASE/'latest_mlp_signs.txt').write_text(str(OUT),encoding='utf8')
    print('FINISHED',OUT,'accuracy',report['accuracy'],'export error',error,flush=True)
    for name in NAMES:print(name,report[name]['recall'],flush=True)

if __name__=='__main__':main()
