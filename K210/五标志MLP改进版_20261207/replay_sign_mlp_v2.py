from improve_sign_mlp import *

def main():
    z=np.load(OUT/'trained_weights.npz');report=json.loads((OUT/'comparison.json').read_text())
    report['before_complete_box_selection']=report['improved']
    total=Counter();located=Counter();correct=Counter();wrong=Counter();rows=[]
    for item in json.loads((OUT/'split_manifest.json').read_text()):
        if item['split']!='test':continue
        name=item['image'];im=Image.open(DATA/'images'/name).convert('RGB');frame=Frame(im)
        boxes=core.candidates(frame);found=[]
        if boxes:
            f=np.asarray([core.extract_features(frame,b) for b in boxes],dtype=np.float32)
            h=np.maximum(0,f@z['w1'].T+z['b1']);s=h@z['w2'].T+z['b2'];s-=s.max(axis=1,keepdims=True);p=np.exp(s);p/=p.sum(axis=1,keepdims=True)
            for b,prob in zip(boxes,p):
                cls=core.accept(prob)
                if cls>=0:found.append((float(prob[cls]),cls,b))
        winner=core.select_detection(found);gt=labels(OUT/'修正标签副本'/Path(name).with_suffix('.txt').name)
        for c,b in gt:
            total[c]+=1;located[c]+=any(core.iou(b,k)>=.5 for k in boxes)
            correct[c]+=winner is not None and winner[1]==c and core.iou(b,winner[2])>=.5
        bad=winner is not None and not any(winner[1]==c and core.iou(b,winner[2])>=.5 for c,b in gt)
        if bad:wrong[winner[1]]+=1
        rows.append(dict(image=name,candidates=len(boxes),winner=winner,wrong=bool(bad)))
    new=dict(targets=dict(total),located=dict(located),correct=dict(correct),wrong_outputs=dict(wrong),total_targets=sum(total.values()),total_correct=sum(correct.values()),wrong_frames=sum(wrong.values()),frames=len(rows))
    report['improved']=new;report['selection']='probability * candidate area ** .35, applied without ground-truth access'
    (OUT/'comparison.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    (OUT/'replay_predictions.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
    shutil.copyfile(__file__,OUT/'replay_sign_mlp_v2.py')
    print(json.dumps(new))
if __name__=='__main__':main()
