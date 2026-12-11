from pathlib import Path
from datetime import datetime
import json,hashlib,math,zipfile,io
import xml.etree.ElementTree as ET
from PyQt5.QtGui import QImage, QPainter
from PyQt5.QtCore import QBuffer, QByteArray, QIODevice, Qt

ROOT=Path(__file__).resolve().parent
def main():
    assignment=json.loads((ROOT/'assignment.json').read_text(encoding='utf8'))
    classes=(ROOT/'data/labels/classes.txt').read_text(encoding='utf-8-sig').splitlines()
    assert classes==['forward_left','forward_right','yield','stop','straight'],'Class list changed'
    records=[];used=set()
    for item in assignment['images']:
        p=ROOT/'data/images'/item['image'];label=ROOT/'data/labels'/p.with_suffix('.txt').name
        assert p.exists() and label.exists(), 'Missing image/label: '+p.name
        assert hashlib.sha256(p.read_bytes()).hexdigest()==item['sha256'],'Image changed: '+p.name
        boxes=[]
        for line in label.read_text(encoding='utf-8-sig').splitlines():
            if not line.strip():continue
            fields=line.split();assert len(fields)==5,p.name
            cls=int(fields[0]);x,y,w,h=map(float,fields[1:])
            assert 0<=cls<len(classes) and all(math.isfinite(v) for v in (x,y,w,h)),p.name
            assert w>0 and h>0 and x-w/2>=-.00001 and y-h/2>=-.00001 and x+w/2<=1.00001 and y+h/2<=1.00001,p.name
            used.add(cls);boxes.append((cls,x,y,w,h))
        records.append((p,label,boxes))
    output=ROOT/'output';output.mkdir(exist_ok=True)
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    with zipfile.ZipFile(output/(stamp+'_return.zip'),'w',zipfile.ZIP_DEFLATED) as z:
        z.write(ROOT/'assignment.json','assignment.json');z.write(ROOT/'data/labels/classes.txt','data/labels/classes.txt')
        for p,label,_ in records:z.write(p,'data/images/'+p.name);z.write(label,'data/labels/'+label.name)
    with zipfile.ZipFile(output/(stamp+'_voc.zip'),'w',zipfile.ZIP_DEFLATED) as z:
        z.writestr('labels.txt','\n'.join(classes[i] for i in sorted(used))+'\n')
        for p,_,boxes in records:
            if not boxes:continue
            im=QImage(str(p));assert not im.isNull(),p.name
            iw,ih=im.width(),im.height();scale=min(224/iw,224/ih);nw,nh=round(iw*scale),round(ih*scale);left,top=(224-nw)//2,(224-nh)//2
            canvas=QImage(224,224,QImage.Format_RGB32);canvas.fill(0xff727272)
            painter=QPainter(canvas);painter.drawImage(left,top,im.scaled(nw,nh,Qt.IgnoreAspectRatio,Qt.SmoothTransformation));painter.end()
            buffer=QBuffer();buffer.open(QIODevice.WriteOnly);assert canvas.save(buffer,'JPEG',95)
            z.writestr('images/'+p.name,bytes(buffer.data()))
            root=ET.Element('annotation');ET.SubElement(root,'filename').text=p.name;ET.SubElement(root,'path').text='images/'+p.name
            size=ET.SubElement(root,'size')
            for key,value in [('width',224),('height',224),('depth',3)]:ET.SubElement(size,key).text=str(value)
            for cls,x,y,w,h in boxes:
                obj=ET.SubElement(root,'object');ET.SubElement(obj,'name').text=classes[cls];ET.SubElement(obj,'difficult').text='0';b=ET.SubElement(obj,'bndbox')
                values=[max(0,math.floor((x-w/2)*nw+left)),max(0,math.floor((y-h/2)*nh+top)),min(224,math.ceil((x+w/2)*nw+left)),min(224,math.ceil((y+h/2)*nh+top))]
                for key,val in zip(('xmin','ymin','xmax','ymax'),values):ET.SubElement(b,key).text=str(val)
            z.writestr('xml/'+p.stem+'.xml',ET.tostring(root,encoding='utf8',xml_declaration=True))
    print('DONE:',len(records),'images;',sum(bool(b) for _,_,b in records),'labelled images. Output:',output)
if __name__=='__main__':main()
