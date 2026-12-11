"""Execute the delivered camera loop against recorded frames on a desktop shim."""
from pathlib import Path
import sys,types,binascii,gc,time,json
from PIL import Image
from improve_sign_mlp import OUT,DATA,Frame

rows=json.loads((OUT/'replay_predictions.json').read_text())
chosen=[]
for cls in range(5):
    r=next(r for r in rows if r['winner'] and not r['wrong'] and r['winner'][1]==cls)
    chosen.extend([r]*3)
    if cls==0:chosen.extend([None,None,None])
class ReplayFrame(Frame):
    def __init__(self,im):super().__init__(im);self.text=[]
    def draw_rectangle(self,*a,**kw):pass
    def draw_string(self,x,y,text,**kw):self.text.append(text)
class Sensor(types.ModuleType):
    RGB565=0;QVGA=1
    def __init__(self):super().__init__('sensor');self.index=0
    def reset(self):pass
    def set_pixformat(self,x):pass
    def set_framesize(self,x):pass
    def skip_frames(self,**kw):pass
    def snapshot(self):
        if self.index==len(chosen):raise StopIteration
        r=chosen[self.index]
        image=ReplayFrame(Image.open(DATA/'images'/r['image']).convert('RGB') if r else Image.new('RGB',(320,240),'white'))
        self.index+=1
        return image
sensor=Sensor();lcd=types.ModuleType('lcd');lcd.init=lambda:None
shown=[];lcd.display=lambda im:shown.append(im.text[:])
sys.modules['sensor']=sensor;sys.modules['image']=types.ModuleType('image');sys.modules['lcd']=lcd
ub=types.ModuleType('ubinascii');ub.a2b_base64=binascii.a2b_base64;sys.modules['ubinascii']=ub
class Clock:
    def tick(self):pass
    def fps(self):return 10.
time.clock=lambda:Clock();time.ticks_ms=lambda:sensor.index*100;time.ticks_diff=lambda a,b:a-b
gc.mem_free=lambda:1024*1024
try:exec(compile((OUT/'sign_mlp_v2_test.py').read_text(encoding='utf8'),'sign_mlp_v2_test.py','exec'),{})
except StopIteration:pass
assert len(shown)==18,len(shown)
names=['LEFT','RIGHT','YIELD','STOP','STRAIGHT']
for cls in range(5):
    end=cls*3+2+(3 if cls else 0)
    assert any(names[cls]+' OK' in t for t in shown[end]),shown[end-2:end+1]
assert any('LEFT OK' in t for t in shown[3])
assert any('LEFT OK' in t for t in shown[4])
assert any('SEARCHING' in t for t in shown[5])
result=dict(frames=len(shown),classes=names,three_frame_confirmation='passed',gap_200ms='passed',class_switch='passed',note='Delivered file executed on desktop shim; not K210 hardware or frame-rate validation.')
(OUT/'源文件回放检查.json').write_text(json.dumps(result,indent=2),encoding='utf8')
print(result)
