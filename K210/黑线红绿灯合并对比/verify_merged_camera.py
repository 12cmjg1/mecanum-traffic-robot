from pathlib import Path
import ast,types,sys,binascii,time,gc,json,hashlib
from PIL import Image
import numpy as np
from merge_ground_mlp import BASE,GROUND,RECEIVED
from compare_merged_colors import RGB,rgb_to_lab

def functions(path):
    tree=ast.parse(path.read_text(encoding='utf-8-sig'))
    return {n.name:ast.dump(n,include_attributes=False) for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef))}

def main():
    target=BASE/'ground_avoid_mlp.py';source=target.read_text(encoding='utf8')
    sensor=types.ModuleType('sensor');image=types.ModuleType('image');image.rgb_to_lab=rgb_to_lab
    sys.modules['sensor']=sensor;sys.modules['image']=image;sys.modules['lcd']=types.ModuleType('lcd')
    ub=types.ModuleType('ubinascii');ub.a2b_base64=binascii.a2b_base64;sys.modules['ubinascii']=ub
    time.ticks_ms=lambda:1000;time.ticks_diff=lambda a,b:a-b
    n={'__name__':'verification'};exec(compile(source,str(target),'exec'),n)
    a,b,c=functions(GROUND),functions(RECEIVED),functions(target)
    road=('stable_lines','verified_black_line','line_luma','scan_dark_runs','fit_road_points','RoadLine','side_line','screen_lines','black_candidates','merge_display_lines','fit_parallel_boundaries','trace_line_outline','edge_flags')
    assert all(a[k]==b[k]==c[k] for k in road)
    color=('stable_cards','arrow_match','cards_from')
    assert all(a[k]==c[k] for k in color)
    assert all(b[k]==c[k] for k in ('_signal_color','signal_at','signal_hits'))
    # Real road computation on a controlled scene verifies integration, not field accuracy.
    frame=RGB(Image.new('RGB',(320,240),(180,180,180)))
    class Link:
        mode=0
        def __init__(self):self.messages=[]
        def read_mode(self,now):pass
        def send(self,*a):self.messages.append(a)
    link=Link();tracker=[None,0,0];result=n['merged_frame'](frame,link,tracker,1000)
    assert link.messages[-1]==(0,0,0,False),link.messages
    assert result[2]==0 and result[3] is None
    # Check all MLP classes and their chassis IDs through the delivered integration.
    from improve_sign_mlp import DATA,OUT
    rows=json.loads((OUT/'replay_predictions.json').read_text());count=0
    saved_road=n['measure_original_road'];saved_cards=n['merged_cards']
    n['measure_original_road']=lambda img:[];n['merged_cards']=lambda img:[]
    for cls in range(5):
        row=next(r for r in rows if r['winner'] and r['winner'][1]==cls and not r['wrong'])
        link.mode=1;tracker=[None,0,0]
        img=RGB(Image.open(DATA/'images'/row['image']).convert('RGB'))
        for j in range(3):
            result=n['merged_frame'](img,link,tracker,1000+j*500)
            if j<2:
                assert link.messages[-1][1]==0,link.messages[-1]
                assert link.messages[-1][3] is True
        assert result[3][1]==cls,(cls,result[3])
        assert result[4]==3 and link.messages[-1][1]==(5,6,12,10,11)[cls]
        count+=1
    real_candidates=n['candidates']
    n['candidates']=lambda img:[]
    result=n['merged_frame'](img,link,tracker,2100)
    assert result[3] is not None and link.messages[-1][1]==0
    n['candidates']=real_candidates
    result=n['merged_frame'](img,link,tracker,2301)
    assert result[4]==1 and link.messages[-1][1]==0
    n['merged_frame'](img,link,tracker,2801)
    n['merged_frame'](img,link,tracker,3301)
    assert link.messages[-1][1]==11
    link.mode=0;n['SIGN_MIN_CENTER_Y']=0
    result=n['merged_frame'](img,link,tracker,3401)
    assert result[4]==1 and link.messages[-1][1]==0
    n['measure_original_road']=saved_road;n['merged_cards']=saved_cards
    # Fresh raw color boxes must mask a maneuver even before display confirmation.
    n['merged_cards']=lambda img:[('RED',(20,130,80,60),.1)]
    n['measure_original_road']=lambda img:[]
    n['candidates']=lambda img:[(20,130,80,60)]
    n['predict_features']=lambda *a:(_ for _ in ()).throw(AssertionError('colored card reached MLP'))
    n['card_tracks']=[];link.mode=0
    n['merged_frame'](frame,link,[None,0,0],2000)
    assert link.messages[-1][1]==0
    # Serialized packet shape and modes are verified using the actual CameraLink.
    packets=[];uart=types.SimpleNamespace(write=lambda p:packets.append(p))
    wire=n['CameraLink'](uart);wire.mode=1;wire.send(2,5,3)
    assert len(packets[0])==15
    check=0
    for v in packets[0][:-2]:check^=v
    assert check==packets[0][-2]
    import struct
    wire.send(0,0,0,True)
    fields=struct.unpack('<B5H2B',packets[-1][:-2])
    assert fields[3]&0x7f==41 and fields[5]&0x100 and fields[6]==0
    def command(target):
        data=bytes((0xa6,1,0,target));checksum=0
        for v in data:checksum^=v
        return data+bytes((checksum,))
    uart.any=lambda:1
    uart.read=lambda size:command(5)
    wire.read_mode(1000);assert wire.task_id==5
    uart.read=lambda size:command(0)
    wire.read_mode(1100);assert wire.task_id==0 and wire.completed_sign==5
    class Canvas:
        def __init__(self):self.calls=[]
        def draw_rectangle(self,*a,**kw):pass
        def draw_line(self,*a,**kw):pass
        def draw_string(self,*a,**kw):self.calls.append((a,kw))
    canvas=Canvas();wire.task_id=5
    n['draw_merged'](canvas,result,0,2.0,wire)
    assert any(a[2]=='LEFT' and k.get('scale')==3 and k['color']==(0,80,255) for a,k in canvas.calls)
    wire.task_id=0;wire.task_changed_ms=1000
    canvas=Canvas();n['draw_merged'](canvas,result,0,2.0,wire)
    assert any(a[2]=='GO' and k.get('scale')==3 for a,k in canvas.calls)
    report=dict(original_black_functions_identical=list(road),received_black_functions_identical=True,original_color_functions_preserved=True,received_color_functions_preserved=True,default_color_source=n['COLOR_SOURCE'],blank_scene='passed',five_signs_and_packet_ids=count,three_frame_display='passed',no_send_before_confirmation='passed',no_stale_send='passed',gap_reconfirmation='passed',mode_switch_reconfirmation='passed',fresh_color_exclusion='passed',uart_packet='15 bytes and XOR passed',source_sha256=hashlib.sha256(target.read_bytes()).hexdigest(),note='Desktop shared-source and integration replay. K210 execution, frame rate and real black-line accuracy not physically tested.')
    out=BASE/'黑线红绿灯合并对比';out.mkdir(exist_ok=True)
    (out/'合并检查结果.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(report,ensure_ascii=False))
if __name__=='__main__':main()
