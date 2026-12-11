from pathlib import Path
import base64,json,py_compile,zipfile,shutil

BASE=Path(r'D:\Documents\个人资料\方案设计与作业提交\自动化实训\最终设计\K210')
OUT=BASE/'五标志MLP改进版_20261207'

RUNTIME='''
# Independent camera test. Does not write main.py and does not send motion commands.
import sensor,image,lcd,time,gc
CONFIRM_FRAMES=3
GAP_MS=200
SHOW_CANDIDATES=False
lcd.init()
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=1500)
clock=time.clock()
track=None
track_start=0
track_hits=0
last_seen=0
last_log=0
gc.collect()
while True:
    clock.tick()
    img=sensor.snapshot()
    now=time.ticks_ms()
    boxes=candidates(img)
    found=[]
    # Finish ALL image reads before adding colored overlays.
    for box in boxes:
        probs=predict_features(extract_features(img,box),WEIGHTS)
        cls=accept(probs)
        if cls>=0:found.append((probs[cls],cls,box))
    winner=select_detection(found)
    if winner:
        if track is None or winner[1]!=track[1] or iou(winner[2],track[2])<.2:
            track_start=now
            track_hits=1
        else:
            track_hits+=1
        track=winner
        last_seen=now
    elif track is not None and time.ticks_diff(now,last_seen)>GAP_MS:
        track=None
        track_hits=0
    if SHOW_CANDIDATES:
        for box in boxes:img.draw_rectangle(box,color=(100,100,100))
    if track is not None:
        prob,cls,box=track
        confirmed=track_hits>=CONFIRM_FRAMES
        color=(0,60,220) if confirmed else (0,200,255)
        img.draw_rectangle(box,color=color,thickness=2)
        img.draw_string(box[0],max(14,box[1]-12),'%s %.2f'%(NAMES[cls],prob),color=color)
        status=NAMES[cls]+(' OK' if confirmed else ' CHECK')
    else:status='SEARCHING'
    img.draw_string(0,0,'V2 %.1ffps C%d %s'%(clock.fps(),len(boxes),status),color=(0,255,255))
    lcd.display(img)
    if time.ticks_diff(now,last_log)>=1000:
        print('MLP V2',status,'candidates',len(boxes),'fps',clock.fps(),'heap',gc.mem_free())
        last_log=now
    img=None
    gc.collect()
'''

def main():
    blob=(OUT/'sign_mlp_v2.bin').read_bytes()
    core=Path('sign_mlp_v2_core.py').read_text(encoding='utf8')
    shutil.copyfile('sign_mlp_v2_core.py',OUT/'sign_mlp_v2_core.py')
    source=core+"\nimport ubinascii\nWEIGHTS=ubinascii.a2b_base64("+repr(base64.b64encode(blob).decode('ascii'))+")\n"+RUNTIME
    target=OUT/'sign_mlp_v2_test.py';target.write_text(source,encoding='utf8')
    py_compile.compile(str(target),doraise=True)
    report=json.loads((OUT/'comparison.json').read_text())
    old=report['baseline'];new=report['improved']
    text=f'''独立测试源文件：sign_mlp_v2_test.py
在 CanMV IDE 中打开并运行这个文件。模型已内嵌，不需要另放权重，也不要覆盖 main.py。
LEFT 左转，RIGHT 右转，YIELD 让，STOP 停，STRAIGHT 直行。
亮蓝框：本帧识别结果；深蓝框：持续确认；短暂漏识别保留 0.2 秒。
SHOW_CANDIDATES=True 可显示灰色候选框。默认不画灰框。
此文件仅测试摄像头识别，不发送电机控制命令。

离线对照：相同修正标签，相同测试录制，自动找框后输出一个标志。新版优先完整的大框，避免小块文字抢占结果。
旧版正确定位并识别 {old['total_correct']}/{old['total_targets']}，错误输出帧 {old['wrong_frames']}。
新版正确定位并识别 {new['total_correct']}/{new['total_targets']}，错误输出帧 {new['wrong_frames']}。
数字来自电脑对 K210 寻框流程的近似回放；开发过程已查看过这批照片。不是板上实测或独立新场景成绩。
34 份让牌修正建议中，进入原训练/测试清单的 {report['repaired_images']} 份用于副本。原图片和原标注未改。
修正副本和训练记录保存在本文件夹。未修改任何底盘代码或板上 main.py。
'''
    (OUT/'使用说明.txt').write_text(text,encoding='utf8')
    with zipfile.ZipFile(OUT/'K210五标志改进版.zip','w',zipfile.ZIP_DEFLATED) as z:
        for name in ('sign_mlp_v2_test.py','使用说明.txt','comparison.json','源文件回放检查.json'):
            if (OUT/name).exists():z.write(OUT/name,name)
    print(target)
    print(text)
if __name__=='__main__':main()
