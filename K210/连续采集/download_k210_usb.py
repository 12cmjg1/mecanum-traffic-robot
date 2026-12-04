"""Read captured photos from K210 SD over USB serial raw REPL."""
import base64
import json
from pathlib import Path,PurePosixPath
import time

from import_recorded_frames import import_sessions,DEFAULT_DESTINATION


class RawREPL:
    def __init__(self,port):
        import serial
        self.port = serial.Serial()
        self.port.port = port
        self.port.baudrate = 115200
        self.port.timeout = 0.1
        self.port.write_timeout = 3
        # Prevent pyserial's default asserted control lines from holding BOOT/reset.
        self.port.dtr = False
        self.port.rts = False
        self.port.open()

    def until(self,ending,seconds=15):
        deadline = time.monotonic()+seconds
        data = bytearray()
        while time.monotonic() < deadline:
            chunk = self.port.read(1)
            if chunk:
                data.extend(chunk)
                if data.endswith(ending):
                    return bytes(data[:-len(ending)])
        raise TimeoutError('K210 串口响应超时，请结束采集并关闭 CanMV IDE 后再导入')

    def enter(self):
        self.port.reset_input_buffer()
        received = bytearray()
        for attempt in range(3):
            self.port.write(b'\x02\r\x03\x03')
            time.sleep(0.4)
            self.port.write(b'\r\x01')
            deadline = time.monotonic()+2
            while time.monotonic() < deadline:
                received.extend(self.port.read(256))
                if b'raw REPL' in received and received.rstrip().endswith(b'>'):
                    return
        if not received:
            raise TimeoutError('COM 口已打开，但 K210 完全没有返回数据。请确认选的是 USB CH340 口，关闭 CanMV IDE，按 RST 复位后重试。')
        raise RuntimeError('K210 有数据返回，但未进入 raw REPL。收到 '+repr(bytes(received[-160:])))

    def execute(self,code):
        data = code.encode('utf-8')
        for start in range(0,len(data),128):
            self.port.write(data[start:start+128])
            time.sleep(0.01)
        self.port.write(b'\x04')
        self.until(b'OK',5)
        output = self.until(b'\x04',30)
        errors = self.until(b'\x04',5)
        self.until(b'>',5)
        if errors.strip():
            raise RuntimeError(errors.decode('utf-8','replace'))
        return output.strip()

    def close(self):
        try:
            self.port.write(b'\x02')
        finally:
            self.port.close()


LIST_FILES = '''import os
try:
 import ujson as json
except ImportError:
 import json
import ubinascii
def capture_files(path):
 result=[]
 for name in os.listdir(path):
  if name in ('.recording',) or name.endswith('.pending') or '.part.' in name:
   continue
  full=path+'/'+name
  stat=os.stat(full)
  if stat[0]&0x4000:
   result.extend(capture_files(full))
  elif name.endswith(('.jpg','.txt','.csv')):
   result.append([full,stat[6]])
 return result
roots=[]
for path in ('/sd/traffic_recordings','/sd/traffic_dataset'):
 try:
  os.stat(path)
  roots.append(path)
 except OSError:
  pass
print(json.dumps(roots))
'''


def download_file(device,remote,size,destination):
    # Always read again, so corruption/changes cannot be hidden by a same-size file.
    temporary = destination.with_suffix(destination.suffix+'.downloading')
    destination.parent.mkdir(parents=True,exist_ok=True)
    device.execute('_photo=open(%r,"rb")' % remote)
    received=0
    try:
        with open(temporary,'wb') as stream:
            while received < size:
                count = min(1536,size-received)
                reply = device.execute(
                    '_data=_photo.read(%d)\nprint(json.dumps([len(_data),sum(_data),ubinascii.b2a_base64(_data).decode().strip()]))' % count)
                length,checksum,text = json.loads(reply)
                chunk = base64.b64decode(text,validate=True)
                if len(chunk) != count or length != count or sum(chunk) != checksum:
                    raise ValueError('图片传输校验失败，请重试 '+remote)
                stream.write(chunk)
                received+=len(chunk)
    finally:
        device.execute('_photo.close()')
    if received != size:
        raise ValueError('图片长度不完整 '+remote)
    if destination.exists() and destination.read_bytes() != temporary.read_bytes():
        raise ValueError('目标内容不同，保留新下载文件 '+str(temporary))
    temporary.replace(destination)


def main():
    import tkinter as tk
    from tkinter import messagebox,simpledialog
    window=tk.Tk()
    window.withdraw()
    device=None
    try:
        import serial.tools.list_ports
        ports=list(serial.tools.list_ports.comports())
        ports.sort(key=lambda p: (p.vid is None,p.device))
        usb_ports=[p for p in ports if p.vid is not None]
        choices='\n'.join(p.device+'  '+p.description for p in ports)
        port=simpledialog.askstring('K210 USB 导入',
            '先结束录制并关闭 CanMV IDE。\n选择 K210 的串口，例如 COM5。\n'+choices,
            initialvalue=usb_ports[0].device if len(usb_ports)==1 else '')
        if not port:
            return
        device=RawREPL(port.strip())
        device.enter()
        roots=json.loads(device.execute(LIST_FILES))
        if not roots:
            raise FileNotFoundError('SD 卡上没有找到 traffic_recordings 或 traffic_dataset')
        photos=0
        for remote_root in roots:
            files=json.loads(device.execute('print(json.dumps(capture_files(%r)))' % remote_root))
            folder=DEFAULT_DESTINATION/'USB备份'/PurePosixPath(remote_root).name
            for index,(remote,size) in enumerate(files,1):
                relative=PurePosixPath(remote).relative_to(PurePosixPath(remote_root))
                if '..' in relative.parts:
                    raise ValueError('非法文件名')
                target=folder.joinpath(*relative.parts)
                print('[USB %d/%d]' % (index,len(files)),remote,flush=True)
                window.update()
                download_file(device,remote,size,target)
                if remote.lower().endswith('.jpg'):
                    photos+=1
            if remote_root.endswith('traffic_recordings'):
                import_sessions(folder,DEFAULT_DESTINATION)
        messagebox.showinfo('导入完成','已读取 %d 张照片\n保存位置\n%s' % (photos,DEFAULT_DESTINATION))
    except ImportError:
        messagebox.showerror('缺少组件','请先运行 安装USB传输组件.cmd')
    except Exception as error:
        messagebox.showerror('导入失败',str(error))
        raise
    finally:
        if device:
            device.close()
        window.destroy()


if __name__=='__main__':
    main()
