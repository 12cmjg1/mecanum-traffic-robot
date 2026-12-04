"""Import completed K210 recording sessions from an SD card into the PC dataset."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil

DEFAULT_DESTINATION = Path(r'D:\Documents\个人资料\方案设计与作业提交\自动化实训\最终设计\K210\采集数据')
CLASSES = ('red_light','green_light','forward_right','forward_left','stop','yield','straight')


def find_sources():
    return [Path(f'{letter}:/traffic_recordings') for letter in 'DEFGHIJKLMNOPQRSTUVWXYZABC'
            if Path(f'{letter}:/traffic_recordings/classes.txt').is_file()]


def dataset_root(source):
    root = Path(source)
    if (root/'traffic_recordings/classes.txt').is_file():
        root /= 'traffic_recordings'
    if not (root/'classes.txt').is_file():
        raise ValueError('请选择 SD 卡根目录或 traffic_recordings 文件夹')
    if (root/'classes.txt').read_text().splitlines() != list(CLASSES):
        raise ValueError('SD 卡类别顺序与采集程序不一致')
    return root


def copy_once(source,destination):
    if destination.exists():
        if hashlib.sha256(source.read_bytes()).digest() != hashlib.sha256(destination.read_bytes()).digest():
            raise ValueError(f'目标文件内容冲突，已保留原文件 {destination}')
        return 0
    temporary = destination.with_suffix(destination.suffix+'.importing')
    shutil.copyfile(source,temporary)
    os.replace(temporary,destination)
    return 1


def import_sessions(source,destination=DEFAULT_DESTINATION):
    root = dataset_root(source)
    destination = Path(destination)
    destination.mkdir(parents=True,exist_ok=True)
    classes_path = destination/'classes.txt'
    text = '\n'.join(CLASSES)+'\n'
    if classes_path.exists() and classes_path.read_text(encoding='utf-8') != text:
        raise ValueError('电脑目标目录已有不同类别表')
    classes_path.write_text(text,encoding='utf-8')
    imported, skipped = 0, 0
    for session in sorted((root/'sessions').glob('session_*')):
        if (session/'.recording').exists() or not (session/'complete.txt').is_file():
            skipped += 1
            continue
        metadata = dict(line.split('=',1) for line in (session/'session.txt').read_text().splitlines() if '=' in line)
        ident = int(metadata['class_id'])
        if not 0 <= ident < len(CLASSES) or metadata['class_name'] != CLASSES[ident]:
            raise ValueError(f'录制类别有误 {session}')
        images = sorted(p for p in (session/'images').glob('frame_*.jpg') if '.part.' not in p.name)
        expected = int((session/'complete.txt').read_text().strip().split('=',1)[1])
        if len(images) != expected:
            raise ValueError(f'录制图片数不完整 {session}')
        if not images:
            continue
        signature = hashlib.sha256((session/'session.txt').read_bytes()+images[0].read_bytes()).hexdigest()[:12]
        target = destination/CLASSES[ident]/(session.name+'_'+signature)
        (target/'images').mkdir(parents=True,exist_ok=True)
        for image in images:
            if metadata.get('box_prelabel') == '1':
                label = session/'labels'/image.with_suffix('.txt').name
                if not label.is_file():
                    raise ValueError(f'缺少预标注 {label}')
                (target/'labels').mkdir(exist_ok=True)
                copy_once(label,target/'labels'/label.name)
            imported += copy_once(image,target/'images'/image.name)
        copy_once(session/'session.txt',target/'session.txt')
        copy_once(session/'complete.txt',target/'complete.txt')
    return imported,skipped


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source')
    parser.add_argument('--destination',default=str(DEFAULT_DESTINATION))
    args = parser.parse_args()
    import tkinter as tk
    from tkinter import filedialog,messagebox
    window = tk.Tk()
    window.withdraw()
    try:
        sources = [Path(args.source)] if args.source else find_sources()
        if not sources:
            chosen = filedialog.askdirectory(title='选择 SD 卡或 traffic_recordings 文件夹')
            if not chosen:
                return
            sources = [Path(chosen)]
        total,skipped = 0,0
        for source in sources:
            count,omitted = import_sessions(source,args.destination)
            total += count
            skipped += omitted
        messagebox.showinfo('导入完成',f'新增 {total} 张照片\n跳过 {skipped} 段未结束录制\n保存位置\n{args.destination}')
    except Exception as error:
        messagebox.showerror('导入失败',str(error))
        raise
    finally:
        window.destroy()


if __name__ == '__main__':
    main()
