"""Reuse the installed LabelImg with an isolated settings file and fixed YOLO format."""
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
SELF_TEST = '--self-test' in sys.argv
if SELF_TEST:
    os.environ['QT_QPA_PLATFORM'] = 'offscreen'

from labelImg import labelImg as ui
from libs.constants import FORMAT_YOLO, SETTING_LABEL_FILE_FORMAT

OriginalSettings = ui.Settings


class LocalSettings(OriginalSettings):
    def __init__(self):
        super().__init__()
        self.path = str(ROOT / 'labelimg_settings.pkl')

    def load(self):
        loaded = super().load()
        self.data[SETTING_LABEL_FILE_FORMAT] = ui.LabelFileFormat.YOLO
        self.data['singleclass'] = False
        return loaded


ui.Settings = LocalSettings
data = ROOT / 'data'
argv = [sys.argv[0], str(data / 'images'), str(data / 'labels' / 'classes.txt'), str(data / 'labels')]
app, win = ui.get_main_app(argv)
win.set_format(FORMAT_YOLO)
if SELF_TEST:
    from libs.yolo_io import YoloReader
    from PyQt5.QtGui import QImage
    images=sorted((data/'images').glob('*.jpg'))
    assert len(images)==1272
    total=0
    for p in images:
        im=QImage(str(p));assert not im.isNull()
        shapes=YoloReader(str(data/'labels'/(p.stem+'.txt')),im).get_shapes()
        for label,points,*_ in shapes:
            assert label in win.label_hist
            assert all(0<=x<=im.width() and 0<=y<=im.height() for x,y in points)
        total+=len(shapes)
    app.processEvents()
    assert win.label_hist==['forward_left','forward_right','yield','stop','straight']
    win.close()
    print('PASS: 1272 images, %d prelabels, five-class list, isolated LabelImg settings'%total)
else:
    sys.exit(app.exec_())
