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
data = ROOT / '待修正标注'
argv = [sys.argv[0], str(data / 'images'), str(data / 'labels' / 'classes.txt'), str(data / 'labels')]
app, win = ui.get_main_app(argv)
win.set_format(FORMAT_YOLO)
if SELF_TEST:
    from libs.yolo_io import YoloReader
    from PyQt5.QtGui import QImage
    counts = {'red_light': 0, 'green_light': 0, 'empty': 0}
    all_images = sorted((data / 'images').glob('*.jpg'))
    assert len(all_images) == 389
    for image in all_images:
        frame = QImage(str(image))
        assert not frame.isNull(), image
        shapes = YoloReader(str(data / 'labels' / (image.stem + '.txt')), frame).get_shapes()
        if not shapes:
            counts['empty'] += 1
        for label, points, *_ in shapes:
            assert label in counts and label != 'empty'
            assert all(0 <= x <= frame.width() and 0 <= y <= frame.height() for x, y in points)
            counts[label] += 1
    assert counts == {'red_light': 162, 'green_light': 158, 'empty': 69}, counts
    app.processEvents()
    for session, label in [('session_000006', 'red_light'), ('session_000004', 'green_light')]:
        image = data / 'images' / f'{session}_frame_000001.jpg'
        win.load_file(str(image))
        app.processEvents()
        assert len(win.canvas.shapes) == 1, (image, len(win.canvas.shapes))
        assert win.canvas.shapes[0].label == label
    assert Path(win.default_save_dir) == data / 'labels'
    assert win.label_hist == ['red_light', 'green_light'], win.label_hist
    win.close()
    print('PASS: 389 images and annotations; LabelImg loads both classes and save directory correctly')
else:
    sys.exit(app.exec_())
