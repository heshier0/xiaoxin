import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PyQt5.QtCore import QPoint
from PyQt5.QtGui import QColor, QImage, QPixmap
from PyQt5.QtWidgets import QApplication

from map_edit.map_label import MapLabel


def test_pgm_brush_and_undo():
    app = QApplication.instance() or QApplication([])
    assert app is not None
    label = MapLabel()
    label.resize(400, 300)
    image = QImage(20, 20, QImage.Format_Grayscale8)
    image.fill(255)
    label.original_pixmap = QPixmap.fromImage(image)

    label.set_pgm_edit_mode(True)
    label._save_pgm_history()
    label._paint_pgm(QPoint(200, 150))
    assert label.original_pixmap.toImage().pixelColor(10, 10) == QColor('black')

    assert label.undo_pgm_edit()
    assert label.original_pixmap.toImage().pixelColor(10, 10) == QColor('white')
