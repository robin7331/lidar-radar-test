import sys
import struct
import math
import serial
import serial.tools.list_ports
import numpy as np
from PyQt6.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QComboBox,
    QPushButton,
    QLabel,
    QMessageBox,
    QSlider,
)
from PyQt6.QtCore import QThread, pyqtSignal, Qt, QTimer, QPointF, QRectF
from PyQt6.QtGui import QPainter, QColor, QPen, QBrush, QRadialGradient

HEADER = b"\x55\xaa\x03\x08"


class LidarThread(QThread):
    points_received = pyqtSignal(list)  # List of (angle_deg, distance_mm, quality)
    error_occurred = pyqtSignal(str)

    def __init__(self, port):
        super().__init__()
        self.port = port
        self.running = False

    def run(self):
        self.running = True
        try:
            ser = serial.Serial(self.port, 115200, timeout=1)
        except Exception as e:
            self.error_occurred.emit(str(e))
            return

        buffer = b""

        while self.running:
            try:
                # Read chunks
                if ser.in_waiting:
                    buffer += ser.read(ser.in_waiting)
                else:
                    # Wait a bit if no data
                    if not buffer:
                        buffer += ser.read(1)

                # Look for header
                while len(buffer) >= 36:
                    header_index = buffer.find(HEADER)

                    if header_index == -1:
                        # Header not found, keep last few bytes just in case header is split
                        buffer = buffer[-3:]
                        break

                    if header_index > 0:
                        # Discard data before header
                        buffer = buffer[header_index:]

                    if len(buffer) < 36:
                        break

                    # Parse packet
                    packet = buffer[:36]
                    buffer = buffer[36:]

                    self.parse_packet(packet)

            except Exception as e:
                self.error_occurred.emit(str(e))
                break

        ser.close()

    def parse_packet(self, packet):
        # Byte offset | Length | Description
        # 0–3         | 4      | Header: 0x55 0xAA 0x03 0x08
        # 4–5         | 2      | Motor speed (uint16 LE)
        # 6–7         | 2      | Start angle (uint16 LE, Q6 format)
        # 8–31        | 24     | 8 samples × 3 bytes each
        # 32–33       | 2      | End angle (uint16 LE, Q6 format)
        # 34–35       | 2      | Unknown

        try:
            # Unpack basic fields
            # < = little endian
            # H = uint16
            # 4s = 4 bytes (header)
            # 24s = 24 bytes (samples)
            _, speed, start_angle_q6, samples_data, end_angle_q6, _ = struct.unpack(
                "<4sHH24sHH", packet
            )

            start_angle = start_angle_q6 / 64.0
            end_angle = end_angle_q6 / 64.0

            # Handle angle wrapping
            diff = end_angle - start_angle
            if diff < 0:
                diff += 360.0

            # 8 samples
            step = (
                diff / 8.0 if diff > 0 else 0
            )  # Or / 7.0? Usually it's a span. Let's assume uniform distribution in the interval.

            points = []
            for i in range(8):
                # Each sample is 3 bytes: dist (2 bytes), quality (1 byte)
                sample_bytes = samples_data[i * 3 : (i + 1) * 3]
                dist_mm, quality = struct.unpack("<HB", sample_bytes)

                if dist_mm > 0:
                    angle = start_angle + (step * i)
                    if angle >= 360.0:
                        angle -= 360.0
                    points.append((angle, dist_mm, quality))

            if points:
                self.points_received.emit(points)

        except Exception as e:
            print(f"Parse error: {e}")


class RadarWidget(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(400, 400)
        self.points = {}  # angle_int -> (distance, quality, timestamp)
        # We use a dict to easily overwrite old points at the same angle

        # Timer to trigger repaint
        self.timer = QTimer()
        self.timer.timeout.connect(self.update)
        self.timer.start(50)  # 20 FPS

        self.max_distance = 6000  # mm, initial scale

    def set_max_distance(self, distance):
        self.max_distance = distance
        self.update()

    def add_points(self, new_points):
        import time

        now = time.time()
        for angle, dist, quality in new_points:
            # Quantize angle to nearest degree or half-degree for storage/display
            angle_key = int(angle * 2)
            self.points[angle_key] = (angle, dist, quality, now)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        # Draw background
        painter.fillRect(self.rect(), Qt.GlobalColor.black)

        width = self.width()
        height = self.height()
        center_x = width / 2
        center_y = height / 2
        radius = min(width, height) / 2 - 10

        # Draw grid
        painter.setPen(QPen(QColor(0, 100, 0), 1))
        # Circles
        for r in [0.25, 0.5, 0.75, 1.0]:
            radius_px = radius * r
            painter.drawEllipse(QPointF(center_x, center_y), radius_px, radius_px)

            # Draw label
            dist_cm = int((self.max_distance * r) / 10)
            painter.drawText(
                int(center_x + 5), int(center_y - radius_px + 15), f"{dist_cm}cm"
            )

        # Lines
        for angle in range(0, 360, 45):
            rad = math.radians(angle)
            x = center_x + math.cos(rad) * radius
            y = center_y + math.sin(rad) * radius
            painter.drawLine(QPointF(center_x, center_y), QPointF(x, y))

        # Draw points
        painter.setPen(Qt.PenStyle.NoPen)

        import time

        now = time.time()

        # Clean up old points
        to_remove = []

        scale = radius / self.max_distance

        for key, (angle, dist, quality, ts) in self.points.items():
            age = now - ts
            if age > 2.0:  # Keep points for 2 seconds
                to_remove.append(key)
                continue

            # Fade out
            alpha = int(255 * (1.0 - age / 2.0))
            if alpha < 0:
                alpha = 0

            # Calculate position
            # Lidar angle usually: 0 is front? Or standard math (0 is right).
            # Let's assume standard math for now, user can rotate if needed.
            # Usually Lidar 0 is "ahead". In screen coords, 0 deg is usually right (3 o'clock).
            # If 0 is front (12 o'clock), we need to subtract 90 deg.
            # Let's stick to raw angle first.

            rad = math.radians(angle)
            dist_px = dist * scale

            # Limit to screen
            if dist_px > radius:
                dist_px = radius

            x = center_x + math.cos(rad) * dist_px
            y = center_y + math.sin(rad) * dist_px  # +y is down in screen coords

            # Color based on quality or just green
            color = QColor(0, 255, 0, alpha)
            painter.setBrush(QBrush(color))
            painter.drawEllipse(QPointF(x, y), 2, 2)

        for k in to_remove:
            del self.points[k]


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Lidar Viewer")
        self.resize(800, 600)

        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        layout = QVBoxLayout(main_widget)

        self.radar = RadarWidget()

        # Controls
        controls_layout = QHBoxLayout()

        self.port_combo = QComboBox()
        self.refresh_ports()
        controls_layout.addWidget(QLabel("Port:"))
        controls_layout.addWidget(self.port_combo)

        self.refresh_btn = QPushButton("Refresh")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        controls_layout.addWidget(self.refresh_btn)

        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self.toggle_connection)
        controls_layout.addWidget(self.connect_btn)

        # Zoom Slider
        controls_layout.addWidget(QLabel("Zoom:"))
        self.zoom_slider = QSlider(Qt.Orientation.Horizontal)
        self.zoom_slider.setRange(1000, 12000)  # 1m to 12m
        self.zoom_slider.setValue(6000)
        self.zoom_slider.valueChanged.connect(self.radar.set_max_distance)
        controls_layout.addWidget(self.zoom_slider)

        controls_layout.addStretch()
        layout.addLayout(controls_layout)

        # Radar
        layout.addWidget(self.radar, 1)

        self.lidar_thread = None

    def refresh_ports(self):
        self.port_combo.clear()
        ports = serial.tools.list_ports.comports()
        for port in ports:
            self.port_combo.addItem(port.device)

    def toggle_connection(self):
        if self.lidar_thread and self.lidar_thread.isRunning():
            self.lidar_thread.running = False
            self.lidar_thread.wait()
            self.lidar_thread = None
            self.connect_btn.setText("Connect")
            self.port_combo.setEnabled(True)
            self.refresh_btn.setEnabled(True)
        else:
            port = self.port_combo.currentText()
            if not port:
                return

            self.lidar_thread = LidarThread(port)
            self.lidar_thread.points_received.connect(self.radar.add_points)
            self.lidar_thread.error_occurred.connect(self.on_error)
            self.lidar_thread.start()

            self.connect_btn.setText("Disconnect")
            self.port_combo.setEnabled(False)
            self.refresh_btn.setEnabled(False)

    def on_error(self, msg):
        QMessageBox.critical(self, "Error", msg)
        self.toggle_connection()

    def closeEvent(self, event):
        if self.lidar_thread:
            self.lidar_thread.running = False
            self.lidar_thread.wait()
        super().closeEvent(event)


def main():
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
