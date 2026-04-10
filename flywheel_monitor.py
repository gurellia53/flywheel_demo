import sys
import serial
import threading
from collections import deque
from datetime import datetime
from queue import Queue
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QLabel, QComboBox, QPushButton, 
                             QSpinBox, QGridLayout, QGroupBox)
from PyQt5.QtCore import Qt, pyqtSignal, QObject, QTimer
from PyQt5.QtGui import QFont
import matplotlib.pyplot as plt
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

class SerialReader(QObject):
    data_received = pyqtSignal(dict)
    connection_status = pyqtSignal(bool)
    
    def __init__(self, port, baudrate, data_queue):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.running = False
        self.ser = None
        self.data_queue = data_queue
        
    def connect(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=1)
            self.running = True
            self.connection_status.emit(True)
            return True
        except:
            self.connection_status.emit(False)
            return False
    
    def disconnect(self):
        self.running = False
        if self.ser:
            self.ser.close()
        self.connection_status.emit(False)
    
    def read_data(self):
        while self.running:
            try:
                if self.ser and self.ser.in_waiting:
                    line = self.ser.readline().decode('utf-8').strip()
                    if line and ':' in line:
                        data = self.parse_line(line)
                        if data:
                            # Put data in queue instead of emitting signal
                            self.data_queue.put(data)
            except:
                pass
    
    def parse_line(self, line):
        """Parse serial output: SP:X VEL:X kP:X kI:X kD:X kFF:X OUT:X"""
        try:
            parts = line.split()
            data = {}
            for part in parts:
                if ':' in part:
                    key, value = part.split(':')
                    data[key] = float(value)
            
            if 'SP' in data and 'OUT' in data:
                data['timestamp'] = datetime.now()
                return data
        except:
            pass
        return None

class PlottingCanvas(FigureCanvas):
    def __init__(self, parent=None, width=10, height=6, dpi=100):
        self.fig = Figure(figsize=(width, height), dpi=dpi)
        self.ax1 = self.fig.add_subplot(211)
        self.ax2 = self.fig.add_subplot(212)
        
        super().__init__(self.fig)
        self.setParent(parent)
        
        self.max_points = 100
        self.times = deque(maxlen=self.max_points)
        self.setpoints = deque(maxlen=self.max_points)
        self.velocities = deque(maxlen=self.max_points)
        self.outputs = deque(maxlen=self.max_points)
        self.kp_vals = deque(maxlen=self.max_points)
        self.ki_vals = deque(maxlen=self.max_points)
        self.kd_vals = deque(maxlen=self.max_points)
        self.kff_vals = deque(maxlen=self.max_points)
        
        self.start_time = None
        self._needs_redraw = False
        
    def add_data(self, data):
        """Ingest a data point (cheap, no drawing)."""
        if self.start_time is None:
            self.start_time = data['timestamp']
        
        elapsed = (data['timestamp'] - self.start_time).total_seconds()
        
        setpoint = 0.0
        motor_output = data.get('OUT', 0)
        if motor_output >= 0.0:
            setpoint = data.get('SP', 0)
        
        self.times.append(elapsed)
        self.setpoints.append(setpoint)
        self.velocities.append(data.get('VEL', 0))
        self.outputs.append(motor_output)
        self.kp_vals.append(data.get('kP', 0))
        self.ki_vals.append(data.get('kI', 0))
        self.kd_vals.append(data.get('kD', 0))
        self.kff_vals.append(data.get('kFF', 0))
        
        self._needs_redraw = True
    
    def refresh_if_needed(self):
        """Called on a timer; only redraws when new data exists."""
        if self._needs_redraw:
            self._needs_redraw = False
            self.draw_plots()
    
    def draw_plots(self):
        self.ax1.clear()
        self.ax2.clear()
        
        times_list = list(self.times)
        
        # Plot 1: Setpoint vs Velocity vs Output (Encoder Speed)
        self.ax1.plot(times_list, list(self.setpoints), 'b-', label='Setpoint', linewidth=1.5)
        self.ax1.plot(times_list, list(self.velocities), 'g--', label='Measured Velocity', linewidth=1.5)
        self.ax1.plot(times_list, list(self.outputs), 'r-', label='Motor Output (PWM)', linewidth=1.5)
        self.ax1.set_ylabel('Speed (0-2000)', fontsize=10)
        self.ax1.set_title('Flywheel Speed Control', fontsize=12, fontweight='bold')
        self.ax1.legend(loc='upper left', fontsize=9, framealpha=0.9)
        self.ax1.grid(True, alpha=0.3)
        self.ax1.set_ylim(-10, 1600)
        
        # Plot 2: PID Gains
        self.ax2.plot(times_list, list(self.kp_vals), 'g-', label='kP', linewidth=1.5)
        self.ax2.plot(times_list, list(self.ki_vals), 'm-', label='kI', linewidth=1.5)
        self.ax2.plot(times_list, list(self.kd_vals), 'c-', label='kD', linewidth=1.5)
        self.ax2.plot(times_list, list(self.kff_vals), 'orange', label='kFF', linewidth=1.5)
        self.ax2.set_xlabel('Time (seconds)', fontsize=10)
        self.ax2.set_ylabel('Gain Value', fontsize=10)
        self.ax2.set_title('PID Gains', fontsize=12, fontweight='bold')
        self.ax2.legend(loc='upper left', fontsize=9, framealpha=0.9)
        self.ax2.grid(True, alpha=0.3)
        
        # Subplots_adjust to lock layout
        self.fig.subplots_adjust(left=0.08, right=0.95, top=0.95, bottom=0.08, hspace=0.3)
        self.draw_idle()

class FlywheelMonitor(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Flywheel PID Monitor')
        self.setGeometry(100, 100, 1400, 900)
        
        self.serial_reader = None
        self.reader_thread = None
        self.data_queue = Queue()
        
        # Timer to poll queue from UI thread
        self.queue_timer = QTimer()
        self.queue_timer.timeout.connect(self.process_queue)
        self.queue_timer.start(50)  # Check queue every 50ms
        
        # Separate timer for plot redraws (throttled)
        self.plot_timer = QTimer()
        self.plot_timer.timeout.connect(self._refresh_plot)
        self.plot_timer.start(150)  # Redraw at most ~7 fps
        
        self.init_ui()
        
    def init_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        main_layout = QHBoxLayout()
        
        # Left side: Controls and display
        left_layout = QVBoxLayout()
        
        # Connection controls
        conn_group = QGroupBox("Serial Connection")
        conn_layout = QGridLayout()
        
        conn_layout.addWidget(QLabel("Port:"), 0, 0)
        self.port_combo = QComboBox()
        self.port_combo.addItems(self.get_available_ports())
        conn_layout.addWidget(self.port_combo, 0, 1)
        
        conn_layout.addWidget(QLabel("Baudrate:"), 1, 0)
        self.baudrate_spin = QSpinBox()
        self.baudrate_spin.setRange(1200, 115200)
        self.baudrate_spin.setValue(115200)
        conn_layout.addWidget(self.baudrate_spin, 1, 1)
        
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self.toggle_connection)
        conn_layout.addWidget(self.connect_btn, 2, 0, 1, 2)
        
        self.status_label = QLabel("Status: Disconnected")
        self.status_label.setFont(QFont('Arial', 10, QFont.Bold))
        conn_layout.addWidget(self.status_label, 3, 0, 1, 2)
        
        conn_group.setLayout(conn_layout)
        left_layout.addWidget(conn_group)
        
        # Data display
        data_group = QGroupBox("Current Values")
        data_layout = QGridLayout()
        
        labels = ['Setpoint:', 'Measured Velocity:', 'Motor Output:', 'kP:', 'kI:', 'kD:', 'kFF:']
        self.data_labels = {}
        
        for i, label_text in enumerate(labels):
            label = QLabel(label_text)
            label.setFont(QFont('Arial', 10, QFont.Bold))
            data_layout.addWidget(label, i, 0)
            
            value_label = QLabel('0.00')
            value_label.setFont(QFont('Courier', 11))
            data_layout.addWidget(value_label, i, 1)
            
            self.data_labels[label_text.split(':')[0].strip()] = value_label
        
        data_group.setLayout(data_layout)
        left_layout.addWidget(data_group)
        
        left_layout.addStretch()
        
        # Right side: Plot
        self.canvas = PlottingCanvas(self, width=8, height=6, dpi=100)
        
        main_layout.addLayout(left_layout, 1)
        main_layout.addWidget(self.canvas, 2)
        
        central_widget.setLayout(main_layout)
    
    def get_available_ports(self):
        import serial.tools.list_ports
        ports = [port.device for port in serial.tools.list_ports.comports()]
        return ports if ports else ['COM1']
    
    def toggle_connection(self):
        if self.serial_reader and self.serial_reader.running:
            self.disconnect()
        else:
            self.connect()
    
    def connect(self):
        port = self.port_combo.currentText()
        baudrate = self.baudrate_spin.value()
        
        # Clear plots when connecting
        self.canvas.times.clear()
        self.canvas.setpoints.clear()
        self.canvas.velocities.clear()
        self.canvas.outputs.clear()
        self.canvas.kp_vals.clear()
        self.canvas.ki_vals.clear()
        self.canvas.kd_vals.clear()
        self.canvas.kff_vals.clear()
        self.canvas.start_time = None
        self.canvas.draw_plots()
        
        self.serial_reader = SerialReader(port, baudrate, self.data_queue)
        
        if self.serial_reader.connect():
            self.serial_reader.connection_status.connect(self.on_connection_status)
            
            self.reader_thread = threading.Thread(target=self.serial_reader.read_data, daemon=True)
            self.reader_thread.start()
            
            self.connect_btn.setText("Disconnect")
            self.status_label.setText(f"Status: Connected to {port}")
            self.status_label.setStyleSheet("color: green;")
        else:
            self.status_label.setText("Status: Failed to connect")
            self.status_label.setStyleSheet("color: red;")
    
    def disconnect(self):
        if self.serial_reader:
            self.serial_reader.disconnect()
        self.connect_btn.setText("Connect")
        self.status_label.setText("Status: Disconnected")
        self.status_label.setStyleSheet("color: red;")
    
    def on_data_received(self, data):
        # Update data labels only (data already buffered by process_queue)
        self.data_labels['Setpoint'].setText(f"{data.get('SP', 0):.2f}")
        self.data_labels['Measured Velocity'].setText(f"{data.get('VEL', 0):.2f}")
        self.data_labels['Motor Output'].setText(f"{data.get('OUT', 0):.2f}")
        self.data_labels['kP'].setText(f"{data.get('kP', 0):.4f}")
        self.data_labels['kI'].setText(f"{data.get('kI', 0):.4f}")
        self.data_labels['kD'].setText(f"{data.get('kD', 0):.4f}")
        self.data_labels['kFF'].setText(f"{data.get('kFF', 0):.4f}")
    
    def on_connection_status(self, connected):
        if not connected:
            self.connect_btn.setText("Connect")
            self.status_label.setText("Status: Disconnected")
            self.status_label.setStyleSheet("color: red;")
    
    def process_queue(self):
        """Process queued data from serial thread in UI thread.
        Only update labels with the latest value; buffer all points for plotting."""
        latest = None
        count = 0
        while not self.data_queue.empty():
            try:
                data = self.data_queue.get_nowait()
                self.canvas.add_data(data)
                latest = data
                count += 1
                # Yield to event loop periodically so the window stays responsive
                if count % 20 == 0:
                    break
            except:
                break
        if latest:
            self.on_data_received(latest)
    
    def _refresh_plot(self):
        """Throttled plot redraw."""
        self.canvas.refresh_if_needed()
    
    def closeEvent(self, event):
        self.queue_timer.stop()
        self.plot_timer.stop()
        if self.serial_reader and self.serial_reader.running:
            self.serial_reader.disconnect()
        event.accept()

if __name__ == '__main__':
    app = QApplication(sys.argv)
    monitor = FlywheelMonitor()
    monitor.show()
    sys.exit(app.exec_())
