import sys
import math
import time
import threading
import struct
from dataclasses import dataclass
import numpy as np

# --- Optional hardware packages ---
try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None
    print("Warning: pyserial package not found. Serial communication features will be disabled.")

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QGroupBox, QLabel, QDoubleSpinBox, QPushButton,
    QComboBox, QTextEdit, QMessageBox, QCheckBox, QSlider
)

from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

# ============================================================
# ROBOT CONFIGURATION
# ============================================================

@dataclass
class RobotConfig:
    L1: float = 130.2 
    L2: float = 119.9
    L3: float = 120.0
    L4: float = 52.8

    motor_steps_per_rev: int = 200
    microsteps: int = 16
    gear_ratio: float = 4.5

    j1_min: float = 0   
    j1_max: float = 180.0
    j2_min: float = 0
    j2_max: float = 120.0
    j3_min: float = 0
    j3_max: float = 100.0

    zero1: float = 0.0
    zero2: float = 0.0
    zero3: float = 0.0

    dir1: int = 1
    dir2: int = 1
    dir3: int = 1

    baud: int = 9600

CFG = RobotConfig()
THETA4_MODE = "FIXED_ZERO"
THETA4_FIXED_DEG = 0.0
STEPS_PER_DEGREE = (CFG.motor_steps_per_rev * CFG.microsteps * CFG.gear_ratio) / 360.0

# ============================================================
# KINEMATICS MATHEMATICS
# ============================================================

def dh_matrix(a, alpha, d, theta):
    ca, sa = math.cos(alpha), math.sin(alpha)
    ct, st = math.cos(theta), math.sin(theta)
    return np.array([
        [ct, -st, 0, a],
        [st*ca, ct*ca, -sa, -sa*d],
        [st*sa, ct*sa, ca, ca*d],
        [0.0, 0.0, 0.0, 1.0]
    ], dtype=float)

def theta4_from_joints(theta1, theta2, theta3):
    if THETA4_MODE == "FIXED_ZERO":
        return math.radians(THETA4_FIXED_DEG)
    if THETA4_MODE == "NEG_SUM_23":
        return -(theta2 + theta3)
    raise ValueError("Unknown THETA4_MODE")

def fk(theta1_deg, theta2_deg, theta3_deg):
    t1 = math.radians(theta1_deg)
    t2 = math.radians(theta2_deg)
    t3 = math.radians(theta3_deg)
    t4 = theta4_from_joints(t1, t2, t3)

    T01 = dh_matrix(0.0, 0.0, CFG.L1, t1)
    T12 = dh_matrix(0.0, math.pi / 2.0, 0.0, math.radians(137.38) - t2)
    T23 = dh_matrix(CFG.L2, 0.0, 0.0, -math.radians(118.38) + t3)
    T34 = dh_matrix(CFG.L3, 0.0, 0.0, t4)

    T02 = T01 @ T12
    T03 = T02 @ T23
    T04 = T03 @ T34

    T45 = np.eye(4)
    T45[0, 3] = CFG.L4
    T05 = T04 @ T45

    p0 = np.array([0.0, 0.0, 0.0])
    p1 = T01[:3, 3]
    p2 = T02[:3, 3]
    p3 = T03[:3, 3]
    p4 = T04[:3, 3]
    p5 = T05[:3, 3]

    return np.vstack([p0, p1, p2, p3, p4, p5]), p5

def numerical_ik(x, y, z, start_angles=None, max_iter=300, tolerance=0.5):
    target = np.array([x, y, z], dtype=float)
    q = np.array([90.0, 0.0, 0.0] if start_angles is None else start_angles, dtype=float)

    limits = np.array([
        [CFG.j1_min, CFG.j1_max],
        [CFG.j2_min, CFG.j2_max],
        [CFG.j3_min, CFG.j3_max]
    ])

    damping, delta, gain = 0.08, 0.01, 0.7

    for _ in range(max_iter):
        _, pos = fk(*q)
        error = target - pos

        if np.linalg.norm(error) <= tolerance:
            return tuple(float(v) for v in q)

        J = np.zeros((3, 3), dtype=float)
        for j in range(3):
            qp = q.copy()
            qp[j] += delta
            _, pp = fk(*qp)
            J[:, j] = (pp - pos) / delta

        A = J @ J.T + (damping ** 2) * np.eye(3)
        try:
            dq = gain * J.T @ np.linalg.solve(A, error)
        except np.linalg.LinAlgError:
            raise ValueError("IK Jacobian singular.")

        q += dq
        for j in range(3):
            q[j] = max(limits[j, 0], min(limits[j, 1], q[j]))

    raise ValueError("Target coordinate unreachable inside joint boundaries.")

# ============================================================
# GUI APPLICATION INTERFACE
# ============================================================

class RobotArmGUI(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Đề tài NCKH 2025-2026 Trường CĐCNQP - Cánh tay robot 3 bậc tự do")
        #self.setGeometry(100, 100, 1100, 750)
        # 🔑 CHANGE: Replaced fixed geometry with showMaximized() for default full screen
        #self.showMaximized() 
        
        self.ser = None
        self.initUI()
        self.update_robot_pose()
        self.update_step_labels()

    def initUI(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QHBoxLayout(main_widget)

        # ------------------- COLUMN 1: LEFT CONTROLS PANEL -------------------
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        main_layout.addWidget(left_panel, 1)

        # 1. Serial Frame
        group_serial = QGroupBox("Chọn cổng truyền thông")
        layout_serial = QHBoxLayout(group_serial)
        self.combo_ports = QComboBox()
        self.refresh_ports()
        self.btn_connect = QPushButton("Kết nối")
        self.btn_connect.clicked.connect(self.toggle_serial)
        layout_serial.addWidget(self.combo_ports)
        layout_serial.addWidget(self.btn_connect)
        left_layout.addWidget(group_serial)

        # 2. Joint Control Frame
        group_joints = QGroupBox(" Vị trí các khớp động cơ (Joint Angles) ")
        layout_joints = QGridLayout(group_joints)
        
        self.spin_j1 = QDoubleSpinBox()
        self.spin_j2 = QDoubleSpinBox()
        self.spin_j3 = QDoubleSpinBox()
        
        self.lbl_step_j1 = QLabel("0 steps")
        self.lbl_step_j2 = QLabel("0 steps")
        self.lbl_step_j3 = QLabel("0 steps")
        
        step_labels = [self.lbl_step_j1, self.lbl_step_j2, self.lbl_step_j3]
        spins = [self.spin_j1, self.spin_j2, self.spin_j3]
        
        layout_joints.addWidget(QLabel("<b>Khớp</b>"), 0, 0)
        layout_joints.addWidget(QLabel("<b>Góc (Deg)</b>"), 0, 1)
        layout_joints.addWidget(QLabel("<b>Bước động cơ</b>"), 0, 2)

        for i, sb in enumerate(spins):
            sb.setRange([CFG.j1_min, CFG.j2_min, CFG.j3_min][i], [CFG.j1_max, CFG.j2_max, CFG.j3_max][i])
            sb.setValue([90.0, 0.0, 0.0][i])
            sb.setDecimals(2)
            sb.valueChanged.connect(self.update_step_labels)
            
            layout_joints.addWidget(QLabel(f"Khớp {i+1}:"), i+1, 0)
            layout_joints.addWidget(sb, i+1, 1)
            layout_joints.addWidget(step_labels[i], i+1, 2)
        
        btn_fk = QPushButton("Chạy động học thuận (Forward Kinematics)")
        btn_fk.clicked.connect(self.process_fk)
        layout_joints.addWidget(btn_fk, 4, 0, 1, 3)
        left_layout.addWidget(group_joints)

        # 3. Cartesian Coordinate Precision Mode Frame
        group_cart = QGroupBox(" Hệ tọa độ không gian (Cartesian Coordinates) ")
        layout_cart = QGridLayout(group_cart)
        self.spin_x = QDoubleSpinBox()
        self.spin_y = QDoubleSpinBox()
        self.spin_z = QDoubleSpinBox()
        
        for i, sb in enumerate([self.spin_x, self.spin_y, self.spin_z]):
            sb.setRange(-500.0, 500.0)
            layout_cart.addWidget(QLabel(f"{['X', 'Y', 'Z'][i]} Điểm đích:"), i, 0)
            layout_cart.addWidget(sb, i, 1)
            
        btn_ik = QPushButton("Chạy đông học nghịch (Inverse Kinematics)")
        btn_ik.clicked.connect(self.process_ik)
        layout_cart.addWidget(btn_ik, 3, 0, 1, 2)
        left_layout.addWidget(group_cart)

        # 4. Cartesian Jog Pad Controller
        group_jog = QGroupBox(" Chạy thủ công trong hệ không gian (Cartesian Jog Pad) ")
        layout_jog = QGridLayout(group_jog)
        
        btn_xp = QPushButton("+X (Tiến)")
        btn_xm = QPushButton("-X (Lùi)")
        btn_yp = QPushButton("+Y (Trái)")
        btn_ym = QPushButton("-Y (Phải)")
        btn_zp = QPushButton("+Z (Lên)")
        btn_zm = QPushButton("-Z (Xuống)")
        
        layout_jog.addWidget(btn_xp, 0, 1)
        layout_jog.addWidget(btn_xm, 2, 1)
        layout_jog.addWidget(btn_yp, 1, 0)
        layout_jog.addWidget(btn_ym, 1, 2)
        layout_jog.addWidget(btn_zp, 0, 2)
        layout_jog.addWidget(btn_zm, 2, 2)
        layout_jog.addWidget(QLabel("⌖ JOG"), 1, 1, Qt.AlignmentFlag.AlignCenter)
        
        btn_xp.clicked.connect(lambda: self.jog_cartesian('X', 1))
        btn_xm.clicked.connect(lambda: self.jog_cartesian('X', -1))
        btn_yp.clicked.connect(lambda: self.jog_cartesian('Y', 1))
        btn_ym.clicked.connect(lambda: self.jog_cartesian('Y', -1))
        btn_zp.clicked.connect(lambda: self.jog_cartesian('Z', 1))
        btn_zm.clicked.connect(lambda: self.jog_cartesian('Z', -1))
        left_layout.addWidget(group_jog)

        # Servo Gripper Control
        group_gripper = QGroupBox(" Cơ cấu kẹp Servo (Gripper Control) ")
        layout_gripper = QHBoxLayout(group_gripper)
        self.slider_gripper = QSlider(Qt.Orientation.Horizontal)
        self.slider_gripper.setRange(0, 180)
        self.slider_gripper.setValue(0)
        self.lbl_gripper_val = QLabel("<b>0°</b>")
        self.lbl_gripper_val.setMinimumWidth(40)
        
        #self.slider_gripper.valueChanged.connect(self.update_gripper_pose)
        # This keeps the number on screen updating smoothly while dragging...
        self.slider_gripper.valueChanged.connect(lambda val: self.lbl_gripper_val.setText(f"<b>{val}°</b>"))
        # ...but only fires the transmission/log calculations when your hand releases the click!
        self.slider_gripper.sliderReleased.connect(self.handle_gripper_release)

        layout_gripper.addWidget(QLabel("Giá trị servo:"))
        layout_gripper.addWidget(self.slider_gripper)
        layout_gripper.addWidget(self.lbl_gripper_val)
        left_layout.addWidget(group_gripper)    
        # 5. Machine Operational Macros Frame
        group_cmds = QGroupBox(" Các lệnh điều khiển máy (Machine Operational Macros) ")
        layout_cmds = QHBoxLayout(group_cmds)
        btn_home = QPushButton("HOME")
        btn_move = QPushButton("MOVE TO TARGET")
        btn_stop = QPushButton("STOP")
        
        btn_home.clicked.connect(lambda: self.send_binary_packet("HOME"))
        btn_move.clicked.connect(lambda: self.send_binary_packet("MOVE TO TARGET"))
        btn_stop.clicked.connect(lambda: self.send_binary_packet("STOP"))
        layout_cmds.addWidget(btn_home)
        layout_cmds.addWidget(btn_move)
        layout_cmds.addWidget(btn_stop)
        left_layout.addWidget(group_cmds)

        # ------------------- COLUMN 2: CENTER MATPLOTLIB PANEL -------------------
        self.fig = Figure()
        self.canvas = FigureCanvas(self.fig)
        main_layout.addWidget(self.canvas, 2)
        self.ax = self.fig.add_subplot(111, projection='3d')
        # ------------------- COLUMN 3: DEEP DIAGNOSTIC RIGHT TERMINAL PANEL -------------------
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        main_layout.addWidget(right_panel, 1)
        group_log_container = QGroupBox(" 📊 Chuẩn đoán sâu và nhật ký sự kiện (Deep Diagnostics & Log Stream) ")
        log_inner_layout = QVBoxLayout(group_log_container)
        self.txt_log = QTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setFontFamily("Consolas")
        self.txt_log.setFontPointSize(9.5)
        self.txt_log.setStyleSheet("background-color: #121212; color: #00FF00; border: 1px solid #333;")
        btn_clear_log = QPushButton("Xóa lịch sử")
        btn_clear_log.clicked.connect(lambda: self.txt_log.clear())
        log_inner_layout.addWidget(self.txt_log)
        log_inner_layout.addWidget(btn_clear_log)
        right_layout.addWidget(group_log_container)

    def log(self, level, category, msg):
        timestamp = time.strftime('%H:%M:%S')
        color_map = {"INFO": "#00FF00", "SUCCESS": "#00FFFF", "WARN": "#FFC107", "CRIT": "#FF5252"}
        html_msg = f'[{timestamp}] <font color="{color_map.get(level, "#FFF")}">[{level}] [{category}] {msg}'
        self.txt_log.append(html_msg)
        # 🔑 CHANGE: Added auto-scroll to lock view to freshest trace stream
        self.txt_log.ensureCursorVisible()

    def refresh_ports(self):
        self.combo_ports.clear()
        if serial:
            ports = [p.device for p in serial.tools.list_ports.comports()]
            self.combo_ports.addItems(ports if ports else ["No Ports Found"])
        else:
            self.combo_ports.addItem("Serial Pack Unavailable")
    def toggle_serial(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.ser = None
            self.btn_connect.setText("CONNECT")
            self.log("INFO", "SERIAL", "Connection closed cleanly by user operator thread.")
        else:
            port = self.combo_ports.currentText()
            if port in ["No Ports Found", "Serial Pack Unavailable"]:
                self.log("CRIT", "SERIAL", "Abort connect: Device address reference unavailable.")
                return
            try:
                self.ser = serial.Serial(port, CFG.baud, timeout=1)
                self.btn_connect.setText("DISCONNECT")
                self.log("SUCCESS", "SERIAL", f"Channel initialized on channel {port} @ {CFG.baud} baud.")
            except Exception as e:
                self.log("CRIT", "SERIAL", f"Connection hardware block error: {e}")

    def get_current_steps(self):
        s1 = int(round(self.spin_j1.value() * STEPS_PER_DEGREE))
        s2 = int(round(self.spin_j2.value() * STEPS_PER_DEGREE))
        s3 = int(round(self.spin_j3.value() * STEPS_PER_DEGREE))
        return s1, s2, s3
    
    def update_step_labels(self):
        s1, s2, s3 = self.get_current_steps()
        self.lbl_step_j1.setText(f"{s1} / 7200")
        self.lbl_step_j2.setText(f"{s2} / 4800")
        self.lbl_step_j3.setText(f"{s3} / 4000")

    def update_gripper_pose(self, value):
        self.lbl_gripper_val.setText(f"{value}°")
        self.log("INFO", "GRIPPER", f"Slider updated -> Target angle modified to: {value}°")
        if self.ser and self.ser.is_open:
            self.send_binary_packet("MOVE TO TARGET")
    def handle_gripper_release(self):
        """Fires exactly once when the operator releases the slider track handle."""
        final_value = self.slider_gripper.value()
        
        # 📊 Log the final event cleanly
        self.log("INFO", "GRIPPER", f"Gripper handle released. Final objective set to: {final_value}°")

        # 🔌 Stream packet out over the wire
        if self.ser and self.ser.is_open:
            self.send_binary_packet("MOVE TO TARGET")

    def update_robot_pose(self):
        j1, j2, j3 = self.spin_j1.value(), self.spin_j2.value(), self.spin_j3.value()
        points, pos = fk(j1, j2, j3)
        self.spin_x.blockSignals(True)
        self.spin_y.blockSignals(True)
        self.spin_z.blockSignals(True)
        self.spin_x.setValue(pos[0])
        self.spin_y.setValue(pos[1])
        self.spin_z.setValue(pos[2])
        self.spin_x.blockSignals(False)
        self.spin_y.blockSignals(False)
        self.spin_z.blockSignals(False)
        self.update_step_labels()
        self.ax.clear()
        self.ax.plot(points[:, 0], points[:, 1], points[:, 2], '-o', linewidth=3, color='#2196F3')
        self.ax.set_xlim([-400, 400])
        self.ax.set_ylim([-400, 400])
        self.ax.set_zlim([0, 400])
        self.ax.set_xlabel('X Axis (mm)')
        self.ax.set_ylabel('Y Axis (mm)')
        self.ax.set_zlabel('Z Axis (mm)')
        self.canvas.draw()

    def process_fk(self):
        self.log("INFO", "KINEMATICS", f"Invoking FK thread matrix with inputs: J1={self.spin_j1.value()}°, J2={self.spin_j2.value()}°, J3={self.spin_j3.value()}°")
        self.update_robot_pose()
        self.log("SUCCESS", "KINEMATICS", f"FK solved -> Position vector: [{self.spin_x.value():.1f}, {self.spin_y.value():.1f}, {self.spin_z.value():.1f}] mm")
        
    def process_ik(self):
        tx, ty, tz = self.spin_x.value(), self.spin_y.value(), self.spin_z.value()
        seed = (self.spin_j1.value(), self.spin_j2.value(), self.spin_j3.value())
        self.log("INFO", "KINEMATICS", f"Invoking IK optimization frame -> Target XYZ: [{tx}, {ty}, {tz}] mm")
        try:
            j1, j2, j3 = numerical_ik(tx, ty, tz, start_angles=seed)
            self.spin_j1.setValue(j1)
            self.spin_j2.setValue(j2)
            self.spin_j3.setValue(j3)
            self.update_robot_pose()
            self.log("SUCCESS", "KINEMATICS", f"IK Solution locked -> Angles: J1={j1:.2f}°, J2={j2:.2f}°, J3={j3:.2f}°")
        except ValueError as e:
            self.log("CRIT", "KINEMATICS", f"IK Optimization engine failure: {e}")
        QMessageBox.warning(self, "Kinematics Error", str(e))
    def jog_cartesian(self, axis, direction):
        JOG_STEP_MM = 5.0
        cx, cy, cz = self.spin_x.value(), self.spin_y.value(), self.spin_z.value()
        seed = (self.spin_j1.value(), self.spin_j2.value(), self.spin_j3.value())
        tx = cx + (JOG_STEP_MM * direction) if axis == 'X' else cx
        ty = cy + (JOG_STEP_MM * direction) if axis == 'Y' else cy
        tz = cz + (JOG_STEP_MM * direction) if axis == 'Z' else cz
        self.log("INFO", "JOG", f"Jog command generated: Shift vector {axis} direction [{direction}] by {JOG_STEP_MM}mm")
        try:
            j1, j2, j3 = numerical_ik(tx, ty, tz, start_angles=seed)
            self.spin_j1.setValue(j1)
            self.spin_j2.setValue(j2)
            self.spin_j3.setValue(j3)
            self.update_robot_pose()
            self.log("SUCCESS", "JOG", f"Jog target calculated safely: New frame coordinate [{tx:.1f}, {ty:.1f}, {tz:.1f}] mm")
            if self.ser and self.ser.is_open:
                self.send_binary_packet("MOVE TO TARGET")
        except ValueError:
            self.log("WARN", "JOG", f"Jog execution aborted: Target coordinate vector [{tx:.1f}, {ty:.1f}, {tz:.1f}] falls outside joint boundary workspace limits.")
    def send_binary_packet(self, command_type):
        if not self.ser or not self.ser.is_open:
            self.log("WARN", "SERIAL", f"Macro delivery pipeline halted: [{command_type}] requires an active serial line connection.")
            return
        try:
            gripper_val = int(self.slider_gripper.value())
            if command_type == "HOME":
                s1, s2, s3 = 0, 0, 0
                gripper_val = 0
                self.log("INFO", "MACRO", "Executing [HOME] protocol routine. Zeroing step position parameters map.")
            elif command_type == "STOP":
                s1, s2, s3 = 0, 0, 0
                self.log("WARN", "MACRO", "Executing [STOP] interrupt protocol sequence. Dispatching breakdown arrays.")
            else:
                s1, s2, s3 = self.get_current_steps()
                self.log("INFO", "MACRO", f"Executing [MOVE] routine loop -> Steps:[{s1}, {s2}, {s3}] | Grip:{gripper_val}")
                # Packing into 7 raw binary bytes matching Arduino struct definition <HHHB
                packet = struct.pack("<HHHB", s1, s2, s3, gripper_val)
                self.ser.write(packet)
                # Print explicit raw binary hex output arrays for deep diagnostics verification
                hex_stream = " ".join(f"0x{b:02X}" for b in packet)
                self.log("SUCCESS", "TX_STREAM", f"Bytes stream pipe dumped -> [ {hex_stream} ] ({len(packet)} bytes sent)")
        except Exception as e:
            self.log("CRIT", "SERIAL", f"Binary serialization packaging stream fault error: {e}")
    def closeEvent(self, event):
        if self.ser and self.ser.is_open:
            self.ser.close()
        event.accept()
if __name__ == "__main__":
    app = QApplication(sys.argv)
    gui = RobotArmGUI()
    gui.showMaximized()  # Start the GUI in maximized mode
    sys.exit(app.exec())