#!/usr/bin/env python3

import os
import re
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge, CvBridgeError
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image


ANSI_ESCAPE_RE = re.compile(r"\x1B\[[0-?]*[ -/]*[@-~]")


def strip_ansi(text):
    return ANSI_ESCAPE_RE.sub("", text)


class ManagedProcess(QtCore.QObject):
    log_line = QtCore.pyqtSignal(str)
    state_changed = QtCore.pyqtSignal()

    def __init__(self, name, parent=None):
        super().__init__(parent)
        self.name = name
        self._process = None
        self._stop_lock = threading.Lock()

    def is_running(self):
        return self._process is not None and self._process.poll() is None

    def start(self, command):
        if self.is_running():
            self.log_line.emit(f"[{self.name}] Process is already running.")
            return False

        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"

        try:
            self._process = subprocess.Popen(
                command,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                text=True,
                bufsize=1,
                env=env,
                start_new_session=True,
            )
        except OSError as exc:
            self._process = None
            self.log_line.emit(f"[{self.name}] Failed to start: {exc}")
            self.state_changed.emit()
            return False

        self.log_line.emit(f"[{self.name}] Started: {' '.join(command)}")
        threading.Thread(
            target=self._stream_output, args=(self._process,), daemon=True
        ).start()
        self.state_changed.emit()
        return True

    def stop(self, timeout=5.0):
        process = self._process
        if process is None or process.poll() is not None:
            return False

        threading.Thread(
            target=self._stop_process, args=(process, timeout), daemon=True
        ).start()
        return True

    def _stream_output(self, process):
        if process.stdout is None:
            return

        for raw_line in iter(process.stdout.readline, ""):
            line = strip_ansi(raw_line.rstrip())
            if line:
                self.log_line.emit(f"[{self.name}] {line}")

        return_code = process.wait()
        if self._process is process:
            self._process = None
            self.log_line.emit(f"[{self.name}] Exited with code {return_code}.")
            self.state_changed.emit()

    def _stop_process(self, process, timeout):
        with self._stop_lock:
            if process.poll() is not None:
                return

            self.log_line.emit(f"[{self.name}] Sending SIGINT.")
            self._signal_process_group(process, signal.SIGINT)

            deadline = time.time() + timeout
            while process.poll() is None and time.time() < deadline:
                time.sleep(0.1)

            if process.poll() is None:
                self.log_line.emit(f"[{self.name}] SIGINT timed out. Sending SIGTERM.")
                self._signal_process_group(process, signal.SIGTERM)
                deadline = time.time() + 3.0
                while process.poll() is None and time.time() < deadline:
                    time.sleep(0.1)

            if process.poll() is None:
                self.log_line.emit(f"[{self.name}] SIGTERM timed out. Sending SIGKILL.")
                self._signal_process_group(process, signal.SIGKILL)

    @staticmethod
    def _signal_process_group(process, sig):
        try:
            os.killpg(os.getpgid(process.pid), sig)
        except (OSError, ProcessLookupError):
            pass


class RecordControlWindow(QtWidgets.QMainWindow):
    image_ready = QtCore.pyqtSignal(QtGui.QImage)
    camera_log_message = QtCore.pyqtSignal(str)

    def __init__(self, node):
        super().__init__()
        self.setWindowTitle("Sensor Record UI")
        self.resize(1500, 920)

        self.bridge = CvBridge()
        self.current_bag_path = ""
        self.last_image_stamp = 0.0
        self.last_image_drawn = 0.0

        mvs_package_path = get_package_share_directory("mvs_ros_driver")
        self.default_camera_config_path = os.path.join(
            mvs_package_path, "config", "left_camera_trigger.yaml"
        )
        self.runtime_config_dir = os.path.join(
            os.path.expanduser("~"), ".data_record_ui"
        )
        os.makedirs(self.runtime_config_dir, exist_ok=True)
        self.runtime_camera_config_path = os.path.join(
            self.runtime_config_dir, "left_camera_trigger.runtime.yaml"
        )
        self.camera_config_source_path = (
            self.runtime_camera_config_path
            if os.path.exists(self.runtime_camera_config_path)
            else self.default_camera_config_path
        )
        self.camera_config = self._load_camera_config(self.camera_config_source_path)

        self.camera_topic = node.declare_parameter(
            "camera_topic", self._normalize_topic(self.camera_config["TopicName"])
        ).value
        self.lidar_topic = node.declare_parameter("lidar_topic", "/livox/lidar").value
        self.imu_topic = node.declare_parameter("imu_topic", "/livox/imu").value
        self.bag_dir = os.path.expanduser(node.declare_parameter("bag_dir", "~/bags").value)
        self.lidar_config = node.declare_parameter("lidar_config", "").value
        os.makedirs(self.bag_dir, exist_ok=True)

        self.camera_process = ManagedProcess("Camera", self)
        self.lidar_process = ManagedProcess("Lidar", self)
        self.record_process = ManagedProcess("Rosbag", self)

        self._build_ui()
        self._connect_signals()

        self.image_subscriber = node.create_subscription(
            Image,
            self.camera_topic,
            self._handle_image,
            qos_profile_sensor_data,
        )

        self.state_timer = QtCore.QTimer(self)
        self.state_timer.timeout.connect(self.refresh_state)
        self.state_timer.start(250)

        self.placeholder_timer = QtCore.QTimer(self)
        self.placeholder_timer.timeout.connect(self._refresh_image_placeholder)
        self.placeholder_timer.start(1000)

        self.append_system_log(f"[UI] Bag files will be written to {self.bag_dir}")
        self.append_system_log(f"[UI] Camera topic: {self.camera_topic}")
        self.append_system_log(f"[UI] Lidar topic: {self.lidar_topic}")
        self.append_system_log(f"[UI] IMU topic: {self.imu_topic}")
        self.append_system_log(
            f"[UI] Camera config loaded from {self.camera_config_source_path}"
        )
        self.refresh_state()

    def _build_ui(self):
        self.setStyleSheet(
            """
            QWidget {
                background: #f4f1ea;
                color: #182126;
                font-size: 14px;
            }
            QGroupBox {
                border: 1px solid #d2c8b8;
                border-radius: 10px;
                margin-top: 10px;
                padding-top: 14px;
                font-weight: 600;
                background: #fbf8f2;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 12px;
                padding: 0 6px;
            }
            QPushButton {
                min-height: 42px;
                border-radius: 8px;
                border: 1px solid #b6996d;
                background: #e7d3ab;
                font-weight: 600;
            }
            QPushButton:disabled {
                background: #ddd6c7;
                color: #7d7464;
                border-color: #ccc3b5;
            }
            QLabel#ImagePanel {
                background: #11181d;
                color: #f6f2ea;
                border-radius: 12px;
                border: 1px solid #314049;
            }
            QPlainTextEdit {
                background: #11181d;
                color: #d8e0e5;
                border: 1px solid #314049;
                border-radius: 12px;
                selection-background-color: #396a7b;
            }
            """
        )

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        root_layout = QtWidgets.QHBoxLayout(central)
        root_layout.setContentsMargins(18, 18, 18, 18)
        root_layout.setSpacing(18)

        main_splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        main_splitter.setChildrenCollapsible(False)
        root_layout.addWidget(main_splitter)

        control_scroll = QtWidgets.QScrollArea()
        control_scroll.setWidgetResizable(True)
        control_scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        control_scroll.setMinimumWidth(430)
        control_scroll.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)
        control_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        control_widget = QtWidgets.QWidget()
        control_widget.setMinimumWidth(430)
        control_panel = QtWidgets.QVBoxLayout(control_widget)
        control_panel.setContentsMargins(0, 0, 0, 0)
        control_panel.setSpacing(14)
        control_scroll.setWidget(control_widget)
        main_splitter.addWidget(control_scroll)

        self.camera_status = self._create_process_group(
            control_panel,
            "Camera",
            self.start_camera,
            self.stop_camera,
        )
        self._build_camera_settings_group(control_panel)
        self.lidar_status = self._create_process_group(
            control_panel,
            "Lidar",
            self.start_lidar,
            self.stop_lidar,
        )

        record_group = QtWidgets.QGroupBox("Recording")
        record_layout = QtWidgets.QVBoxLayout(record_group)
        record_layout.setSpacing(10)

        self.record_status = QtWidgets.QLabel("Stopped")
        self.record_status.setStyleSheet("font-size: 18px; font-weight: 700;")
        record_layout.addWidget(self.record_status)

        self.bag_path_label = QtWidgets.QLabel("Current bag: None")
        self.bag_path_label.setWordWrap(True)
        record_layout.addWidget(self.bag_path_label)

        self.start_record_button = QtWidgets.QPushButton("Start Recording")
        self.stop_record_button = QtWidgets.QPushButton("Stop Recording")
        record_layout.addWidget(self.start_record_button)
        record_layout.addWidget(self.stop_record_button)

        control_panel.addWidget(record_group)
        control_panel.addStretch(1)

        right_splitter = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        right_splitter.setChildrenCollapsible(False)
        main_splitter.addWidget(right_splitter)

        image_container = QtWidgets.QGroupBox("Camera Preview")
        image_layout = QtWidgets.QVBoxLayout(image_container)
        image_layout.setContentsMargins(12, 18, 12, 12)
        self.image_label = QtWidgets.QLabel("Waiting for image stream")
        self.image_label.setObjectName("ImagePanel")
        self.image_label.setAlignment(QtCore.Qt.AlignCenter)
        self.image_label.setMinimumSize(720, 460)
        image_layout.addWidget(self.image_label)
        right_splitter.addWidget(image_container)

        log_container = QtWidgets.QGroupBox("Runtime Log")
        log_layout = QtWidgets.QVBoxLayout(log_container)
        log_layout.setContentsMargins(12, 18, 12, 12)
        self.log_tabs = QtWidgets.QTabWidget()
        self.camera_log_view = self._create_log_view()
        self.lidar_log_view = self._create_log_view()
        self.record_log_view = self._create_log_view()
        self.system_log_view = self._create_log_view()
        self.log_tabs.addTab(self.camera_log_view, "Camera")
        self.log_tabs.addTab(self.lidar_log_view, "Lidar")
        self.log_tabs.addTab(self.record_log_view, "Rosbag")
        self.log_tabs.addTab(self.system_log_view, "System")
        log_layout.addWidget(self.log_tabs)
        right_splitter.addWidget(log_container)
        main_splitter.setStretchFactor(0, 0)
        main_splitter.setStretchFactor(1, 1)
        main_splitter.setSizes([460, 1020])
        right_splitter.setSizes([520, 260])

    def _create_log_view(self):
        log_view = QtWidgets.QPlainTextEdit()
        log_view.setReadOnly(True)
        log_view.document().setMaximumBlockCount(1500)
        return log_view

    def _build_camera_settings_group(self, parent_layout):
        self.camera_settings_group = QtWidgets.QGroupBox("Camera Settings")
        layout = QtWidgets.QFormLayout(self.camera_settings_group)
        layout.setContentsMargins(12, 18, 12, 12)
        layout.setHorizontalSpacing(12)
        layout.setVerticalSpacing(10)

        self.trigger_enable_checkbox = QtWidgets.QCheckBox("Enabled")

        self.exposure_auto_combo = QtWidgets.QComboBox()
        self.exposure_auto_combo.addItems(["Off", "Once", "Continues"])

        self.exposure_time_spin = QtWidgets.QSpinBox()
        self.exposure_time_spin.setRange(1, 1000000)
        self.exposure_time_spin.setSingleStep(100)
        self.exposure_time_spin.setSuffix(" us")

        self.auto_exposure_lower_spin = QtWidgets.QSpinBox()
        self.auto_exposure_lower_spin.setRange(1, 1000000)
        self.auto_exposure_lower_spin.setSingleStep(100)
        self.auto_exposure_lower_spin.setSuffix(" us")

        self.auto_exposure_upper_spin = QtWidgets.QSpinBox()
        self.auto_exposure_upper_spin.setRange(1, 1000000)
        self.auto_exposure_upper_spin.setSingleStep(100)
        self.auto_exposure_upper_spin.setSuffix(" us")

        self.gain_auto_combo = QtWidgets.QComboBox()
        self.gain_auto_combo.addItems(["Off", "Once", "Continues"])

        self.gain_spin = QtWidgets.QDoubleSpinBox()
        self.gain_spin.setRange(0.0, 25.0)
        self.gain_spin.setDecimals(3)
        self.gain_spin.setSingleStep(0.1)

        self.gamma_spin = QtWidgets.QDoubleSpinBox()
        self.gamma_spin.setRange(0.0, 25.0)
        self.gamma_spin.setDecimals(3)
        self.gamma_spin.setSingleStep(0.1)

        self.image_scale_spin = QtWidgets.QDoubleSpinBox()
        self.image_scale_spin.setRange(0.1, 1.0)
        self.image_scale_spin.setDecimals(2)
        self.image_scale_spin.setSingleStep(0.05)

        note_label = QtWidgets.QLabel(
            "Camera settings are applied only when Start Camera is pressed.\n"
            "They stay locked while the camera is running."
        )
        note_label.setWordWrap(True)
        note_label.setStyleSheet("color: #6c6455; font-size: 12px;")

        layout.addRow("Trigger", self.trigger_enable_checkbox)
        layout.addRow("Exposure Mode", self.exposure_auto_combo)
        layout.addRow("Exposure Time", self.exposure_time_spin)
        layout.addRow("Auto Exp Lower", self.auto_exposure_lower_spin)
        layout.addRow("Auto Exp Upper", self.auto_exposure_upper_spin)
        layout.addRow("Gain Mode", self.gain_auto_combo)
        layout.addRow("Gain", self.gain_spin)
        layout.addRow("Gamma", self.gamma_spin)
        layout.addRow("Image Scale", self.image_scale_spin)
        layout.addRow(note_label)

        parent_layout.addWidget(self.camera_settings_group)
        self._apply_camera_config_to_controls()
        self._refresh_camera_settings_enabled()

    def _connect_signals(self):
        self.start_record_button.clicked.connect(self.start_recording)
        self.stop_record_button.clicked.connect(self.stop_recording)
        self.image_ready.connect(self._draw_image)
        self.camera_log_message.connect(self.append_camera_log)
        self.exposure_auto_combo.currentIndexChanged.connect(
            self._refresh_camera_settings_enabled
        )
        self.gain_auto_combo.currentIndexChanged.connect(
            self._refresh_camera_settings_enabled
        )

        self.camera_process.log_line.connect(self.append_camera_log)
        self.lidar_process.log_line.connect(self.append_lidar_log)
        self.record_process.log_line.connect(self.append_record_log)

        for process in (self.camera_process, self.lidar_process, self.record_process):
            process.state_changed.connect(self.refresh_state)

    def _create_process_group(self, parent_layout, title, start_handler, stop_handler):
        group = QtWidgets.QGroupBox(title)
        layout = QtWidgets.QVBoxLayout(group)
        layout.setSpacing(10)

        status = QtWidgets.QLabel("Stopped")
        status.setStyleSheet("font-size: 18px; font-weight: 700;")
        layout.addWidget(status)

        start_button = QtWidgets.QPushButton(f"Start {title}")
        stop_button = QtWidgets.QPushButton(f"Stop {title}")
        start_button.clicked.connect(start_handler)
        stop_button.clicked.connect(stop_handler)
        layout.addWidget(start_button)
        layout.addWidget(stop_button)
        parent_layout.addWidget(group)

        if title == "Camera":
            self.start_camera_button = start_button
            self.stop_camera_button = stop_button
        else:
            self.start_lidar_button = start_button
            self.stop_lidar_button = stop_button
        return status

    def _append_to_log_view(self, log_view, message):
        timestamp = datetime.now().strftime("%H:%M:%S")
        log_view.appendPlainText(f"{timestamp}  {message}")
        log_view.verticalScrollBar().setValue(
            log_view.verticalScrollBar().maximum()
        )

    def append_camera_log(self, message):
        self._append_to_log_view(self.camera_log_view, message)

    def append_lidar_log(self, message):
        self._append_to_log_view(self.lidar_log_view, message)

    def append_record_log(self, message):
        self._append_to_log_view(self.record_log_view, message)

    def append_system_log(self, message):
        self._append_to_log_view(self.system_log_view, message)

    @staticmethod
    def _normalize_topic(topic_name):
        if not topic_name:
            return "/left_camera/image"
        return topic_name if topic_name.startswith("/") else f"/{topic_name}"

    @staticmethod
    def _read_storage_string(storage, key, default):
        node = storage.getNode(key)
        if node.empty():
            return default
        value = node.string()
        return value if value else default

    @staticmethod
    def _read_storage_int(storage, key, default):
        node = storage.getNode(key)
        if node.empty():
            return default
        return int(round(node.real()))

    @staticmethod
    def _read_storage_float(storage, key, default):
        node = storage.getNode(key)
        if node.empty():
            return default
        return float(node.real())

    def _load_camera_config(self, path):
        storage = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
        if not storage.isOpened():
            raise RuntimeError(f"Failed to open camera config: {path}")

        config = {
            "SerialNumber": self._read_storage_string(storage, "SerialNumber", ""),
            "TopicName": self._read_storage_string(
                storage, "TopicName", "left_camera/image"
            ),
            "TriggerEnable": self._read_storage_int(storage, "TriggerEnable", 1),
            "ExposureAutoMode": self._read_storage_int(storage, "ExposureAutoMode", 0),
            "ExposureTime": self._read_storage_int(storage, "ExposureTime", 5000),
            "AutoExposureTimeLower": self._read_storage_int(
                storage, "AutoExposureTimeLower", 100
            ),
            "AutoExposureTimeUpper": self._read_storage_int(
                storage, "AutoExposureTimeUpper", 20000
            ),
            "image_scale": self._read_storage_float(storage, "image_scale", 0.5),
            "GainAuto": self._read_storage_int(storage, "GainAuto", 2),
            "Gain": self._read_storage_float(storage, "Gain", 15.0),
            "Gamma": self._read_storage_float(storage, "Gamma", 0.7),
            "GammaSelector": self._read_storage_int(storage, "GammaSelector", 1),
            "PixelFormat": self._read_storage_int(storage, "PixelFormat", 4),
        }
        storage.release()
        return config

    def _write_camera_config(self, path, config):
        storage = cv2.FileStorage(path, cv2.FILE_STORAGE_WRITE)
        if not storage.isOpened():
            raise RuntimeError(f"Failed to write camera config: {path}")

        storage.write("SerialNumber", config["SerialNumber"])
        storage.write("TopicName", config["TopicName"])
        storage.write("TriggerEnable", int(config["TriggerEnable"]))
        storage.write("ExposureAutoMode", int(config["ExposureAutoMode"]))
        storage.write("ExposureTime", int(config["ExposureTime"]))
        storage.write(
            "AutoExposureTimeLower", int(config["AutoExposureTimeLower"])
        )
        storage.write(
            "AutoExposureTimeUpper", int(config["AutoExposureTimeUpper"])
        )
        storage.write("image_scale", float(config["image_scale"]))
        storage.write("GainAuto", int(config["GainAuto"]))
        storage.write("Gain", float(config["Gain"]))
        storage.write("Gamma", float(config["Gamma"]))
        storage.write("GammaSelector", int(config["GammaSelector"]))
        storage.write("PixelFormat", int(config["PixelFormat"]))
        storage.release()

    def _apply_camera_config_to_controls(self):
        self.trigger_enable_checkbox.setChecked(bool(self.camera_config["TriggerEnable"]))
        self.exposure_auto_combo.setCurrentIndex(self.camera_config["ExposureAutoMode"])
        self.exposure_time_spin.setValue(self.camera_config["ExposureTime"])
        self.auto_exposure_lower_spin.setValue(
            self.camera_config["AutoExposureTimeLower"]
        )
        self.auto_exposure_upper_spin.setValue(
            self.camera_config["AutoExposureTimeUpper"]
        )
        self.gain_auto_combo.setCurrentIndex(self.camera_config["GainAuto"])
        self.gain_spin.setValue(self.camera_config["Gain"])
        self.gamma_spin.setValue(self.camera_config["Gamma"])
        self.image_scale_spin.setValue(self.camera_config["image_scale"])

    def _collect_camera_config_from_controls(self):
        config = dict(self.camera_config)
        config["TriggerEnable"] = 1 if self.trigger_enable_checkbox.isChecked() else 0
        config["ExposureAutoMode"] = self.exposure_auto_combo.currentIndex()
        config["ExposureTime"] = self.exposure_time_spin.value()
        config["AutoExposureTimeLower"] = self.auto_exposure_lower_spin.value()
        config["AutoExposureTimeUpper"] = self.auto_exposure_upper_spin.value()
        config["GainAuto"] = self.gain_auto_combo.currentIndex()
        config["Gain"] = self.gain_spin.value()
        config["Gamma"] = self.gamma_spin.value()
        config["image_scale"] = self.image_scale_spin.value()
        return config

    def _refresh_camera_settings_enabled(self):
        camera_running = self.camera_process.is_running()
        self.camera_settings_group.setEnabled(not camera_running)

        controls_enabled = not camera_running
        manual_exposure = controls_enabled and self.exposure_auto_combo.currentIndex() == 0
        auto_exposure = controls_enabled and self.exposure_auto_combo.currentIndex() == 2
        manual_gain = controls_enabled and self.gain_auto_combo.currentIndex() == 0

        self.exposure_time_spin.setEnabled(manual_exposure)
        self.auto_exposure_lower_spin.setEnabled(auto_exposure)
        self.auto_exposure_upper_spin.setEnabled(auto_exposure)
        self.gain_spin.setEnabled(manual_gain)

    def refresh_state(self):
        camera_running = self.camera_process.is_running()
        lidar_running = self.lidar_process.is_running()
        record_running = self.record_process.is_running()

        self._apply_status_style(self.camera_status, camera_running)
        self._apply_status_style(self.lidar_status, lidar_running)
        self._apply_status_style(self.record_status, record_running)

        self.start_camera_button.setEnabled(not camera_running)
        self.stop_camera_button.setEnabled(camera_running)
        self.start_lidar_button.setEnabled(not lidar_running)
        self.stop_lidar_button.setEnabled(lidar_running)

        self.start_record_button.setEnabled(
            not record_running and camera_running and lidar_running
        )
        self.stop_record_button.setEnabled(record_running)
        self._refresh_camera_settings_enabled()

        if record_running and self.current_bag_path:
            self.bag_path_label.setText(f"Current bag: {self.current_bag_path}")
        elif self.current_bag_path:
            self.bag_path_label.setText(f"Last bag: {self.current_bag_path}")
        else:
            self.bag_path_label.setText("Current bag: None")

    def _apply_status_style(self, label, running):
        if running:
            label.setText("Running")
            label.setStyleSheet(
                "font-size: 18px; font-weight: 700; color: #1f6f43;"
            )
        else:
            label.setText("Stopped")
            label.setStyleSheet(
                "font-size: 18px; font-weight: 700; color: #9e3b29;"
            )

    def start_camera(self):
        camera_config = self._collect_camera_config_from_controls()
        camera_config["TopicName"] = self.camera_topic
        if (
            camera_config["ExposureAutoMode"] == 2
            and camera_config["AutoExposureTimeLower"]
            > camera_config["AutoExposureTimeUpper"]
        ):
            QtWidgets.QMessageBox.warning(
                self,
                "Camera Settings",
                "Auto exposure lower bound must be smaller than upper bound.",
            )
            return

        try:
            self._write_camera_config(self.runtime_camera_config_path, camera_config)
        except RuntimeError as exc:
            QtWidgets.QMessageBox.warning(self, "Camera Settings", str(exc))
            self.append_system_log(f"[UI] {exc}")
            return

        self.camera_config = camera_config
        self.append_system_log(
            f"[UI] Camera config saved to {self.runtime_camera_config_path}"
        )
        self.camera_process.start(
            [
                "ros2",
                "launch",
                "mvs_ros_driver",
                "mvs_camera_trigger.launch.py",
                f"config_file:={self.runtime_camera_config_path}",
            ]
        )
        self.refresh_state()

    def stop_camera(self):
        self.camera_process.stop(timeout=6.0)

    def start_lidar(self):
        command = ["ros2", "launch", "livox_ros_driver2", "msg_MID360_launch.py"]
        if self.lidar_config:
            command.append(f"user_config_path:={os.path.expanduser(self.lidar_config)}")
        self.lidar_process.start(command)
        self.refresh_state()

    def stop_lidar(self):
        self.lidar_process.stop(timeout=6.0)

    def start_recording(self):
        if self.record_process.is_running():
            return

        os.makedirs(self.bag_dir, exist_ok=True)
        bag_path = os.path.join(
            self.bag_dir, f"record_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}"
        )
        started = self.record_process.start(
            [
                "ros2",
                "bag",
                "record",
                "--storage",
                "mcap",
                "--output",
                bag_path,
                self.lidar_topic,
                self.imu_topic,
                self.camera_topic,
            ]
        )
        if started:
            self.current_bag_path = bag_path
            self.append_record_log(f"[Rosbag] Recording to {self.current_bag_path}")
        self.refresh_state()

    def stop_recording(self):
        self.record_process.stop(timeout=10.0)

    def _handle_image(self, msg):
        now = time.time()
        if now - self.last_image_drawn < 0.08:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        except CvBridgeError as exc:
            self.camera_log_message.emit(f"[Camera] Failed to decode image: {exc}")
            return

        height, width, channel_count = cv_image.shape
        bytes_per_line = channel_count * width
        image = QtGui.QImage(
            cv_image.data,
            width,
            height,
            bytes_per_line,
            QtGui.QImage.Format_RGB888,
        ).copy()

        self.last_image_stamp = now
        self.last_image_drawn = now
        self.image_ready.emit(image)

    @QtCore.pyqtSlot(QtGui.QImage)
    def _draw_image(self, image):
        pixmap = QtGui.QPixmap.fromImage(image)
        scaled = pixmap.scaled(
            self.image_label.size(),
            QtCore.Qt.KeepAspectRatio,
            QtCore.Qt.SmoothTransformation,
        )
        self.image_label.setPixmap(scaled)

    def _refresh_image_placeholder(self):
        if time.time() - self.last_image_stamp < 1.5:
            return
        self.image_label.setPixmap(QtGui.QPixmap())
        self.image_label.setText("Waiting for image stream")

    def closeEvent(self, event):
        self.append_system_log("[UI] Stopping managed processes before exit.")

        self.stop_recording()
        self.stop_camera()
        self.stop_lidar()

        deadline = time.time() + 8.0
        while time.time() < deadline:
            if not any(
                process.is_running()
                for process in (
                    self.record_process,
                    self.camera_process,
                    self.lidar_process,
                )
            ):
                break
            QtWidgets.QApplication.processEvents()
            time.sleep(0.1)

        event.accept()


def main():
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    app = QtWidgets.QApplication(remove_ros_args(sys.argv))
    node = rclpy.create_node("data_record_ui")
    executor = SingleThreadedExecutor()
    try:
        window = RecordControlWindow(node)
        executor.add_node(node)
        ros_thread = threading.Thread(target=executor.spin)
        ros_thread.start()
        try:
            signal.signal(signal.SIGINT, lambda *_args: window.close())
            signal.signal(signal.SIGTERM, lambda *_args: window.close())
            window.show()
            return app.exec_()
        finally:
            executor.shutdown()
            ros_thread.join()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
