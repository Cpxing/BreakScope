#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
纳米孔径监控系统 - 重构版本
整合Keithley 2230 USB电压控制和Keithley 6485串口电流读取
使用科学的孔径拟合公式实现纳米孔径的实时监控和分析
"""

import sys
import serial
import time
import threading
import csv
import numpy as np
from datetime import datetime
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QLabel, QLineEdit, QPushButton, 
                             QGroupBox, QGridLayout, QSpinBox, QDoubleSpinBox,
                             QTextEdit, QFileDialog, QProgressBar, QCheckBox,
                             QTabWidget, QTableWidget, QTableWidgetItem, QComboBox,
                             QRadioButton, QButtonGroup, QMessageBox)
from PyQt5.QtCore import QTimer, QThread, pyqtSignal, Qt, QMutex
from PyQt5.QtGui import QFont, QPalette, QColor
import pyqtgraph as pg
import pyvisa


class RealTimeIVFitter:
    """实时I-V线性拟合器"""
    
    def __init__(self, max_points=20):
        self.max_points = max_points
        self.voltage_data = []
        self.current_data = []
        self.timestamps = []
        self.fit_params = None
        self.last_fit_time = 0
        
    def add_data_point(self, voltage, current, timestamp):
        """添加数据点"""
        self.voltage_data.append(voltage)
        self.current_data.append(current)
        self.timestamps.append(timestamp)
        
        # 保持最大点数限制
        if len(self.voltage_data) > self.max_points:
            self.voltage_data.pop(0)
            self.current_data.pop(0)
            self.timestamps.pop(0)
            
        # 当数据点足够时进行拟合
        if len(self.voltage_data) >= 3:
            self.perform_fit()
    
    def perform_fit(self):
        """执行线性拟合"""
        try:
            if len(self.voltage_data) < 3:
                return None
                
            # 转换为numpy数组
            v = np.array(self.voltage_data)
            i = np.array(self.current_data)
            
            # 线性拟合：I = a*V + b
            coeffs = np.polyfit(v, i, 1)
            a, b = coeffs
            
            # 计算拟合值
            i_fit = np.polyval(coeffs, v)
            
            # 计算R²
            ss_res = np.sum((i - i_fit) ** 2)
            ss_tot = np.sum((i - np.mean(i)) ** 2)
            r_squared = 1 - (ss_res / ss_tot) if ss_tot != 0 else 0
            
            # 计算电导和电阻
            conductance = abs(a)  # 电导 = |斜率|
            resistance = 1.0 / conductance if conductance > 0 else float('inf')
            
            self.fit_params = {
                'slope': a,
                'intercept': b,
                'conductance': conductance,
                'resistance': resistance,
                'r_squared': r_squared,
                'equation': f"I = {a:.2e}V + {b:.2e}",
                'timestamp': time.time()
            }
            
            self.last_fit_time = time.time()
            
        except Exception as e:
            print(f"拟合失败: {e}")
            self.fit_params = None
    
    def get_fit_parameters(self):
        """获取拟合参数"""
        return self.fit_params
    
    def get_conductance(self):
        """获取电导值"""
        if self.fit_params:
            return self.fit_params['conductance']
        return None
    
    def get_resistance(self):
        """获取电阻值"""
        if self.fit_params:
            return self.fit_params['resistance']
        return None
    
    def get_fit_quality(self):
        """获取拟合质量R²"""
        if self.fit_params:
            return self.fit_params['r_squared']
        return None
    
    def get_fit_equation(self):
        """获取拟合方程"""
        if self.fit_params:
            return self.fit_params['equation']
        return None
    
    def clear_data(self):
        """清空数据"""
        self.voltage_data.clear()
        self.current_data.clear()
        self.timestamps.clear()
        self.fit_params = None
        self.last_fit_time = 0
    
    def get_data_count(self):
        """获取当前数据点数"""
        return len(self.voltage_data)
    
    def is_fit_valid(self, max_age_seconds=5):
        """检查拟合结果是否仍然有效"""
        if not self.fit_params:
            return False
        return (time.time() - self.last_fit_time) < max_age_seconds


# 全局USB资源锁，防止多线程冲突
usb_mutex = QMutex()

class VoltageControlThread(QThread):
    """USB电压控制线程 - 支持实时电压控制"""
    voltage_updated = pyqtSignal(float, float)  # 电压, 时间
    control_completed = pyqtSignal()
    error_occurred = pyqtSignal(str)
    ramp_completed = pyqtSignal()  # 斜坡完成信号
    
    def __init__(self, visa_address):
        super().__init__()
        self.visa_address = visa_address
        self.running = False
        self.rm = None
        self.instr = None
        self.current_voltage = 0.0
        self.target_voltage = 0.0
        self.voltage_step = 0.0
        self.step_duration = 10.0  # 默认10秒
        self.control_mode = "hold"  # hold: 保持电压, ramp: 斜坡变化
        self.start_time = 0.0
        self.ramp_start_time = 0.0  # 斜坡开始时间
        self.ramp_start_voltage = 0.0  # 斜坡开始时的电压
        self.ramp_completed_flag = False  # 斜坡完成标志
        
    def run(self):
        try:
            # 连接Keithley 2230 USB设备
            self.rm = pyvisa.ResourceManager()
            self.instr = self.rm.open_resource(self.visa_address, access_mode=4)  # 独占模式
            self.instr.timeout = 8000
            
            # 初始化仪器
            if not self.initialize_instrument():
                self.error_occurred.emit("USB仪器初始化失败")
                return
                
            # 开始电压控制循环
            self.running = True
            self.start_time = time.time()
            
            while self.running:
                try:
                    if self.control_mode == "hold":
                        # 保持指定电压
                        if not self.write_command(f"VOLT {self.target_voltage:.6f}"):
                            self.error_occurred.emit("电压设置失败")
                            break
                        time.sleep(0.1)
                        
                    elif self.control_mode == "ramp":
                        # 持续斜坡电压变化 - 每10秒一个周期
                        elapsed = time.time() - self.ramp_start_time
                        cycle_time = elapsed % self.step_duration  # 当前周期内的时间
                        cycle_number = int(elapsed // self.step_duration)  # 当前周期数
                        
                        if cycle_time <= self.step_duration:
                            # 计算当前目标电压 - 基于当前周期的起始电压
                            progress = cycle_time / self.step_duration
                            cycle_start_voltage = self.ramp_start_voltage + (self.voltage_step * cycle_number)
                            current_target = cycle_start_voltage + (self.voltage_step * progress)
                            
                            # 检查电压范围，防止超出安全范围
                            if abs(current_target) > 100:
                                self.log_message(f"电压 {current_target:.3f}V 超出安全范围，停止斜坡")
                                self.control_mode = "hold"
                                self.target_voltage = 100 if current_target > 0 else -100
                                break
                            
                            # 添加调试信息 - 每2秒显示一次
                            if int(cycle_time) % 2 == 0 and int(cycle_time * 10) % 10 == 0:
                                self.log_message(f"斜坡周期 {cycle_number + 1}, 进度: {progress*100:.1f}%, 目标电压: {current_target:.3f}V, 当前电压: {self.current_voltage:.3f}V")
                            
                            if not self.write_command(f"VOLT {current_target:.6f}"):
                                self.error_occurred.emit("电压设置失败")
                                break
                            time.sleep(0.1)
                        else:
                            # 周期完成，准备下一个周期
                            cycle_start_voltage = self.ramp_start_voltage + (self.voltage_step * cycle_number)
                            final_voltage = cycle_start_voltage + self.voltage_step
                            self.current_voltage = final_voltage
                            self.log_message(f"斜坡周期 {cycle_number + 1} 完成，当前电压: {final_voltage:.3f}V，开始下一个周期")
                    
                    # 读取实际电压
                    voltage_str = self.safe_query("FETC:VOLT? CH1")
                    if voltage_str:
                        try:
                            voltage = float(voltage_str)
                            self.current_voltage = voltage
                            elapsed = time.time() - self.start_time
                            self.voltage_updated.emit(voltage, elapsed)
                        except ValueError:
                            pass
                    
                    # 控制循环频率
                    time.sleep(0.1)
                    
                except Exception as e:
                    self.error_occurred.emit(f"USB电压控制错误: {str(e)}")
                    break
                    
            if self.running:
                self.control_completed.emit()
                
        except Exception as e:
            self.error_occurred.emit(f"USB连接错误: {str(e)}")
        finally:
            if self.instr:
                self.instr.close()
            if self.rm:
                self.rm.close()
                
    def initialize_instrument(self):
        """初始化Keithley 2230 USB设备"""
        try:
            init_commands = [
                ("*RST", 1.5),  # 重置仪器，需要较长时间
                ("*CLS", 0.3),  # 清除状态
                ("INST:SEL CH1", 0.3),  # 选择通道1
                ("VOLT 0", 0.3),  # 设置初始电压0V
                ("VOLT:LIM 100", 0.5),  # 设置电压上限100V
                ("OUTP ON", 0.8)  # 开启输出，需要较长时间
            ]
            
            for cmd, delay in init_commands:
                if not self.write_command(cmd):
                    return False
                time.sleep(delay)
            return True
        except:
            return False
            
    def write_command(self, command):
        """发送SCPI命令到USB设备 - 带资源锁保护"""
        if not self.instr or self.instr.session is None:
            return False
            
        try:
            usb_mutex.lock()
            time.sleep(0.08)  # 增加命令间隔
            self.instr.write(command)
            return True
        except Exception as e:
            print(f"USB命令发送失败: {e}")
            return False
        finally:
            usb_mutex.unlock()
            
    def safe_query(self, query, timeout=3000, max_retries=3):
        """安全查询方法：带超时和重试机制"""
        if not self.instr or self.instr.session is None:
            return ""
            
        original_timeout = self.instr.timeout
        self.instr.timeout = timeout
        
        for attempt in range(max_retries):
            try:
                usb_mutex.lock()
                time.sleep(0.08)  # 增加查询间隔
                response = self.instr.query(query).strip()
                self.instr.timeout = original_timeout
                return response
            except Exception as e:
                print(f"USB查询错误 (尝试 {attempt + 1}/{max_retries}): {e}")
                if attempt < max_retries - 1:
                    time.sleep(0.2 * (attempt + 1))
            finally:
                usb_mutex.unlock()
                
        self.instr.timeout = original_timeout
        return ""
    
    def set_hold_voltage(self, voltage):
        """设置保持电压"""
        self.control_mode = "hold"
        self.target_voltage = voltage
        self.log_message(f"设置保持电压: {voltage}V")
    
    def set_ramp_voltage(self, voltage_change, duration=10.0):
        """设置斜坡电压变化"""
        self.control_mode = "ramp"
        self.voltage_step = voltage_change
        self.step_duration = duration
        self.ramp_start_time = time.time()  # 使用独立的斜坡开始时间
        self.ramp_start_voltage = self.current_voltage  # 记录斜坡开始时的电压
        self.log_message(f"设置斜坡电压变化: 从 {self.current_voltage:.3f}V 变化 {voltage_change}V, 时长: {duration}秒")
    
    def log_message(self, message):
        """记录日志消息"""
        print(f"[电压控制] {message}")
        
    def stop(self):
        self.running = False
        if self.instr and self.instr.session is not None:
            self.write_command("OUTP OFF")

class CurrentMonitorThread(QThread):
    """串口电流监控线程 - 保持原有串口连接方式"""
    current_updated = pyqtSignal(float, float)  # 电流, 时间
    monitor_completed = pyqtSignal()
    error_occurred = pyqtSignal(str)
    
    def __init__(self, port, duration, sample_rate=10):
        super().__init__()
        self.port = port
        self.duration = duration
        self.sample_rate = sample_rate
        self.running = False
        self.ser = None
        
    def run(self):
        try:
            # Workaround: 尝试先以默认参数打开一次，解决 "设备没有发挥作用" (WinError 31) 问题
            try:
                with serial.Serial(self.port) as s:
                    pass
            except Exception:
                pass
            time.sleep(0.1)

            # 连接Keithley 6485串口设备
            self.ser = serial.Serial(
                port=self.port,
                baudrate=57600,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.1,
                xonxoff=True
            )
            
            # 配置仪器
            self.configure_instrument()
            
            # 开始监控
            self.running = True
            start_time = time.time()
            sample_interval = 1.0 / self.sample_rate
            
            # 持续监控电流，直到手动停止
            while self.running:
                try:
                    # 读取电流
                    self.ser.write(b':READ?\r\n')
                    response = self.ser.readline().decode().strip()
                    
                    if response:
                        try:
                            current = float(response)
                            elapsed = time.time() - start_time
                            self.current_updated.emit(current, elapsed)
                        except ValueError:
                            pass
                            
                    # 等待到下一个采样点，保持原来的采样频率
                    time.sleep(sample_interval)
                    
                except Exception as e:
                    self.error_occurred.emit(f"串口电流读取错误: {str(e)}")
                    break
                    
            if self.running:
                self.monitor_completed.emit()
                
        except Exception as e:
            self.error_occurred.emit(f"串口连接错误: {str(e)}")
        finally:
            if self.ser:
                self.ser.close()
                
    def configure_instrument(self):
        """配置Keithley 6485串口设备"""
        commands = [
            b'*RST\r\n',

            b'SENS:CURR:RANG:AUTO:LLIM 2e-7\r\n',
            b'SENS:CURR:RANG:AUTO:ULIM 200e-6\r\n',
            b'SENS:CURR:RANG:AUTO ON\r\n',
            b'DISP:DIG 7\r\n',


            b':SENS:CURR:NPLC 1\r\n',
            b':SYST:ZCH OFF\r\n',
            b':FORM:ELEM READ\r\n',
            b':TRIG:DEL 0\r\n'
        ]
        
        for cmd in commands:
            self.ser.write(cmd)
            time.sleep(0.05)
            
    def stop(self):
        self.running = False

class NanoPoreMonitorGUI(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("纳米孔径监控系统 - USB重构版")
        self.setGeometry(100, 100, 1200, 800)
        
        # 线程对象
        self.voltage_thread = None
        self.current_thread = None
        
        # 数据存储
        self.voltage_data = []
        self.current_data = []
        self.time_data = []
        self.resistance_data = []
        self.current_time_data = []  # 电流数据对应的时间
        self.resistance_time_data = []  # 电阻数据对应的时间
        self.diameter_data = []  # 孔径数据
        self.diameter_time_data = []  # 孔径数据对应的时间
        
        # 物理参数
        self.solution_conductivity = 9.3  # S/m, 默认值
        self.membrane_thickness = 15e-9   # m, 默认50nm
        
        # 实时I-V拟合器
        self.iv_fitter = RealTimeIVFitter(max_points=40)
        
        # I-V图表数据存储 - 保存所有历史数据点
        self.iv_plot_voltage_data = []
        self.iv_plot_current_data = []
        
        # 图表显示参数
        self.time_window = 25.0  # 时间窗口大小（秒）
        
        # 创建界面
        self.create_ui()
        
        # 定时器 - 与gui_2230.py保持一致的更新频率
        self.plot_timer = QTimer()
        self.plot_timer.timeout.connect(self.update_plots)
        self.plot_timer.start(100)  # 与gui_2230.py保持一致，100ms更新一次
        
        # 快速更新定时器 - 专门用于电阻图和孔径图的实时更新
        self.fast_update_timer = QTimer()
        self.fast_update_timer.timeout.connect(self.fast_update_plots)
        self.fast_update_timer.start(20)  # 20ms更新一次，确保电阻图和孔径图更新流畅
        
    def create_ui(self):
        """创建主界面"""
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        
        # 创建标签页
        self.tab_widget = QTabWidget()
        
        # 控制面板标签页
        self.create_control_tab()
        
        # 实时监控标签页
        self.create_monitor_tab()
        

        
        main_layout.addWidget(self.tab_widget)
        
    def create_control_tab(self):
        """创建控制面板标签页"""
        control_widget = QWidget()
        control_layout = QVBoxLayout(control_widget)
        
        # 设备连接设置
        connection_group = QGroupBox("设备连接")
        connection_layout = QGridLayout(connection_group)
        
        # Keithley 2230 USB设置
        connection_layout.addWidget(QLabel("Keithley 2230 VISA地址:"), 0, 0)
        self.visa_edit = QLineEdit("")
        self.visa_edit.setPlaceholderText("例如: USB0::0x05E6::0x2230::0123456789AF::INSTR")
        connection_layout.addWidget(self.visa_edit, 0, 1)
        
        # 自动检测按钮
        self.detect_btn = QPushButton("自动检测USB")
        self.detect_btn.clicked.connect(self.detect_usb_devices)
        connection_layout.addWidget(self.detect_btn, 0, 2)
        
        # 测试连接按钮
        self.test_voltage_btn = QPushButton("测试2230连接")
        self.test_voltage_btn.clicked.connect(self.test_voltage_connection)
        connection_layout.addWidget(self.test_voltage_btn, 0, 3)
        
        # Keithley 6485 串口设置
        connection_layout.addWidget(QLabel("Keithley 6485 串口:"), 1, 0)
        self.current_port_edit = QLineEdit("COM3")
        connection_layout.addWidget(self.current_port_edit, 1, 1)
        
        self.test_current_btn = QPushButton("测试6485连接")
        self.test_current_btn.clicked.connect(self.test_current_connection)
        connection_layout.addWidget(self.test_current_btn, 1, 2)
        
        control_layout.addWidget(connection_group)
        
        # 物理参数设置
        physics_group = QGroupBox("物理参数")
        physics_layout = QGridLayout(physics_group)
        
        physics_layout.addWidget(QLabel("溶液电导率 (S/m):"), 0, 0)
        self.conductivity_edit = QDoubleSpinBox()
        self.conductivity_edit.setRange(0.01, 100.0)
        self.conductivity_edit.setValue(9.30)
        self.conductivity_edit.setDecimals(3)
        physics_layout.addWidget(self.conductivity_edit, 0, 1)
        
        physics_layout.addWidget(QLabel("膜厚度 (nm):"), 0, 2)
        self.thickness_edit = QSpinBox()
        self.thickness_edit.setRange(10, 1000)
        self.thickness_edit.setValue(15)
        physics_layout.addWidget(self.thickness_edit, 0, 3)
        
        physics_layout.addWidget(QLabel("孔径类型:"), 1, 0)
        self.pore_type_combo = QComboBox()
        self.pore_type_combo.addItems(["固态纳米孔", "蛋白质纳米孔", "DNA纳米孔", "其他"])
        physics_layout.addWidget(self.pore_type_combo, 1, 1)
        
        control_layout.addWidget(physics_group)
        
        # 实验参数设置
        param_group = QGroupBox("实验参数")
        param_layout = QGridLayout(param_group)
        
        param_layout.addWidget(QLabel("电流采样率 (Hz):"), 0, 0)
        self.sample_rate_edit = QSpinBox()
        self.sample_rate_edit.setRange(1, 100)
        self.sample_rate_edit.setValue(10)
        param_layout.addWidget(self.sample_rate_edit, 0, 1)
        
        param_layout.addWidget(QLabel("图表时间窗口 (秒):"), 0, 2)
        self.time_window_edit = QSpinBox()
        self.time_window_edit.setRange(10, 100)
        self.time_window_edit.setValue(25)
        self.time_window_edit.valueChanged.connect(self.on_time_window_changed)
        param_layout.addWidget(self.time_window_edit, 0, 3)
        
        control_layout.addWidget(param_group)
        
        # 状态显示
        status_group = QGroupBox("实验状态")
        status_layout = QGridLayout(status_group)
        
        status_layout.addWidget(QLabel("电压控制状态:"), 0, 0)
        self.voltage_status_label = QLabel("未开始")
        self.voltage_status_label.setStyleSheet("color: gray; font-weight: bold;")
        status_layout.addWidget(self.voltage_status_label, 0, 1)
        
        status_layout.addWidget(QLabel("电流监控状态:"), 1, 0)
        self.current_status_label = QLabel("未开始")
        self.current_status_label.setStyleSheet("color: gray; font-weight: bold;")
        status_layout.addWidget(self.current_status_label, 1, 1)
        
        # 添加电压控制模式显示
        status_layout.addWidget(QLabel("电压控制模式:"), 2, 0)
        self.voltage_mode_label = QLabel("未设置")
        self.voltage_mode_label.setStyleSheet("color: gray; font-weight: bold;")
        status_layout.addWidget(self.voltage_mode_label, 2, 1)
        
        control_layout.addWidget(status_group)
        
        # 日志显示
        log_group = QGroupBox("操作日志")
        log_layout = QVBoxLayout(log_group)
        
        self.log_text = QTextEdit()
        self.log_text.setMaximumHeight(120)
        self.log_text.setReadOnly(True)
        log_layout.addWidget(self.log_text)
        
        control_layout.addWidget(log_group)
        
        self.tab_widget.addTab(control_widget, "控制面板")
        
    def create_monitor_tab(self):
        """创建实时监控标签页"""
        monitor_widget = QWidget()
        monitor_layout = QVBoxLayout(monitor_widget)
        
        # 实时电压控制 - 从控制面板移动过来
        voltage_control_group = QGroupBox("实时电压控制")
        voltage_control_layout = QGridLayout(voltage_control_group)
        
        # 10秒内增加电压控制
        voltage_control_layout.addWidget(QLabel("10秒内增加电压 (V):"), 0, 0)
        self.ramp_voltage_edit = QDoubleSpinBox()
        self.ramp_voltage_edit.setRange(-100.0, 100.0)
        self.ramp_voltage_edit.setValue(0.50)
        self.ramp_voltage_edit.setDecimals(2)
        voltage_control_layout.addWidget(self.ramp_voltage_edit, 0, 1)
        
        self.ramp_voltage_btn = QPushButton("开始斜坡变化")
        self.ramp_voltage_btn.clicked.connect(self.start_ramp_voltage)
        self.ramp_voltage_btn.setStyleSheet("QPushButton { background-color: #FF9800; color: white; font-weight: bold; }")
        voltage_control_layout.addWidget(self.ramp_voltage_btn, 0, 2)
        
        # 添加"保持电压"按钮，用于在斜坡过程中保持当前电压
        self.hold_current_voltage_btn = QPushButton("保持电压")
        self.hold_current_voltage_btn.clicked.connect(self.hold_current_voltage)
        self.hold_current_voltage_btn.setEnabled(False)  # 初始状态禁用
        self.hold_current_voltage_btn.setStyleSheet("QPushButton { background-color: #9C27B0; color: white; font-weight: bold; }")
        voltage_control_layout.addWidget(self.hold_current_voltage_btn, 0, 3)
        
        # 保持指定电压控制
        voltage_control_layout.addWidget(QLabel("保持电压 (V):"), 1, 0)
        self.hold_voltage_edit = QDoubleSpinBox()
        self.hold_voltage_edit.setRange(-100.0, 100.0)
        self.hold_voltage_edit.setValue(0.0)
        self.hold_voltage_edit.setDecimals(2)
        voltage_control_layout.addWidget(self.hold_voltage_edit, 1, 1)
        
        self.hold_voltage_btn = QPushButton("设置保持电压")
        self.hold_voltage_btn.clicked.connect(self.set_hold_voltage)
        self.hold_voltage_btn.setStyleSheet("QPushButton { background-color: #4CAF50; color: white; font-weight: bold; }")
        voltage_control_layout.addWidget(self.hold_voltage_btn, 1, 2)
        
        # 当前电压显示
        voltage_control_layout.addWidget(QLabel("当前电压:"), 2, 0)
        self.current_voltage_display = QLabel("0.00 V")
        self.current_voltage_display.setFont(QFont("Arial", 12, QFont.Bold))
        self.current_voltage_display.setStyleSheet("color: blue; background-color: #f0f0f0; padding: 5px; border: 1px solid #ccc;")
        voltage_control_layout.addWidget(self.current_voltage_display, 2, 1, 1, 2)
        
        # 实验控制 - 从控制面板移动过来
        control_btn_group = QGroupBox("实验控制")
        main_control_layout = QVBoxLayout(control_btn_group)
        control_btn_layout = QHBoxLayout()
        control_btn_layout2 = QHBoxLayout()
        # control_btn_layout3 = QHBoxLayout()
        
        
        self.start_experiment_btn = QPushButton("开始实验")
        self.start_experiment_btn.clicked.connect(self.start_experiment)
        self.start_experiment_btn.setStyleSheet("QPushButton { background-color: #4CAF50; color: white; font-weight: bold; }")
        control_btn_layout.addWidget(self.start_experiment_btn)
        
        self.stop_experiment_btn = QPushButton("停止实验")
        self.stop_experiment_btn.clicked.connect(self.stop_experiment)
        self.stop_experiment_btn.setEnabled(False)
        self.stop_experiment_btn.setStyleSheet("QPushButton { background-color: #f44336; color: white; font-weight: bold; }")
        control_btn_layout.addWidget(self.stop_experiment_btn)
        
        # 添加电压置0按钮
        self.reset_voltage_btn = QPushButton("电压置0")
        self.reset_voltage_btn.clicked.connect(self.reset_voltage)
        self.reset_voltage_btn.setStyleSheet("QPushButton { background-color: #9C27B0; color: white; font-weight: bold; }")
        control_btn_layout2.addWidget(self.reset_voltage_btn)
        



        # # 添加 继续 和 暂停 按钮
        # self.continue_btn = QPushButton("继续")
        # self.continue_btn.clicked.connect(self.continue_experiment)
        # self.continue_btn.setStyleSheet("QPushButton { background-color: #4CAF50; color: white; font-weight: bold; }")
        # control_btn_layout3.addWidget(self.continue_btn)
        
        # self.pause_btn = QPushButton("暂停")
        # self.pause_btn.clicked.connect(self.pause_experiment)
        # self.pause_btn.setStyleSheet("QPushButton { background-color: #f44336; color: white; font-weight: bold; }")
        # control_btn_layout3.addWidget(self.pause_btn)

        main_control_layout.addLayout(control_btn_layout)
        main_control_layout.addLayout(control_btn_layout2)
        # main_control_layout.addLayout(control_btn_layout3)
        control_btn_group.setLayout(main_control_layout)
        
        # 创建水平布局，让"实时电压控制"和"实验控制"并列排放
        monitor_control_layout = QHBoxLayout()
        monitor_control_layout.addWidget(voltage_control_group)
        monitor_control_layout.addWidget(control_btn_group)
        
        # 将并列的布局添加到主布局中
        monitor_layout.addLayout(monitor_control_layout)


        
        # 实时数据显示
        data_display_group = QGroupBox("实时数据")
        data_display_layout = QGridLayout(data_display_group)
        
        data_display_layout.addWidget(QLabel("当前电压:"), 0, 0)
        self.current_voltage_label = QLabel("-- V")
        self.current_voltage_label.setFont(QFont("Arial", 16, QFont.Bold))
        self.current_voltage_label.setStyleSheet("color: blue;")
        data_display_layout.addWidget(self.current_voltage_label, 0, 1)
        
        data_display_layout.addWidget(QLabel("当前电流:"), 0, 2)
        self.current_current_label = QLabel("-- A")
        self.current_current_label.setFont(QFont("Arial", 16, QFont.Bold))
        self.current_current_label.setStyleSheet("color: red;")
        data_display_layout.addWidget(self.current_current_label, 0, 3)
        
        data_display_layout.addWidget(QLabel("计算电阻:"), 1, 0)
        self.resistance_label = QLabel("-- Ω")
        self.resistance_label.setFont(QFont("Arial", 14, QFont.Bold))
        self.resistance_label.setStyleSheet("color: green;")
        data_display_layout.addWidget(self.resistance_label, 1, 1)
        
        data_display_layout.addWidget(QLabel("实验时间:"), 1, 2)
        self.experiment_time_label = QLabel("-- s")
        self.experiment_time_label.setFont(QFont("Arial", 14))
        data_display_layout.addWidget(self.experiment_time_label, 1, 3)
        
        # 添加孔径直径显示 - 新增功能
        data_display_layout.addWidget(QLabel("孔径直径:"), 2, 0)
        self.current_diameter_label = QLabel("-- nm")
        self.current_diameter_label.setFont(QFont("Arial", 14, QFont.Bold))
        self.current_diameter_label.setStyleSheet("color: purple;")
        data_display_layout.addWidget(self.current_diameter_label, 2, 1)
        
        data_display_layout.addWidget(QLabel("孔径类型:"), 2, 2)
        self.current_pore_type_label = QLabel("--")
        self.current_pore_type_label.setFont(QFont("Arial", 12))
        self.current_pore_type_label.setStyleSheet("color: darkblue;")
        data_display_layout.addWidget(self.current_pore_type_label, 2, 3)
        
        monitor_layout.addWidget(data_display_group)
        
        # 图表区域
        plot_group = QGroupBox("实时监控图表")
        plot_layout = QVBoxLayout(plot_group)
        
        # 创建子图表
        plot_widget = pg.GraphicsLayoutWidget()
        
        # 电压-时间图
        voltage_plot = plot_widget.addPlot(row=0, col=0)
        voltage_plot.setTitle("电压-时间关系")
        voltage_plot.setLabel('left', '电压 (V)')
        voltage_plot.setLabel('bottom', '时间 (秒)')
        voltage_plot.showGrid(x=True, y=True)
        voltage_plot.setXRange(0, self.time_window)  # 设置初始X轴范围
        self.voltage_plot = voltage_plot
        
        # 电流-时间图
        current_plot = plot_widget.addPlot(row=0, col=1)
        current_plot.setTitle("电流-时间关系")
        current_plot.setLabel('left', '电流 (A)')
        current_plot.setLabel('bottom', '时间 (秒)')
        current_plot.showGrid(x=True, y=True)
        current_plot.setXRange(0, self.time_window)  # 设置初始X轴范围
        self.current_plot = current_plot
        
        # 电阻-时间图
        resistance_plot = plot_widget.addPlot(row=1, col=0)
        resistance_plot.setTitle("电阻-时间关系")
        resistance_plot.setLabel('left', '电阻 (Ω)')
        resistance_plot.setLabel('bottom', '时间 (秒)')
        resistance_plot.showGrid(x=True, y=True)
        resistance_plot.setXRange(0, self.time_window)  # 设置初始X轴范围
        self.resistance_plot = resistance_plot
        
        # 孔径-时间图
        diameter_plot = plot_widget.addPlot(row=1, col=1)
        diameter_plot.setTitle("孔径-时间关系")
        diameter_plot.setLabel('left', '孔径直径 (nm)')
        diameter_plot.setLabel('bottom', '时间 (秒)')
        diameter_plot.showGrid(x=True, y=True)
        diameter_plot.setXRange(0, self.time_window)  # 设置初始X轴范围
        self.diameter_plot = diameter_plot
        
        # I-V关系图 - 新增
        iv_plot = plot_widget.addPlot(row=2, col=0, colspan=2)  # 跨越两列
        iv_plot.setTitle("I-V关系图 (实时拟合)")
        iv_plot.setLabel('left', '电流 (A)')
        iv_plot.setLabel('bottom', '电压 (V)')
        iv_plot.showGrid(x=True, y=True)
        iv_plot.setXRange(0, 25)  # 设置电压范围
        self.iv_plot = iv_plot
        
        plot_layout.addWidget(plot_widget)
        monitor_layout.addWidget(plot_group)
        
        self.tab_widget.addTab(monitor_widget, "实时监控")
        

        
    def detect_usb_devices(self):
        """自动检测USB设备"""
        try:
            rm = pyvisa.ResourceManager()
            devices = rm.list_resources()
            usb_devices = [d for d in devices if 'USB' in d]
            
            if not usb_devices:
                self.log_message("未找到任何USB设备")
                return
                
            # 默认选择第一个USB设备
            if usb_devices:
                self.visa_edit.setText(usb_devices[0])
                self.log_message(f"已选择USB设备: {usb_devices[0]}")
                
        except Exception as e:
            self.log_message(f"USB设备检测失败: {str(e)}")
            
    def test_voltage_connection(self):
        """测试Keithley 2230 USB连接"""
        visa_address = self.visa_edit.text().strip()
        if not visa_address:
            self.log_message("请输入VISA地址")
            return
            
        try:
            rm = pyvisa.ResourceManager()
            instr = rm.open_resource(visa_address, access_mode=4)  # 独占模式
            instr.timeout = 5000
            
            # 测试通信
            response = instr.query("*IDN?").strip()
            instr.close()
            rm.close()
            
            if "2230" in response:
                self.log_message(f"Keithley 2230 USB连接成功: {response}")
                self.voltage_status_label.setText("已连接")
                self.voltage_status_label.setStyleSheet("color: green; font-weight: bold;")
            else:
                self.log_message(f"Keithley 2230 USB连接失败: {response}")
                
        except Exception as e:
            self.log_message(f"Keithley 2230 USB连接错误: {str(e)}")
            
    def test_current_connection(self):
        """测试Keithley 6485串口连接"""
        port = self.current_port_edit.text()
        try:
            # Workaround: 尝试先以默认参数打开一次，解决 "设备没有发挥作用" (WinError 31) 问题
            try:
                with serial.Serial(port) as s:
                    pass
            except Exception:
                pass
            time.sleep(0.1)

            ser = serial.Serial(port, 57600, timeout=2)
            time.sleep(2)
            ser.write(b"*IDN?\r\n")
            response = ser.read(100).decode().strip()
            ser.close()
            
            if "6485" in response or "6487" in response:
                self.log_message(f"Keithley 6485 串口连接成功: {response}")
                self.current_status_label.setText("已连接")
                self.current_status_label.setStyleSheet("color: green; font-weight: bold;")
            else:
                self.log_message(f"Keithley 6485 串口连接失败: {response}")
        except Exception as e:
            self.log_message(f"Keithley 6485 串口连接错误: {str(e)}")
            
    def start_experiment(self):
        """开始实验"""
        # 清空之前的数据
        self.voltage_data.clear()
        self.current_data.clear()
        self.time_data.clear()
        self.resistance_data.clear()
        self.current_time_data.clear()
        self.resistance_time_data.clear()
        self.diameter_data.clear()
        self.diameter_time_data.clear()
        
        # 清空拟合器数据
        self.iv_fitter.clear_data()
        
        # 清空I-V图表数据
        self.iv_plot_voltage_data.clear()
        self.iv_plot_current_data.clear()
        
        # 获取参数
        sample_rate = self.sample_rate_edit.value()
        
        # 获取物理参数
        self.solution_conductivity = self.conductivity_edit.value()
        self.membrane_thickness = self.thickness_edit.value() * 1e-9  # 转换为米
        
        # 启动USB电压控制线程
        self.voltage_thread = VoltageControlThread(
            self.visa_edit.text()
        )
        self.voltage_thread.voltage_updated.connect(self.on_voltage_updated)
        self.voltage_thread.control_completed.connect(self.on_voltage_completed)
        self.voltage_thread.error_occurred.connect(self.on_error_occurred)
        self.voltage_thread.ramp_completed.connect(self.on_ramp_completed)
        self.voltage_thread.start()
        
        # 启动串口电流监控线程
        self.current_thread = CurrentMonitorThread(
            self.current_port_edit.text(),
            3600,  # 默认1小时，可以持续运行
            sample_rate
        )
        self.current_thread.current_updated.connect(self.on_current_updated)
        self.current_thread.monitor_completed.connect(self.on_current_completed)
        self.current_thread.error_occurred.connect(self.on_error_occurred)
        self.current_thread.start()
        
        # 更新界面状态
        self.start_experiment_btn.setEnabled(False)
        self.stop_experiment_btn.setEnabled(True)
        self.voltage_status_label.setText("运行中")
        self.voltage_status_label.setStyleSheet("color: blue; font-weight: bold;")
        self.current_status_label.setText("运行中")
        self.current_status_label.setStyleSheet("color: blue; font-weight: bold;")
        
        # 确保"保持电压"按钮在实验开始时处于禁用状态
        self.hold_current_voltage_btn.setEnabled(False)
        
        # 启动快速更新定时器
        if hasattr(self, 'fast_update_timer'):
            self.fast_update_timer.start(20)
            
        # 初始化孔径显示
        self.current_diameter_label.setText("-- nm")
        self.current_pore_type_label.setText("--")
        
        # 清空I-V图
        if hasattr(self, 'iv_plot'):
            self.iv_plot.clear()
            self.iv_plot.setTitle("I-V关系图 (实时拟合)")
        
        self.log_message(f"开始纳米孔径实验 - 电流采样率: {sample_rate}Hz")
        self.log_message(f"物理参数 - 电导率: {self.solution_conductivity} S/m, 膜厚: {self.membrane_thickness*1e9:.1f} nm")
        
    def start_ramp_voltage(self):
        """开始斜坡电压变化"""
        if not hasattr(self, 'voltage_thread') or not self.voltage_thread or not self.voltage_thread.isRunning():
            QMessageBox.warning(self, "警告", "请先开始实验")
            return
            
        voltage_change = self.ramp_voltage_edit.value()
        if abs(voltage_change) < 0.01:
            QMessageBox.warning(self, "警告", "电压变化值太小")
            return
            
        # 获取当前电压作为起始点
        current_voltage = self.voltage_thread.current_voltage
        final_voltage = current_voltage + voltage_change
        
        # 检查电压范围
        if abs(final_voltage) > 25:
            QMessageBox.warning(self, "警告", f"最终电压 {final_voltage:.1f}V 超出安全范围 (±25V)")
            return
            
        self.voltage_thread.set_ramp_voltage(voltage_change, 10.0)
        self.voltage_mode_label.setText("斜坡变化模式")
        self.voltage_mode_label.setStyleSheet("color: orange; font-weight: bold;")
        
        # 更新按钮状态 - 持续斜坡模式
        self.ramp_voltage_btn.setEnabled(True)  # 保持启用状态
        self.ramp_voltage_btn.setText("停止斜坡")
        self.ramp_voltage_btn.clicked.disconnect()  # 断开之前的连接
        self.ramp_voltage_btn.clicked.connect(self.stop_ramp_voltage)  # 连接到停止功能
        
        # 启用"保持电压"按钮，让用户可以在斜坡过程中保持当前电压
        self.hold_current_voltage_btn.setEnabled(True)
        
        self.log_message(f"开始持续斜坡电压变化: 每10秒增加 {voltage_change}V，当前电压: {current_voltage:.3f}V")
        
    def stop_ramp_voltage(self):
        """停止斜坡电压变化"""
        if not hasattr(self, 'voltage_thread') or not self.voltage_thread or not self.voltage_thread.isRunning():
            return
            
        # 切换到保持当前电压模式
        current_voltage = self.voltage_thread.current_voltage
        self.voltage_thread.set_hold_voltage(current_voltage)
        
        # 恢复按钮状态
        self.ramp_voltage_btn.clicked.disconnect()  # 断开停止功能连接
        self.ramp_voltage_btn.clicked.connect(self.start_ramp_voltage)  # 重新连接到开始功能
        self.ramp_voltage_btn.setText("开始斜坡变化")
        
        # 禁用"保持电压"按钮
        self.hold_current_voltage_btn.setEnabled(False)
        
        self.voltage_mode_label.setText("保持电压模式")
        self.voltage_mode_label.setStyleSheet("color: green; font-weight: bold;")
        
        self.log_message(f"停止斜坡电压变化，保持当前电压: {current_voltage:.3f}V")
        
    def reset_ramp_button(self):
        """重置斜坡按钮状态"""
        self.ramp_voltage_btn.setEnabled(True)
        self.ramp_voltage_btn.setText("开始斜坡变化")
        # 同时重置"保持电压"按钮状态
        self.hold_current_voltage_btn.setEnabled(False)
        
    def set_hold_voltage(self):
        """设置保持电压"""
        if not hasattr(self, 'voltage_thread') or not self.voltage_thread or not self.voltage_thread.isRunning():
            QMessageBox.warning(self, "警告", "请先开始实验")
            return
            
        voltage = self.hold_voltage_edit.value()
        self.voltage_thread.set_hold_voltage(voltage)
        self.voltage_mode_label.setText("保持电压模式")
        self.voltage_mode_label.setStyleSheet("color: green; font-weight: bold;")
        self.log_message(f"设置保持电压: {voltage}V")
        
    def hold_current_voltage(self):
        """在斜坡过程中保持当前电压"""
        if not hasattr(self, 'voltage_thread') or not self.voltage_thread or not self.voltage_thread.isRunning():
            QMessageBox.warning(self, "警告", "请先开始实验")
            return
            
        # 获取当前电压
        current_voltage = self.voltage_thread.current_voltage
        
        # 切换到保持当前电压模式
        self.voltage_thread.set_hold_voltage(current_voltage)
        
        # 停止斜坡模式，恢复按钮状态
        self.ramp_voltage_btn.clicked.disconnect()  # 断开停止功能连接
        self.ramp_voltage_btn.clicked.connect(self.start_ramp_voltage)  # 重新连接到开始功能
        self.ramp_voltage_btn.setText("开始斜坡变化")
        
        # 禁用"保持电压"按钮
        self.hold_current_voltage_btn.setEnabled(False)
        
        # 更新电压控制模式显示
        self.voltage_mode_label.setText("保持电压模式")
        self.voltage_mode_label.setStyleSheet("color: green; font-weight: bold;")
        
        self.log_message(f"在斜坡过程中保持当前电压: {current_voltage:.3f}V")
        
    def reset_voltage(self):
        """将电压设置为0"""
        try:
            # 如果实验正在运行，使用线程控制
            if hasattr(self, 'voltage_thread') and self.voltage_thread and self.voltage_thread.isRunning():
                self.voltage_thread.set_hold_voltage(0.0)
                self.voltage_mode_label.setText("保持电压模式")
                self.voltage_mode_label.setStyleSheet("color: green; font-weight: bold;")
                self.log_message("电压已置0")
            else:
                # 如果实验未运行，直接控制USB设备
                visa_address = self.visa_edit.text().strip()
                if not visa_address:
                    QMessageBox.warning(self, "警告", "请输入VISA地址")
                    return
                
                # 直接连接设备并设置电压
                rm = pyvisa.ResourceManager()
                instr = rm.open_resource(visa_address, access_mode=4)
                instr.timeout = 5000
                
                try:
                    # 设置电压为0
                    instr.write("VOLT 0")
                    time.sleep(0.5)
                    
                    # 读取实际电压确认
                    voltage_str = instr.query("FETC:VOLT? CH1").strip()
                    if voltage_str:
                        try:
                            voltage = float(voltage_str)
                            self.log_message(f"电压已置0，当前电压: {voltage:.3f}V")
                            # 更新显示
                            if hasattr(self, 'current_voltage_display'):
                                self.current_voltage_display.setText(f"{voltage:.3f} V")
                        except ValueError:
                            self.log_message("电压置0成功，但无法读取当前电压值")
                    else:
                        self.log_message("电压置0成功")
                        
                finally:
                    instr.close()
                    rm.close()
                    
        except Exception as e:
            self.log_message(f"电压置0失败: {str(e)}")
            QMessageBox.critical(self, "错误", f"电压置0失败: {str(e)}")
        
    def stop_experiment(self):
        """停止实验"""
        if self.voltage_thread:
            self.voltage_thread.stop()
            self.voltage_thread.wait()
            
        if self.current_thread:
            self.current_thread.stop()
            self.current_thread.wait()
            
        # 停止快速更新定时器
        if hasattr(self, 'fast_update_timer'):
            self.fast_update_timer.stop()
            
        # 更新界面状态
        self.start_experiment_btn.setEnabled(True)
        self.stop_experiment_btn.setEnabled(False)
        self.voltage_status_label.setText("已停止")
        self.voltage_status_label.setStyleSheet("color: gray; font-weight: bold;")
        self.current_status_label.setText("已停止")
        self.current_status_label.setStyleSheet("color: gray; font-weight: bold;")
        
        # 重置电压控制模式显示
        if hasattr(self, 'voltage_mode_label'):
            self.voltage_mode_label.setText("未设置")
            self.voltage_mode_label.setStyleSheet("color: gray; font-weight: bold;")
        
        # 重置孔径显示
        self.current_diameter_label.setText("-- nm")
        self.current_pore_type_label.setText("--")
        
        # 清空拟合器数据
        self.iv_fitter.clear_data()
        
        # 清空I-V图表数据
        self.iv_plot_voltage_data.clear()
        self.iv_plot_current_data.clear()
        
        # 重置"保持电压"按钮状态
        self.hold_current_voltage_btn.setEnabled(False)
        
        self.log_message("实验已停止")
        
    def on_voltage_updated(self, voltage, elapsed_time):
        """电压更新回调"""
        self.voltage_data.append(voltage)
        self.time_data.append(elapsed_time)
        self.current_voltage_label.setText(f"{voltage:.3f} V")
        self.experiment_time_label.setText(f"{elapsed_time:.1f} s")
        
        # 更新当前电压显示
        if hasattr(self, 'current_voltage_display'):
            self.current_voltage_display.setText(f"{voltage:.3f} V")
        
        # 调试信息
        if len(self.voltage_data) % 10 == 0:  # 每10个数据点显示一次
            self.log_message(f"电压数据: {len(self.voltage_data)} 点, 电流数据: {len(self.current_data)} 点, 电阻数据: {len(self.resistance_data)} 点")
        
        # 使用实时I-V拟合或欧姆定律计算电阻
        if len(self.current_data) > 0:
            # 找到最接近时间点的电流值
            current_idx = min(range(len(self.current_time_data)), 
                            key=lambda i: abs(self.current_time_data[i] - elapsed_time))
            current = self.current_data[current_idx]
            
            # 添加数据点到拟合器
            self.iv_fitter.add_data_point(voltage, current, elapsed_time)
            
            # 同时保存到I-V图表数据列表（保留所有历史数据）
            self.iv_plot_voltage_data.append(voltage)
            self.iv_plot_current_data.append(current)
            
            # 判断使用哪种方法计算电阻
            use_ohm_law = False
            resistance = None
            conductance = None
            fit_quality = None
            calculation_method = ""
            
            # 检查是否处于保持电压模式
            if hasattr(self, 'voltage_mode_label'):
                voltage_mode = self.voltage_mode_label.text()
                if "保持电压模式" in voltage_mode:
                    use_ohm_law = True
            
            if use_ohm_law:
                # 使用欧姆定律计算
                if abs(current) > 1e-12:
                    resistance = voltage / abs(current)
                    conductance = abs(1.0 / resistance) if resistance > 0 else float('inf')
                    calculation_method = "欧姆定律"
                    fit_quality = None
            else:
                # 使用拟合结果
                resistance = self.iv_fitter.get_resistance()
                if resistance is not None and self.iv_fitter.is_fit_valid():
                    conductance = self.iv_fitter.get_conductance()
                    fit_quality = self.iv_fitter.get_fit_quality()
                    calculation_method = "I-V拟合"
            
            # 如果计算成功，更新显示
            if resistance is not None and resistance > 0:
                # 保存电阻数据并更新显示
                self.resistance_data.append(resistance)
                self.resistance_time_data.append(elapsed_time)
                self.resistance_label.setText(f"{resistance:.2e} Ω")
                
                # 调试信息
                if len(self.resistance_data) % 10 == 0:  # 每10个数据点显示一次
                    if use_ohm_law:
                        self.log_message(f"{calculation_method}电阻: {resistance:.2e} Ω (电压: {voltage:.3f}V, 电流: {current:.2e}A)")
                    else:
                        self.log_message(f"{calculation_method}电阻: {resistance:.2e} Ω (R²={fit_quality:.3f}, 电压: {voltage:.3f}V, 电流: {current:.2e}A)")
                
                # 更新电阻图和孔径图
                # 立即更新电阻图
                if len(self.resistance_data) > 0 and len(self.resistance_time_data) > 0:
                    self.resistance_plot.clear()
                    self.resistance_plot.plot(self.resistance_time_data, self.resistance_data, pen='g', symbol='d', symbolSize=3)
                    self.update_plot_scroll(self.resistance_plot, self.resistance_time_data)
                    self.resistance_plot.replot()
                
                # 计算孔径直径
                if resistance > 1e-6:
                    estimated_diameter = self.solve_pore_diameter(
                        conductance, self.solution_conductivity, self.membrane_thickness
                    )
                    
                    if estimated_diameter > 0:
                        self.diameter_data.append(estimated_diameter)
                        self.diameter_time_data.append(elapsed_time)
                        
                        # 实时更新孔径显示
                        self.current_diameter_label.setText(f"{estimated_diameter:.1f} nm")
                        
                        # 更新孔径类型显示
                        if estimated_diameter < 10:
                            pore_type = "超小孔"
                        elif estimated_diameter < 50:
                            pore_type = "小孔"
                        elif estimated_diameter < 100:
                            pore_type = "中等孔"
                        else:
                            pore_type = "大孔"
                        self.current_pore_type_label.setText(pore_type)
                        
                        # 立即更新孔径图
                        if len(self.diameter_data) > 0 and len(self.diameter_time_data) > 0:
                            self.diameter_plot.clear()
                            self.diameter_plot.plot(self.diameter_time_data, self.diameter_data, pen='m', symbol='o', symbolSize=3)
                            self.update_plot_scroll(self.diameter_plot, self.diameter_time_data)
                            self.diameter_plot.replot()
                        
                        # 更新I-V关系图
                        self.update_iv_plot()
                        
                        # 调试信息
                        if len(self.diameter_data) % 10 == 0:  # 每10个数据点显示一次
                            if use_ohm_law:
                                self.log_message(f"孔径计算: {estimated_diameter:.1f} nm ({calculation_method}电导: {conductance:.2e} S)")
                            else:
                                self.log_message(f"孔径计算: {estimated_diameter:.1f} nm ({calculation_method}电导: {conductance:.2e} S, R²={fit_quality:.3f})")
        
    def on_current_updated(self, current, elapsed_time):
        """电流更新回调"""
        self.current_data.append(current)
        self.current_time_data.append(elapsed_time)
        self.current_current_label.setText(f"{current:.2e} A")
        

                
    def on_voltage_completed(self):
        """电压控制完成"""
        self.voltage_status_label.setText("已完成")
        self.voltage_status_label.setStyleSheet("color: green; font-weight: bold;")
        
    def on_current_completed(self):
        """电流监控完成"""
        self.current_status_label.setText("已完成")
        self.current_status_label.setStyleSheet("color: green; font-weight: bold;")
        
    def on_ramp_completed(self):
        """斜坡电压变化完成 - 现在用于持续斜坡模式"""
        # 持续斜坡模式下，这个方法不会被调用
        pass
    
    def on_error_occurred(self, error_msg):
        """错误处理"""
        self.log_message(f"错误: {error_msg}")
        # 重置斜坡按钮状态
        self.reset_ramp_button()
        self.stop_experiment()
        
    def update_plots(self):
        """更新图表 - 主要更新电压图和电流图"""
        # 更新电压图
        if len(self.voltage_data) > 0 and len(self.time_data) > 0:
            self.voltage_plot.clear()
            self.voltage_plot.plot(self.time_data, self.voltage_data, pen='b', symbol='o', symbolSize=3)
            self.update_plot_scroll(self.voltage_plot, self.time_data)
            
        # 更新电流图 - 使用电流自己的时间数据
        if len(self.current_data) > 0 and len(self.current_time_data) > 0:
            self.current_plot.clear()
            self.current_plot.plot(self.current_time_data, self.current_data, pen='r', symbol='s', symbolSize=3)
            self.update_plot_scroll(self.current_plot, self.current_time_data)
            
        # 调试信息 - 每100次更新显示一次数据状态
        if hasattr(self, '_plot_update_count'):
            self._plot_update_count += 1
        else:
            self._plot_update_count = 0
            
        if self._plot_update_count % 100 == 0:  # 每100次更新显示一次
            self.log_message(f"图表更新 - 电压: {len(self.voltage_data)}, 电流: {len(self.current_data)}, 电阻: {len(self.resistance_data)}, 孔径: {len(self.diameter_data)}")
    
    def update_plot_scroll(self, plot_widget, time_data):
        """更新图表的滚动显示 - 可配置时间窗口"""
        if len(time_data) > 0 and time_data[-1] > self.time_window:
            x_min = time_data[-1] - self.time_window
            x_max = time_data[-1]
            plot_widget.setXRange(x_min, x_max)
    
    def fast_update_plots(self):
        """快速更新电阻图和孔径图"""
        # 快速更新电阻图
        if len(self.resistance_data) > 0 and len(self.resistance_time_data) > 0:
            self.resistance_plot.clear()
            self.resistance_plot.plot(self.resistance_time_data, self.resistance_data, pen='g', symbol='d', symbolSize=3)
            self.update_plot_scroll(self.resistance_plot, self.resistance_time_data)
        
        # 快速更新孔径图
        if len(self.diameter_data) > 0 and len(self.diameter_time_data) > 0:
            self.diameter_plot.clear()
            self.diameter_plot.plot(self.diameter_time_data, self.diameter_data, pen='m', symbol='o', symbolSize=3)
            self.update_plot_scroll(self.diameter_plot, self.diameter_time_data)
    
    def update_iv_plot(self):
        """更新I-V关系图"""
        try:
            # 获取拟合器的数据（用于拟合计算）
            fitter_voltage_points = self.iv_fitter.voltage_data
            fitter_current_points = self.iv_fitter.current_data

            # 获取所有历史数据点（用于显示）
            all_voltage_points = self.iv_plot_voltage_data
            all_current_points = self.iv_plot_current_data
            
            if len(all_voltage_points) >= 2:
                # 清空图表
                self.iv_plot.clear()
                
                # 绘制所有历史数据点（蓝色小点）
                self.iv_plot.plot(all_voltage_points, all_current_points, pen=None, symbol='o', symbolSize=4, symbolBrush='b', symbolPen='w')
                
                # 如果有拟合结果，绘制拟合线
                fit_params = self.iv_fitter.get_fit_parameters()
                if fit_params and self.iv_fitter.is_fit_valid():
                    # 计算拟合线的范围（基于拟合器的数据范围）
                    if len(fitter_voltage_points) >= 2:
                        v_min, v_max = min(fitter_voltage_points), max(fitter_voltage_points)
                        v_range = v_max - v_min
                        v_extended = [v_min - v_range * 0.1, v_max + v_range * 0.1]
                        
                        # 计算拟合线的电流值
                        i_fit = [fit_params['slope'] * v + fit_params['intercept'] for v in v_extended]
                        
                        # 绘制拟合线（红色粗线）
                        self.iv_plot.plot(v_extended, i_fit, pen='r', width=3)
                        
                        # 高亮显示用于拟合的最新20个点（红色大点）
                        if len(fitter_voltage_points) > 0:
                            self.iv_plot.plot(fitter_voltage_points, fitter_current_points, pen=None, symbol='o', symbolSize=8, symbolBrush='r', symbolPen='w')
                        
                        # 添加拟合方程标签
                        equation = fit_params['equation']
                        r_squared = fit_params['r_squared']
                        self.iv_plot.setTitle(f"I-V关系图 (实时拟合) - {equation}, R²={r_squared:.3f}")
                    else:
                        self.iv_plot.setTitle("I-V关系图 (实时拟合)")
                else:
                    self.iv_plot.setTitle("I-V关系图 (实时拟合)")
                
                # 设置坐标轴范围（基于所有数据）
                if len(all_voltage_points) > 0:
                    v_abs_max = max(abs(min(all_voltage_points)), abs(max(all_voltage_points)))
                    # 限制X轴范围在-1到25之间
                    x_min = max(0, -v_abs_max * 1.1)
                    x_max = min(25, v_abs_max * 1.1)
                    self.iv_plot.setXRange(x_min, x_max)
                    
                    # i_abs_max = max(abs(min(all_current_points)), abs(max(all_current_points)))
                    # if i_abs_max > 0:
                    #     self.iv_plot.setYRange(-i_abs_max * 1.2, i_abs_max * 1.2)
                
        except Exception as e:
            print(f"更新I-V图失败: {e}")
    
    def on_time_window_changed(self, value):
        """时间窗口改变回调"""
        self.time_window = float(value)
        self.log_message(f"图表时间窗口已设置为: {self.time_window} 秒")
                
    def solve_pore_diameter(self, conductance, conductivity, thickness):
        """
        使用科学公式求解纳米孔径直径
        
        基于公式: G = σ * [4l/(πd²) + 1/d]^(-1)
        其中: G = 电导, σ = 溶液电导率, l = 膜厚, d = 孔径直径
        
        使用二分法搜索求解，避免牛顿法的收敛问题
        """
        try:
            # 确保电导为正数
            conductance = abs(conductance)
            if conductance <= 0:
                return -1
                
            # 使用二分法搜索，范围从1nm到1000nm
            d_min, d_max = 0.1, 1000.0
            tolerance = 0.01  # 1%误差内认为收敛
            
            for iteration in range(100):  # 增加最大迭代次数
                d_mid = (d_min + d_max) / 2
                
                # 计算当前猜测值对应的电导
                d_m = d_mid * 1e-9  # 转换为米
                # 正确实现公式: G = σ * [4l/(πd²) + 1/d]^(-1)
                G_calc = conductivity * (4 * thickness / (np.pi * d_m**2) + 1 / d_m)**(-1)
                
                # 计算误差
                error = abs(G_calc - conductance) / conductance
                
                if error < tolerance:
                    return d_mid
                
                # 二分法更新搜索范围
                if G_calc < conductance:
                    d_min = d_mid  # 电导太小，需要增大孔径
                else:
                    d_max = d_mid  # 电导太大，需要减小孔径
                
                # 检查搜索范围是否足够小
                if (d_max - d_min) < 0.01:
                    break
            
            # 返回最接近的结果
            return d_mid
            
        except Exception as e:
            print(f"孔径直径计算错误: {e}")
            return -1
            

                    

            
    def log_message(self, message):
        """添加日志消息"""
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.log_text.append(f"[{timestamp}] {message}")
        

            


        
    def closeEvent(self, event):
        """关闭事件"""
        # 停止所有定时器
        if hasattr(self, 'plot_timer'):
            self.plot_timer.stop()
        if hasattr(self, 'fast_update_timer'):
            self.fast_update_timer.stop()
            

            
        self.stop_experiment()
        event.accept()

def main():
    app = QApplication(sys.argv)
    
    # 设置应用样式
    app.setStyle('Fusion')
    
    # 创建主窗口
    window = NanoPoreMonitorGUI()
    window.show()
    
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()
