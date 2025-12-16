#coding=gb2312
import sys
import nidaqmx
import numpy as np
from PySide6.QtWidgets import QApplication, QMessageBox
from PySide6.QtUiTools import QUiLoader
from PySide6.QtCore import QThread, Signal, QObject, Slot, QTimer
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
import traceback
from scipy import signal
import time

# 导入您的SMC库
try:
    from smc import SMCController
    SMC_AVAILABLE = True
except ImportError:
    SMC_AVAILABLE = False
    print("警告: 无法导入SMC库，电机控制功能将不可用")

class MotorControlThread(QThread):
    """电机控制专用线程，处理耗时的运动控制操作"""
    control_finished = Signal(str)  # 控制完成信号
    control_error = Signal(str)     # 控制错误信号
    log_message = Signal(str)       # 日志信息信号
    
    def __init__(self):
        super().__init__()
        self.smc = None
        self.parts = []
        self.running = False
        
    def initialize_controller(self, port_name):
        """初始化控制器"""
        try:
            if not SMC_AVAILABLE:
                raise Exception("SMC库不可用")
                
            self.smc = SMCController()
            result = self.smc.board_init(0, 1, port_name, 115200)
            
            if result == 0:
                self.log_message.emit("电机控制器初始化成功")
                return True
            else:
                raise Exception(f"电机控制器初始化失败，错误码: {result}")
        except Exception as e:
            self.control_error.emit(f"初始化错误: {str(e)}")
            return False
            
    def set_parameters(self, parts):
        """设置运动参数"""
        try:
            self.parts = parts.copy()
            
            if self.parts[0] == 'ptt':
                self._set_ptt_parameters()
            elif self.parts[0] == 'vmove' and len(self.parts) == 9:
                self._set_vmove_parameters()
            elif self.parts[0] == 'pts':
                self._set_pts_parameters()
            else:
                raise Exception("请输入正确的运动模式")
                
            self.control_finished.emit("参数设置成功")
        except Exception as e:
            self.control_error.emit(f"参数设置错误: {str(e)}")
            
    def _set_ptt_parameters(self):
        """设置PTT参数"""
        ptime = []
        ppos = []
        if self.parts[1] != "0" or self.parts[2] != "0":
            raise Exception("数据错误，头两个数据应为0")
        else:
            for i in range(1, len(self.parts), 2):
                ptime.append(int(self.parts[i]))
                if i + 1 < len(self.parts):
                    ppos.append(int(self.parts[i + 1]))
            self.smc.ptt_table_unit(0, 0, len(ptime), ptime, ppos)
            self.log_message.emit("设置PTT参数成功")
            
    def _set_vmove_parameters(self):
        """设置定速运动参数"""
        # 'vmove,起始速度，最大速度，加速时间，减速时间，停止速度，首次运行方向，循环次数,单趟运行时间'
        self.smc.set_profile_unit(0, 0, 
                                float(self.parts[1]), float(self.parts[2]), 
                                float(self.parts[3]), float(self.parts[4]), 
                                float(self.parts[5]))
        self.log_message.emit("设置VMOVE参数成功")
        
    def _set_pts_parameters(self):
        """设置PTS参数"""
        ptime = []
        ppos = []
        pper = []
        if self.parts[1] != "0" or self.parts[2] != "0":
            raise Exception("数据错误，头两个数据应为0")
        else:
            for i in range(1, len(self.parts), 3):
                ptime.append(int(self.parts[i]))
                if i + 1 < len(self.parts):
                    ppos.append(int(self.parts[i + 1]))
                if i + 2 < len(self.parts):
                    pper.append(int(self.parts[i + 2]))
            self.smc.pts_table_unit(0, 0, len(ptime), ptime, ppos, pper)
            self.log_message.emit("设置PTS参数成功")
            
    def start_movement(self):
        """开始运动"""
        try:
            if not self.parts:
                raise Exception("请先设置运动参数")
                
            self.running = True
            if self.parts[0] == 'vmove':
                self._execute_vmove()
            elif self.parts[0] == 'ptt' or self.parts[0] == 'pts':
                self._execute_pvt()
            else:
                raise Exception("不能运动，请输入正确的运动模式")
                
            self.running = False
            self.control_finished.emit("运动执行完成")
        except Exception as e:
            self.running = False
            self.control_error.emit(f"运动执行错误: {str(e)}")
            
    def _execute_vmove(self):
        """执行定速运动"""
        # 定速运动逻辑
        self.smc.vmove(0, 0, 1)
        time.sleep(1)  # 注意：在线程中使用sleep是可以的
        self.smc.stop(0, 0, 1)  # 运行离开原点
        
        for i in range(int(self.parts[7])):
            if not self.running:  # 允许中断
                break
            self.smc.vmove(0, 0, int(self.parts[6]))
            time.sleep(int(self.parts[8]))
            # 切换方向
            self.parts[6] = "0" if self.parts[6] == "1" else "1"
            self.smc.stop(0, 0, 1)
        self.log_message.emit('往返定速运行结束')
        
    def _execute_pvt(self):
        """执行PVT运动"""
        self.smc.pvt_move(0, 1, [0])
        self.log_message.emit('PVT运行结束')
        
    def stop_movement(self):
        """停止运动"""
        self.running = False
        try:
            if self.smc:
                self.smc.stop(0, 0, 1)
                self.log_message.emit("运动已停止")
        except Exception as e:
            self.log_message.emit(f"停止运动时出错: {str(e)}")
            
    '''#发现这里没用上
    def cleanup(self):
        """清理资源"""
        try:
            if self.smc:
                self.smc.board_close(0)
                self.smc = None
            self.log_message.emit("电机控制器资源已释放")
        except Exception as e:
            self.log_message.emit(f"清理资源时出错: {str(e)}")'''

class FPGAThread(QThread):
    data_received = Signal(bytes)     # 接收数据信号
    error_occurred = Signal(str)      # 错误信息信号
    log_message = Signal(str)         # 日志信息信号
    
    def __init__(self, port_name, baudrate=9600):
        super().__init__()
        self.port_name = port_name
        self.baudrate = baudrate
        self.serial = None
        self.running = True
        self.received_data = bytearray()  # 存储接收到的数据
        
    def run(self):
        try:
            self.serial = QSerialPort()
            self.serial.setPortName(self.port_name)
            self.serial.setBaudRate(self.baudrate)
            
            self.log_message.emit(f"FPGA串口初始化，端口: {self.port_name}，波特率: {self.baudrate}")
            
            if not self.serial.open(QSerialPort.ReadWrite):
                raise Exception(f"无法打开串口 {self.port_name}")
            
            self.log_message.emit("FPGA串口打开成功")
            
            # 连接数据接收信号
            self.serial.readyRead.connect(self.read_data)
            
            # 保持线程运行直到被停止
            while self.running:
                self.msleep(100)
                
        except Exception as e:
            error_msg = f"FPGA串口错误: {str(e)}"
            self.error_occurred.emit(error_msg)
            self.log_message.emit(error_msg)
        finally:
            if self.serial and self.serial.isOpen():
                self.serial.close()
            self.log_message.emit("FPGA串口已关闭")
            
    def read_data(self):
        """读取串口数据"""
        try:
            if self.serial:
                while self.serial.canReadLine() or self.serial.bytesAvailable() > 0:
                    data = self.serial.readAll()
                    if data:
                        self.received_data.extend(data)
                        self.data_received.emit(bytes(data))
                        self.log_message.emit(f"FPGA接收数据: {len(data)} 字节")
        except Exception as e:
            self.log_message.emit(f"读取数据错误: {str(e)}")
            
    def send_data(self, data):
        """发送数据"""
        try:
            if self.serial and self.serial.isOpen():
                bytes_written = self.serial.write(data)
                self.serial.flush()
                self.log_message.emit(f"FPGA发送数据: {len(data)} 字节")
                return bytes_written
            else:
                self.log_message.emit("串口未打开，无法发送数据")
                return 0
        except Exception as e:
            self.log_message.emit(f"发送数据错误: {str(e)}")
            return 0
            
    def get_received_data(self):
        """获取已接收的数据"""
        return bytes(self.received_data)
        
    def clear_received_data(self):
        """清空接收数据缓存"""
        self.received_data.clear()
        self.log_message.emit("FPGA接收数据缓存已清空")
            
    def stop(self):
        """停止线程"""
        self.running = False
        self.wait()

class MotorThread(QThread):
    connection_changed = Signal(bool)
    error_occurred = Signal(str)
    log_message = Signal(str)
    position_updated = Signal(float)  # 发送位置信息(mm)
    
    def __init__(self, port_name):
        super().__init__()
        self.port_name = port_name
        self.smc = None
        self.connected = False
        self.enabled = False
        self.running = True
        self.position_timer = None
        
    def run(self):
        try:
            if not SMC_AVAILABLE:
                raise Exception("SMC库不可用")
                
            self.log_message.emit(f"初始化电机控制器，端口: {self.port_name}")
            
            # 实例化SMC控制器
            self.smc = SMCController()
            
            # 初始化连接
            result = self.smc.board_init(0, 1, self.port_name, 115200)
            
            if result == 0:
                self.connected = True
                self.connection_changed.emit(True)
                
                # 启动位置更新定时器
                self.start_position_updates()
            else:
                raise Exception(f"电机控制器连接失败，错误码: {result}")
            self.exec()
                
        except Exception as e:
            error_msg = f"电机连接错误: {str(e)}"
            self.error_occurred.emit(error_msg)
            self.log_message.emit(error_msg)
            self.connection_changed.emit(False)
        
    def start_position_updates(self):
        """启动位置更新"""
        self.position_timer = QTimer()
        #self.position_timer.moveToThread(self)  # 确保定时器在正确线程中
        self.position_timer.timeout.connect(self.update_position)
        self.position_timer.start(1000//30)  # 30Hz更新频率
        self.log_message.emit("位置更新定时器已启动")
        
    def update_position(self):
        """更新电机位置"""
        try:
            if  self.connected:
                # 获取位置信息 (um转mm)
                result = self.smc.get_position_unit(0, 0)
                if result[0] == 0:  # 检查是否成功
                    position_um = result[1]
                    position_mm = position_um / 1000.0  # um转mm
                    self.position_updated.emit(position_mm)
                else:
                    self.log_message.emit(f"位置获取失败，错误码: {result[0]}")
            else:
                self.log_message.emit("位置获取失败，未连接到电机")
        except Exception as e:
            self.log_message.emit(f"位置更新错误: {str(e)}")
            
    def enable_motor(self):
        """使能电机"""
        try:
            if self.smc and self.connected:
                result = self.smc.write_sevon_pin(0, 0, 0)  # 使能电机
                if result == 0:
                    self.enabled = True
                    self.log_message.emit("电机已使能")
                    return True
                else:
                    error_msg = f"使能电机失败，错误码: {result}"
                    self.log_message.emit(error_msg)
                    return False
            else:
                error_msg = "电机未连接"
                self.log_message.emit(error_msg)
                return False
        except Exception as e:
            error_msg = f"使能电机错误: {str(e)}"
            self.log_message.emit(error_msg)
            return False
            
    def disable_motor(self):
        """失能电机"""
        try:
            if self.smc and self.connected:
                result = self.smc.write_sevon_pin(0, 0, 1)  # 失能电机
                if result == 0:
                    self.enabled = False
                    self.log_message.emit("电机已失能")
                    return True
                else:
                    error_msg = f"失能电机失败，错误码: {result}"
                    self.log_message.emit(error_msg)
                    return False
            else:
                error_msg = "电机未连接"
                self.log_message.emit(error_msg)
                return False
        except Exception as e:
            error_msg = f"失能电机错误: {str(e)}"
            self.log_message.emit(error_msg)
            return False
            
    def emergency_stop(self):
        """紧急停止"""
        try:
            if self.smc and self.connected:
                # 先使能再紧急停止
                self.smc.write_sevon_pin(0, 0, 0)
                result = self.smc.stop(0, 0, 1)
                self.smc.write_sevon_pin(0, 0, 1)#关闭使能，也可改
                
                if result == 0:
                    self.log_message.emit("紧急停止执行成功")
                    return True
                else:
                    error_msg = f"紧急停止失败，错误码: {result}"
                    self.log_message.emit(error_msg)
                    return False
            else:
                error_msg = "电机未连接"
                self.log_message.emit(error_msg)
                return False
        except Exception as e:
            error_msg = f"紧急停止错误: {str(e)}"
            self.log_message.emit(error_msg)
            return False
            
    def home(self):
        """电机归零"""
        try:
            if self.smc and self.connected:
                # 设置回原点参数
                self.smc.set_home_profile_unit(0, 0, 99, 30000, 1, 1)
                self.smc.set_home_position_unit(0, 0, 1, 0)
                self.smc.set_homemode(0, 0, 0, 1, 0, 1)
                
                # 开始回原点
                result = self.smc.home_move(0, 0)
                if result == 0:
                    self.log_message.emit("开始回原点")
                    # 检查回原点模式
                    home_mode = self.smc.get_homemode(0, 0)
                    self.log_message.emit(f"回原点模式: {home_mode}")
                    return True
                else:
                    error_msg = f"回原点启动失败，错误码: {result}"
                    self.log_message.emit(error_msg)
                    return False
            else:
                error_msg = "电机未连接"
                self.log_message.emit(error_msg)
                return False
        except Exception as e:
            error_msg = f"回原点错误: {str(e)}"
            self.log_message.emit(error_msg)
            return False
            
    def stop(self):
        """停止线程并清理资源"""
        self.running = False
        try:
            if self.position_timer:
                self.position_timer.stop()
                self.log_message.emit("位置更新定时器已停止")
                
            if self.smc and self.connected:
                # 失能电机
                self.disable_motor()
                # 关闭板卡连接
                self.smc.board_close(0)
                self.smc.write_sevon_pin(0, 0, 1)#关闭使能
                self.log_message.emit("电机控制器连接已关闭")
                self.position_timer.stop()
        except Exception as e:
            self.log_message.emit(f"清理电机控制器时出错: {str(e)}")
        finally:
            self.connected = False
            self.smc = None

class NIDataCollector(QObject):
    data_ready = Signal(np.ndarray)  # 发送采集到的数据
    error_occurred = Signal(str)     # 发送错误信息
    log_message = Signal(str)        # 发送日志信息
    finished = Signal()              # 采集完成信号
    
    def __init__(self, device_name, sample_rate=10000, sample_duration=1.0, continuous=True):
        super().__init__()
        self.device_name = device_name
        self.sample_rate = sample_rate
        self.sample_duration = sample_duration
        self.samples_per_read = int(sample_rate * sample_duration)#-100#读取少一点，计算就那么计
        self.continuous = continuous
        self.running = False
        
    @Slot()
    def collect_data(self):
        try:
            self.log_message.emit(f"开始创建DAQ任务，设备: {self.device_name}")
            # 创建DAQ任务
            with nidaqmx.Task() as task:
                # 使用AI0通道
                task.ai_channels.add_ai_voltage_chan(f"{self.device_name}/ai0")
                self.log_message.emit(f"添加AI通道完成")
                
                # 设置采样率和采样点数
                task.timing.cfg_samp_clk_timing(
                    rate=self.sample_rate,
                    samps_per_chan=self.samples_per_read*2,#缓冲区加了十倍冗余
                    sample_mode=nidaqmx.constants.AcquisitionType.CONTINUOUS,#设置采集模式为连续
                    
                )
                self.log_message.emit(f"配置采样参数完成，采样率: {self.sample_rate}Hz, 采样点数: {self.samples_per_read}")
                
                # 开始采集
                task.start()
                self.running = True
                self.log_message.emit("开始数据采集")
                
                if self.continuous:
                    # 连续采集
                    count = 0
                    while self.running:
                        count += 1
                        self.log_message.emit(f"第{count}次采集开始")
                        # 读取数据
                        
                        data = task.read(number_of_samples_per_channel=self.samples_per_read)
                        
                        # 发送数据
                        self.data_ready.emit(np.array(data))
                        self.log_message.emit(f"第{count}次采集完成，数据点数: {len(data)}")
                        #time.sleep(self.sample_duration+0.1)#采集完后休眠0.1秒
                else:
                    # 单次采集
                    self.log_message.emit("单次采集开始")
                    data = task.read(number_of_samples_per_channel=self.samples_per_read)
                    self.data_ready.emit(np.array(data))
                    self.log_message.emit(f"单次采集完成，数据点数: {len(data)}")
                    self.running = False
                    
        except Exception as e:
            error_msg = f"NI采集错误: {str(e)}\n{traceback.format_exc()}"
            self.error_occurred.emit(error_msg)
            self.log_message.emit(error_msg)
        finally:
            self.running = False
            self.log_message.emit("采集完成")
            self.finished.emit()

    def stop(self):
        self.running = False
        self.log_message.emit("收到停止信号")

class NIThread(QThread):
    def __init__(self, collector):
        super().__init__()
        self.collector = collector
        
    def run(self):
        self.collector.collect_data()

class SerialThread(QThread):
    connection_changed = Signal(bool)
    error_occurred = Signal(str)
    log_message = Signal(str)

    def __init__(self, port_name):
        super().__init__()
        self.port_name = port_name
        self.serial = QSerialPort()
        self.running = True

    def run(self):
        self.serial.setPortName(self.port_name)
        self.serial.setBaudRate(QSerialPort.Baud9600)
        
        self.log_message.emit(f"尝试打开串口: {self.port_name}")
        
        if not self.serial.open(QSerialPort.ReadWrite):
            error_msg = f"无法打开串口 {self.port_name}"
            self.error_occurred.emit(error_msg)
            self.log_message.emit(error_msg)
            self.connection_changed.emit(False)
            return
        
        self.connection_changed.emit(True)
        self.log_message.emit("串口打开成功")
        
        while self.running:
            self.msleep(100)
        
        self.serial.close()
        self.log_message.emit("串口关闭")

    def stop(self):
        self.running = False
        self.wait()

uiLoader = QUiLoader()

class Stats:
    def __init__(self):       
        # 从ui文件中加载界面
        self.ui = uiLoader.load('main.ui')
        
        # 日志行数限制
        self.max_log_lines = 200
        self.log_lines = []
        
        # 初始化串口线程
        self.serial_thread = None
        self.fpga_thread = None
        self.ni_thread = None
        self.ni_collector = None
        self.motor_thread = None
        self.motor_control_thread = None  # 新增的电机控制线程
        self.sampling = False
        self.device_connected = False
        self.fpga_connected = False
        self.motor_connected = False
        self.motor_enabled = False
        self.motor_moving = False  # 新增运动状态标志
        
        # 初始化图表
        self.init_chart()
        
        # 连接按钮信号（使用容错方式）
        self.connect_signals()
        
        # 初始化串口列表
        self.refresh_serial_ports()
        self.refresh_motor_ports()
        self.refresh_fpga_ports()
        # 初始化NI设备列表
        self.refresh_ni_devices()
        # 初始化采样参数
        self.init_sample_parameters()
        self.init_fpga_parameters()
        # 初始化LCD显示
        self.init_lcd_display()

        #修改按钮可用状态
        self.ui.ptn_ni_stop_sample.setEnabled(False)

    def connect_signals(self):
        """自动连接以 'ptn_' 开头的按钮的 clicked 信号"""
        # 定义按钮名到槽函数的映射
        button_to_slot = {
            'ptn_fpga_connect': self.toggle_fpga_connection,
            'ptn_ni_connect': self.toggle_ni_connection,
            'ptn_ni_loop_sample': self.toggle_sampling,
            'ptn_ni_stop_sample': self.stop_sampling,
            'ptn_ni_set': self.set_ni_parameters,
            'ptn_ni_single_sample': self.single_sample,
            'ptn_fpga_single_sample': self.fpga_single_sample,
            'ptn_fpga_pos_sample': self.fpga_position_sample,
            'ptn_fpga_set': self.fpga_set_parameters,
            'ptn_motor_connect': self.toggle_motor_connection,
            'ptn_motor_en': self.toggle_motor_enable,
            'ptn_motor_stop': self.emergency_stop,
            'ptn_motor_home': self.home_motor,
            'ptn_motor_set': self.set_motor_parameters,
            'ptn_motor_start': self.start_motor_movement,
            #'ptn_motor_stop_move': self.stop_motor_movement,
        }

        # 自动连接存在的按钮
        for button_name, slot in button_to_slot.items():
            if hasattr(self.ui, button_name):
                getattr(self.ui, button_name).clicked.connect(slot)
            else:
                print(f"警告: UI 中缺少按钮 '{button_name}'")
    def init_chart(self):
        """初始化matplotlib图表"""
        try:
            # 创建Figure和Canvas
            self.figure = Figure(figsize=(5, 4), dpi=100)
            self.canvas = FigureCanvas(self.figure)
            self.ax = self.figure.add_subplot(111)
            
            # 设置标题和标签（使用英文避免字体问题）
            self.ax.set_title("Spectrum")
            self.ax.set_xlabel("Frequency (Hz)")
            self.ax.set_ylabel("Amplitude")
            
            # 将canvas添加到布局中
            layout = self.ui.chartview_ni.layout()
            if layout is None:
                from PySide6.QtWidgets import QVBoxLayout
                layout = QVBoxLayout(self.ui.chartview_ni)
                layout.setContentsMargins(0, 0, 0, 0)
            # 清除现有内容
            for i in reversed(range(layout.count())): 
                layout.itemAt(i).widget().setParent(None)
            layout.addWidget(self.canvas)
            
            self.log_message("图表初始化完成")
        except Exception as e:
            self.log_message(f"图表初始化错误: {str(e)}")

    def init_sample_parameters(self):
        """初始化采样参数"""
        # 初始化采样率选项
        if hasattr(self.ui, 'comboBox_ni_sample_rate'):
            self.ui.comboBox_ni_sample_rate.clear()
            self.ui.comboBox_ni_sample_rate.addItems(["1000", "2000", "5000", "10000", "20000", "50000"])
            self.ui.comboBox_ni_sample_rate.setCurrentText("10000")  # 默认10kHz
        
        # 初始化采样时间选项
        if hasattr(self.ui, 'comboBox_ni_sample_time'):
            self.ui.comboBox_ni_sample_time.clear()
            self.ui.comboBox_ni_sample_time.addItems(["0.005", "0.01", "0.02", "0.05", "0.1", "1.0", "10.0"])
            self.ui.comboBox_ni_sample_time.setCurrentText("1.0")  # 默认1秒

    def init_fpga_parameters(self):
        """初始化FPGA参数"""
        # 初始化FPGA采集时间间隔选项
        if hasattr(self.ui, 'comboBox_fpga_set_t'):
            self.ui.comboBox_fpga_set_t.clear()
            self.ui.comboBox_fpga_set_t.addItems(["5ms", "10ms", "100ms", "1s", "2s", "5s", "10s"])
            self.ui.comboBox_fpga_set_t.setCurrentText("5ms")
        
        # 初始化FPGA位置间隔选项
        if hasattr(self.ui, 'comboBox_fpga_set_pos'):
            self.ui.comboBox_fpga_set_pos.clear()
            self.ui.comboBox_fpga_set_pos.addItems(["1mm", "2mm", "5mm", "10mm", "20mm", "50mm", "100mm"])
            self.ui.comboBox_fpga_set_pos.setCurrentText("1mm")

    def init_lcd_display(self):
        """初始化LCD显示"""
        if hasattr(self.ui, 'lcd_motor_pos'):
            # 设置LCD数字位数
            self.ui.lcd_motor_pos.setDigitCount(13)
            # 设置初始显示值
            self.ui.lcd_motor_pos.display("0.000000")
            self.log_message("LCD显示初始化完成")

    def log_message(self, message):
        """记录日志消息到textBrowser，限制行数"""
        # 添加新消息到列表
        self.log_lines.append(message)
        
        # 如果超过最大行数，删除最早的行
        if len(self.log_lines) > self.max_log_lines:
            self.log_lines = self.log_lines[-self.max_log_lines:]
        
        # 更新显示
        if hasattr(self.ui, 'textBrowser'):
            # 清空并重新显示所有行
            self.ui.textBrowser.clear()
            self.ui.textBrowser.append('\n'.join(self.log_lines))

    def refresh_serial_ports(self):
        """刷新可用的串口列表"""
        if hasattr(self.ui, 'comboBox_fpga_port'):
            self.ui.comboBox_fpga_port.clear()
            ports = QSerialPortInfo.availablePorts()
            for port in ports:
                self.ui.comboBox_fpga_port.addItem(port.portName())
            self.log_message(f"刷新串口列表，找到 {len(ports)} 个串口")

    def refresh_fpga_ports(self):
        """刷新FPGA可用的串口列表"""
        # FPGA端口和普通串口使用同一个列表
        self.refresh_serial_ports()

    def refresh_motor_ports(self):
        """刷新电机可用的串口列表"""
        if hasattr(self.ui, 'comboBox_motor_port'):
            self.ui.comboBox_motor_port.clear()
            ports = QSerialPortInfo.availablePorts()
            for port in ports:
                self.ui.comboBox_motor_port.addItem(port.portName())
            self.log_message(f"刷新电机串口列表，找到 {len(ports)} 个串口")

    def refresh_ni_devices(self):
        """刷新NI设备列表"""
        if hasattr(self.ui, 'comboBox_ni_port'):
            self.ui.comboBox_ni_port.clear()
            try:
                devices = nidaqmx.system.System.local().devices
                for device in devices:
                    self.ui.comboBox_ni_port.addItem(device.name)
                self.log_message(f"刷新NI设备列表，找到 {len(devices)} 个设备")
            except Exception as e:
                error_msg = f"无法获取NI设备列表: {str(e)}"
                QMessageBox.warning(self.ui, "错误", error_msg)
                self.log_message(error_msg)

    def toggle_fpga_connection(self):
        """连接或断开FPGA串口"""
        if not hasattr(self.ui, 'ptn_fpga_connect') or not hasattr(self.ui, 'comboBox_fpga_port'):
            return
            
        if self.fpga_thread and self.fpga_thread.isRunning():
            # 当前已连接，需要断开
            self.log_message("断开FPGA串口连接")
            self.fpga_thread.stop()
            self.fpga_thread = None
            self.fpga_connected = False
            self.ui.ptn_fpga_connect.setText("连接")
            if hasattr(self.ui, 'label_status_fpga'):
                self.ui.label_status_fpga.setStyleSheet("background-color: red; border-radius: 10px; border: 1px solid gray;")
        else:
            # 获取选中的串口
            port_name = self.ui.comboBox_fpga_port.currentText()
            if not port_name:
                self.log_message("未选择FPGA串口")
                return
                
            # 创建并启动FPGA串口通信线程
            self.fpga_thread = FPGAThread(port_name)
            self.fpga_thread.data_received.connect(self.on_fpga_data_received)
            self.fpga_thread.error_occurred.connect(self.on_fpga_error)
            self.fpga_thread.log_message.connect(self.log_message)
            self.fpga_thread.start()
            self.fpga_connected = True
            self.ui.ptn_fpga_connect.setText("断开")
            self.log_message(f"开始连接FPGA串口: {port_name}")
            if hasattr(self.ui, 'label_status_fpga'):
                self.ui.label_status_fpga.setStyleSheet("background-color: green; border-radius: 10px; border: 1px solid gray;")

    def on_fpga_data_received(self, data):
        """处理FPGA接收到的数据"""
        self.log_message(f"FPGA接收到 {len(data)} 字节数据")
        # 这里可以添加对接收数据的处理逻辑

    def on_fpga_error(self, error_msg):
        """处理FPGA串口错误"""
        self.log_message(f"FPGA错误: {error_msg}")
        QMessageBox.critical(self.ui, "FPGA错误", error_msg)
        # 断开连接
        self.fpga_connected = False
        self.fpga_thread = None
        self.ui.ptn_fpga_connect.setText("连接")
        if hasattr(self.ui, 'label_status_fpga'):
            self.ui.label_status_fpga.setStyleSheet("background-color: red; border-radius: 10px; border: 1px solid gray;")

    def fpga_single_sample(self):
        """FPGA单次采样 - 发送0x53"""
        if not hasattr(self.ui, 'ptn_fpga_single_sample'):
            return
            
        if not self.fpga_connected or not self.fpga_thread:
            warning_msg = "请先连接FPGA串口"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        try:
            # 发送单字节0x53
            data = b'\x53'
            bytes_sent = self.fpga_thread.send_data(data)
            if bytes_sent > 0:
                self.log_message("发送FPGA单次采样命令: 0x53")
            else:
                self.log_message("发送FPGA单次采样命令失败")
        except Exception as e:
            error_msg = f"FPGA单次采样错误: {str(e)}"
            self.log_message(error_msg)

    def fpga_position_sample(self):
        """FPGA位置采样 - 发送0x57"""
        if not hasattr(self.ui, 'ptn_fpga_pos_sample'):
            return
            
        if not self.fpga_connected or not self.fpga_thread:
            warning_msg = "请先连接FPGA串口"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        try:
            # 发送单字节0x57
            data = b'\x57'
            bytes_sent = self.fpga_thread.send_data(data)
            if bytes_sent > 0:
                self.log_message("发送FPGA位置采样命令: 0x57")
            else:
                self.log_message("发送FPGA位置采样命令失败")
        except Exception as e:
            error_msg = f"FPGA位置采样错误: {str(e)}"
            self.log_message(error_msg)

    def fpga_set_parameters(self):
        """设置FPGA参数"""
        if not hasattr(self.ui, 'ptn_fpga_set'):
            return
            
        if not self.fpga_connected or not self.fpga_thread:
            warning_msg = "请先连接FPGA串口"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        try:
            # 获取时间间隔设置
            time_setting = "5ms"  # 默认值
            pos_setting = "1mm"   # 默认值
            
            if hasattr(self.ui, 'comboBox_fpga_set_t'):
                time_setting = self.ui.comboBox_fpga_set_t.currentText()
                
            if hasattr(self.ui, 'comboBox_fpga_set_pos'):
                pos_setting = self.ui.comboBox_fpga_set_pos.currentText()
            
            # 时间间隔编码: 1=5ms, 2=10ms, 3=100ms, 4=1s, 5=2s, 6=5s, 7=10s
            time_map = {"5ms": 1, "10ms": 2, "100ms": 3, "1s": 4, "2s": 5, "5s": 6, "10s": 7}
            # 位置间隔编码: 1=1mm, 2=2mm, 3=5mm, 4=10mm, 5=20mm, 6=50mm, 7=100mm
            pos_map = {"1mm": 1, "2mm": 2, "5mm": 3, "10mm": 4, "20mm": 5, "50mm": 6, "100mm": 7}
            
            time_code = time_map.get(time_setting, 1)
            pos_code = pos_map.get(pos_setting, 1)
            
            # 构造命令字节：高4位为时间，低4位为位置
            command_byte = (time_code << 4) | pos_code
            data = bytes([command_byte])
            
            bytes_sent = self.fpga_thread.send_data(data)
            if bytes_sent > 0:
                self.log_message(f"设置FPGA参数 - 时间: {time_setting}({time_code}), 位置: {pos_setting}({pos_code})")
                self.log_message(f"发送命令字节: 0x{command_byte:02X}")
            else:
                self.log_message("发送FPGA参数设置命令失败")
            
        except Exception as e:
            error_msg = f"FPGA参数设置错误: {str(e)}"
            self.log_message(error_msg)

    def toggle_motor_connection(self):
        """连接或断开电机"""
        if not hasattr(self.ui, 'ptn_motor_connect') or not hasattr(self.ui, 'comboBox_motor_port'):
            return
            
        if self.motor_connected:
            # 当前已连接，需要断开
            self.log_message("断开电机连接")
            self.disconnect_motor()
        else:
            # 连接电机
            self.log_message("连接电机")
            self.connect_motor()

    def connect_motor(self):
        """连接电机"""
        if not hasattr(self.ui, 'comboBox_motor_port') or not hasattr(self.ui, 'ptn_motor_connect'):
            return
            
        # 获取选中的串口
        port_name = self.ui.comboBox_motor_port.currentText()
        if not port_name:
            warning_msg = "请选择电机串口"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        # 创建并启动电机控制线程
        self.motor_thread = MotorThread(port_name)
        self.motor_thread.connection_changed.connect(self.on_motor_connection_changed)
        self.motor_thread.error_occurred.connect(self.on_motor_error)
        self.motor_thread.log_message.connect(self.log_message)
        self.motor_thread.position_updated.connect(self.update_motor_position)
        self.motor_thread.start()
        
        self.log_message(f"开始连接电机控制器，端口: {port_name}")

    def disconnect_motor(self):
        """断开电机连接"""
        if not hasattr(self.ui, 'ptn_motor_connect') or not hasattr(self.ui, 'ptn_motor_en'):
            return
        
        # 如果正在运动，先停止运动
        if self.motor_moving and self.motor_control_thread:
            self.stop_motor_movement()
            
        if self.motor_thread and self.motor_thread.isRunning():
            # 停止线程
            self.motor_thread.stop()
            self.motor_thread.quit()
            self.motor_thread.wait(3000)  # 等待最多3秒
            
        self.motor_thread = None
        self.motor_connected = False
        self.motor_enabled = False
        self.ui.ptn_motor_connect.setText("连接")
        self.ui.ptn_motor_en.setText("使能电机")
        if hasattr(self.ui, 'label_status_motor'):
            self.ui.label_status_motor.setStyleSheet("background-color: red; border-radius: 10px; border: 1px solid gray;")
        self.log_message("电机连接已断开")

    def toggle_motor_enable(self):
        """使能或失能电机"""
        if not hasattr(self.ui, 'ptn_motor_en'):
            return
            
        if not self.motor_connected:
            warning_msg = "请先连接电机"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        if self.motor_enabled:
            # 当前已使能，需要失能
            self.disable_motor()
        else:
            # 当前未使能，需要使能
            self.enable_motor()

    def enable_motor(self):
        """使能电机"""
        if not hasattr(self.ui, 'ptn_motor_en'):
            return
            
        try:
            if self.motor_thread:
                if self.motor_thread.enable_motor():
                    self.motor_enabled = True
                    self.ui.ptn_motor_en.setText("失能电机")
                    if hasattr(self.ui, 'label_status_motor'):
                        self.ui.label_status_motor.setStyleSheet("background-color: green; border-radius: 10px; border: 1px solid gray;")
                    self.log_message("电机使能成功")
                else:
                    self.log_message("电机使能失败")
            else:
                self.log_message("电机线程未初始化")
        except Exception as e:
            error_msg = f"使能电机时出错: {str(e)}"
            self.log_message(error_msg)

    def disable_motor(self):
        """失能电机"""
        if not hasattr(self.ui, 'ptn_motor_en'):
            return
            
        try:
            if self.motor_thread:
                if self.motor_thread.disable_motor():
                    self.motor_enabled = False
                    self.ui.ptn_motor_en.setText("使能电机")
                    if hasattr(self.ui, 'label_status_motor'):
                        self.ui.label_status_motor.setStyleSheet("background-color: yellow; border-radius: 10px; border: 1px solid gray;")
                    self.log_message("电机失能成功")
                else:
                    self.log_message("电机失能失败")
            else:
                self.log_message("电机线程未初始化")
        except Exception as e:
            error_msg = f"失能电机时出错: {str(e)}"
            self.log_message(error_msg)

    def emergency_stop(self):
        """紧急停止"""
        if not hasattr(self.ui, 'ptn_motor_stop'):
            return
            
        if not self.motor_connected:
            warning_msg = "请先连接电机"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        try:
            # 如果正在运动，先停止运动线程
            if self.motor_moving and self.motor_control_thread:
                self.motor_control_thread.stop_movement()
                
            if self.motor_thread:
                if self.motor_thread.emergency_stop():
                    self.log_message("紧急停止执行成功")
                    self.ui.ptn_motor_en.setText("使能电机")#修改按钮文本
                    self.motor_moving = False
                    if hasattr(self.ui, 'ptn_motor_start'):
                        self.ui.ptn_motor_start.setEnabled(True)
                else:
                    self.log_message("紧急停止执行失败")
            else:
                self.log_message("电机线程未初始化")
        except Exception as e:
            error_msg = f"紧急停止时出错: {str(e)}"
            self.log_message(error_msg)

    def home_motor(self):
        """电机归零"""
        if not hasattr(self.ui, 'ptn_motor_home'):
            return
            
        if not self.motor_connected:
            warning_msg = "请先连接电机"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        try:
            if self.motor_thread:
                if self.motor_thread.home():
                    self.log_message("开始回原点运动")
                else:
                    self.log_message("回原点启动失败")
            else:
                self.log_message("电机线程未初始化")
        except Exception as e:
            error_msg = f"回原点时出错: {str(e)}"
            self.log_message(error_msg)

    def set_motor_parameters(self):
        """设置电机运动参数"""
        if not hasattr(self.ui, 'ptn_motor_set') or not hasattr(self.ui, 'plainTextEdit_motor_commands'):
            return
            
        if not self.motor_connected:
            warning_msg = "请先连接电机"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        try:
            # 获取输入的参数
            if hasattr(self.ui, 'plainTextEdit_motor_commands'):
                data = self.ui.plainTextEdit_motor_commands.toPlainText()
                if data:
                    parts = data.split(",")
                    if len(parts) >= 1:
                        # 创建电机控制线程（如果还没有的话）
                        if not self.motor_control_thread:
                            self.motor_control_thread = MotorControlThread()
                            self.motor_control_thread.control_finished.connect(self.on_motor_control_finished)
                            self.motor_control_thread.control_error.connect(self.on_motor_control_error)
                            self.motor_control_thread.log_message.connect(self.log_message)
                        
                        # 初始化控制器（如果还没初始化）
                        port_name = self.ui.comboBox_motor_port.currentText()
                        if self.motor_control_thread.initialize_controller(port_name):
                            self.motor_control_thread.set_parameters(parts)
                        else:
                            self.log_message("电机控制器初始化失败")
                    else:
                        self.log_message("参数格式不正确")
                else:
                    self.log_message("请输入运动参数")
            else:
                self.log_message("找不到参数输入控件")
        except Exception as e:
            error_msg = f"设置电机参数时出错: {str(e)}"
            self.log_message(error_msg)

    def start_motor_movement(self):
        """开始电机运动"""
        if not hasattr(self.ui, 'ptn_motor_start'):
            return
            
        if not self.motor_connected or not self.motor_enabled:
            warning_msg = "请先连接并使能电机"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        if not self.motor_control_thread:
            warning_msg = "请先设置运动参数"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        try:
            # 禁用开始按钮，防止重复点击
            self.ui.ptn_motor_start.setEnabled(False)
            self.motor_moving = True
            
            # 在单独的线程中执行运动控制
            self.motor_control_thread.start_movement()
            
            self.log_message("开始执行电机运动")
        except Exception as e:
            error_msg = f"开始电机运动时出错: {str(e)}"
            self.log_message(error_msg)
            self.ui.ptn_motor_start.setEnabled(True)
            self.motor_moving = False

    def stop_motor_movement(self):
        """停止电机运动"""
        if not hasattr(self.ui, 'ptn_motor_stop_move'):
            return
            
        if self.motor_control_thread and self.motor_moving:
            try:
                self.motor_control_thread.stop_movement()
                self.log_message("发送停止运动命令")
            except Exception as e:
                error_msg = f"停止电机运动时出错: {str(e)}"
                self.log_message(error_msg)
        else:
            self.log_message("没有正在进行的运动")

    def on_motor_control_finished(self, message):
        """电机控制完成回调"""
        self.log_message(f"电机控制完成: {message}")
        self.motor_moving = False
        if hasattr(self.ui, 'ptn_motor_start'):
            self.ui.ptn_motor_start.setEnabled(True)

    def on_motor_control_error(self, error_msg):
        """电机控制错误回调"""
        self.log_message(f"电机控制错误: {error_msg}")
        self.motor_moving = False
        if hasattr(self.ui, 'ptn_motor_start'):
            self.ui.ptn_motor_start.setEnabled(True)
        QMessageBox.critical(self.ui, "电机控制错误", error_msg)

    def update_motor_position(self, position_mm):
        """更新电机位置显示"""
        if hasattr(self.ui, 'lcd_motor_pos'):
            # 格式化显示，保留6位小数
            formatted_position = f"{position_mm:.6f}"
            self.ui.lcd_motor_pos.display(formatted_position)

    def toggle_ni_connection(self):
        """连接或断开NI设备"""
        if not hasattr(self.ui, 'ptn_ni_connect'):
            return
            
        if self.device_connected:
            # 当前已连接，需要断开
            self.log_message("断开NI设备连接")
            self.disconnect_ni_device()
        else:
            # 连接设备
            self.log_message("连接NI设备")
            self.connect_ni_device()

    def connect_ni_device(self):
        """连接NI设备"""
        if not hasattr(self.ui, 'comboBox_ni_port') or not hasattr(self.ui, 'ptn_ni_connect'):
            return
            
        # 获取选中的设备
        device_name = self.ui.comboBox_ni_port.currentText()
        if not device_name:
            warning_msg = "请选择NI设备"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        # 获取采样参数
        try:
            if hasattr(self.ui, 'comboBox_ni_sample_rate') and hasattr(self.ui, 'comboBox_ni_sample_time'):
                sample_rate = int(self.ui.comboBox_ni_sample_rate.currentText())
                sample_time = float(self.ui.comboBox_ni_sample_time.currentText())
                self.log_message(f"采样参数 - 采样率: {sample_rate}Hz, 采样时间: {sample_time}s")
        except ValueError as e:
            warning_msg = f"采样参数设置错误: {str(e)}"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        self.device_connected = True
        self.ui.ptn_ni_connect.setText("断开")
        if hasattr(self.ui, 'label_status_ni'):
            self.ui.label_status_ni.setStyleSheet("background-color: green; border-radius: 10px; border: 1px solid gray;")
        self.log_message(f"NI设备 {device_name} 连接成功")

    def disconnect_ni_device(self):
        """断开NI设备"""
        if not hasattr(self.ui, 'ptn_ni_connect'):
            return
            
        # 如果正在采集中，先停止采样
        if self.sampling:
            self.log_message("停止采样后断开设备")
            self.stop_sampling()
            
        self.device_connected = False
        self.ui.ptn_ni_connect.setText("连接")
        if hasattr(self.ui, 'label_status_ni'):
            self.ui.label_status_ni.setStyleSheet("background-color: red; border-radius: 10px; border: 1px solid gray;")
        self.log_message("NI设备断开连接")

    def toggle_sampling(self):
        """开始或停止连续采样"""
        if not hasattr(self.ui, 'ptn_ni_loop_sample'):
            return
            
        if not self.device_connected:
            warning_msg = "请先连接NI设备"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        if self.sampling:
            # 停止采样
            self.log_message("停止连续采样")
            self.stop_sampling()
        else:
            # 开始连续采样
            self.log_message("开始连续采样")
            self.start_continuous_sampling()

    def start_continuous_sampling(self):
        """开始连续采样"""
        if not hasattr(self.ui, 'ptn_ni_loop_sample'):
            return
            
        # 如果有正在运行的线程，先停止
        if self.ni_thread and self.ni_thread.isRunning():
            self.log_message("停止当前线程后重新开始")
            self.stop_current_thread()
            
        # 获取最新的采样参数
        try:
            if hasattr(self.ui, 'comboBox_ni_sample_rate') and hasattr(self.ui, 'comboBox_ni_sample_time'):
                sample_rate = int(self.ui.comboBox_ni_sample_rate.currentText())
                sample_time = float(self.ui.comboBox_ni_sample_time.currentText())
                self.log_message(f"连续采样参数 - 采样率: {sample_rate}Hz, 采样时间: {sample_time}s")
        except ValueError as e:
            warning_msg = f"采样参数设置错误: {str(e)}"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        # 创建新的连续采样器和线程
        if hasattr(self.ui, 'comboBox_ni_port'):
            device_name = self.ui.comboBox_ni_port.currentText()
            self.ni_collector = NIDataCollector(device_name, sample_rate, sample_time, continuous=True)
            self.ni_collector.data_ready.connect(self.update_spectrum)
            self.ni_collector.error_occurred.connect(self.on_ni_error)
            self.ni_collector.log_message.connect(self.log_message)
            self.ni_collector.finished.connect(self.on_continuous_finished)
            
            self.ni_thread = NIThread(self.ni_collector)
            self.ni_thread.start()
                
            self.sampling = True

            #self.ui.ptn_ni_loop_sample.setText("停止采集")
            self.ui.ptn_ni_stop_sample.setEnabled(True)
            self.ui.ptn_ni_loop_sample.setEnabled(False)
            self.ui.ptn_ni_single_sample.setEnabled(False)
            if hasattr(self.ui, 'label_status_ni'):
                self.ui.label_status_ni.setStyleSheet("background-color: blue; border-radius: 10px; border: 1px solid gray;")
            self.log_message("连续采集线程已启动")

    def single_sample(self):
        """单次采样 - 每次点击都会触发一次新的采集"""
        if not hasattr(self.ui, 'ptn_ni_single_sample'):
            return
            
        self.log_message("执行单次采样")
        
        if not self.device_connected:
            warning_msg = "请先连接NI设备"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        # 如果正在连续采样，先停止
        if self.sampling:
            self.log_message("停止连续采样以执行单次采样")
            self.stop_sampling()
            
        # 获取采样参数
        try:
            if hasattr(self.ui, 'comboBox_ni_sample_rate') and hasattr(self.ui, 'comboBox_ni_sample_time'):
                sample_rate = int(self.ui.comboBox_ni_sample_rate.currentText())
                sample_time = float(self.ui.comboBox_ni_sample_time.currentText())
                self.log_message(f"单次采样参数 - 采样率: {sample_rate}Hz, 采样时间: {sample_time}s")
        except ValueError as e:
            warning_msg = f"采样参数设置错误: {str(e)}"
            QMessageBox.warning(self.ui, "警告", warning_msg)
            self.log_message(warning_msg)
            return
            
        # 创建单次采样器和线程
        if hasattr(self.ui, 'comboBox_ni_port'):
            device_name = self.ui.comboBox_ni_port.currentText()
            collector = NIDataCollector(device_name, sample_rate, sample_time, continuous=False)
            collector.data_ready.connect(self.update_spectrum)
            collector.error_occurred.connect(self.on_ni_error)
            collector.log_message.connect(self.log_message)
            
            thread = NIThread(collector)
            thread.start()
            # 保持线程引用直到完成
            thread.finished.connect(lambda: self.on_single_finished(thread))
            self.log_message("单次采样线程已启动")

    def on_single_finished(self, thread):
        """单次采样完成回调"""
        self.log_message("单次采样线程已完成")
        thread.deleteLater()

    def on_continuous_finished(self):
        """连续采样完成回调"""
        if not hasattr(self.ui, 'ptn_ni_loop_sample'):
            return
            
        self.sampling = False
        self.ui.ptn_ni_stop_sample.setEnabled(False)
        self.ui.ptn_ni_single_sample.setEnabled(True)
        self.ui.ptn_ni_loop_sample.setEnabled(True)
        if hasattr(self.ui, 'label_status_ni'):
            self.ui.label_status_ni.setStyleSheet("background-color: green; border-radius: 10px; border: 1px solid gray;")
        self.log_message("连续采样已停止")

    def stop_current_thread(self):
        """停止当前线程"""
        if self.ni_collector:
            self.ni_collector.stop()
        if self.ni_thread and self.ni_thread.isRunning():
            self.ni_thread.quit()
            self.ni_thread.wait()

    def stop_sampling(self):
        """停止采样"""
        if not hasattr(self.ui, 'ptn_ni_loop_sample'):
            return
            
        self.log_message("请求停止采样")
        self.stop_current_thread()
        self.sampling = False
        self.ui.ptn_ni_single_sample.setEnabled(True)
        self.ui.ptn_ni_loop_sample.setEnabled(True)
        if hasattr(self.ui, 'label_status_ni'):
            self.ui.label_status_ni.setStyleSheet("background-color: green; border-radius: 10px; border: 1px solid gray;")
        self.log_message("采样已停止")

    def set_ni_parameters(self):
        """设置NI采样参数"""
        if not hasattr(self.ui, 'ptn_ni_set'):
            return
            
        self.log_message("采样参数已设置")
        QMessageBox.information(self.ui, "成功", "参数设置成功")

    def apply_filters(self, data, sample_rate):
        """应用必要的滤波器处理振动信号"""
        try:
            # 1. 高通滤波器 - 去除直流分量和低频噪声
            # 截止频率设为1Hz，去除直流分量
            nyquist = sample_rate / 2
            highpass_cutoff = 1.0
            if highpass_cutoff < nyquist:
                sos_highpass = signal.butter(4, highpass_cutoff/nyquist, btype='high', output='sos')
                data = signal.sosfilt(sos_highpass, data)
                self.log_message(f"应用高通滤波器，截止频率: {highpass_cutoff} Hz")
            
            # 2. 低通滤波器 - 抗混叠滤波
            # 截止频率设为采样率的40%（根据奈奎斯特定理）
            lowpass_cutoff = min(nyquist * 0.4, 20000)  # 最大不超过20kHz
            if lowpass_cutoff < nyquist:
                sos_lowpass = signal.butter(4, lowpass_cutoff/nyquist, btype='low', output='sos')
                data = signal.sosfilt(sos_lowpass, data)
                self.log_message(f"应用低通滤波器，截止频率: {lowpass_cutoff} Hz")
            
            # 3. 带通滤波器（可选）- 如果关注特定频段
            # 示例：关注10Hz到1000Hz的振动信号
            bandpass_low = 10.0
            bandpass_high = min(1000.0, nyquist * 0.4)
            if bandpass_low < bandpass_high and bandpass_high < nyquist:
                sos_bandpass = signal.butter(4, [bandpass_low/nyquist, bandpass_high/nyquist], btype='band', output='sos')
                data = signal.sosfilt(sos_bandpass, data)
                self.log_message(f"应用带通滤波器，频率范围: {bandpass_low}-{bandpass_high} Hz")
            
            return data
            
        except Exception as e:
            self.log_message(f"滤波器应用错误: {str(e)}")
            return data  # 出错时返回原始数据

    def update_spectrum(self, data):
        """更新频谱图"""
        try:
            self.log_message(f"更新频谱图，数据点数: {len(data)}")
            
            # 获取采样率
            sample_rate = 10000  # 默认值
            try:
                if hasattr(self.ui, 'comboBox_ni_sample_rate'):
                    sample_rate = int(self.ui.comboBox_ni_sample_rate.currentText())

            except:
                pass
            
            # 应用滤波器处理振动信号
            filtered_data = self.apply_filters(data, sample_rate)
            
            # 清空之前的图形
            self.ax.clear()
            
            # 计算FFT
            fft_data = np.fft.fft(filtered_data)
            magnitude = np.abs(fft_data)[:len(fft_data)//2]  # 取正频率部分
            freqs = np.fft.fftfreq(len(filtered_data), 1/sample_rate)[:len(fft_data)//2]
            
            # 绘制频谱图
            self.ax.plot(freqs, magnitude, color='blue')
            self.ax.set_title("Vibration Spectrum")
            self.ax.set_xlabel("Frequency (Hz)")
            self.ax.set_ylabel("Amplitude")
            
            # 限制显示范围为0到采样率的一半
            self.ax.set_xlim([0, sample_rate/2])
            
            # 找出振幅最高的前三个频率
            if len(magnitude) > 0:
                # 获取排序后的索引
                sorted_indices = np.argsort(magnitude)[::-1]  # 降序排列
                top3_indices = sorted_indices[:3]
                base_x_text=10
                base_y_text=10
                # 标注前三个最高振幅的频率
                for i, idx in enumerate(top3_indices):
                    if idx < len(freqs):
                        freq = freqs[idx]
                        amp = magnitude[idx]
                        text_x=base_x_text+i*40
                        text_y=base_y_text
                        # 在图上标注
                        self.ax.annotate(f'{freq:.1f} Hz', 
                                        xy=(freq, amp), 
                                        xytext=(text_x, text_y), 
                                        textcoords='offset points',
                                        bbox=dict(boxstyle='round,pad=0.3', facecolor='yellow', alpha=0.7),
                                        arrowprops=dict(arrowstyle='->', connectionstyle='arc3,rad=0'),
                                        fontsize=8)
            
            # 刷新画布
            self.canvas.draw()
            self.log_message("频谱图更新完成")
                
        except Exception as e:
            error_msg = f"频谱更新错误: {str(e)}\n{traceback.format_exc()}"
            self.log_message(error_msg)
            print(error_msg)

    def on_motor_connection_changed(self, connected):
        """处理电机连接状态变化"""
        if not hasattr(self.ui, 'ptn_motor_connect'):
            return
            
        self.motor_connected = connected
        if connected:
            self.ui.ptn_motor_connect.setText("断开")
            if hasattr(self.ui, 'label_status_motor'):
                self.ui.label_status_motor.setStyleSheet("background-color: yellow; border-radius: 10px; border: 1px solid gray;")
            self.log_message("电机控制器连接成功")
        else:
            self.ui.ptn_motor_connect.setText("连接")
            if hasattr(self.ui, 'label_status_motor'):
                self.ui.label_status_motor.setStyleSheet("background-color: red; border-radius: 10px; border: 1px solid gray;")
            self.log_message("电机控制器连接失败")

    def on_motor_error(self, error_msg):
        """处理电机错误信息"""
        if not hasattr(self.ui, 'ptn_motor_connect') or not hasattr(self.ui, 'ptn_motor_en'):
            return
            
        self.log_message(error_msg)
        QMessageBox.critical(self.ui, "电机错误", error_msg)

    def on_ni_error(self, error_msg):
        """处理NI设备错误信息"""
        self.log_message(error_msg)
        QMessageBox.critical(self.ui, "NI设备错误", error_msg)

if __name__ == "__main__":
    app = QApplication(sys.argv)
    stats = Stats()
    stats.ui.show()
    sys.exit(app.exec())