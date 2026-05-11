import serial
import time
import numpy as np
from queue import Queue, Empty
import threading


class Servo():
    def __init__(self, port='/dev/ttyUSB0', baudrate=115200, num_joints=7, in_min=[500] * 7, in_max=[2500] * 7):
        self.port = port
        self.num_joints = num_joints
        self.baudrate = baudrate
        # 打开串口连接
        self.ser = serial.Serial(self.port, self.baudrate, timeout=0.5)
        print(f"✅ 成功连接舵机控制板 (端口: {self.port})")

        # 多线程自动读取相关配置
        self.current_angles = [None] * self.num_joints
        self.angle_lock = threading.Lock()
        self._is_reading = False
        self._read_thread = None

        # ========== 【适配你的舵机参数】500-2500全范围 ==========
        self.in_min = in_min  # 输入最小值：统一500
        self.in_max = in_max  # 输入最大值：统一2500
        # 输出范围和输入一致，直接用500-2500控制舵机
        self.out_min = [500, 500, 500, 500, 500, 1500, 1000]
        self.out_max = [2500, 2500, 2500, 2500, 2500, 1500, 1550]

        # 初始化机械臂+读取舵机信息
        self.servo_init()
        self.read_version()

    def servo_init(self):
        print("⚙️ 正在初始化机械臂...")
        self.torque_off()

    def id_set(self, old_id, new_id):
        """修改舵机ID（修改时总线上只能接这一个舵机）"""
        command = f"#{old_id:03d}PID{new_id:03d}!"
        response = self.send_command(command)
        print(f"修改 ID: {old_id} -> {new_id}, 返回值: {response}")

    def id_read(self, id):
        command = f"#{id:03d}PID!"
        response = self.send_command(command)
        print(response)

    def read_version(self):
        """读取所有舵机ID/版本信息"""
        version = []
        for i in range(self.num_joints):
            command = f"#{i:03d}PID!"
            version.append(self.send_command(command))
            time.sleep(0.2)
        print(f"舵机信息读取完成\33[92m{version}\33[0m")

    def send_command(self, command: str, expect_response: bool = True, timeout: float = 0.05) -> str:
        """串口指令发送核心函数"""
        self.ser.reset_input_buffer()
        self.ser.write(command.encode('ascii'))
        self.ser.flush()

        if not expect_response:
            return ""

        start_time = time.time()
        response = b""
        while (time.time() - start_time) < timeout:
            if self.ser.in_waiting > 0:
                response += self.ser.read(self.ser.in_waiting)
                if b'!' in response:
                    break
            time.sleep(0.001)
        return response.decode('ascii', errors='ignore')

    def torque_off(self):
        """关闭扭矩（失能，可手动掰动舵机）"""
        for id in range(self.num_joints):
            command = f"#{id:03d}PULM!"
            self.send_command(command)
        print("机械臂已失能")
        time.sleep(1)

    def torque_on(self):
        """开启扭矩（使能，舵机锁定可控制）"""
        for id in range(self.num_joints):
            command = f"#{id:03d}PULR!"
            self.send_command(command)
        print("机械臂已使能")
        time.sleep(1)

    def zero_set(self):
        """设置当前位置为零点"""
        for id in range(self.num_joints):
            command = f"#{id:03d}PSCK!"
            res = self.send_command(command)
            print(res)

    def reset(self):
        """恢复舵机出厂设置"""
        for id in range(self.num_joints):
            self.send_command(f"#{id:03d}PCLE!")
        print("✅ 已恢复出厂设置")

    def read_position(self, servo_id):
        """读取单个舵机当前位置"""
        command = f"#{servo_id:03d}PRAD!"
        response = self.send_command(command)
        return response

    def read_all_angles(self):
        """读取所有舵机当前角度，返回列表"""
        servo_angle = []
        for servo_id in range(self.num_joints):
            response = self.read_position(servo_id)
            if response and 'P' in response and response.endswith('!'):
                try:
                    pos_str = response.split('P')[1].replace('!', '')
                    angle = int(pos_str)
                    servo_angle.append(angle)
                except ValueError:
                    print(f"⚠️ 解析舵机 {servo_id} 的数据失败: {response}")
                    servo_angle.append(None)
            else:
                print(f"❌ 舵机 {servo_id} 无响应或返回格式错误")
                servo_angle.append(None)
        return servo_angle

    def control_all_angles(self, servo_angles, duration=1000):
        """批量控制所有舵机到目标角度"""
        for index, angle in enumerate(servo_angles):
            command = f"#{index:03d}P{int(angle):04d}T{duration}!"
            self.send_command(command, expect_response=False)

    def map_angle_piper(self, val):
        """角度线性映射+限幅，防止超范围"""
        val = np.array(val)
        in_min, in_max = np.array(self.in_min), np.array(self.in_max)
        out_min, out_max = np.array(self.out_min), np.array(self.out_max)

        raw_val = (val - in_min) * (out_max - out_min) / (in_max - in_min)
        raw_val += out_min

        lower = np.minimum(out_min, out_max)
        upper = np.maximum(out_min, out_max)
        safe_val = np.clip(raw_val, lower, upper).astype(int)
        return safe_val.tolist()

    def start_auto_read(self, interval=0.01):
        """开启后台自动读取角度线程"""
        if self._read_thread is not None and self._read_thread.is_alive():
            print(f"⚠️ 端口 {self.port} 的读取线程已在运行")
            return
        self._is_reading = True
        self._read_thread = threading.Thread(target=self._auto_read_loop, args=(interval,), daemon=True)
        self._read_thread.start()
        print(f"🚀 已开启后台自动读取线程 (端口: {self.port})")

    def _auto_read_loop(self, interval):
        """后台读取循环"""
        while self._is_reading:
            angles = self.read_all_angles()
            with self.angle_lock:
                self.current_angles = angles
            time.sleep(interval)

    def get_latest_angles(self):
        """获取最新角度（无阻塞）"""
        with self.angle_lock:
            return list(self.current_angles)

    def stop_auto_read(self):
        """停止后台读取线程"""
        self._is_reading = False
        if self._read_thread is not None:
            self._read_thread.join()
            print(f"🛑 已停止后台读取线程 (端口: {self.port})")


if __name__ == "__main__":
    # ========== 【核心控制逻辑】连续执行四个动作 ==========
    # 初始化机械臂
    servo = Servo(port='/dev/ttyUSB0', num_joints=7)

    # 1. 必须先使能舵机
    servo.torque_on()

    # ========== 【定义四个动作】每个动作是7个舵机的目标角度 ==========
    # 注意：角度要符合你在 __init__ 里设置的 out_min/out_max 限制
    action_0 = [1500, 1500, 1500, 1500, 1600, 1500, 1550]  # 动作1：初始姿态
    action_1 = [1521, 1736, 1671, 1524, 1717, 1524, 1000]  # 动作1：初始姿态
    action_2 = [1519, 2001, 1779, 1523, 1714, 1524, 1001]  # 动作2：第1、2舵机动
    action_3 = [1519, 2001, 1779, 1523, 1714, 1524, 1461]  # 动作3：第3、4舵机动
    action_4 = [2168, 1810, 1713, 1530, 1718, 1518, 1461]  # 动作4：第5、7舵机动
    action_5 = [2168, 2025, 1718, 1529, 1715, 1519, 1015]  # 动作4：第5、7舵机动
    action_6 = [1500, 1500, 1500, 1500, 1600, 1500, 1550]  # 动作4：第5、7舵机动
    # 把四个动作放进列表，形成动作序列
    action_sequence = [action_0, action_1, action_2, action_3, action_4, action_5, action_6]

    # 每个动作的执行时间（毫秒），数值越大越慢
    move_duration = 1000
    # 每个动作完成后停留的时间（秒）
    stay_time = 1.0

    print("🚀 开始循环执行四个动作...")
    print("按 Ctrl+C 可以停止程序")

    try:
        # 无限循环执行动作序列
        while True:
            for i, action in enumerate(action_sequence):
                print(f"▶️ 执行动作 {i + 1}/{len(action_sequence)}: {action}")

                # 发送控制指令
                servo.control_all_angles(action, duration=move_duration)

                # 等待舵机运动完成 + 停留
                time.sleep(move_duration / 1000 + stay_time)

    except KeyboardInterrupt:
        print("\n🛑 程序已停止")
        # 停止时失能舵机，方便手动调整
        servo.torque_off()
