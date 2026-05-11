import serial
import time


class Servo():
    def __init__(self, port='/dev/ttyUSB0', baudrate=115200, num_joints=7):
        self.port = port
        self.num_joints = num_joints
        self.baudrate = baudrate
        self.ser = serial.Serial(self.port, self.baudrate, timeout=0.5)
        print(f"✅ 成功连接舵机控制板 (端口: {self.port})")
        self.servo_init()

    def servo_init(self):
        print("⚙️ 正在初始化机械臂...")
        self.torque_off()

    def send_command(self, command: str, expect_response: bool = True, timeout: float = 0.05) -> str:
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
        """关闭扭矩，可手动掰动"""
        for id in range(self.num_joints):
            command = f"#{id:03d}PULM!"
            self.send_command(command)
        print("✅ 机械臂已失能，你可以自由掰动了！")
        time.sleep(1)

    def read_position(self, servo_id):
        command = f"#{servo_id:03d}PRAD!"
        response = self.send_command(command)
        return response

    def read_all_angles(self):
        """读取所有舵机当前角度"""
        servo_angle = []
        for servo_id in range(self.num_joints):
            response = self.read_position(servo_id)
            if response and 'P' in response and response.endswith('!'):
                try:
                    pos_str = response.split('P')[1].replace('!', '')
                    angle = int(pos_str)
                    servo_angle.append(angle)
                except ValueError:
                    servo_angle.append(None)
            else:
                servo_angle.append(None)
        return servo_angle


if __name__ == "__main__":
    # ========== 【配置】 ==========
    refresh_interval = 0.1  # 刷新间隔（秒），0.1=每100ms刷新一次

    # ========== 【初始化】 ==========
    print("🚀 准备实时显示机械臂角度...")
    servo = Servo(port='/dev/ttyUSB0', num_joints=7)

    print(f"\n📊 开始实时显示！")
    print(f"   刷新间隔: {refresh_interval}秒")
    print("   按 Ctrl+C 停止\n")
    print("-" * 80)
    print(f"{'关节1':<8} {'关节2':<8} {'关节3':<8} {'关节4':<8} {'关节5':<8} {'关节6':<8} {'关节7':<8}")
    print("-" * 80)

    try:
        while True:
            # 读取当前所有角度
            angles = servo.read_all_angles()

            # 格式化打印（同一行刷新）
            print(
                f"\r{angles[0]:<8} {angles[1]:<8} {angles[2]:<8} {angles[3]:<8} {angles[4]:<8} {angles[5]:<8} {angles[6]:<8}",
                end='')

            # 等待下一次刷新
            time.sleep(refresh_interval)

    except KeyboardInterrupt:
        print(f"\n\n🛑 程序已停止")
