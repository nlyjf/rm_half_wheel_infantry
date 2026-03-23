import serial
import struct
import time
import sys
import re

# --- 配置参数 ---
TARGET_FILE = "application/chassis/chassis.c"
DEFAULT_COM_PORT = "COM3"
BAUD_RATE = 115200

def modify_steer_pid_params(target_name, kp, ki, kd):
    """用正则表达式修改 C 代码中的舵向电机 PID 参数"""
    with open(TARGET_FILE, "r", encoding="utf-8") as f:
        content = f.read()

    # 寻找 motor_steer_config 初始化块
    # 根据 target_name (angle_PID, speed_PID, current_PID) 替换里面的值

    # 构造匹配对应PID结构体开始到结束的正则
    pattern = fr'(motor_steer_config\s*=\s*\{{.*?\.{target_name}\s*=\s*\{{)([^}}]+)(\}})'

    def replace_struct_body(match):
        prefix = match.group(1)
        body = match.group(2)
        suffix = match.group(3)

        body = re.sub(r'(\.Kp\s*=\s*)[\d\.]+', fr'\g<1>{kp}', body)
        body = re.sub(r'(\.Ki\s*=\s*)[\d\.]+', fr'\g<1>{ki}', body)
        body = re.sub(r'(\.Kd\s*=\s*)[\d\.]+', fr'\g<1>{kd}', body)

        return prefix + body + suffix

    if re.search(pattern, content, flags=re.DOTALL):
        content = re.sub(pattern, replace_struct_body, content, flags=re.DOTALL)
        with open(TARGET_FILE, "w", encoding="utf-8") as f:
            f.write(content)
        print(f"[*] 已将最佳舵向 {target_name} 参数 Kp={kp}, Ki={ki}, Kd={kd} 保存至 {TARGET_FILE}")
    else:
        print(f"[!] 找不到目标 {target_name} 的有效 PID 初始化结构，无法保存文件。")

def send_vofa_cmd_steer(ser, kp, ki, kd, axis_id):
    """通过串口发送 VOFA+ JustFloat 格式，模式为 2.0 (舵向电机PID调参)"""
    # [kp, ki, kd, axis_id, mode=2.0]
    data = struct.pack('<5f', kp, ki, kd, float(axis_id), 2.0)
    tail = bytes([0x00, 0x00, 0x80, 0x7F])
    ser.write(data + tail)
    ser.flush()

def wait_for_score_via_serial(ser, timeout=30.0):
    start_time = time.time()
    buffer = bytearray()
    tail_pattern = bytes([0x00, 0x00, 0x80, 0x7F])

    ser.reset_input_buffer()
    saw_reset = False

    while time.time() - start_time < timeout:
        if ser.in_waiting > 0:
            buffer.extend(ser.read(ser.in_waiting))

            tail_idx = buffer.find(tail_pattern)
            while tail_idx != -1:
                frame = buffer[:tail_idx]
                buffer = buffer[tail_idx + 4:]

                if len(frame) >= 16:
                    frame_to_parse = frame[-16:]
                    floats = struct.unpack('<4f', frame_to_parse)
                    tune_finished = floats[3]

                    if not saw_reset:
                        if tune_finished < 0.5:
                            saw_reset = True
                    else:
                        if tune_finished >= 1.0:
                            tune_score = floats[2]
                            ser.reset_input_buffer()
                            return tune_score

                tail_idx = buffer.find(tail_pattern)

        time.sleep(0.01)

    print("[!] 等待串口超时，未收到测试完成信号。可能是电机没停稳超过了超时时间。")
    return float('inf')

def main():
    # 默认调角速度环
    target_name = "speed_PID"
    com_port = DEFAULT_COM_PORT

    if len(sys.argv) > 1:
        target_name = sys.argv[1]
    if len(sys.argv) > 2:
        com_port = sys.argv[2]

    # 根据传入参数决定 axis_id (3: angle_PID, 4: speed_PID, 5: current_PID)
    axis_id = 4
    if "angle" in target_name:
        axis_id = 3
    elif "speed" in target_name:
        axis_id = 4
    elif "current" in target_name:
        axis_id = 5

    # 简单的网格搜索示例，你可以根据不同的环调整范围
    if axis_id == 3: # 角度环 (一般只用P)
        kp_list = [65.0, 70.0, 75.0]
        ki_list = [0.0]
        kd_list = [0.0]
    elif axis_id == 4: # 速度环 (PI)
        kp_list = [4.0,4.5,5.0,5.5,6.0]
        ki_list = [0.5, 1.0, 1.5]
        kd_list = [0.0]
    elif axis_id == 5: # 电流环 (PI)
        kp_list = [1.5,1.6,1.7, 1.8,1.9,2.0, 2.1]
        ki_list = [0.0,0.1,0.2,0.3,0.4,0.5]
        kd_list = [0.0]

    best_score = float('inf')
    best_params = None
    tested_params = []

    print(f"=== 开始基于串口 (VOFA+) 的 舵向电机 {target_name} 自动调参 ===")
    print(f"[*] 目标配置: {target_name} (Axis ID: {axis_id})")
    print(f"[*] 串口: {com_port} @ {BAUD_RATE}")

    try:
        ser = serial.Serial(com_port, BAUD_RATE, timeout=0.1)
    except Exception as e:
        print(f"[!] 无法打开串口 {com_port}: {e}")
        return

    try:
        time.sleep(1)

        for kp in kp_list:
            for ki in ki_list:
                for kd in kd_list:
                    print(f"\n[*] 正在发送参数测试: Kp={kp}, Ki={ki}, Kd={kd}")
                    send_vofa_cmd_steer(ser, kp, ki, kd, axis_id)

                    print("[*] 等待下位机执行阶跃测试并返回评分...")
                    score = wait_for_score_via_serial(ser, timeout=20.0)

                    time.sleep(0.5)

                    print(f"[+] 当前参数评分: {score}")
                    tested_params.append({'kp': kp, 'ki': ki, 'kd': kd, 'score': score})

                    if score < best_score:
                        best_score = score
                        best_params = (kp, ki, kd)

    except KeyboardInterrupt:
        print("\n[!] 收到中断信号...")
    finally:
        ser.close()

        print("\n=== 调参总结 ===")
        if tested_params:
            for p in tested_params:
                print(f"  Kp={p['kp']}, Ki={p['ki']}, Kd={p['kd']} -> 得分: {p['score']}")

        if best_params:
            print(f"\n目前最佳参数: Kp={best_params[0]}, Ki={best_params[1]}, Kd={best_params[2]}, 得分: {best_score}")
            modify_steer_pid_params(target_name, *best_params)
        else:
            print("\n调参未能找到有效参数。")

if __name__ == "__main__":
    main()