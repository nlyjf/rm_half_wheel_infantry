import serial
import struct
import time
import sys
import re

# --- 配置参数 ---
TARGET_FILE = "application/chassis/chassis.c"
DEFAULT_COM_PORT = "CO13"  # 默认串口号，根据实际情况修改或通过命令行参数传入
BAUD_RATE = 115200

def modify_pid_params(target_name, kp, ki, kd):
    """用正则表达式修改 C 代码中的 PID 参数，用于最后保存最佳参数"""
    with open(TARGET_FILE, "r", encoding="utf-8") as f:
        content = f.read()

    # 根据 target_name 决定匹配模式
    if "chassis_" in target_name:
        pattern = fr"({target_name}\s*=\s*{{)([^}}]+)(}})"
    else:
        pattern = fr"({target_name}\s*=\s*{{(?:(?!\}};)[\s\S])*?\.current_PID\s*=\s*{{)([^}}]+)(}})"

    def replace_struct_body(match):
        prefix = match.group(1)
        body = match.group(2)
        suffix = match.group(3)

        body = re.sub(r'(\.Kp\s*=\s*)[\d\.]+', fr'\g<1>{kp}', body)
        body = re.sub(r'(\.Ki\s*=\s*)[\d\.]+', fr'\g<1>{ki}', body)
        body = re.sub(r'(\.Kd\s*=\s*)[\d\.]+', fr'\g<1>{kd}', body)

        return prefix + body + suffix

    if re.search(pattern, content):
        content = re.sub(pattern, replace_struct_body, content, flags=re.DOTALL)
        with open(TARGET_FILE, "w", encoding="utf-8") as f:
            f.write(content)
        print(f"[*] 已将最佳参数 Kp={kp}, Ki={ki}, Kd={kd} 保存至 {TARGET_FILE}")
    else:
        print(f"[!] 找不到目标 {target_name} 的有效 PID 初始化结构，无法保存文件。")

def send_vofa_cmd(ser, kp, ki, kd, axis_id):
    """通过串口发送 VOFA+ JustFloat 格式的 PID 参数和轴索引"""
    # 按照 [kp, ki, kd, axis_id] 的顺序打包为 float (小端)
    data = struct.pack('<4f', kp, ki, kd, float(axis_id))
    # 添加 VOFA+ JustFloat 协议尾部
    tail = bytes([0x00, 0x00, 0x80, 0x7F])
    ser.write(data + tail)
    ser.flush()

def wait_for_score_via_serial(ser, timeout=30.0):
    """
    通过串口读取下位机回传的测试分数。
    假设下位机回传格式为: [ref, measure, tune_score, tune_finished] + tail
    """
    start_time = time.time()
    buffer = bytearray()
    tail_pattern = bytes([0x00, 0x00, 0x80, 0x7F])

    # 每次开始等待前，清空之前的输入缓存，防止读到上一次测试残留的数据
    ser.reset_input_buffer()

    # 增加状态机：首先必须看到下位机发来的 tune_finished == 0，说明下位机已经正确响应了新参数的清理动作
    saw_reset = False

    while time.time() - start_time < timeout:
        if ser.in_waiting > 0:
            buffer.extend(ser.read(ser.in_waiting))

            # 查找帧尾
            tail_idx = buffer.find(tail_pattern)
            while tail_idx != -1:
                # 提取一帧数据
                frame = buffer[:tail_idx]
                # 移除已处理的数据和帧尾
                buffer = buffer[tail_idx + 4:]

                # 检查帧长度，假设下位机发送了至少 4 个 float (16 字节)
                # 分别是：0: ref, 1: measure, 2: tune_score, 3: tune_finished
                if len(frame) >= 16:
                    # 避免越界提取，只取最后的 16 字节 (防止有粘包)
                    frame_to_parse = frame[-16:]
                    floats = struct.unpack('<4f', frame_to_parse)

                    # 索引3是 tune_finished 标志位 (根据之前的假设/约定)
                    tune_finished = floats[3]

                    if not saw_reset:
                        if tune_finished < 0.5: # 认为是 0
                            saw_reset = True
                            print("  [>] 下位机已确认新参数并重置状态，开始阶跃测试...")
                    else:
                        if tune_finished >= 1.0:
                            tune_score = floats[2]
                            # 收到了成功标志，稍微多清空一下可能残留在缓存里的相同帧
                            ser.reset_input_buffer()
                            return tune_score

                # 继续查找下一帧
                tail_idx = buffer.find(tail_pattern)

        time.sleep(0.01)

    print("[!] 等待串口超时，未收到测试完成信号。可能是底盘没停稳超过了超时时间。")
    return float('inf')

def main():
    target_name = "chassis_vz_pid_config"
    com_port = DEFAULT_COM_PORT

    # 解析命令行参数 (可以传入 target_name 和 COM 端口)
    if len(sys.argv) > 1:
        target_name = sys.argv[1]
    if len(sys.argv) > 2:
        com_port = sys.argv[2]

    # 根据 target_name 判断当前在调哪个轴: 0: vx, 1: vy, 2: wz
    axis_id = 2
    if "vx" in target_name:
        axis_id = 0
    elif "vy" in target_name:
        axis_id = 1

    # 简单的网格搜索示例，你可以根据需要调整范围
    kp_list = [13.0, 14.0, 15.0, 16.0, 17.0, 18.0, 19.0, 20.0]
    ki_list = [0.0,]
    kd_list = [0.01, 0.02, 0.03, 0.04, 0.05]

    best_score = float('inf')
    best_params = None
    tested_params = []

    print(f"=== 开始基于串口 (VOFA+) 的全自动 PID 调参 ===")
    print(f"[*] 目标配置: {target_name} (Axis ID: {axis_id})")
    print(f"[*] 串口: {com_port} @ {BAUD_RATE}")

    try:
        ser = serial.Serial(com_port, BAUD_RATE, timeout=0.1)
    except Exception as e:
        print(f"[!] 无法打开串口 {com_port}: {e}")
        print("请检查串口号是否正确，或是否被其他程序（如 VOFA+ 上位机）占用。")
        return

    try:
        # 给一点时间让单片机和串口就绪
        time.sleep(1)

        for kp in kp_list:
            for ki in ki_list:
                for kd in kd_list:
                    print(f"\n[*] 正在发送参数测试: Kp={kp}, Ki={ki}, Kd={kd}")
                    # 发送参数及轴信息，下位机会自动清空历史数据并开始新一轮测试
                    send_vofa_cmd(ser, kp, ki, kd, axis_id)

                    # 等待测试完成并获取得分
                    print("[*] 等待下位机执行阶跃测试并返回评分...")
                    # 增加超时时间到 20 秒，因为底盘刹车和静止可能需要较长时间
                    score = wait_for_score_via_serial(ser, timeout=20.0)

                    # 发送完一次后，等待一小段时间，确保下位机完全处理完毕当前状态并重置
                    time.sleep(0.5)

                    print(f"[+] 当前参数评分: {score}")
                    tested_params.append({'kp': kp, 'ki': ki, 'kd': kd, 'score': score})

                    if score < best_score:
                        best_score = score
                        best_params = (kp, ki, kd)

    except KeyboardInterrupt:
        print("\n[!] 接收到手动中断信号 (KeyboardInterrupt)，正在停止调参过程...")
    finally:
        ser.close()

        print("\n=== 调参总结 ===")
        if tested_params:
            print("已尝试过的所有参数组:")
            for p in tested_params:
                print(f"  Kp={p['kp']}, Ki={p['ki']}, Kd={p['kd']} -> 得分: {p['score']}")
        else:
            print("尚未完成任何参数组的尝试。")

        if best_params:
            print(f"\n目前最佳参数: Kp={best_params[0]}, Ki={best_params[1]}, Kd={best_params[2]}, 得分: {best_score}")
            # 将最佳参数写回 C 文件持久化保存
            modify_pid_params(target_name, *best_params)
        else:
            print("\n调参未能找到有效参数。")

if __name__ == "__main__":
    main()