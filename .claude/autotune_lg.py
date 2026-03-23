import serial
import struct
import time
import sys
import re

TARGET_FILE = "application/chassis/chassis.c"
DEFAULT_COM_PORT = "COM3"
BAUD_RATE = 115200

def modify_lg_params(left_err, right_err):
    """用正则表达式修改 C 代码中的光电门参数，用于最后保存最佳参数"""
    with open(TARGET_FILE, "r", encoding="utf-8") as f:
        content = f.read()

    # 寻找匹配 light_gate_error 初始化结构的地方
    pattern = r'(static\s+float\s+light_gate_error\[2\]\[2\]\s*=\s*\{\s*)\{\s*[-.\d]+f\s*,\s*[-.\d]+f\s*\}\s*,\s*//[^\{\n]+\n\s*\{\s*[-.\d]+f\s*,\s*[-.\d]+f\s*\}\s*//[^\{\n]+'

    # 构建新的初始化块
    replacement = f'\\1{{{left_err}f, {left_err}f}}, // 左轮的两种误差 [left]\n    {{{right_err}f, {right_err}f}}  // 右轮的两种误差 [right]'

    if re.search(pattern, content):
        content = re.sub(pattern, replacement, content)
        with open(TARGET_FILE, "w", encoding="utf-8") as f:
            f.write(content)
        print(f"[*] 已将最佳光电门误差参数 Left={left_err}, Right={right_err} 保存至 {TARGET_FILE}")
    else:
        print("[!] 找不到 light_gate_error 结构进行替换，请手动修改。")

def send_vofa_cmd_lg(ser, left_err, right_err):
    """通过串口发送 VOFA+ JustFloat 格式，模式为1 (光电门调参)"""
    # 按照 [left_err, right_err, 0, 0, mode=1.0] 的顺序打包为 float (小端)
    data = struct.pack('<5f', left_err, right_err, 0.0, 0.0, 1.0)
    # 添加 VOFA+ JustFloat 协议尾部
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

    print("[!] 等待串口超时，未收到测试完成信号。")
    return float('inf')

def main():
    com_port = DEFAULT_COM_PORT
    if len(sys.argv) > 1:
        com_port = sys.argv[1]

    # 你确认的基准值，在此基础上进行微调
    base_left = -41.8
    base_right = -73.1

    # 生成搜索网格，范围 -2.0度 到 +2.0度，步长 0.5度
    delta_list = [-2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0]

    # 也可以用更粗的步长先搜索大范围： [-5.0, -2.5, 0.0, 2.5, 5.0]

    best_score = float('inf')
    best_params = None
    tested_params = []

    print(f"=== 开始基于串口 (VOFA+) 的全自动 光电门误差(Zero Error) 调参 ===")
    print(f"[*] 基准值: Left={base_left}, Right={base_right}")
    print(f"[*] 串口: {com_port} @ {BAUD_RATE}")

    try:
        ser = serial.Serial(com_port, BAUD_RATE, timeout=0.1)
    except Exception as e:
        print(f"[!] 无法打开串口 {com_port}: {e}")
        return

    try:
        time.sleep(1)

        for d_l in delta_list:
            for d_r in delta_list:
                l_err = round(base_left + d_l, 2)
                r_err = round(base_right + d_r, 2)

                print(f"\n[*] 测试光电门参数: Left={l_err}, Right={r_err}")
                send_vofa_cmd_lg(ser, l_err, r_err)

                # 等待底盘跑直线并返回直线偏航/功率得分
                print("[*] 等待下位机执行直线测试并返回偏航/功耗评分...")
                score = wait_for_score_via_serial(ser, timeout=20.0)

                time.sleep(0.5)

                print(f"[+] 当前参数评分: {score}")
                tested_params.append({'l': l_err, 'r': r_err, 'score': score})

                if score < best_score:
                    best_score = score
                    best_params = (l_err, r_err)

    except KeyboardInterrupt:
        print("\n[!] 收到中断信号...")
    finally:
        ser.close()

        print("\n=== 调参总结 ===")
        if best_params:
            print(f"\n目前最佳参数: Left={best_params[0]}, Right={best_params[1]}, 得分: {best_score}")
            modify_lg_params(*best_params)
        else:
            print("\n调参未能找到有效参数。")

if __name__ == "__main__":
    main()