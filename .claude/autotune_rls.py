import serial
import struct
import time
import sys
import re

TARGET_FILE = "application/chassis/Chassis_Power_Ctrl.c"
DEFAULT_COM_PORT = "COM13"
BAUD_RATE = 115200

def modify_rls_params(lamda, p_init):
    """用正则表达式修改 C 代码中的 RLS 参数，用于最后保存最佳参数"""
    with open(TARGET_FILE, "r", encoding="utf-8") as f:
        content = f.read()

    # 寻找 RLS_Init(&RLS_Power_Info, 4, 1, 0.9999f, 100.0f);
    pattern = r'(RLS_Init\(&RLS_Power_Info,\s*4,\s*1,\s*)([-.\d]+)(f?,\s*)([-.\d]+)(f?\);)'

    def replace_rls_init(match):
        prefix = match.group(1)
        suffix1 = match.group(3)
        suffix2 = match.group(5)

        return prefix + f"{lamda}" + suffix1 + f"{p_init}" + suffix2

    if re.search(pattern, content):
        content = re.sub(pattern, replace_rls_init, content)
        with open(TARGET_FILE, "w", encoding="utf-8") as f:
            f.write(content)
        print(f"[*] 已将最佳 RLS 参数 Lamda={lamda}, P_Init={p_init} 保存至 {TARGET_FILE}")
    else:
        print(f"[!] 找不到 RLS_Init 结构进行替换，请手动修改。")

def send_vofa_cmd_rls(ser, lamda, p_init):
    """通过串口发送 VOFA+ JustFloat 格式，模式为3 (RLS 调参)"""
    # 按照 [lamda, p_init, 0, 0, mode=3.0] 的顺序打包为 float (小端)
    data = struct.pack('<5f', lamda, p_init, 0.0, 0.0, 3.0)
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

    lamda_list = [0.99, 0.995, 0.999, 0.9995, 0.9999, 0.99995, 0.99999, 1.0]
    p_init_list = [10.0, 50.0, 100.0, 200.0, 500.0, 1000.0]

    best_score = float('inf')
    best_params = None
    tested_params = []

    print(f"=== 开始基于串口 (VOFA+) 的全自动 RLS 调参 ===")
    print(f"[*] 串口: {com_port} @ {BAUD_RATE}")

    try:
        ser = serial.Serial(com_port, BAUD_RATE, timeout=0.1)
    except Exception as e:
        print(f"[!] 无法打开串口 {com_port}: {e}")
        return

    try:
        time.sleep(1)

        for lamda in lamda_list:
            for p_init in p_init_list:
                print(f"\n[*] 测试 RLS 参数: Lamda={lamda}, P_Init={p_init}")
                send_vofa_cmd_rls(ser, lamda, p_init)

                print("[*] 等待下位机执行测试并返回评分 (要求机器人在旋转模式)...")
                score = wait_for_score_via_serial(ser, timeout=40.0)

                time.sleep(0.5)

                print(f"[+] 当前参数评分: {score}")
                tested_params.append({'lamda': lamda, 'p_init': p_init, 'score': score})

                if score < best_score:
                    best_score = score
                    best_params = (lamda, p_init)

    except KeyboardInterrupt:
        print("\n[!] 收到中断信号...")
    finally:
        ser.close()

        print("\n=== 调参总结 ===")
        if tested_params:
            print("已尝试过的参数组:")
            for p in tested_params:
                print(f"  Lamda={p['lamda']}, P_Init={p['p_init']} -> 得分: {p['score']}")
                
        if best_params:
            print(f"\n目前最佳参数: Lamda={best_params[0]}, P_Init={best_params[1]}, 得分: {best_score}")
            modify_rls_params(*best_params)
        else:
            print("\n调参未能找到有效参数。")

if __name__ == "__main__":
    main()
