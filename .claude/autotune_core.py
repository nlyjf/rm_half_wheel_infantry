import re
import subprocess
import time
import struct
import sys
import io
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf8', line_buffering=True)
from pyocd.core.helpers import ConnectHelper

# --- 配置参数 ---
TARGET_FILE = "application/chassis/chassis.c"
MAKE_BUILD_CMD = ["mingw32-make", "-j32"]
MAKE_FLASH_CMD = ["mingw32-make", "download_dap"]

# 你的 Makefile 编译输出的 ELF 文件路径 (请根据实际情况修改，通常在 build/ 目录下)
ELF_FILE_PATH = "build/basic_framework.elf"

def get_symbol_address(elf_path, symbol_name):
    try:
        # 这个保持获取输出，因为需要解析内容，但是如果发生异常我们会打印出来
        result = subprocess.run(["arm-none-eabi-nm", elf_path], capture_output=True, text=True, errors='replace')
        for line in result.stdout.splitlines():
            if symbol_name in line:
                parts = line.split()
                if len(parts) >= 3 and parts[2] == symbol_name:
                    return int(parts[0], 16)
        print(f"[!] 找不到符号 {symbol_name}")
        return None
    except Exception as e:
        print(f"[!] nm 命令执行失败: {e}")
        return None

def modify_pid_params(target_name, kp, ki, kd):
    """用正则表达式修改 C 代码中的 PID 参数"""
    with open(TARGET_FILE, "r", encoding="utf-8") as f:
        content = f.read()

    # 根据 target_name 决定匹配模式
    if "chassis_" in target_name:
        # 尝试匹配 chassis_vz_pid_config 等直接的 PID 配置块
        pattern = fr"({target_name}\s*=\s*{{)([^}}]+)(}})"
    else:
        # 限制 [\s\S]*? 不要跨越结构体的结束标志 "};"
        pattern = fr"({target_name}\s*=\s*{{(?:(?!\}};)[\s\S])*?\.current_PID\s*=\s*{{)([^}}]+)(}})"

    def replace_struct_body(match):
        prefix = match.group(1)
        body = match.group(2)
        suffix = match.group(3)

        # 替换结构体内的 .Kp = xxx, 等值，兼容行内注释
        body = re.sub(r'(\.Kp\s*=\s*)[\d\.]+', fr'\g<1>{kp}', body)
        body = re.sub(r'(\.Ki\s*=\s*)[\d\.]+', fr'\g<1>{ki}', body)
        body = re.sub(r'(\.Kd\s*=\s*)[\d\.]+', fr'\g<1>{kd}', body)

        return prefix + body + suffix

    if re.search(pattern, content):
        content = re.sub(pattern, replace_struct_body, content, flags=re.DOTALL)
    else:
        print(f"[!] 找不到目标 {target_name} 的有效 PID 初始化结构")

    with open(TARGET_FILE, "w", encoding="utf-8") as f:
        f.write(content)

def compile_and_flash():
    """编译并烧录"""
    print("[*] 正在编译...")
    # 取消 capture_output，允许它的输出直接打在屏幕上避免缓冲区阻塞
    build_res = subprocess.run(MAKE_BUILD_CMD)
    if build_res.returncode != 0:
        print("[!] 编译失败！")
        return False

    print("[*] 正在烧录...")
    flash_res = subprocess.run(MAKE_FLASH_CMD)
    if flash_res.returncode != 0:
        print("[!] 烧录失败！")
        return False

    return True

def read_float_from_memory(target, address):
    """从内存地址读取 32 位数据并转换为浮点数"""
    val_int = target.read32(address)
    # 将无符号整数转换为 IEEE 754 浮点数
    val_float = struct.unpack('f', struct.pack('I', val_int))[0]
    return val_float

def wait_for_score_via_swd():
    """通过 PWLink (DAPLink) 直接读取单片机内存获取分数"""
    print("[*] 准备连接 PWLink 获取内存地址...")

    try:
        # 1. 解析 ELF 文件获取变量在 RAM 中的绝对地址
        print("    [1] 正在通过 nm 解析 ELF 文件...")
        finished_flag_addr = get_symbol_address(ELF_FILE_PATH, "tune_finished")
        score_addr = get_symbol_address(ELF_FILE_PATH, "tune_score")

        if finished_flag_addr is None or score_addr is None:
            print("[!] 获取地址失败，跳过读取。")
            return float('inf')

        print(f"    [2] 地址已获取: tune_finished=0x{finished_flag_addr:X}, tune_score=0x{score_addr:X}")
        print("    [3] 正在连接 DAPLink...")

        # 2. 连接 DAPLink (使用 attach 模式，不暂停单片机运行)
        with ConnectHelper.session_with_chosen_probe(target_override="stm32f407ig", init_board=False, options={"connect_mode": "attach"}) as session:
            board = session.board
            target = board.target

            print("    [SWD] 已连接！正在等待测试完成标志位(最长等待 300 秒)...")
            timeout = 300  # 超时 300 秒 (5分钟)，等待IMU预热、找零和遥控器操作
            start_time = time.time()

            # 3. 轮询读取内存中的标志位
            last_print_time = start_time
            while time.time() - start_time < timeout:
                current_time = time.time()
                # 每隔10秒打印一次等待心跳，避免看起来像死机
                if current_time - last_print_time > 10:
                    print(f"    [SWD] 仍在等待... 已过 {int(current_time - start_time)} 秒")
                    last_print_time = current_time

                # 读取 8 位的标志位 (uint8_t)
                is_finished = target.read8(finished_flag_addr)

                if is_finished == 1:
                    # 4. 如果测试完成，读取 float 类型的分数
                    score = read_float_from_memory(target, score_addr)
                    print(f"    [SWD] 成功读取内存分数: {score}")

                    # 读完之后，最好能重置一下标志位，方便下一次读取
                    target.write8(finished_flag_addr, 0)

                    return score

                time.sleep(0.1) # 歇 100ms 再读，不占用太多总线带宽

            print("[!] 等待超时，单片机未将 tune_finished 置 1")
            return float('inf')

    except Exception as e:
        print(f"[!] PyOCD 内存读取异常: {e}")
        return float('inf')

def main():
    import sys
    target_name = sys.argv[1] if len(sys.argv) > 1 else "chassis_vz_pid_config"

    # 简单的网格搜索示例，你可以根据需要调整范围
    kp_list = [26.5,27,27.5]
    ki_list = [0.0]
    kd_list = [0.0]
    best_score = float('inf')
    best_params = None
    tested_params = []

    print(f"=== 开始全自动 PID 调参 ({target_name}) ===")
    try:
        for kp in kp_list:
            for ki in ki_list:
                for kd in kd_list:
                    modify_pid_params(target_name, kp, ki, kd)
                    if not compile_and_flash():
                        continue

                    score = wait_for_score_via_swd()
                    print(f"[+] 当前参数 Kp={kp}, Ki={ki}, Kd={kd} 的评分为: {score}\n")

                    tested_params.append({'kp': kp, 'ki': ki, 'kd': kd, 'score': score})

                    if score < best_score:
                        best_score = score
                        best_params = (kp, ki, kd)
    except KeyboardInterrupt:
        print("\n[!] 接收到手动中断信号 (KeyboardInterrupt)，正在停止调参过程...")
    finally:
        print("\n=== 调参总结 ===")
        if tested_params:
            print("已尝试过的所有参数组:")
            for p in tested_params:
                print(f"  Kp={p['kp']}, Ki={p['ki']}, Kd={p['kd']} -> 得分: {p['score']}")
        else:
            print("尚未完成任何参数组的尝试。")

        if best_params:
            print(f"\n目前最佳参数: Kp={best_params[0]}, Ki={best_params[1]}, Kd={best_params[2]}, 得分: {best_score}")
            # 将最佳参数写回文件
            print("正在将目前最佳参数写回文件...")
            modify_pid_params(target_name, *best_params)
            compile_and_flash()
        else:
            print("\n调参未能找到有效参数。")

if __name__ == "__main__":
    main()