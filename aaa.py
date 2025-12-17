import serial
import time

# Workaround: 尝试先以默认参数打开一次，解决 "设备没有发挥作用" (WinError 31) 问题
try:
    with serial.Serial('COM3') as s:
        pass
except Exception:
    pass
time.sleep(0.1)

try:
    # 配置串口连接
    print("Opening serial port...")
    ser = serial.Serial(
        port='COM3',            # 串口号
        baudrate=57600,          # 波特率（文档默认值）
        bytesize=serial.EIGHTBITS,  # 8位数据位
        parity=serial.PARITY_NONE, # 无校验
        stopbits=serial.STOPBITS_ONE, # 1停止位
        timeout=1               # 超时时间(秒)
    )
    
    print("Sending command...")
    ser.write(b':SYST:ERR?\n')
    time.sleep(0.5)
    if ser.in_waiting:
        response = ser.readline()
        print(f"Response: {response.decode().strip()}")
    else:
        print("No response received.")
    
    ser.close()
    print("Done.")

except Exception as e:
    print(f"An error occurred: {e}")




# import serial
# from serial.tools import list_ports
# import time
#
# ports = list_ports.comports()
# for p in ports:
#     print(p)


# # kill_com3_processes.py
# import os
# import time
# import serial
# from serial.tools import list_ports


# def kill_processes_using_com3():
#     """结束可能占用COM3的进程"""
#     print("清理可能占用COM3的进程...")

#     # 常见占用串口的程序
#     processes = [
#         'ttermpro.exe',  # Tera Term
#         'putty.exe',  # PuTTY
#         'realterm.exe',  # RealTerm
#         'hypertrm.exe',  # HyperTerminal
#         'python.exe',  # Python
#         'pythonw.exe',  # Python窗口程序
#     ]

#     for proc in processes:
#         os.system(f'taskkill /F /IM {proc} 2>nul')
#         print(f"尝试结束: {proc}")

#     time.sleep(2)  # 等待系统释放资源
#     print("清理完成")


# def test_com3():
#     """测试COM3连接"""
#     print("\n测试COM3连接...")

#     # 先查看端口状态
#     ports = list_ports.comports()
#     print("当前可用串口:")
#     for p in ports:
#         print(f"  {p.device}: {p.description}")

#     if not any(p.device == 'COM3' for p in ports):
#         print("✗ COM3不存在")
#         return False

#     try:
#         # 尝试以最基本的方式连接
#         print("\n尝试连接COM3...")
#         ser = serial.Serial('COM3', timeout=2)
#         print("✓ COM3连接成功！")

#         # 简单通信测试
#         print("发送测试命令: *IDN?")
#         ser.write(b'*IDN?\n')
#         time.sleep(0.5)

#         if ser.in_waiting:
#             response = ser.readline()
#             print(f"设备响应: {response.decode('utf-8', errors='ignore').strip()}")
#         else:
#             print("无响应")

#         ser.close()
#         print("串口已关闭")
#         return True

#     except Exception as e:
#         print(f"✗ 连接失败: {e}")
#         return False


# if __name__ == "__main__":
#     kill_processes_using_com3()
#     test_com3()
#     input("\n按Enter退出...")