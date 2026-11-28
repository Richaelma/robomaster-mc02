"""Send official VT03/VT13 robot-side keyboard frames through a transparent serial link."""

import argparse
import struct


FRAME_INTERVAL_MS = 14
OFFICIAL_BAUD = 921600
MODE_C = 0
MODE_N = 1
KEY_BITS = {"w": 0, "s": 1, "a": 2, "d": 3, "q": 6, "e": 7}


def make_frame(mode, paused, keyboard):
    # 五路模拟量居中，鼠标、自定义键和扳机保持零输入。
    bits = 0x53A9
    for offset in (16, 27, 38, 49, 65):
        bits |= 1024 << offset
    bits |= mode << 60
    bits |= int(paused) << 62
    bits |= keyboard << 136
    payload = bits.to_bytes(19, byteorder="little")

    # CRC 按大疆随附 C 例程计算，低字节先发送。
    crc = 0xFFFF
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return payload + struct.pack("<H", crc)


class KeyboardControl:
    def __init__(self):
        self.pressed = set()
        self.pause()

    def pause(self):
        self.mode = MODE_C
        self.paused = True
        self.neutral_stop_sent = False

    def key_down(self, key):
        if key in self.pressed:
            return
        self.pressed.add(key)
        if key == "escape":
            self.pause()
        elif key == "c":
            self.mode = MODE_C
            self.paused = False
            self.neutral_stop_sent = False
        elif key == "n" and self.neutral_stop_sent and self.keyboard() == 0:
            self.mode = MODE_N
            self.neutral_stop_sent = False

    def key_up(self, key):
        self.pressed.discard(key)

    def lose_focus(self):
        self.pause()
        self.pressed.clear()

    def keyboard(self):
        return sum(1 << bit for key, bit in KEY_BITS.items() if key in self.pressed)

    def frame(self):
        return make_frame(self.mode, self.paused, 0 if self.paused else self.keyboard())

    def mark_sent(self):
        self.neutral_stop_sent = self.mode == MODE_C and not self.paused and self.keyboard() == 0


def run_window(port, baud):
    import tkinter as tk
    from tkinter import messagebox

    try:
        import serial
    except ModuleNotFoundError as error:
        raise SystemExit("请先安装 pyserial：py -m pip install pyserial") from error

    root = tk.Tk()
    root.title("MC02 底盘键盘遥控")
    control = KeyboardControl()
    status = tk.StringVar(value="暂停")
    tk.Label(root, text=f"{port}  ·  {baud} baud  ·  VTM 8N1").pack(padx=20, pady=(14, 4))
    tk.Label(root, text="C 停车回中  ·  N 请求使能  ·  Esc 暂停").pack(padx=20)
    tk.Label(root, text="WASD 平移  ·  Q/E 旋转  ·  失去焦点时暂停").pack(padx=20)
    tk.Label(root, textvariable=status).pack(pady=(4, 14))

    try:
        link = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, write_timeout=0.03)
    except (serial.SerialException, ValueError) as error:
        messagebox.showerror("无法打开串口", str(error), parent=root)
        root.destroy()
        return 1

    def send_frame():
        frame = control.frame()
        if link.write(frame) != len(frame):
            raise serial.SerialException("VTM 帧未完整写入")
        control.mark_sent()

    def close():
        control.lose_focus()
        try:
            if link.is_open:
                send_frame()
        except serial.SerialException:
            pass  # 发送端掉线时由 MC02 接收超时停车。
        finally:
            link.close()
            root.destroy()

    def send_regularly():
        try:
            send_frame()
        except serial.SerialException as error:
            control.lose_focus()
            link.close()
            status.set(f"串口已断开，重新打开程序。{error}")
            return
        if control.paused:
            status.set("暂停")
        elif control.mode == MODE_C:
            status.set("已发送停车挡 C")
        else:
            status.set("正在发送 N 挡")
        root.after(FRAME_INTERVAL_MS, send_regularly)

    root.bind("<KeyPress>", lambda event: control.key_down(event.keysym.lower()))
    root.bind("<KeyRelease>", lambda event: control.key_up(event.keysym.lower()))
    root.bind("<FocusOut>", lambda event: control.lose_focus())
    root.bind("<Button-1>", lambda event: root.focus_set())
    root.protocol("WM_DELETE_WINDOW", close)
    root.after(0, send_regularly)
    root.mainloop()
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="PC-side module serial port, e.g. COM6")
    parser.add_argument("--baud", type=int, default=OFFICIAL_BAUD, help="Local serial baud (default: 921600)")
    args = parser.parse_args()
    return run_window(args.port, args.baud)


if __name__ == "__main__":
    raise SystemExit(main())
