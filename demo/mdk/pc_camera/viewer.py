"""HC-05 camera viewer. Run python viewer.py, or use --demo offline."""
import argparse
from collections import deque
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from protocol import FrameParser, GRAY8, MONO1, encode_frame

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None


class Receiver(threading.Thread):
    def __init__(self, port, baud, mode, fps, frames, events):
        super().__init__(daemon=True)
        self.port, self.baud, self.mode, self.fps = port, baud, mode, fps
        self.frames, self.events = frames, events
        self.stop_event = threading.Event()

    def run(self):
        parser = FrameParser()
        received = total = 0
        started = last_report = time.monotonic()
        try:
            with serial.Serial(self.port, self.baud, timeout=0.05,
                               write_timeout=0.5, rtscts=False, dsrdtr=False) as link:
                link.reset_input_buffer()
                link.write((f"CAM STOP\nCAM MODE={self.mode}\nCAM FPS={self.fps}\n"
                            "CAM START\n").encode("ascii"))
                self.events.put(("connected", self.port))
                while not self.stop_event.is_set():
                    data = link.read(min(max(link.in_waiting, 1), 65536))
                    total += len(data)
                    for frame in parser.feed(data):
                        received += 1
                        # ACK valid packets promptly, independently of UI refresh.
                        link.write(f"CAM ACK={frame.sequence}\n".encode("ascii"))
                        try:
                            self.frames.get_nowait()
                        except queue.Empty:
                            pass
                        self.frames.put_nowait(frame)
                    now = time.monotonic()
                    if now - last_report >= 0.5:
                        self.events.put(("stats", (received, total / max(now - started, .001),
                                                   parser.bad_frames, parser.bad_headers)))
                        last_report = now
                link.write(b"CAM STOP\n")
        except Exception as error:
            self.events.put(("error", str(error)))
        finally:
            self.events.put(("closed", None))


class CameraViewer:
    def __init__(self, root, demo=False):
        self.root, self.demo = root, demo
        self.worker = None
        self.frames = queue.Queue(maxsize=1)
        self.events = queue.SimpleQueue()
        self.current = self.original = self.displayed = None
        self.frame_times = deque(maxlen=20)
        self.demo_sequence = 0
        self.display_count = 0
        self.closing = False
        root.title("SmartCar · HC-05 摄像头")
        root.geometry("850x650")
        root.minsize(740, 570)
        root.configure(bg="#eef2f6")
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TFrame", background="#eef2f6")
        style.configure("TLabel", background="#eef2f6", font=("Microsoft YaHei UI", 10))
        style.configure("Title.TLabel", font=("Microsoft YaHei UI", 18, "bold"))
        style.configure("TButton", padding=(12, 6))
        style.configure("TCombobox", padding=4)
        body = ttk.Frame(root, padding=20)
        body.pack(fill="both", expand=True)
        ttk.Label(body, text="SmartCar 摄像头", style="Title.TLabel").pack(anchor="w")
        ttk.Label(body, text="HC-05 蓝牙图传  ·  188 × 120  ·  CRC 校验").pack(anchor="w", pady=(3, 14))
        row = ttk.Frame(body)
        row.pack(fill="x")
        self.port = tk.StringVar()
        self.baud = tk.StringVar(value="921600")
        self.mode = tk.StringVar(value="二值图（省带宽）")
        self.fps = tk.StringVar(value="2")
        self.zoom = tk.StringVar(value="3")
        ttk.Label(row, text="串口").grid(row=0, column=0, sticky="w")
        self.port_box = ttk.Combobox(row, textvariable=self.port, width=33)
        self.port_box.grid(row=1, column=0, padx=(0, 8), sticky="ew")
        self.refresh_button = ttk.Button(row, text="刷新", command=self.refresh_ports)
        self.refresh_button.grid(row=1, column=1, padx=(0, 12))
        ttk.Label(row, text="波特率").grid(row=0, column=2, sticky="w")
        self.baud_box = ttk.Combobox(row, textvariable=self.baud, width=11, state="readonly",
                                     values=("115200", "230400", "460800", "921600", "1382400"))
        self.baud_box.grid(row=1, column=2, padx=(0, 8))
        self.connect_button = ttk.Button(row, text="连接", command=self.toggle_connection)
        self.connect_button.grid(row=1, column=3)
        row.columnconfigure(0, weight=1)
        options = ttk.Frame(body)
        options.pack(fill="x", pady=12)
        ttk.Label(options, text="图像").pack(side="left")
        self.mode_box = ttk.Combobox(options, textvariable=self.mode, width=12, state="readonly",
                                     values=("原始灰度图", "二值图（省带宽）"))
        self.mode_box.pack(side="left", padx=(6, 14))
        ttk.Label(options, text="目标帧率").pack(side="left")
        self.fps_box = ttk.Combobox(options, textvariable=self.fps, width=4, state="readonly",
                                    values=("1", "2", "3", "4", "5", "10"))
        self.fps_box.pack(side="left", padx=(6, 14))
        ttk.Label(options, text="放大").pack(side="left")
        zoom_box = ttk.Combobox(options, textvariable=self.zoom, width=4, state="readonly",
                                values=("1", "2", "3", "4", "5"))
        zoom_box.pack(side="left", padx=6)
        zoom_box.bind("<<ComboboxSelected>>", lambda event: self.render())
        self.save_button = ttk.Button(options, text="保存 PNG", command=self.save_frame, state="disabled")
        self.save_button.pack(side="right")
        self.canvas = tk.Canvas(body, bg="#111b29", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda event: self.render())
        self.connection_status = tk.StringVar(value="离线演示" if demo else "未连接 · 选择蓝牙串口后连接")
        self.image_status = tk.StringVar(value="等待完整图像帧")
        self.link_status = tk.StringVar(value="有效帧 0    接收 0 KB/s    CRC 错误 0")
        ttk.Label(body, textvariable=self.connection_status).pack(anchor="w", pady=(12, 3))
        ttk.Label(body, textvariable=self.image_status).pack(anchor="w")
        ttk.Label(body, textvariable=self.link_status).pack(anchor="w", pady=(3, 0))
        self.refresh_ports()
        self.render()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(30, self.poll)
        if demo:
            self.connect_button.configure(state="disabled")
            root.after(100, self.demo_frame)

    def refresh_ports(self):
        if list_ports is None:
            self.port_box["values"] = ()
            return
        try:
            ports = [f"{p.device} — {p.description}" for p in list_ports.comports()]
        except Exception as error:
            self.connection_status.set(f"无法枚举串口：{error}；可手动输入 COM 号")
            return
        self.port_box["values"] = ports
        # Do not automatically choose a port: CH340 may be the debug cable,
        # whereas HC-05 can expose separate incoming/outgoing Bluetooth ports.

    def set_controls(self, connected):
        self.port_box.configure(state="disabled" if connected else "normal")
        self.refresh_button.configure(state="disabled" if connected else "normal")
        for widget in (self.baud_box, self.mode_box, self.fps_box):
            widget.configure(state="disabled" if connected else "readonly")
        self.connect_button.configure(text="断开" if connected else "连接", state="normal")

    def toggle_connection(self):
        if self.worker is not None:
            self.worker.stop_event.set()
            self.connect_button.configure(state="disabled")
            self.connection_status.set("正在断开…")
            return
        if serial is None:
            messagebox.showerror("缺少串口库", "请运行：python -m pip install -r requirements.txt")
            return
        port = self.port.get().split(" — ")[0].strip()
        if not port:
            messagebox.showinfo("选择串口", "请选择电脑为 HC-05 分配的蓝牙串口，或手动输入 COM 号。")
            return
        self.frame_times.clear()
        self.current = self.original = self.displayed = None
        self.save_button.configure(state="disabled")
        self.render()
        self.link_status.set("有效帧 0    接收 0 KB/s    CRC 错误 0")
        self.image_status.set("等待完整图像帧")
        mode = "GRAY" if self.mode.get() == "原始灰度图" else "BINARY"
        self.worker = Receiver(port, int(self.baud.get()), mode, int(self.fps.get()), self.frames, self.events)
        self.set_controls(True)
        self.connection_status.set(f"正在打开 {port}…")
        self.worker.start()

    def accept_frame(self, frame):
        self.current = frame
        self.display_count += 1
        # Tk's PPM handler reads both P5 (PGM grayscale) and P6 (PPM).
        self.original = tk.PhotoImage(data=frame.pgm(), format="PPM")
        now = time.monotonic()
        self.frame_times.append(now)
        fps = ((len(self.frame_times) - 1) / (now - self.frame_times[0])
               if len(self.frame_times) > 1 and now > self.frame_times[0] else 0)
        name = "灰度" if frame.format == GRAY8 else "二值"
        self.image_status.set(f"{frame.width} × {frame.height}  {name}    帧 #{frame.sequence}    显示 {fps:.1f} FPS")
        self.save_button.configure(state="normal")
        self.render()

    def render(self):
        self.canvas.delete("all")
        x, y = self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2
        if self.original is None:
            self.canvas.create_text(x, y, fill="#94a3b8", text="等待摄像头图像", font=("Microsoft YaHei UI", 16))
            return
        scale = int(self.zoom.get())
        self.displayed = self.original.zoom(scale, scale)
        self.canvas.create_image(x, y, image=self.displayed)

    def save_frame(self):
        if self.original is None:
            return
        filename = filedialog.asksaveasfilename(defaultextension=".png", filetypes=[("PNG 图像", "*.png")],
                                               initialfile=f"camera_{self.current.sequence:06d}.png")
        if filename:
            try:
                self.original.write(filename, format="png")
            except tk.TclError as error:
                messagebox.showerror("保存失败", str(error))

    def poll(self):
        while True:
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "connected":
                self.connection_status.set(f"已连接 {value} · 等待图像；确认 HC-05 与 MCU 波特率一致")
            elif kind == "stats":
                count, rate, crc, headers = value
                self.link_status.set(f"有效帧 {count}    接收 {rate / 1024:.1f} KB/s    CRC 错误 {crc}    帧头错误 {headers}")
                if count and self.frame_times and time.monotonic() - self.frame_times[-1] > 5:
                    self.connection_status.set("超过 5 秒未收到完整帧 · 请检查蓝牙连接或降低目标帧率")
            elif kind == "error":
                self.connection_status.set(f"串口错误：{value}")
            elif kind == "closed":
                if self.worker:
                    self.worker.join(timeout=0)
                self.worker = None
                self.set_controls(False)
                if self.closing:
                    self.root.destroy()
                    return
                if not self.connection_status.get().startswith("串口错误"):
                    self.connection_status.set("已断开")
        try:
            self.accept_frame(self.frames.get_nowait())
        except queue.Empty:
            pass
        self.root.after(30, self.poll)

    def demo_frame(self):
        if self.closing:
            return
        import math
        width, height = 188, 120
        center = 94 + int(20 * math.sin(self.demo_sequence / 7))
        pixels = bytes(205 if abs(x - center) < 8 + y // 3 else 25
                       for y in range(height) for x in range(width))
        format = GRAY8 if self.mode.get() == "原始灰度图" else MONO1
        if format == MONO1:
            pixels = bytes(255 if p > 128 else 0 for p in pixels)
        parser = FrameParser()
        self.accept_frame(parser.feed(encode_frame(self.demo_sequence, width, height, pixels, format))[0])
        self.demo_sequence += 1
        self.root.after(500, self.demo_frame)

    def close(self):
        self.closing = True
        if self.worker is not None:
            self.worker.stop_event.set()
            self.connect_button.configure(state="disabled")
            self.connection_status.set("正在关闭串口…")
        else:
            self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true", help="Offline generated images; never opens serial")
    parser.add_argument("--smoke-test", action="store_true", help="Run Tk/PGM/PNG checks without serial")
    args = parser.parse_args()
    root = tk.Tk()
    app = CameraViewer(root, args.demo or args.smoke_test)
    errors = []
    if args.smoke_test:
        root.withdraw()

        def verify():
            try:
                import tempfile
                assert app.current and app.original.width() == 188 and app.original.height() == 120
                assert app.current.format == MONO1
                assert set(app.current.pixels()) <= {0, 255}
                with tempfile.TemporaryDirectory() as folder:
                    target = Path(folder) / "frame.png"
                    app.original.write(str(target), format="png")
                    assert target.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
                app.mode.set("原始灰度图")
                app.demo_frame()
                assert app.current.format == GRAY8
                print("PASS: Tk grayscale/mono rendering, zoom, PNG save; no serial opened.")
            except Exception as error:
                errors.append(error)
            finally:
                app.close()

        root.after(700, verify)
    root.mainloop()
    if errors:
        raise errors[0]


if __name__ == "__main__":
    main()
