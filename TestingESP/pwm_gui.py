import tkinter as tk
from tkinter import ttk, messagebox
import threading
import serial
import serial.tools.list_ports


class PwmControlApp:
    MAX_READ_BYTES_PER_CYCLE = 2048
    MAX_LINES_PER_CYCLE = 50
    MAX_LOG_LINES = 600

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("ESP32S3 Pump + Pressure + MPU6050 Monitor")
        self.root.geometry("920x680")

        self.ser = None

        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="115200")

        self.level_var = tk.IntVar(value=0)
        self.valve_var = tk.IntVar(value=0)
        self.automode_var = tk.IntVar(value=0)
        self.rgb_r_var = tk.IntVar(value=0)
        self.rgb_g_var = tk.IntVar(value=0)
        self.rgb_b_var = tk.IntVar(value=0)

        self.data_vars = {
            "pressure_kpa": tk.StringVar(value="0.000"),
            "set_kpa": tk.StringVar(value="0.000"),
            "level": tk.StringVar(value="0"),
            "pump": tk.StringVar(value="0"),
            "valve": tk.StringVar(value="0"),
            "automode": tk.StringVar(value="0"),
            "rgb_r": tk.StringVar(value="0"),
            "rgb_g": tk.StringVar(value="0"),
            "rgb_b": tk.StringVar(value="0"),
            "up_ax": tk.StringVar(value="0.000"),
            "up_ay": tk.StringVar(value="0.000"),
            "up_az": tk.StringVar(value="0.000"),
            "up_gx": tk.StringVar(value="0.000"),
            "up_gy": tk.StringVar(value="0.000"),
            "up_gz": tk.StringVar(value="0.000"),
            "dn_ax": tk.StringVar(value="0.000"),
            "dn_ay": tk.StringVar(value="0.000"),
            "dn_az": tk.StringVar(value="0.000"),
            "dn_gx": tk.StringVar(value="0.000"),
            "dn_gy": tk.StringVar(value="0.000"),
            "dn_gz": tk.StringVar(value="0.000"),
        }

        self._is_refreshing_ports = False

        self._build_ui()
        self.level_var.trace_add("write", self.on_level_changed)
        self.refresh_ports()
        self.poll_serial()

    def _build_ui(self):
        top = ttk.LabelFrame(self.root, text="Serial")
        top.pack(fill="x", padx=12, pady=10)

        ttk.Label(top, text="Port").grid(row=0, column=0, padx=6, pady=8, sticky="w")
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=22, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=6, pady=8, sticky="w")

        ttk.Button(top, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, padx=6, pady=8)

        ttk.Label(top, text="Baud").grid(row=0, column=3, padx=6, pady=8, sticky="w")
        ttk.Entry(top, textvariable=self.baud_var, width=10).grid(row=0, column=4, padx=6, pady=8, sticky="w")

        self.connect_btn = ttk.Button(top, text="Connect", command=self.connect)
        self.connect_btn.grid(row=0, column=5, padx=6, pady=8)

        self.disconnect_btn = ttk.Button(top, text="Disconnect", command=self.disconnect, state="disabled")
        self.disconnect_btn.grid(row=0, column=6, padx=6, pady=8)

        ctrl = ttk.LabelFrame(self.root, text="Pump Control")
        ctrl.pack(fill="x", padx=12, pady=8)

        ttk.Label(
            ctrl,
            text="Levels: 0=off, 1=33%, 2=66%, 3=100% (based on sensor full scale)",
        ).grid(row=0, column=0, columnspan=6, padx=6, pady=(8, 4), sticky="w")

        ttk.Label(ctrl, text="Level").grid(row=1, column=0, padx=6, pady=8, sticky="w")
        ttk.Radiobutton(ctrl, text="Level 0", variable=self.level_var, value=0).grid(row=1, column=1, padx=6, pady=8)
        ttk.Radiobutton(ctrl, text="Level 1", variable=self.level_var, value=1).grid(row=1, column=2, padx=6, pady=8)
        ttk.Radiobutton(ctrl, text="Level 2", variable=self.level_var, value=2).grid(row=1, column=3, padx=6, pady=8)
        ttk.Radiobutton(ctrl, text="Level 3", variable=self.level_var, value=3).grid(row=1, column=4, padx=6, pady=8)

        btns = ttk.Frame(ctrl)
        btns.grid(row=2, column=0, columnspan=6, padx=6, pady=8, sticky="w")
        ttk.Button(btns, text="Send Level", command=self.send_level).pack(side="left", padx=4)
        ttk.Button(btns, text="Read Status", command=self.read_status).pack(side="left", padx=4)

        auto = ttk.LabelFrame(self.root, text="Auto Mode Control")
        auto.pack(fill="x", padx=12, pady=8)

        ttk.Label(auto, text="Auto Mode (50% Blue Flash)").grid(row=0, column=0, padx=6, pady=8, sticky="w")
        ttk.Checkbutton(auto, text="Enable Auto Mode", variable=self.automode_var, command=self.send_automode).grid(row=0, column=1, padx=6, pady=8)

        io = ttk.LabelFrame(self.root, text="Valve + RGB (Common Anode) Control")
        io.pack(fill="x", padx=12, pady=8)

        ttk.Label(io, text="Valve").grid(row=0, column=0, padx=6, pady=8, sticky="w")
        ttk.Radiobutton(io, text="Close", variable=self.valve_var, value=0).grid(row=0, column=1, padx=6, pady=8)
        ttk.Radiobutton(io, text="Open", variable=self.valve_var, value=1).grid(row=0, column=2, padx=6, pady=8)
        ttk.Button(io, text="Send Valve", command=self.send_valve).grid(row=0, column=3, padx=6, pady=8)

        ttk.Label(io, text="RGB (0=off, 1=on)").grid(row=1, column=0, padx=6, pady=8, sticky="w")
        ttk.Checkbutton(io, text="R", variable=self.rgb_r_var).grid(row=1, column=1, padx=6, pady=8)
        ttk.Checkbutton(io, text="G", variable=self.rgb_g_var).grid(row=1, column=2, padx=6, pady=8)
        ttk.Checkbutton(io, text="B", variable=self.rgb_b_var).grid(row=1, column=3, padx=6, pady=8)
        ttk.Button(io, text="Send RGB", command=self.send_rgb).grid(row=1, column=4, padx=6, pady=8)

        data_frame = ttk.LabelFrame(self.root, text="Sensor Data (10 Hz)")
        data_frame.pack(fill="x", padx=12, pady=8)

        self._build_data_grid(data_frame)

        log_frame = ttk.LabelFrame(self.root, text="Device Log")
        log_frame.pack(fill="both", expand=True, padx=12, pady=8)

        self.log_text = tk.Text(log_frame, height=14, wrap="word")
        self.log_text.pack(fill="both", expand=True, padx=8, pady=8)
        self.log_text.configure(state="disabled")

    def _build_data_grid(self, parent: ttk.LabelFrame):
        headers = [
            ("Pressure (kPa)", "pressure_kpa"),
            ("Setpoint (kPa)", "set_kpa"),
            ("Level", "level"),
            ("Pump", "pump"),
            ("Valve", "valve"),
            ("AutoMode", "automode"),
            ("RGB R", "rgb_r"),
            ("RGB G", "rgb_g"),
            ("RGB B", "rgb_b"),
        ]
        row = 0
        for title, key in headers:
            ttk.Label(parent, text=title).grid(row=row, column=0, padx=6, pady=4, sticky="w")
            ttk.Label(parent, textvariable=self.data_vars[key]).grid(row=row, column=1, padx=6, pady=4, sticky="w")
            row += 1

        ttk.Separator(parent, orient="horizontal").grid(row=row, column=0, columnspan=4, sticky="ew", pady=6)
        row += 1

        ttk.Label(parent, text="Upper MPU6050 (g, dps)").grid(row=row, column=0, padx=6, pady=4, sticky="w")
        row += 1
        self._add_vec_row(parent, row, "Accel", "up_ax", "up_ay", "up_az")
        row += 1
        self._add_vec_row(parent, row, "Gyro", "up_gx", "up_gy", "up_gz")
        row += 1

        ttk.Separator(parent, orient="horizontal").grid(row=row, column=0, columnspan=4, sticky="ew", pady=6)
        row += 1

        ttk.Label(parent, text="Lower MPU6050 (g, dps)").grid(row=row, column=0, padx=6, pady=4, sticky="w")
        row += 1
        self._add_vec_row(parent, row, "Accel", "dn_ax", "dn_ay", "dn_az")
        row += 1
        self._add_vec_row(parent, row, "Gyro", "dn_gx", "dn_gy", "dn_gz")

        parent.columnconfigure(1, weight=1)

    def _add_vec_row(self, parent, row, label, key_x, key_y, key_z):
        ttk.Label(parent, text=f"{label} X/Y/Z").grid(row=row, column=0, padx=6, pady=4, sticky="w")
        ttk.Label(parent, textvariable=self.data_vars[key_x]).grid(row=row, column=1, padx=6, pady=4, sticky="w")
        ttk.Label(parent, textvariable=self.data_vars[key_y]).grid(row=row, column=2, padx=6, pady=4, sticky="w")
        ttk.Label(parent, textvariable=self.data_vars[key_z]).grid(row=row, column=3, padx=6, pady=4, sticky="w")

    def append_log(self, text: str):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", text + "\n")

        # Keep log size bounded to avoid UI slowdown during heavy serial output.
        line_count = int(self.log_text.index("end-1c").split(".")[0])
        if line_count > self.MAX_LOG_LINES:
            trim_to = line_count - self.MAX_LOG_LINES
            self.log_text.delete("1.0", f"{trim_to + 1}.0")

        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def refresh_ports(self):
        if self._is_refreshing_ports:
            return

        self._is_refreshing_ports = True

        def worker():
            ports = []
            err = None
            try:
                ports = [p.device for p in serial.tools.list_ports.comports()]
            except Exception as e:
                err = str(e)

            def apply_result():
                self._is_refreshing_ports = False
                if err:
                    self.append_log(f"Port scan error: {err}")
                    return

                self.port_combo["values"] = ports
                if ports and not self.port_var.get():
                    self.port_var.set(ports[0])
                self.append_log(f"Ports: {', '.join(ports) if ports else 'none'}")

            self.root.after(0, apply_result)

        threading.Thread(target=worker, daemon=True).start()

    def connect(self):
        if self.ser and self.ser.is_open:
            return

        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("Error", "Please select a serial port")
            return

        try:
            baud = int(self.baud_var.get().strip())
        except ValueError:
            messagebox.showerror("Error", "Invalid baud rate")
            return

        try:
            self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.05)
        except Exception as e:
            messagebox.showerror("Connect failed", str(e))
            self.ser = None
            return

        self.connect_btn.configure(state="disabled")
        self.disconnect_btn.configure(state="normal")
        self.append_log(f"Connected: {port} @ {baud}")
        self.send_line("HELP")
        self.send_level()
        self.send_valve()

    def disconnect(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.connect_btn.configure(state="normal")
        self.disconnect_btn.configure(state="disabled")
        self.append_log("Disconnected")

    def send_line(self, line: str):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Warning", "Not connected")
            return
        try:
            self.ser.write((line + "\n").encode("utf-8"))
            self.append_log(f"> {line}")
        except Exception as e:
            self.append_log(f"Write error: {e}")

    def read_status(self):
        self.send_line("STATUS")

    def send_level(self):
        level = int(self.level_var.get())
        self.send_line(f"LEVEL {level}")

    def send_valve(self):
        open_state = int(self.valve_var.get())
        self.send_line(f"VALVE {open_state}")

    def send_rgb(self):
        r = int(self.rgb_r_var.get())
        g = int(self.rgb_g_var.get())
        b = int(self.rgb_b_var.get())
        self.send_line(f"RGB {r} {g} {b}")

    def send_automode(self):
        mode = int(self.automode_var.get())
        self.send_line(f"AUTOMODE {mode}")

    def poll_serial(self):
        if self.ser and self.ser.is_open:
            try:
                waiting = self.ser.in_waiting
                if waiting > 0:
                    read_size = min(waiting, self.MAX_READ_BYTES_PER_CYCLE)
                    data = self.ser.read(read_size).decode(errors="ignore")
                    lines = data.splitlines()
                    shown = 0
                    for line in lines:
                        line = line.strip()
                        if line:
                            if line.startswith("DATA,"):
                                self.apply_data_line(line)
                            else:
                                self.append_log(f"< {line}")
                            shown += 1
                            if shown >= self.MAX_LINES_PER_CYCLE:
                                self.append_log("< ...output truncated...")
                                break
            except Exception as e:
                self.append_log(f"Read error: {e}")
                self.disconnect()

        self.root.after(100, self.poll_serial)

    def on_level_changed(self, *_):
        self.data_vars["level"].set(str(self.level_var.get()))
        if self.ser and self.ser.is_open:
            self.send_level()

    def apply_data_line(self, line: str):
        parts = line.split(",")
        for part in parts[1:]:
            if "=" not in part:
                continue
            key, value = part.split("=", 1)
            key = key.strip()
            value = value.strip()
            if key in self.data_vars:
                self.data_vars[key].set(value)


if __name__ == "__main__":
    root = tk.Tk()
    app = PwmControlApp(root)
    root.mainloop()
