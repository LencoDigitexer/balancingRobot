import queue
import random
import threading
import time
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox

import serial
import serial.tools.list_ports


class PIDTunerApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("PID Tuner + Самообучение + WASD Управление")
        self.root.geometry("1020x900")
        self.root.minsize(920, 780)

        self.ser = None
        self.rx_queue = queue.Queue()
        self.stop_event = threading.Event()
        self.rx_thread = None

        self.max_points = 200
        self.angle_hist = deque([0.0] * self.max_points, maxlen=self.max_points)
        self.out_hist = deque([0.0] * self.max_points, maxlen=self.max_points)

        self.pending_cmds = {}
        self.throttle_scheduled = False
        self.updating_ui = False

        self.params = {
            "p": {"label": "Kp (Пропорциональный)", "val": 120.0, "min": 0.0, "max": 500.0, "res": 0.5},
            "i": {"label": "Ki (Интегральный)",     "val": 5.0,   "min": 0.0, "max": 150.0, "res": 0.5},
            "d": {"label": "Kd (Дифференциальный)", "val": 4.0,   "min": 0.0, "max": 60.0,  "res": 0.1},
            "s": {"label": "Setpoint (Угол нуля °)", "val": 0.0,  "min": -10.0, "max": 10.0, "res": 0.1},
        }
        self.scales = {}
        self.entries = {}
        self.max_entries = {}

        # --- Состояние WASD управления ---
        self.keys_down = set()  # {"W", "A", "S", "D"}
        self.wasd_btns = {}
        self.drive_tilt_var = tk.DoubleVar(value=2.5)
        self.turn_speed_var = tk.IntVar(value=500)
        self.rev_ws_var = tk.BooleanVar(value=False)
        self.rev_ad_var = tk.BooleanVar(value=False)

        # --- Состояние автообучения ---
        self.tuning_active = False
        self.tune_state = "IDLE"
        self.tune_method = "ARS"
        self.tune_iter = 0
        self.best_p = [120.0, 5.0, 4.0]
        self.cand_p = [120.0, 5.0, 4.0]
        self.best_loss = float("inf")

        self.tw_order = [0, 2, 1]
        self.tw_pos = 0
        self.tw_phase = "BASELINE"
        self.tw_dp = [30.0, 2.0, 1.5]

        self.ars_radius = [35.0, 4.0, 2.0]
        self.ars_no_improve = 0
        self.ars_baseline_done = False

        self.spsa_phase = "BASELINE"
        self.spsa_k = 0
        self.spsa_theta = [120.0, 5.0, 4.0]
        self.spsa_dir = [1, 1, 1]
        self.spsa_scales = [25.0, 3.0, 1.5]
        self.spsa_loss_plus = 0.0
        self.spsa_loss_minus = 0.0

        self.upright_since = None
        self.eval_start_time = 0.0
        self.eval_samples = []

        self.auto_setpoint_var = tk.BooleanVar(value=False)
        self.last_setpoint_send = 0.0

        self._build_ui()
        self._bind_keyboard()
        self.refresh_ports()

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(30, self.process_rx_queue)
        self.root.after(100, self.drive_keepalive_loop)

    # --------------------------------------------------------
    # ПОСТРОЕНИЕ ИНТЕРФЕЙСА
    # --------------------------------------------------------
    def _build_ui(self):
        # 1. Подключение
        conn_frame = ttk.LabelFrame(self.root, text="Подключение к Arduino (USB)", padding=8)
        conn_frame.pack(fill=tk.X, padx=10, pady=(8, 4))

        ttk.Label(conn_frame, text="COM-порт:").pack(side=tk.LEFT, padx=(0, 5))
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn_frame, textvariable=self.port_var, width=28, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=5)
        ttk.Button(conn_frame, text="Обновить", command=self.refresh_ports).pack(side=tk.LEFT, padx=3)

        ttk.Label(conn_frame, text="Скорость:").pack(side=tk.LEFT, padx=(10, 5))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(
            conn_frame, textvariable=self.baud_var, width=9, state="readonly",
            values=["9600", "57600", "115200", "250000"]
        ).pack(side=tk.LEFT, padx=5)

        self.connect_btn = ttk.Button(conn_frame, text="Подключить", command=self.toggle_connection)
        self.connect_btn.pack(side=tk.LEFT, padx=8)

        self.status_lbl = ttk.Label(conn_frame, text="Отключено", foreground="red")
        self.status_lbl.pack(side=tk.RIGHT, padx=5)

        # 2. Верхняя зона: Ползунки PID (слева) + WASD Пульт (справа)
        top_split = ttk.Frame(self.root)
        top_split.pack(fill=tk.X, padx=10, pady=4)

        pid_frame = ttk.LabelFrame(top_split, text="Коэффициенты PID", padding=8)
        pid_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))

        for row, (key, cfg) in enumerate(self.params.items()):
            ttk.Label(pid_frame, text=cfg["label"], width=23).grid(row=row, column=0, sticky="w", pady=3)

            scale = tk.Scale(
                pid_frame, from_=cfg["min"], to=cfg["max"], resolution=cfg["res"],
                orient=tk.HORIZONTAL, length=240, showvalue=False,
                command=lambda val, k=key: self.on_slider_move(k, val),
            )
            scale.set(cfg["val"])
            scale.grid(row=row, column=1, sticky="ew", padx=6)
            self.scales[key] = scale

            entry_var = tk.StringVar(value=f"{cfg['val']:.2f}")
            entry = ttk.Entry(pid_frame, textvariable=entry_var, width=8, justify="right")
            entry.grid(row=row, column=2, padx=3)
            entry.bind("<Return>", lambda e, k=key: self.on_entry_commit(k))
            entry.bind("<FocusOut>", lambda e, k=key: self.on_entry_commit(k))
            self.entries[key] = entry_var

            ttk.Label(pid_frame, text="Макс:").grid(row=row, column=3, padx=(6, 2))
            max_var = tk.StringVar(value=str(cfg["max"]))
            max_entry = ttk.Entry(pid_frame, textvariable=max_var, width=6, justify="right")
            max_entry.grid(row=row, column=4, padx=2)
            max_entry.bind("<Return>", lambda e, k=key: self.on_max_change(k))
            max_entry.bind("<FocusOut>", lambda e, k=key: self.on_max_change(k))
            self.max_entries[key] = max_var

        pid_frame.columnconfigure(1, weight=1)

        btn_frame = ttk.Frame(pid_frame)
        btn_frame.grid(row=len(self.params), column=0, columnspan=5, sticky="ew", pady=(6, 0))
        ttk.Button(btn_frame, text="Отправить все", command=self.send_all_params).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_frame, text="Смягчить (-25%)", command=self.soften_pid).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_frame, text="Копировать код", command=self.copy_arduino_code).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_frame, text="СТОП (в 0)", command=self.emergency_zero).pack(side=tk.RIGHT, padx=2)

        # --- Панель WASD ---
        wasd_frame = ttk.LabelFrame(top_split, text="Управление (WASD / Стрелки)", padding=8)
        wasd_frame.pack(side=tk.RIGHT, fill=tk.Y)

        pad = ttk.Frame(wasd_frame)
        pad.pack(pady=(0, 6))

        btn_specs = [("W", 0, 1), ("A", 1, 0), ("S", 1, 1), ("D", 1, 2)]
        for k, r, c in btn_specs:
            b = tk.Label(
                pad, text=k, width=5, height=2, relief=tk.RAISED, bd=2,
                font=("Segoe UI", 11, "bold"), bg="#e9ecef", fg="#222"
            )
            b.grid(row=r, column=c, padx=3, pady=3)
            b.bind("<ButtonPress-1>", lambda e, key=k: self._mouse_key_down(key))
            b.bind("<ButtonRelease-1>", lambda e, key=k: self._mouse_key_up(key))
            self.wasd_btns[k] = b

        spd_grid = ttk.Frame(wasd_frame)
        spd_grid.pack(fill=tk.X, pady=2)

        ttk.Label(spd_grid, text="Ход W/S (°):").grid(row=0, column=0, sticky="w")
        tk.Scale(
            spd_grid, from_=0.5, to=6.0, resolution=0.5, orient=tk.HORIZONTAL,
            variable=self.drive_tilt_var, length=110
        ).grid(row=0, column=1, padx=4)

        ttk.Label(spd_grid, text="Поворот A/D:").grid(row=1, column=0, sticky="w")
        tk.Scale(
            spd_grid, from_=100, to=2000, resolution=50, orient=tk.HORIZONTAL,
            variable=self.turn_speed_var, length=110
        ).grid(row=1, column=1, padx=4)

        rev_row = ttk.Frame(wasd_frame)
        rev_row.pack(fill=tk.X, pady=(4, 0))
        ttk.Checkbutton(rev_row, text="Реверс W/S", variable=self.rev_ws_var).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Checkbutton(rev_row, text="Реверс A/D", variable=self.rev_ad_var).pack(side=tk.LEFT)

        ttk.Label(wasd_frame, text="Esc — вернуть фокус на WASD", font=("Segoe UI", 8), foreground="#666").pack(pady=(4, 0))

        # 3. Блок Самообучения
        tune_frame = ttk.LabelFrame(self.root, text="Самообучение PID", padding=8)
        tune_frame.pack(fill=tk.X, padx=10, pady=4)

        row1 = ttk.Frame(tune_frame)
        row1.pack(fill=tk.X)

        self.tune_btn = ttk.Button(row1, text="▶ Старт обучения", command=self.toggle_autotune)
        self.tune_btn.pack(side=tk.LEFT, padx=(0, 8))

        ttk.Label(row1, text="Метод:").pack(side=tk.LEFT)
        self.method_var = tk.StringVar(value="ARS (Быстрый случайный поиск)")
        self.method_combo = ttk.Combobox(
            row1, textvariable=self.method_var, width=30, state="readonly",
            values=[
                "ARS (Быстрый случайный поиск)",
                "SPSA (Быстрый градиент за 2 замера)",
                "Twiddle (Поочерёдный Kp → Kd → Ki)",
            ]
        )
        self.method_combo.pack(side=tk.LEFT, padx=(4, 10))

        ttk.Label(row1, text="Тест (с):").pack(side=tk.LEFT)
        self.eval_sec_var = tk.StringVar(value="2.5")
        ttk.Entry(row1, textvariable=self.eval_sec_var, width=5, justify="center").pack(side=tk.LEFT, padx=(4, 10))

        ttk.Label(row1, text="Штраф дрожи:").pack(side=tk.LEFT)
        self.tremble_weight_var = tk.StringVar(value="0.6")
        ttk.Entry(row1, textvariable=self.tremble_weight_var, width=5, justify="center").pack(side=tk.LEFT, padx=(4, 6))

        ttk.Button(row1, text="Применить лучшие", command=self.apply_best_params).pack(side=tk.RIGHT)

        row2 = ttk.Frame(tune_frame)
        row2.pack(fill=tk.X, pady=(4, 2))
        ttk.Checkbutton(
            row2, text="Автоподстройка Setpoint (центр тяжести)",
            variable=self.auto_setpoint_var
        ).pack(side=tk.LEFT)

        stat_row = ttk.Frame(tune_frame)
        stat_row.pack(fill=tk.X, pady=(2, 4))

        self.tune_status_var = tk.StringVar(value="Ожидание запуска.")
        self.tune_status_lbl = ttk.Label(stat_row, textvariable=self.tune_status_var, font=("Segoe UI", 9, "bold"), foreground="#1a5fb4")
        self.tune_status_lbl.pack(side=tk.LEFT)

        self.progress_var = tk.DoubleVar(value=0.0)
        self.progress_bar = ttk.Progressbar(stat_row, variable=self.progress_var, maximum=100.0, length=210)
        self.progress_bar.pack(side=tk.RIGHT, padx=(10, 0))

        self.best_status_var = tk.StringVar(value="Лучший результат: —")
        ttk.Label(tune_frame, textvariable=self.best_status_var, font=("Consolas", 9, "bold"), foreground="#267326").pack(anchor="w", pady=(0, 4))

        cols = ("iter", "method", "probe", "kp", "ki", "kd", "dur", "loss", "tremble", "note")
        self.history_tree = ttk.Treeview(tune_frame, columns=cols, show="headings", height=5)
        headers = [
            ("iter", "#", 35), ("method", "Метод", 65), ("probe", "Шаг", 75),
            ("kp", "Kp", 60), ("ki", "Ki", 55), ("kd", "Kd", 55),
            ("dur", "Время", 55), ("loss", "Loss", 80), ("tremble", "Дрожь", 70), ("note", "Итог", 170),
        ]
        for col_id, text, w in headers:
            self.history_tree.heading(col_id, text=text)
            self.history_tree.column(col_id, width=w, anchor="center" if col_id != "note" else "w")

        self.history_tree.tag_configure("best", background="#e6f7e6", foreground="#1b5e20")
        self.history_tree.tag_configure("fell", background="#fdeaea", foreground="#b71c1c")
        self.history_tree.pack(fill=tk.X)

        # 4. Телеметрия + График
        vis_frame = ttk.LabelFrame(self.root, text="Телеметрия в реальном времени", padding=8)
        vis_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=4)

        val_bar = ttk.Frame(vis_frame)
        val_bar.pack(fill=tk.X, pady=(0, 4))

        self.tele_vars = {
            "Ang": tk.StringVar(value="Ang: 0.00°"),
            "P":   tk.StringVar(value="P: 0.0"),
            "I":   tk.StringVar(value="I: 0.0"),
            "D":   tk.StringVar(value="D: 0.0"),
            "Out": tk.StringVar(value="Out: 0"),
        }
        colors = {"Ang": "#0066cc", "P": "#228822", "I": "#cc7700", "D": "#9933cc", "Out": "#cc2222"}
        for k, var in self.tele_vars.items():
            ttk.Label(val_bar, textvariable=var, font=("Consolas", 11, "bold"), foreground=colors[k], width=15).pack(side=tk.LEFT, padx=4)

        self.canvas = tk.Canvas(vis_frame, bg="#181a1f", height=130, highlightthickness=1, highlightbackground="#444")
        self.canvas.pack(fill=tk.BOTH, expand=True)

        # 5. Журнал Serial
        log_frame = ttk.LabelFrame(self.root, text="Журнал Serial", padding=6)
        log_frame.pack(fill=tk.X, padx=10, pady=(4, 8))

        self.log_text = tk.Text(log_frame, height=4, state="disabled", font=("Consolas", 9), bg="#f8f8f8")
        self.log_text.pack(fill=tk.X)

    # --------------------------------------------------------
    # WASD КЛАВИАТУРА И МЫШЬ (работает и на EN, и на RU раскладке)
    # --------------------------------------------------------
    def _bind_keyboard(self):
        self.root.bind_all("<KeyPress>", self._on_key_press)
        self.root.bind_all("<KeyRelease>", self._on_key_release)
        self.root.bind("<FocusOut>", self._on_window_focus_out)

    @staticmethod
    def _map_keycode(keycode: int):
        # Windows Virtual Keycodes: работают независимо от RU/EN раскладки
        if keycode in (87, 38):   # W / Ц / Стрелка вверх
            return "W"
        if keycode in (83, 40):   # S / Ы / Стрелка вниз
            return "S"
        if keycode in (65, 37):   # A / Ф / Стрелка влево
            return "A"
        if keycode in (68, 39):   # D / В / Стрелка вправо
            return "D"
        return None

    def _on_key_press(self, event):
        if event.keysym == "Escape":
            self.root.focus_set()
            return
        # Если курсор сейчас в текстовом поле ввода числа — не перехватываем клавиши
        if isinstance(event.widget, (tk.Entry, ttk.Entry, ttk.Combobox)):
            return

        k = self._map_keycode(event.keycode)
        if k and k not in self.keys_down:
            self.keys_down.add(k)
            self._update_wasd_visuals()
            self.send_drive_command()

    def _on_key_release(self, event):
        k = self._map_keycode(event.keycode)
        if k and k in self.keys_down:
            self.keys_down.discard(k)
            self._update_wasd_visuals()
            self.send_drive_command()

    def _mouse_key_down(self, k: str):
        self.root.focus_set()
        if k not in self.keys_down:
            self.keys_down.add(k)
            self._update_wasd_visuals()
            self.send_drive_command()

    def _mouse_key_up(self, k: str):
        if k in self.keys_down:
            self.keys_down.discard(k)
            self._update_wasd_visuals()
            self.send_drive_command()

    def _on_window_focus_out(self, event):
        if event.widget == self.root and self.keys_down:
            self.keys_down.clear()
            self._update_wasd_visuals()
            self.send_drive_command()

    def _update_wasd_visuals(self):
        for k, btn in self.wasd_btns.items():
            if k in self.keys_down:
                btn.config(bg="#4da6ff", fg="white", relief=tk.SUNKEN)
            else:
                btn.config(bg="#e9ecef", fg="#222", relief=tk.RAISED)

    def send_drive_command(self):
        if not self.ser or not self.ser.is_open:
            return
        tilt = 0.0
        turn = 0

        if "W" in self.keys_down:
            tilt += self.drive_tilt_var.get()
        if "S" in self.keys_down:
            tilt -= self.drive_tilt_var.get()
        if self.rev_ws_var.get():
            tilt = -tilt

        if "A" in self.keys_down:
            turn -= self.turn_speed_var.get()
        if "D" in self.keys_down:
            turn += self.turn_speed_var.get()
        if self.rev_ad_var.get():
            turn = -turn

        self.send_raw(f"m{tilt:.2f},{turn}")

    def drive_keepalive_loop(self):
        # Пока нажата хотя бы одна клавиша WASD — шлём команду каждые 100 мс (для watchdog на Arduino)
        if self.keys_down and self.ser and self.ser.is_open:
            self.send_drive_command()
        self.root.after(100, self.drive_keepalive_loop)

    # --------------------------------------------------------
    # COM-ПОРТ
    # --------------------------------------------------------
    def refresh_ports(self):
        ports = serial.tools.list_ports.comports()
        items = [f"{p.device} — {p.description}" for p in ports]
        self.port_combo["values"] = items
        if items and not self.port_var.get():
            self.port_combo.current(0)

    def toggle_connection(self):
        if self.ser and self.ser.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        sel = self.port_var.get()
        if not sel:
            messagebox.showwarning("Порт не выбран", "Выберите COM-порт Arduino.")
            return
        port_name = sel.split(" — ")[0].strip()
        baud = int(self.baud_var.get())

        try:
            self.ser = serial.Serial(port_name, baudrate=baud, timeout=0.1)
        except Exception as e:
            messagebox.showerror("Ошибка подключения", f"Не удалось открыть {port_name}:\n{e}")
            return

        self.stop_event.clear()
        self.rx_thread = threading.Thread(target=self.serial_reader_loop, daemon=True)
        self.rx_thread.start()

        self.connect_btn.config(text="Отключить")
        self.status_lbl.config(text=f"Подключено ({port_name})", foreground="green")
        self.append_log(f"[PC] Подключено к {port_name} @ {baud}. Ожидание калибровки MPU6050...")

    def disconnect(self):
        self.keys_down.clear()
        self._update_wasd_visuals()
        if self.tuning_active:
            self.stop_autotune(apply_best=False)
        self.stop_event.set()
        if self.rx_thread and self.rx_thread.is_alive():
            self.rx_thread.join(timeout=0.5)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

        self.connect_btn.config(text="Подключить")
        self.status_lbl.config(text="Отключено", foreground="red")
        self.append_log("[PC] Отключено.")

    def serial_reader_loop(self):
        buf = bytearray()
        while not self.stop_event.is_set():
            try:
                if not self.ser or not self.ser.is_open:
                    break
                data = self.ser.read(128)
                if data:
                    buf.extend(data)
                    while b"\n" in buf:
                        line_bytes, _, buf = buf.partition(b"\n")
                        line = line_bytes.decode("utf-8", errors="replace").strip()
                        if line:
                            self.rx_queue.put(line)
                else:
                    time.sleep(0.01)
            except Exception as e:
                self.rx_queue.put(f"__ERR__:{e}")
                break

    def send_raw(self, text: str):
        if not self.ser or not self.ser.is_open:
            return
        try:
            self.ser.write((text + "\n").encode("ascii"))
        except Exception as e:
            self.append_log(f"[ERR] Ошибка отправки: {e}")
            self.disconnect()

    # --------------------------------------------------------
    # ПОЛЗУНКИ И КНОПКИ PID
    # --------------------------------------------------------
    def set_param_ui(self, key: str, val: float, send_serial: bool = False):
        self.updating_ui = True
        scale = self.scales[key]
        if val > float(scale.cget("to")):
            scale.config(to=round(val * 1.2, 1))
            self.max_entries[key].set(str(scale.cget("to")))
        if val < float(scale.cget("from")):
            scale.config(from_=val)
        self.params[key]["val"] = val
        scale.set(val)
        self.entries[key].set(f"{val:.2f}")
        self.updating_ui = False
        if send_serial:
            self.send_raw(f"{key}{val:.2f}")

    def on_slider_move(self, key: str, val_str: str):
        if self.updating_ui:
            return
        val = float(val_str)
        self.params[key]["val"] = val
        self.entries[key].set(f"{val:.2f}")
        self.queue_param_send(key, val)

    def on_entry_commit(self, key: str):
        try:
            val = float(self.entries[key].get().replace(",", "."))
        except ValueError:
            self.entries[key].set(f"{self.params[key]['val']:.2f}")
            return
        self.set_param_ui(key, val, send_serial=True)
        self.root.focus_set()

    def on_max_change(self, key: str):
        try:
            new_max = float(self.max_entries[key].get().replace(",", "."))
            if new_max > float(self.scales[key].cget("from")):
                self.scales[key].config(to=new_max)
        except ValueError:
            self.max_entries[key].set(str(self.scales[key].cget("to")))
        self.root.focus_set()

    def queue_param_send(self, key: str, val: float):
        self.pending_cmds[key] = val
        if not self.throttle_scheduled:
            self.throttle_scheduled = True
            self.root.after(70, self.flush_pending_cmds)

    def flush_pending_cmds(self):
        self.throttle_scheduled = False
        if not self.pending_cmds:
            return
        items = list(self.pending_cmds.items())
        self.pending_cmds.clear()
        for key, val in items:
            self.send_raw(f"{key}{val:.2f}")

    def send_all_params(self):
        for key, cfg in self.params.items():
            self.send_raw(f"{key}{cfg['val']:.2f}")
        self.append_log("[PC] Все параметры PID отправлены в Arduino.")

    def soften_pid(self):
        new_p = round(self.params["p"]["val"] * 0.75, 1)
        new_d = round(self.params["d"]["val"] * 0.75, 2)
        self.set_param_ui("p", new_p, send_serial=True)
        self.set_param_ui("d", new_d, send_serial=True)
        self.append_log(f"[PC] Смягчено (-25%): Kp={new_p}, Kd={new_d}")

    def emergency_zero(self):
        self.keys_down.clear()
        self._update_wasd_visuals()
        self.send_raw("m0,0")
        if self.tuning_active:
            self.stop_autotune(apply_best=False)
        for key in ("p", "i", "d"):
            self.set_param_ui(key, 0.0, send_serial=True)
        self.append_log("[PC] ЭКСТРЕННЫЙ СБРОС: Kp=0, Ki=0, Kd=0")

    def copy_arduino_code(self):
        snippet = (
            f"float Kp = {self.params['p']['val']:.2f}f;\n"
            f"float Ki = {self.params['i']['val']:.2f}f;\n"
            f"float Kd = {self.params['d']['val']:.2f}f;\n"
            f"float setpoint = {self.params['s']['val']:.2f}f;\n"
        )
        self.root.clipboard_clear()
        self.root.clipboard_append(snippet)
        self.append_log("[PC] Код коэффициентов скопирован в буфер обмена!")

    # --------------------------------------------------------
    # САМООБУЧЕНИЕ (ARS / SPSA / TWIDDLE)
    # --------------------------------------------------------
    def toggle_autotune(self):
        if self.tuning_active:
            self.stop_autotune(apply_best=True)
        else:
            self.start_autotune()

    def start_autotune(self):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Нет подключения", "Сначала подключитесь к Arduino.")
            return

        for item in self.history_tree.get_children():
            self.history_tree.delete(item)

        sel = self.method_var.get()
        if sel.startswith("ARS"):
            self.tune_method = "ARS"
        elif sel.startswith("SPSA"):
            self.tune_method = "SPSA"
        else:
            self.tune_method = "TWIDDLE"

        p0 = [self.params["p"]["val"], self.params["i"]["val"], self.params["d"]["val"]]
        self.best_p = list(p0)
        self.cand_p = list(p0)
        self.best_loss = float("inf")
        self.tune_iter = 0

        self.tw_pos = 0
        self.tw_phase = "BASELINE"
        self.tw_dp = [max(p0[0] * 0.25, 15.0), max(p0[1] * 0.30, 2.0), max(p0[2] * 0.30, 1.0)]

        self.ars_baseline_done = False
        self.ars_no_improve = 0
        self.ars_radius = [max(p0[0] * 0.35, 25.0), max(p0[1] * 0.40, 3.0), max(p0[2] * 0.45, 2.0)]

        self.spsa_phase = "BASELINE"
        self.spsa_k = 0
        self.spsa_theta = list(p0)
        self.spsa_scales = [max(p0[0] * 0.25, 20.0), max(p0[1] * 0.30, 2.0), max(p0[2] * 0.35, 1.5)]

        self.tune_state = "WAIT_UPRIGHT"
        self.upright_since = None
        self.eval_samples = []
        self.tuning_active = True
        self.progress_var.set(0.0)
        self.method_combo.config(state="disabled")
        self.tune_btn.config(text="■ Остановить обучение")

        self.apply_candidate_to_robot(self.cand_p)
        self.tune_status_lbl.config(foreground="#1a5fb4")
        self.tune_status_var.set(f"[{self.tune_method}] Ожидание вертикали (< 8°)...")
        self.best_status_var.set("Лучший результат: ожидание базового замера...")

    def stop_autotune(self, apply_best: bool = True):
        self.tuning_active = False
        self.tune_state = "IDLE"
        self.progress_var.set(0.0)
        self.method_combo.config(state="readonly")
        self.tune_btn.config(text="▶ Старт обучения")
        if apply_best and self.best_loss < float("inf"):
            self.apply_best_params()
        self.tune_status_lbl.config(foreground="#1a5fb4")
        self.tune_status_var.set("Обучение остановлено.")

    def apply_best_params(self):
        for key, val in zip(("p", "i", "d"), self.best_p):
            self.set_param_ui(key, val, send_serial=True)
        self.append_log(
            f"[AutoTune] Применены лучшие: Kp={self.best_p[0]:.1f}, Ki={self.best_p[1]:.1f}, Kd={self.best_p[2]:.2f}"
        )

    def apply_candidate_to_robot(self, p_list):
        for key, val in zip(("p", "i", "d"), p_list):
            self.set_param_ui(key, round(val, 2), send_serial=True)

    def get_eval_duration(self) -> float:
        try:
            v = float(self.eval_sec_var.get().replace(",", "."))
            return max(1.2, min(15.0, v))
        except ValueError:
            return 2.5

    def get_tremble_weight(self) -> float:
        try:
            v = float(self.tremble_weight_var.get().replace(",", "."))
            return max(0.0, min(5.0, v))
        except ValueError:
            return 0.6

    def step_autotune(self, angle: float, out_val: float):
        if not self.tuning_active:
            return

        now = time.monotonic()
        setpoint = self.params["s"]["val"]
        err = abs(angle - setpoint)
        eval_dur = self.get_eval_duration()

        if self.tune_state == "WAIT_UPRIGHT":
            self.progress_var.set(0.0)
            if abs(angle) > 90.0:
                self.tune_status_lbl.config(foreground="#cc0000")
                self.tune_status_var.set(f"⚠ Датчик {angle:.1f}° (перевёрнут)! Проверьте MPU_UPSIDE_DOWN.")
                self.upright_since = None
                return

            if err < 8.0:
                if self.upright_since is None:
                    self.upright_since = now
                hold_need = 0.30
                wait_pct = min(100.0, ((now - self.upright_since) / hold_need) * 100.0)
                self.tune_status_lbl.config(foreground="#1a5fb4")
                self.tune_status_var.set(f"[{self.tune_method}] Вертикаль ОК... старт ({wait_pct:.0f}%)")
                if now - self.upright_since >= hold_need:
                    self.tune_state = "EVALUATING"
                    self.eval_start_time = now
                    self.eval_samples = []
            else:
                self.upright_since = None
                self.tune_status_lbl.config(foreground="#b35900")
                self.tune_status_var.set(
                    f"[{self.tune_method}] Попытка #{self.tune_iter + 1}: наклон {angle:.1f}°. Поставьте вертикально..."
                )

        elif self.tune_state == "EVALUATING":
            elapsed = now - self.eval_start_time
            self.eval_samples.append((angle - setpoint, out_val))

            if err > 30.0:
                loss, tremble = self.compute_loss(self.eval_samples, eval_dur, elapsed, fell=True)
                self.finish_episode(loss, tremble, elapsed, fell=True)
                return

            pct = min(100.0, (elapsed / eval_dur) * 100.0)
            self.progress_var.set(pct)
            self.tune_status_lbl.config(foreground="#1b5e20")
            self.tune_status_var.set(
                f"[{self.tune_method}] #{self.tune_iter + 1}: замер {elapsed:.1f}/{eval_dur:.1f}с "
                f"(Kp={self.cand_p[0]:.1f} Ki={self.cand_p[1]:.1f} Kd={self.cand_p[2]:.2f})"
            )

            if elapsed >= eval_dur:
                loss, tremble = self.compute_loss(self.eval_samples, eval_dur, elapsed, fell=False)
                self.finish_episode(loss, tremble, eval_dur, fell=False)

    def compute_loss(self, samples, target_dur: float, elapsed: float, fell: bool):
        if not samples:
            return 1e9, 0.0
        n = len(samples)
        mse = sum(e * e for e, _ in samples) / n
        out_rms = sum((o / 2000.0) ** 2 for _, o in samples) / n

        ang_jitter = 0.0
        out_jitter = 0.0
        if n > 1:
            ang_diffs = [samples[k][0] - samples[k - 1][0] for k in range(1, n)]
            out_diffs = [(samples[k][1] - samples[k - 1][1]) / 400.0 for k in range(1, n)]
            ang_jitter = sum(d * d for d in ang_diffs) / len(ang_diffs)
            out_jitter = sum(d * d for d in out_diffs) / len(out_diffs)

        w_tremble = self.get_tremble_weight()
        tremble_score = w_tremble * (out_jitter + 2.0 * ang_jitter)
        score = mse + 0.1 * out_rms + tremble_score

        if fell:
            return 1_000_000.0 + max(0.0, target_dur - elapsed) * 100_000.0 + score, tremble_score
        return score, tremble_score

    def finish_episode(self, loss: float, tremble: float, dur: float, fell: bool):
        self.tune_iter += 1
        probe_label = self.get_probe_label()
        is_best = loss < self.best_loss

        if fell:
            note = f"Упал на {dur:.1f}с"
            tag = "fell"
        elif is_best:
            note = "★ НОВЫЙ ЛУЧШИЙ!"
            tag = "best"
        else:
            note = "Хуже лучшего"
            tag = ""

        loss_disp = f"{loss:.0f}" if fell else f"{loss:.2f}"
        self.history_tree.insert(
            "", 0,
            values=(
                self.tune_iter, self.tune_method, probe_label,
                f"{self.cand_p[0]:.1f}", f"{self.cand_p[1]:.1f}", f"{self.cand_p[2]:.2f}",
                f"{dur:.1f}с", loss_disp, f"{tremble:.2f}", note
            ),
            tags=(tag,) if tag else ()
        )

        if self.tune_method == "ARS":
            done = self._step_ars(loss, is_best)
        elif self.tune_method == "SPSA":
            done = self._step_spsa(loss, is_best)
        else:
            done = self._step_twiddle(loss, is_best)

        loss_str = f"штраф {self.best_loss:.0f}" if self.best_loss >= 1e6 else f"{self.best_loss:.2f}"
        self.best_status_var.set(
            f"Лучший результат: Loss={loss_str} | Kp={self.best_p[0]:.1f}, Ki={self.best_p[1]:.1f}, Kd={self.best_p[2]:.2f}"
        )

        if done:
            self.append_log(f"[{self.tune_method}] Оптимизация завершена!")
            self.stop_autotune(apply_best=True)
            return

        self.apply_candidate_to_robot(self.cand_p)
        self.tune_state = "WAIT_UPRIGHT"
        self.upright_since = None

    def get_probe_label(self) -> str:
        if self.tune_method == "ARS":
            return "База" if not self.ars_baseline_done else "Прыжок±"
        if self.tune_method == "SPSA":
            return {"BASELINE": "База", "PLUS": "Град +Δ", "MINUS": "Град -Δ", "CHECK": "Шаг града"}[self.spsa_phase]
        if self.tw_phase == "BASELINE":
            return "База"
        names = ("Kp", "Ki", "Kd")
        sign = "+" if self.tw_phase == "TRY_POS" else "-"
        return f"{names[self.tw_order[self.tw_pos]]}{sign}"

    def _step_ars(self, loss: float, is_best: bool) -> bool:
        if not self.ars_baseline_done:
            self.ars_baseline_done = True
            self.best_loss = loss
            self.best_p = list(self.cand_p)
        elif is_best:
            self.best_loss = loss
            self.best_p = list(self.cand_p)
            self.ars_no_improve = 0
        else:
            self.ars_no_improve += 1
            if self.ars_no_improve >= 5:
                self.ars_radius = [r * 0.72 for r in self.ars_radius]
                self.ars_no_improve = 0

        if sum(self.ars_radius) < 2.0:
            return True

        self.cand_p = [
            max(5.0, self.best_p[0] + random.uniform(-1.0, 1.0) * self.ars_radius[0]),
            max(0.0, self.best_p[1] + random.uniform(-1.0, 1.0) * self.ars_radius[1]),
            max(0.2, self.best_p[2] + random.uniform(-1.0, 1.0) * self.ars_radius[2]),
        ]
        return False

    def _step_spsa(self, loss: float, is_best: bool) -> bool:
        decay = 1.0 / (1.0 + 0.12 * self.spsa_k)

        if self.spsa_phase == "BASELINE":
            self.best_loss = loss
            self.best_p = list(self.cand_p)
            self.spsa_theta = list(self.cand_p)
            self._spsa_prepare_plus(decay)
            return False

        if is_best:
            self.best_loss = loss
            self.best_p = list(self.cand_p)

        if self.spsa_phase == "PLUS":
            self.spsa_loss_plus = loss
            self.spsa_phase = "MINUS"
            self.cand_p = [
                max(0.0, self.spsa_theta[i] - decay * self.spsa_scales[i] * self.spsa_dir[i])
                for i in range(3)
            ]
            return False

        if self.spsa_phase == "MINUS":
            self.spsa_loss_minus = loss
            if self.spsa_loss_plus < 1e6 and self.spsa_loss_minus < 1e6:
                grad = (self.spsa_loss_plus - self.spsa_loss_minus) / (
                    self.spsa_loss_plus + self.spsa_loss_minus + 1e-6
                )
                p_next = [
                    max(0.0, self.spsa_theta[i] - 0.85 * decay * self.spsa_scales[i] * grad * self.spsa_dir[i])
                    for i in range(3)
                ]
                self.spsa_theta = list(p_next)
                self.cand_p = list(p_next)
                self.spsa_phase = "CHECK"
                return False
            else:
                self.spsa_theta = list(self.best_p)
                self.spsa_k += 1
                self._spsa_prepare_plus(1.0 / (1.0 + 0.12 * self.spsa_k))
                return decay < 0.15

        if self.spsa_phase == "CHECK":
            if not is_best:
                self.spsa_theta = [0.5 * self.spsa_theta[i] + 0.5 * self.best_p[i] for i in range(3)]
            self.spsa_k += 1
            next_decay = 1.0 / (1.0 + 0.12 * self.spsa_k)
            if next_decay < 0.15:
                return True
            self._spsa_prepare_plus(next_decay)
            return False

        return False

    def _spsa_prepare_plus(self, decay: float):
        self.spsa_dir = [random.choice((-1, 1)) for _ in range(3)]
        self.spsa_phase = "PLUS"
        self.cand_p = [
            max(0.0, self.spsa_theta[i] + decay * self.spsa_scales[i] * self.spsa_dir[i])
            for i in range(3)
        ]

    def _step_twiddle(self, loss: float, is_best: bool) -> bool:
        idx = self.tw_order[self.tw_pos]

        if self.tw_phase == "BASELINE":
            self.best_loss = loss
            self.best_p = list(self.cand_p)
            self.tw_pos = 0
            idx = self.tw_order[0]
            self.tw_phase = "TRY_POS"
            self.cand_p = list(self.best_p)
            self.cand_p[idx] += self.tw_dp[idx]
            return False

        if self.tw_phase == "TRY_POS":
            if is_best:
                self.best_loss = loss
                self.best_p = list(self.cand_p)
                self.tw_dp[idx] *= 1.15
                self._tw_next_axis()
            else:
                self.tw_phase = "TRY_NEG"
                self.cand_p = list(self.best_p)
                self.cand_p[idx] = max(0.0, self.best_p[idx] - self.tw_dp[idx])
        elif self.tw_phase == "TRY_NEG":
            if is_best:
                self.best_loss = loss
                self.best_p = list(self.cand_p)
                self.tw_dp[idx] *= 1.15
            else:
                self.tw_dp[idx] *= 0.80
            self._tw_next_axis()

        return sum(self.tw_dp) < 1.5

    def _tw_next_axis(self):
        self.tw_pos = (self.tw_pos + 1) % 3
        idx = self.tw_order[self.tw_pos]
        self.tw_phase = "TRY_POS"
        self.cand_p = list(self.best_p)
        self.cand_p[idx] += self.tw_dp[idx]

    # --------------------------------------------------------
    # АВТОПОДСТРОЙКА SETPOINT
    # --------------------------------------------------------
    def step_auto_setpoint(self, angle: float, out_val: float):
        if not self.auto_setpoint_var.get() or self.keys_down:
            return
        if self.tuning_active and self.tune_state == "EVALUATING":
            return

        sp = self.params["s"]["val"]
        if abs(angle - sp) > 12.0 or abs(out_val) < 10.0:
            return

        sp_new = max(-8.0, min(8.0, sp + 0.000015 * out_val))
        self.params["s"]["val"] = sp_new

        now = time.monotonic()
        if now - self.last_setpoint_send >= 0.35:
            self.last_setpoint_send = now
            self.set_param_ui("s", sp_new, send_serial=True)

    # --------------------------------------------------------
    # ТЕЛЕМЕТРИЯ И ГРАФИК
    # --------------------------------------------------------
    def process_rx_queue(self):
        updated_graph = False
        while not self.rx_queue.empty():
            line = self.rx_queue.get_nowait()
            if line.startswith("__ERR__:"):
                self.append_log(f"[ERR] Соединение разорвано: {line[8:]}")
                self.disconnect()
                break

            if line.startswith("Ang:"):
                ang, out_v = self.parse_telemetry(line)
                if ang is not None:
                    updated_graph = True
                    self.step_auto_setpoint(ang, out_v)
                    self.step_autotune(ang, out_v)
            else:
                self.append_log(f"[Arduino] {line}")

        if updated_graph:
            self.draw_graph()

        self.root.after(30, self.process_rx_queue)

    def parse_telemetry(self, line: str):
        try:
            parts = line.split(",")
            vals = {}
            for part in parts:
                k, v = part.split(":")
                vals[k.strip()] = float(v.strip())

            ang = vals.get("Ang")
            out_v = vals.get("Out", 0.0)

            if ang is not None:
                self.tele_vars["Ang"].set(f"Ang: {ang:.2f}°")
                self.angle_hist.append(ang)
            if "P" in vals:
                self.tele_vars["P"].set(f"P: {vals['P']:.1f}")
            if "I" in vals:
                self.tele_vars["I"].set(f"I: {vals['I']:.1f}")
            if "D" in vals:
                self.tele_vars["D"].set(f"D: {vals['D']:.1f}")
            if "Out" in vals:
                self.tele_vars["Out"].set(f"Out: {out_v:.0f}")
                self.out_hist.append(out_v)

            return ang, out_v
        except Exception:
            return None, None

    def draw_graph(self):
        c = self.canvas
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 20 or h < 20:
            return

        c.delete("all")
        mid_y = h / 2.0

        c.create_line(0, mid_y, w, mid_y, fill="#555555", dash=(4, 4))
        for deg in (-30, -15, 15, 30):
            y = mid_y - (deg / 45.0) * (h * 0.45)
            c.create_line(0, y, w, y, fill="#2a2d35")
            c.create_text(6, y - 7, text=f"{deg}°", fill="#666", anchor="w", font=("Consolas", 8))

        sp = max(-45.0, min(45.0, self.params["s"]["val"]))
        sp_y = mid_y - (sp / 45.0) * (h * 0.45)
        c.create_line(0, sp_y, w, sp_y, fill="#33aa55", dash=(3, 3))

        dx = w / float(self.max_points - 1)

        out_pts = []
        for idx, val in enumerate(self.out_hist):
            x = idx * dx
            clamped = max(-8000.0, min(8000.0, val))
            y = mid_y - (clamped / 8000.0) * (h * 0.45)
            out_pts.extend((x, y))
        if len(out_pts) >= 4:
            c.create_line(*out_pts, fill="#e05252", width=1.5)

        ang_pts = []
        for idx, val in enumerate(self.angle_hist):
            x = idx * dx
            clamped = max(-45.0, min(45.0, val))
            y = mid_y - (clamped / 45.0) * (h * 0.45)
            ang_pts.extend((x, y))
        if len(ang_pts) >= 4:
            c.create_line(*ang_pts, fill="#4da6ff", width=2)

    def append_log(self, msg: str):
        self.log_text.config(state="normal")
        self.log_text.insert(tk.END, msg + "\n")
        self.log_text.see(tk.END)
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > 250:
            self.log_text.delete("1.0", "2.0")
        self.log_text.config(state="disabled")

    def on_close(self):
        self.keys_down.clear()
        self.send_raw("m0,0")
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = PIDTunerApp(root)
    root.mainloop()
