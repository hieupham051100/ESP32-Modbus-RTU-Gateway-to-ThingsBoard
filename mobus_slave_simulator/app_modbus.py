#!/usr/bin/env python3
"""
Modbus RTU Multi-Slave Simulator - GUI
Yêu cầu: pip install "pymodbus==3.6.9" pyserial
Chạy:    python modbus_slave_gui.py
"""

import struct
import threading
import time
import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox
from datetime import datetime

try:
    from pymodbus.server import StartSerialServer
    from pymodbus.datastore import (
        ModbusSequentialDataBlock,
        ModbusSlaveContext,
        ModbusServerContext,
    )
    from pymodbus.framer import ModbusRtuFramer
    import serial.tools.list_ports
    PYMODBUS_OK = True
except ImportError as e:
    PYMODBUS_OK = False
    IMPORT_ERROR = str(e)

# ══════════════════════════════════════════════════════════════════
#  HELPER
# ══════════════════════════════════════════════════════════════════
def float_to_regs(v):
    raw = struct.pack(">f", float(v))
    hi = struct.unpack(">H", raw[0:2])[0]
    lo = struct.unpack(">H", raw[2:4])[0]
    # ESP-IDF PARAM_TYPE_FLOAT copies raw bytes into little-endian float storage.
    # Send low word first so registers [lo, hi] become bytes CD AB on ESP32.
    return [lo, hi]

def regs_to_float(lo, hi):
    raw = struct.pack(">HH", hi, lo)
    return struct.unpack(">f", raw)[0]

SLAVE_NAMES = {
    1: "ES35-SW (SHT35)",
    2: "PM-2133D",
    3: "VFD Inverter",
    4: "ADAM-6050",
    5: "Moxa ioLogik R1200",
}

PARAM_DEFS = {
    1: [
        {"name": "S1_ES35_Temperature", "area": "hr", "addr": 0, "kind": "u16", "scale": 0.1, "unit": "C", "signed": True},
        {"name": "S1_ES35_Humidity", "area": "hr", "addr": 1, "kind": "u16", "scale": 0.1, "unit": "%rH"},
        {"name": "S1_ES35_AlarmTempHi", "area": "hr", "addr": 2, "kind": "u16", "scale": 0.1, "unit": "C"},
        {"name": "S1_ES35_AlarmTempLo", "area": "hr", "addr": 3, "kind": "u16", "scale": 0.1, "unit": "C", "signed": True},
        {"name": "S1_ES35_SlaveAddrCfg", "area": "hr", "addr": 10, "kind": "u16", "scale": 1.0, "unit": "--"},
    ],
    2: [
        {"name": "S2_PM2133_VoltA", "area": "ir", "addr": 0, "kind": "float", "unit": "V"},
        {"name": "S2_PM2133_VoltB", "area": "ir", "addr": 2, "kind": "float", "unit": "V"},
        {"name": "S2_PM2133_VoltC", "area": "ir", "addr": 4, "kind": "float", "unit": "V"},
        {"name": "S2_PM2133_CurrA", "area": "ir", "addr": 6, "kind": "float", "unit": "A"},
        {"name": "S2_PM2133_CurrB", "area": "ir", "addr": 8, "kind": "float", "unit": "A"},
        {"name": "S2_PM2133_CurrC", "area": "ir", "addr": 10, "kind": "float", "unit": "A"},
        {"name": "S2_PM2133_ActivePwrTotal", "area": "ir", "addr": 12, "kind": "float", "unit": "kW"},
        {"name": "S2_PM2133_ReactPwrTotal", "area": "ir", "addr": 14, "kind": "float", "unit": "kVAR"},
        {"name": "S2_PM2133_ApparPwrTotal", "area": "ir", "addr": 16, "kind": "float", "unit": "kVA"},
        {"name": "S2_PM2133_PFTotal", "area": "ir", "addr": 18, "kind": "float", "unit": "PF"},
        {"name": "S2_PM2133_Frequency", "area": "ir", "addr": 20, "kind": "float", "unit": "Hz"},
        {"name": "S2_PM2133_EnergyKWh", "area": "ir", "addr": 22, "kind": "float", "unit": "kWh"},
        {"name": "S2_PM2133_CT_Ratio", "area": "hr", "addr": 0, "kind": "u16", "scale": 1.0, "unit": "--"},
        {"name": "S2_PM2133_ResetEnergy", "area": "hr", "addr": 5, "kind": "u16", "scale": 1.0, "unit": "--"},
    ],
    3: [
        {"name": "S3_VFD_OutputFreq", "area": "ir", "addr": 0, "kind": "u16", "scale": 0.01, "unit": "Hz"},
        {"name": "S3_VFD_OutputCurr", "area": "ir", "addr": 1, "kind": "u16", "scale": 0.1, "unit": "A"},
        {"name": "S3_VFD_DcBusVolt", "area": "ir", "addr": 2, "kind": "u16", "scale": 1.0, "unit": "V"},
        {"name": "S3_VFD_OutputTorque", "area": "ir", "addr": 3, "kind": "u16", "scale": 0.1, "unit": "%"},
        {"name": "S3_VFD_FreqSetpoint", "area": "hr", "addr": 0, "kind": "u16", "scale": 0.01, "unit": "Hz"},
        {"name": "S3_VFD_AccelTime", "area": "hr", "addr": 1, "kind": "u16", "scale": 0.1, "unit": "s"},
        {"name": "S3_VFD_DecelTime", "area": "hr", "addr": 2, "kind": "u16", "scale": 0.1, "unit": "s"},
        {"name": "S3_VFD_MaxFreq", "area": "hr", "addr": 3, "kind": "u16", "scale": 0.01, "unit": "Hz"},
        {"name": "S3_VFD_RunStop", "area": "co", "addr": 0, "kind": "bit", "unit": "on/off"},
        {"name": "S3_VFD_FwdRev", "area": "co", "addr": 1, "kind": "bit", "unit": "on/off"},
        {"name": "S3_VFD_FaultReset", "area": "co", "addr": 2, "kind": "bit", "unit": "on/off"},
        {"name": "S3_VFD_IsRunning", "area": "di", "addr": 0, "kind": "bit", "unit": "on/off"},
        {"name": "S3_VFD_AtSpeed", "area": "di", "addr": 1, "kind": "bit", "unit": "on/off"},
        {"name": "S3_VFD_FaultActive", "area": "di", "addr": 2, "kind": "bit", "unit": "on/off"},
    ],
    4: [
        {"name": "S4_ADAM_DO_Ch0", "area": "co", "addr": 16, "kind": "bit", "unit": "on/off"},
        {"name": "S4_ADAM_DO_Ch1", "area": "co", "addr": 17, "kind": "bit", "unit": "on/off"},
        {"name": "S4_ADAM_DO_Ch2", "area": "co", "addr": 18, "kind": "bit", "unit": "on/off"},
        {"name": "S4_ADAM_DI_Ch0", "area": "di", "addr": 0, "kind": "bit", "unit": "on/off"},
        {"name": "S4_ADAM_DI_Ch1", "area": "di", "addr": 1, "kind": "bit", "unit": "on/off"},
        {"name": "S4_ADAM_DI_Ch2", "area": "di", "addr": 2, "kind": "bit", "unit": "on/off"},
        {"name": "S4_ADAM_WatchdogEn", "area": "hr", "addr": 120, "kind": "u16", "scale": 1.0, "unit": "--"},
        {"name": "S4_ADAM_WatchdogTimeout", "area": "hr", "addr": 121, "kind": "u16", "scale": 1.0, "unit": "s"},
    ],
    5: [
        {"name": "S5_Moxa_AI_Ch0", "area": "hr", "addr": 0, "kind": "ai_moxa", "unit": "mA"},
        {"name": "S5_Moxa_AI_Ch1", "area": "hr", "addr": 1, "kind": "ai_moxa", "unit": "mA"},
        {"name": "S5_Moxa_AI_Ch2", "area": "hr", "addr": 2, "kind": "ai_moxa", "unit": "mA"},
        {"name": "S5_Moxa_AI_Ch3", "area": "hr", "addr": 3, "kind": "ai_moxa", "unit": "mA"},
        {"name": "S5_Moxa_DO_Ch0", "area": "co", "addr": 0, "kind": "bit", "unit": "on/off"},
        {"name": "S5_Moxa_DO_Ch1", "area": "co", "addr": 1, "kind": "bit", "unit": "on/off"},
        {"name": "S5_Moxa_DI_Ch0", "area": "di", "addr": 0, "kind": "bit", "unit": "on/off"},
        {"name": "S5_Moxa_DI_Ch1", "area": "di", "addr": 1, "kind": "bit", "unit": "on/off"},
        {"name": "S5_Moxa_DI_Ch2", "area": "di", "addr": 2, "kind": "bit", "unit": "on/off"},
    ],
}

def get_ports():
    fallback_ports = [f"COM{i}" for i in range(1, 21)] + ["/dev/ttyUSB0"]
    try:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        for port in fallback_ports:
            if port not in ports:
                ports.append(port)
        return ports
    except:
        return fallback_ports

# ══════════════════════════════════════════════════════════════════
#  SLAVE DATA MODEL
# ══════════════════════════════════════════════════════════════════
class SlaveData:
    def __init__(self, slave_id, name=None):
        self.id = slave_id
        self.name = name or SLAVE_NAMES.get(slave_id, f"Slave {slave_id}")
        self.hr = [0] * 130
        self.ir = [0] * 64
        self.co = [False] * 32
        self.di = [False] * 32
        self.co_widgets = {}
        self.di_widgets = {}
        self._load_defaults()

    def _set_float(self, regs, addr, value):
        hi, lo = float_to_regs(value)
        regs[addr] = hi
        regs[addr + 1] = lo

    def _load_defaults(self):
        if self.id == 1:
            # ES35-SW: holding U16 x10
            self.hr[0] = 253       # 25.3 C
            self.hr[1] = 641       # 64.1 %rH
            self.hr[2] = 350       # high alarm 35.0 C
            self.hr[3] = 180       # low alarm 18.0 C
            self.hr[10] = 1
        elif self.id == 2:
            # PM-2133D: input float, holding config
            for addr, val in [
                (0, 220.5), (2, 221.1), (4, 219.8),
                (6, 12.4), (8, 11.9), (10, 12.1),
                (12, 7.85), (14, 1.20), (16, 8.10),
                (18, 0.97), (20, 50.0), (22, 12345.6),
            ]:
                self._set_float(self.ir, addr, val)
            self.hr[0] = 100
            self.hr[5] = 0
        elif self.id == 3:
            # VFD: U16 scaled values, coils and discrete status
            self.ir[0] = 5000      # 50.00 Hz
            self.ir[1] = 123       # 12.3 A
            self.ir[2] = 540       # 540 V
            self.ir[3] = 825       # 82.5 %
            self.hr[0] = 5000
            self.hr[1] = 100       # 10.0 s
            self.hr[2] = 100
            self.hr[3] = 6000
            self.co[0] = True
            self.co[1] = False
            self.co[2] = False
            self.di[0] = True
            self.di[1] = True
            self.di[2] = False
        elif self.id == 4:
            # ADAM-6050: DO at coils 16..18, DI at 0..2, config HR 120..121
            self.co[16] = True
            self.co[17] = False
            self.co[18] = True
            self.di[0] = True
            self.di[1] = False
            self.di[2] = True
            self.hr[120] = 1
            self.hr[121] = 30
        elif self.id == 5:
            # Moxa ioLogik: AI raw 0..65535 maps to 4..20 mA
            self.hr[0] = 8192
            self.hr[1] = 24576
            self.hr[2] = 40960
            self.hr[3] = 57344
            self.co[0] = True
            self.co[1] = False
            self.di[0] = True
            self.di[1] = True
            self.di[2] = False

    def make_context(self):
        return ModbusSlaveContext(
            di=ModbusSequentialDataBlock(0, [int(x) for x in self.di]),
            co=ModbusSequentialDataBlock(0, [int(x) for x in self.co]),
            hr=ModbusSequentialDataBlock(0, self.hr[:]),
            ir=ModbusSequentialDataBlock(0, self.ir[:]),
            zero_mode=True,
        )

# ══════════════════════════════════════════════════════════════════
#  MAIN APPLICATION
# ══════════════════════════════════════════════════════════════════
class ModbusSlaveApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Modbus RTU Slave Simulator")
        self.geometry("900x680")
        self.resizable(True, True)
        self.configure(bg="#f5f5f5")

        self.slaves = {}          # id -> SlaveData
        self.mb_contexts = {}     # id -> ModbusSlaveContext (live)
        self.server_thread = None
        self.running = False
        self.start_time = None
        self.rx_count = 0
        self.tx_count = 0
        self.current_slave = None

        self._build_ui()
        for sid in range(1, 6):
            self._add_slave(sid, SLAVE_NAMES[sid])
        self.new_id_var.set("6")
        self._tick()
        self._auto_refresh()
        if not PYMODBUS_OK:
            self.log(f"[ERROR] {IMPORT_ERROR}", "error")
            self.log("Chạy: pip install \"pymodbus==3.6.9\" pyserial", "warn")

    # ── BUILD UI ──────────────────────────────────────────────────
    def _build_ui(self):
        # ── TOP TOOLBAR ──
        top = tk.Frame(self, bg="#2c3e50", pady=6, padx=10)
        top.pack(fill=tk.X)

        tk.Label(top, text="Modbus Slave Simulator", bg="#2c3e50",
                 fg="white", font=("Segoe UI", 12, "bold")).pack(side=tk.LEFT)

        # Status
        self.status_lbl = tk.Label(top, text="● Offline", bg="#2c3e50",
                                   fg="#e74c3c", font=("Segoe UI", 10))
        self.status_lbl.pack(side=tk.RIGHT, padx=10)

        # ── CONFIG BAR ──
        cfg = tk.Frame(self, bg="#ecf0f1", pady=5, padx=10,
                       relief=tk.FLAT, bd=0)
        cfg.pack(fill=tk.X)

        def lbl(parent, text):
            tk.Label(parent, text=text, bg="#ecf0f1",
                     font=("Segoe UI", 9), fg="#555").pack(side=tk.LEFT, padx=(8,2))

        lbl(cfg, "Port")
        self.port_var = tk.StringVar()
        ports = get_ports()
        self.port_cb = ttk.Combobox(cfg, textvariable=self.port_var,
                                    values=ports, width=12)
        self.port_cb.set("COM9" if "COM9" in ports else ports[0]); self.port_cb.pack(side=tk.LEFT)

        lbl(cfg, "Baud")
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(cfg, textvariable=self.baud_var,
                     values=["9600","19200","57600","115200"],
                     width=8, state="readonly").pack(side=tk.LEFT)

        lbl(cfg, "Parity")
        self.parity_var = tk.StringVar(value="None")
        ttk.Combobox(cfg, textvariable=self.parity_var,
                     values=["None","Even","Odd"],
                     width=6, state="readonly").pack(side=tk.LEFT)

        self.conn_btn = tk.Button(cfg, text="▶  Connect",
                                  bg="#27ae60", fg="white",
                                  font=("Segoe UI", 9, "bold"),
                                  relief=tk.FLAT, padx=12, pady=3,
                                  cursor="hand2", command=self._toggle_connect)
        self.conn_btn.pack(side=tk.LEFT, padx=10)

        # Refresh ports
        tk.Button(cfg, text="⟳", bg="#ecf0f1", relief=tk.FLAT,
                  cursor="hand2", font=("Segoe UI", 11),
                  command=self._refresh_ports).pack(side=tk.LEFT)

        # ── STATS ──
        stat = tk.Frame(self, bg="#f5f5f5", pady=4, padx=10)
        stat.pack(fill=tk.X)

        self.stat_vars = {}
        for label, key in [("Slaves active","slaves"),("RX","rx"),("TX","tx"),("Uptime","uptime")]:
            f = tk.Frame(stat, bg="white", relief=tk.FLAT, bd=1,
                         highlightbackground="#ddd", highlightthickness=1)
            f.pack(side=tk.LEFT, padx=4, ipadx=10, ipady=4)
            self.stat_vars[key] = tk.StringVar(value="0" if key!="uptime" else "00:00")
            tk.Label(f, textvariable=self.stat_vars[key], bg="white",
                     font=("Segoe UI", 14, "bold"), fg="#2c3e50").pack()
            tk.Label(f, text=label, bg="white",
                     font=("Segoe UI", 8), fg="#888").pack()

        # ── SLAVE TABS + ADD ──
        slave_bar = tk.Frame(self, bg="#f5f5f5", pady=4, padx=10)
        slave_bar.pack(fill=tk.X)

        tk.Label(slave_bar, text="Slaves:", bg="#f5f5f5",
                 font=("Segoe UI", 9, "bold"), fg="#555").pack(side=tk.LEFT)

        self.slave_btn_frame = tk.Frame(slave_bar, bg="#f5f5f5")
        self.slave_btn_frame.pack(side=tk.LEFT, padx=6)

        # Add slave controls
        tk.Label(slave_bar, text="Add ID:", bg="#f5f5f5",
                 font=("Segoe UI", 9), fg="#555").pack(side=tk.LEFT, padx=(10,2))
        self.new_id_var = tk.StringVar(value="2")
        tk.Spinbox(slave_bar, from_=1, to=247, width=4,
                   textvariable=self.new_id_var,
                   font=("Segoe UI", 9)).pack(side=tk.LEFT)
        tk.Label(slave_bar, text="Name:", bg="#f5f5f5",
                 font=("Segoe UI", 9), fg="#555").pack(side=tk.LEFT, padx=(8,2))
        self.new_name_var = tk.StringVar()
        tk.Entry(slave_bar, textvariable=self.new_name_var,
                 width=20, font=("Segoe UI", 9)).pack(side=tk.LEFT)
        tk.Button(slave_bar, text="+ Add Slave",
                  bg="#2980b9", fg="white", relief=tk.FLAT,
                  font=("Segoe UI", 9), padx=8, pady=2,
                  cursor="hand2",
                  command=lambda: self._add_slave(int(self.new_id_var.get()),
                                                  self.new_name_var.get().strip() or None)
                  ).pack(side=tk.LEFT, padx=6)

        # ── MAIN PANE ──
        pane = tk.PanedWindow(self, orient=tk.VERTICAL, bg="#f5f5f5",
                              sashrelief=tk.FLAT, sashwidth=6)
        pane.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0,6))

        # Register notebook
        self.nb = ttk.Notebook(pane)
        pane.add(self.nb, height=400)

        # Log
        log_frame = tk.Frame(pane, bg="#1e1e1e")
        pane.add(log_frame, height=160)

        tk.Label(log_frame, text=" Activity Log", bg="#1e1e1e",
                 fg="#aaa", font=("Segoe UI", 9, "bold"),
                 anchor=tk.W).pack(fill=tk.X)
        self.log_box = scrolledtext.ScrolledText(
            log_frame, bg="#1e1e1e", fg="#00ff88",
            font=("Consolas", 10), relief=tk.FLAT,
            state=tk.DISABLED, wrap=tk.WORD)
        self.log_box.pack(fill=tk.BOTH, expand=True)
        self.log_box.tag_config("error", foreground="#ff5555")
        self.log_box.tag_config("warn",  foreground="#f1c40f")
        self.log_box.tag_config("info",  foreground="#5dade2")
        self.log_box.tag_config("rx",    foreground="#2ecc71")

        tk.Button(log_frame, text="Clear log", bg="#1e1e1e", fg="#666",
                  relief=tk.FLAT, font=("Segoe UI", 8),
                  command=self._clear_log).pack(anchor=tk.E, padx=4, pady=2)

    # ── SLAVE MANAGEMENT ─────────────────────────────────────────
    def _slave_title(self, sd):
        return f"Slave #{sd.id} - {sd.name}"

    def _add_slave(self, sid, name=None):
        if sid in self.slaves:
            messagebox.showwarning("Duplicate", f"Slave ID {sid} đã tồn tại!")
            return
        if not 1 <= sid <= 247:
            messagebox.showwarning("Invalid", "Slave ID phải từ 1 đến 247")
            return

        sd = SlaveData(sid, name)
        self.slaves[sid] = sd
        self.current_slave = sid

        # Build tab
        tab = tk.Frame(self.nb, bg="#f9f9f9")
        self.nb.add(tab, text=f"  {self._slave_title(sd)}  ")

        # Sub-notebook for register types
        snb = ttk.Notebook(tab)
        snb.pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

        self._build_param_tab(snb, sd)
        self._build_hr_tab(snb, sd)
        self._build_ir_tab(snb, sd)
        self._build_coil_tab(snb, sd)
        self._build_discrete_tab(snb, sd)

        # Remove button
        btn_row = tk.Frame(tab, bg="#f9f9f9")
        btn_row.pack(fill=tk.X, padx=6, pady=2)
        tk.Button(btn_row, text=f"✕  Remove Slave #{sid}",
                  bg="#e74c3c", fg="white", relief=tk.FLAT,
                  font=("Segoe UI", 9), padx=8,
                  cursor="hand2",
                  command=lambda s=sid: self._remove_slave(s)
                  ).pack(side=tk.RIGHT)

        self.stat_vars["slaves"].set(str(len(self.slaves)))
        self.new_id_var.set(str(sid + 1))
        if hasattr(self, "new_name_var"):
            self.new_name_var.set("")
        self.log(f"Added {self._slave_title(sd)}", "info")

    def _remove_slave(self, sid):
        if len(self.slaves) <= 1:
            messagebox.showwarning("Warning", "Cần ít nhất 1 slave!")
            return
        # Remove notebook tab
        for i in range(self.nb.index("end")):
            if f"Slave #{sid}" in self.nb.tab(i, "text"):
                self.nb.forget(i)
                break
        del self.slaves[sid]
        if sid in self.mb_contexts:
            del self.mb_contexts[sid]
        self.stat_vars["slaves"].set(str(len(self.slaves)))
        self.log(f"Removed Slave #{sid}", "warn")

    # ── REGISTER TABS ─────────────────────────────────────────────
    def _reg_table(self, parent, columns, rows_data):
        frame = tk.Frame(parent, bg="white")
        frame.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        tree = ttk.Treeview(frame, columns=columns, show="headings",
                            height=12, selectmode="browse")
        col_widths = {"Addr":70,"Dec":90,"Hex":90,"Float":110,
                      "Mode":60,"Value":90,"State":70}
        for c in columns:
            tree.heading(c, text=c)
            tree.column(c, width=col_widths.get(c,90), anchor=tk.CENTER)

        vsb = ttk.Scrollbar(frame, orient=tk.VERTICAL, command=tree.yview)
        tree.configure(yscrollcommand=vsb.set)
        tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        vsb.pack(side=tk.RIGHT, fill=tk.Y)

        for row in rows_data:
            tree.insert("", tk.END, values=row)
        return tree

    def _area(self, sd, area):
        return {"hr": sd.hr, "ir": sd.ir, "co": sd.co, "di": sd.di}[area]

    def _param_raw(self, sd, p):
        arr = self._area(sd, p["area"])
        a = p["addr"]
        if p["kind"] == "float":
            return f"{arr[a]},{arr[a+1]}"
        if p["kind"] == "bit":
            return "1" if arr[a] else "0"
        return str(arr[a])

    def _param_value(self, sd, p):
        arr = self._area(sd, p["area"])
        a = p["addr"]
        kind = p["kind"]
        if kind == "float":
            return regs_to_float(arr[a], arr[a+1])
        if kind == "bit":
            return 1.0 if arr[a] else 0.0
        raw = int(arr[a])
        if p.get("signed") and raw >= 0x8000:
            raw -= 0x10000
        if kind == "ai_moxa":
            return 4.0 + (raw * 16.0 / 65535.0)
        return raw * float(p.get("scale", 1.0))

    def _set_param_value(self, sd, p, value_text):
        arr = self._area(sd, p["area"])
        a = p["addr"]
        kind = p["kind"]
        if kind == "float":
            regs = float_to_regs(float(value_text))
            arr[a] = regs[0]
            arr[a + 1] = regs[1]
            return
        if kind == "bit":
            txt = value_text.strip().lower()
            arr[a] = txt in ("1", "on", "true", "run", "yes")
            return
        value = float(value_text)
        if kind == "ai_moxa":
            raw = round((value - 4.0) * 65535.0 / 16.0)
        else:
            raw = round(value / float(p.get("scale", 1.0)))
        arr[a] = int(raw) & 0xFFFF

    def _param_rows(self, sd):
        rows = []
        for p in PARAM_DEFS.get(sd.id, []):
            val = self._param_value(sd, p)
            value = "ON" if p["kind"] == "bit" and val else "OFF" if p["kind"] == "bit" else f"{val:.3f}"
            addr_prefix = {"hr": "4", "ir": "3", "co": "0", "di": "1"}[p["area"]]
            rows.append((p["name"], p["area"].upper(), f"{addr_prefix}{p['addr']:04d}",
                         self._param_raw(sd, p), value, p["unit"]))
        return rows

    def _build_param_tab(self, nb, sd):
        tab = tk.Frame(nb, bg="white")
        nb.add(tab, text=" Parameters ")

        tree = self._reg_table(
            tab,
            ("Name", "Area", "Addr", "Raw", "Value", "Unit"),
            self._param_rows(sd),
        )
        tree.column("Name", width=220, anchor=tk.W)
        tree.column("Area", width=60)
        tree.column("Addr", width=70)
        tree.column("Raw", width=100)
        tree.column("Value", width=100)
        tree.column("Unit", width=70)

        edit = tk.Frame(tab, bg="white", pady=4)
        edit.pack(fill=tk.X, padx=6)
        tk.Label(edit, text="Value:", bg="white", font=("Segoe UI",9)).pack(side=tk.LEFT)
        val_e = tk.Entry(edit, width=12, font=("Segoe UI",9))
        val_e.pack(side=tk.LEFT, padx=4)

        params = PARAM_DEFS.get(sd.id, [])

        def selected_param():
            sel = tree.selection()
            if not sel:
                raise ValueError("Select a parameter row first")
            idx = tree.index(sel[0])
            return params[idx]

        def refresh():
            for item in tree.get_children():
                tree.delete(item)
            for row in self._param_rows(sd):
                tree.insert("", tk.END, values=row)

        def on_select(_event=None):
            try:
                p = selected_param()
                val = self._param_value(sd, p)
                val_e.delete(0, tk.END)
                val_e.insert(0, "1" if p["kind"] == "bit" and val else "0" if p["kind"] == "bit" else f"{val:.3f}")
            except Exception:
                pass

        def set_value():
            try:
                p = selected_param()
                self._set_param_value(sd, p, val_e.get())
                refresh()
                self._sync_context(sd)
                self.log(f"Slave#{sd.id} {p['name']} = {val_e.get()} {p['unit']}","info")
            except Exception as ex:
                self.log(str(ex), "error")

        tree.bind("<<TreeviewSelect>>", on_select)
        tk.Button(edit, text="Set value", bg="#2980b9", fg="white",
                  relief=tk.FLAT, font=("Segoe UI",9), padx=8,
                  command=set_value).pack(side=tk.LEFT, padx=4)
        tk.Button(edit, text="Refresh", bg="#7f8c8d", fg="white",
                  relief=tk.FLAT, font=("Segoe UI",9), padx=8,
                  command=refresh).pack(side=tk.LEFT)

    def _refresh_param(self, tree, sd):
        for item in tree.get_children():
            tree.delete(item)
        for row in self._param_rows(sd):
            tree.insert("", tk.END, values=row)

    def _build_hr_tab(self, nb, sd):
        tab = tk.Frame(nb, bg="white")
        nb.add(tab, text=" Holding Registers (4x) ")
        rows = []
        for i in range(len(sd.hr)):
            v = sd.hr[i]
            fv = ""
            if i + 1 < len(sd.hr) and i % 2 == 0:
                fv = f"{regs_to_float(sd.hr[i], sd.hr[i+1]):.3f}"
            rows.append((f"4{i:04d}", v, f"0x{v:04X}", fv, "R/W"))
        tree = self._reg_table(tab, ("Addr","Dec","Hex","Float","Mode"), rows)

        # Edit controls
        edit = tk.Frame(tab, bg="white", pady=4)
        edit.pack(fill=tk.X, padx=6)
        tk.Label(edit, text="Addr:", bg="white", font=("Segoe UI",9)).pack(side=tk.LEFT)
        addr_e = tk.Spinbox(edit, from_=0, to=len(sd.hr)-1, width=5, font=("Segoe UI",9))
        addr_e.pack(side=tk.LEFT, padx=4)
        tk.Label(edit, text="Value:", bg="white", font=("Segoe UI",9)).pack(side=tk.LEFT)
        val_e = tk.Entry(edit, width=10, font=("Segoe UI",9))
        val_e.pack(side=tk.LEFT, padx=4)

        def set_float():
            try:
                a = int(addr_e.get())
                if a < 0 or a + 1 >= len(sd.hr):
                    raise ValueError(f"Float needs 2 registers: address must be 0..{len(sd.hr) - 2}")
                f = float(val_e.get())
                regs = float_to_regs(f)
                sd.hr[a] = regs[0]; sd.hr[a+1] = regs[1]
                self._refresh_hr(tree, sd)
                self._sync_context(sd)
                self.log(f"Slave#{sd.id} HR[{a}]={f:.3f} → [{regs[0]},{regs[1]}]","info")
            except Exception as ex:
                self.log(str(ex), "error")

        def set_raw():
            try:
                a = int(addr_e.get())
                if a < 0 or a >= len(sd.hr):
                    raise ValueError(f"Raw address must be 0..{len(sd.hr) - 1}")
                v = int(val_e.get(), 0)
                sd.hr[a] = v & 0xFFFF
                self._refresh_hr(tree, sd)
                self._sync_context(sd)
                self.log(f"Slave#{sd.id} HR[{a}] = {v} (0x{v:04X})","info")
            except Exception as ex:
                self.log(str(ex), "error")

        tk.Button(edit, text="Set float (2 regs)", bg="#2980b9", fg="white",
                  relief=tk.FLAT, font=("Segoe UI",9), padx=6,
                  command=set_float).pack(side=tk.LEFT, padx=4)
        tk.Button(edit, text="Set raw uint16", bg="#7f8c8d", fg="white",
                  relief=tk.FLAT, font=("Segoe UI",9), padx=6,
                  command=set_raw).pack(side=tk.LEFT)

    def _refresh_hr(self, tree, sd):
        for item in tree.get_children():
            tree.delete(item)
        for i in range(len(sd.hr)):
            v = sd.hr[i]
            fv = ""
            if i + 1 < len(sd.hr) and i % 2 == 0:
                fv = f"{regs_to_float(sd.hr[i], sd.hr[i+1]):.3f}"
            tree.insert("", tk.END, values=(f"4{i:04d}", v, f"0x{v:04X}", fv, "R/W"))

    def _build_ir_tab(self, nb, sd):
        tab = tk.Frame(nb, bg="white")
        nb.add(tab, text=" Input Registers (3x) ")
        rows = []
        for i in range(len(sd.ir)):
            v = sd.ir[i]
            fv = f"{regs_to_float(sd.ir[i],sd.ir[i+1]):.3f}" if i + 1 < len(sd.ir) and i % 2 == 0 else ""
            rows.append((f"3{i:04d}", v, f"0x{v:04X}", fv, "RO"))
        tree = self._reg_table(tab, ("Addr","Dec","Hex","Float","Mode"), rows)

        edit = tk.Frame(tab, bg="white", pady=4)
        edit.pack(fill=tk.X, padx=6)
        tk.Label(edit, text="Addr:", bg="white", font=("Segoe UI",9)).pack(side=tk.LEFT)
        addr_e = tk.Spinbox(edit, from_=0, to=len(sd.ir)-1, width=4, font=("Segoe UI",9))
        addr_e.pack(side=tk.LEFT, padx=4)
        tk.Label(edit, text="Float val:", bg="white", font=("Segoe UI",9)).pack(side=tk.LEFT)
        val_e = tk.Entry(edit, width=10, font=("Segoe UI",9))
        val_e.pack(side=tk.LEFT, padx=4)

        def set_ir():
            try:
                a = int(addr_e.get())
                if a < 0 or a + 1 >= len(sd.ir):
                    raise ValueError(f"Float needs 2 registers: address must be 0..{len(sd.ir) - 2}")
                f = float(val_e.get())
                regs = float_to_regs(f)
                sd.ir[a]=regs[0]; sd.ir[a+1]=regs[1]
                self._refresh_ir(tree, sd)
                self._sync_context(sd)
                self.log(f"Slave#{sd.id} IR[{a}]={f:.3f}","info")
            except Exception as ex:
                self.log(str(ex), "error")

        def set_ir_raw():
            try:
                a = int(addr_e.get())
                if a < 0 or a >= len(sd.ir):
                    raise ValueError(f"Raw address must be 0..{len(sd.ir) - 1}")
                v = int(val_e.get(), 0)
                sd.ir[a] = v & 0xFFFF
                self._refresh_ir(tree, sd)
                self._sync_context(sd)
                self.log(f"Slave#{sd.id} IR[{a}] = {v} (0x{v:04X})","info")
            except Exception as ex:
                self.log(str(ex), "error")

        tk.Button(edit, text="Set float (2 regs)", bg="#2980b9", fg="white",
                  relief=tk.FLAT, font=("Segoe UI",9), padx=6,
                  command=set_ir).pack(side=tk.LEFT, padx=4)
        tk.Button(edit, text="Set raw uint16", bg="#7f8c8d", fg="white",
                  relief=tk.FLAT, font=("Segoe UI",9), padx=6,
                  command=set_ir_raw).pack(side=tk.LEFT)

    def _refresh_ir(self, tree, sd):
        for item in tree.get_children():
            tree.delete(item)
        for i in range(len(sd.ir)):
            v = sd.ir[i]
            fv = f"{regs_to_float(sd.ir[i],sd.ir[i+1]):.3f}" if i + 1 < len(sd.ir) and i % 2 == 0 else ""
            tree.insert("", tk.END, values=(f"3{i:04d}", v, f"0x{v:04X}", fv, "RO"))

    def _build_coil_tab(self, nb, sd):
        tab = tk.Frame(nb, bg="white")
        nb.add(tab, text=" Coils (0x) ")
        self._coil_grid_widget(tab, sd, "co", "0")

    def _build_discrete_tab(self, nb, sd):
        tab = tk.Frame(nb, bg="white")
        nb.add(tab, text=" Discrete Inputs (1x) ")
        self._coil_grid_widget(tab, sd, "di", "1")

    def _coil_grid_widget(self, parent, sd, field, prefix):
        arr = getattr(sd, field)
        frame = tk.Frame(parent, bg="white")
        frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        widgets = {}
        cols = 10
        for i, val in enumerate(arr):
            r, c = divmod(i, cols)
            cell = tk.Frame(frame, bg="white")
            cell.grid(row=r, column=c, padx=4, pady=4)
            tk.Label(cell, text=f"{prefix}{i:04d}", bg="white",
                     font=("Consolas", 8), fg="#888").pack()
            color = "#27ae60" if val else "#bdc3c7"
            txt = "ON" if val else "OFF"
            btn = tk.Button(cell, text=txt, bg=color, fg="white",
                            width=4, font=("Segoe UI", 8, "bold"),
                            relief=tk.FLAT, cursor="hand2")
            btn.pack()
            value_lbl = tk.Label(cell, text="1" if val else "0", bg="white",
                                 font=("Consolas", 9), fg="#555")
            value_lbl.pack()
            widgets[i] = (btn, value_lbl)

            def make_toggle(idx=i, b=btn):
                def toggle():
                    cur = getattr(sd, field)[idx]
                    getattr(sd, field)[idx] = not cur
                    new = getattr(sd, field)[idx]
                    b.config(bg="#27ae60" if new else "#bdc3c7",
                             text="ON" if new else "OFF")
                    self._sync_context(sd)
                    self.log(f"Slave#{sd.id} {field}[{idx}] → {'ON' if new else 'OFF'}","info")
                return toggle

            btn.config(command=make_toggle(i, btn))

        if field == "co":
            sd.co_widgets = widgets
        else:
            sd.di_widgets = widgets

    def _refresh_bit_widgets(self, sd, field):
        arr = getattr(sd, field)
        widgets = sd.co_widgets if field == "co" else sd.di_widgets
        for idx, pair in widgets.items():
            if idx >= len(arr):
                continue
            val = bool(arr[idx])
            btn, value_lbl = pair
            btn.config(bg="#27ae60" if val else "#bdc3c7",
                       text="ON" if val else "OFF")
            value_lbl.config(text="1" if val else "0")

    def _pull_context(self, sd):
        if sd.id not in self.mb_contexts:
            return

        ctx = self.mb_contexts[sd.id]
        try:
            sd.hr[:] = [int(x) for x in ctx.getValues(3, 0, len(sd.hr))]
            sd.ir[:] = [int(x) for x in ctx.getValues(4, 0, len(sd.ir))]
            sd.co[:] = [bool(x) for x in ctx.getValues(1, 0, len(sd.co))]
            sd.di[:] = [bool(x) for x in ctx.getValues(2, 0, len(sd.di))]
            self._refresh_bit_widgets(sd, "co")
            self._refresh_bit_widgets(sd, "di")
        except Exception:
            pass

    # ── SERVER ────────────────────────────────────────────────────
    def _toggle_connect(self):
        if not PYMODBUS_OK:
            messagebox.showerror("Error", "pymodbus chưa cài!\npip install \"pymodbus==3.6.9\" pyserial")
            return
        if self.running:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port  = self.port_var.get()
        baud  = int(self.baud_var.get())
        pmap  = {"None":"N","Even":"E","Odd":"O"}
        par   = pmap.get(self.parity_var.get(), "N")

        # Build contexts
        self.mb_contexts = {}
        for sid, sd in self.slaves.items():
            self.mb_contexts[sid] = sd.make_context()
        context = ModbusServerContext(slaves=self.mb_contexts, single=False)

        def run():
            try:
                StartSerialServer(
                    context=context,
                    framer=ModbusRtuFramer,
                    port=port, baudrate=baud,
                    bytesize=8, parity=par, stopbits=1, timeout=1,
                )
            except Exception as e:
                self.after(0, lambda: self.log(f"[SERVER ERROR] {e}", "error"))
                self.after(0, self._disconnect)

        self.server_thread = threading.Thread(target=run, daemon=True)
        self.server_thread.start()
        self.running = True
        self.start_time = time.time()

        self.conn_btn.config(text="■  Disconnect", bg="#e74c3c")
        self.status_lbl.config(text=f"● Online — {port} @ {baud}", fg="#2ecc71")
        ids = list(self.slaves.keys())
        self.log(f"[CONNECT] {port} {baud}bps RTU — slaves: {ids}", "info")

    def _disconnect(self):
        self.running = False
        self.start_time = None
        self.conn_btn.config(text="▶  Connect", bg="#27ae60")
        self.status_lbl.config(text="● Offline", fg="#e74c3c")
        self.stat_vars["uptime"].set("00:00")
        self.log("[DISCONNECT]", "warn")

    def _sync_context(self, sd):
        """Cập nhật giá trị live vào ModbusSlaveContext đang chạy"""
        if sd.id not in self.mb_contexts:
            return
        ctx = self.mb_contexts[sd.id]
        try:
            ctx.setValues(3, 0, sd.hr[:])   # holding
            ctx.setValues(4, 0, sd.ir[:])   # input
            ctx.setValues(1, 0, [int(x) for x in sd.co])  # coil
            ctx.setValues(2, 0, [int(x) for x in sd.di])  # discrete
        except Exception:
            pass

    # ── TICK (uptime + stats) ─────────────────────────────────────
    def _tick(self):
        if self.running and self.start_time:
            s = int(time.time() - self.start_time)
            self.stat_vars["uptime"].set(f"{s//60:02d}:{s%60:02d}")
        self.after(1000, self._tick)
    def _auto_refresh(self):
        for sid, sd in self.slaves.items():
            if self.running:
                self._pull_context(sd)
            # refresh HR tab nếu đang hiển thị slave hiện tại
            if self.current_slave == sid:
                for tab_id in range(self.nb.index("end")):
                    tab_text = self.nb.tab(tab_id, "text")
                    if f"Slave #{sid}" in tab_text:
                        tab = self.nb.nametowidget(self.nb.tabs()[tab_id])
                        for child in tab.winfo_children():
                            if isinstance(child, ttk.Notebook):
                                snb = child
                                for sub_tab in snb.winfo_children():
                                    for widget in sub_tab.winfo_children():
                                        if isinstance(widget, ttk.Treeview):
                                            tab_name = snb.tab(sub_tab, "text")
                                            if "Parameters" in tab_name:
                                                self._refresh_param(widget, sd)
                                            elif "Holding" in tab_name:
                                                self._refresh_hr(widget, sd)
                                            elif "Input" in tab_name:
                                                self._refresh_ir(widget, sd)
        self.after(500, self._auto_refresh)  # chạy lại sau 500ms
    # ── LOG ───────────────────────────────────────────────────────
    def log(self, msg, tag=""):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.log_box.config(state=tk.NORMAL)
        self.log_box.insert(tk.END, f"[{ts}] {msg}\n", tag)
        self.log_box.see(tk.END)
        self.log_box.config(state=tk.DISABLED)

    def _clear_log(self):
        self.log_box.config(state=tk.NORMAL)
        self.log_box.delete("1.0", tk.END)
        self.log_box.config(state=tk.DISABLED)

    def _refresh_ports(self):
        ports = get_ports()
        self.port_cb["values"] = ports
        if ports: self.port_var.set(ports[0])

# ══════════════════════════════════════════════════════════════════
if __name__ == "__main__":
    app = ModbusSlaveApp()
    app.mainloop()
