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

# Helper functions

def float_to_regs(v):
    raw = struct.pack(">f", float(v))
    hi = struct.unpack(">H", raw[0:2])[0]
    lo = struct.unpack(">H", raw[2:4])[0]
    return [hi, lo]

def regs_to_float(hi, lo):
    raw = struct.pack(">HH", hi, lo)
    return struct.unpack(">f", raw)[0]

def get_ports():
    try:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        return ports if ports else ["COM3"]
    except:
        return ["COM3", "COM4", "/dev/ttyUSB0"]

# Slave Data
class SlaveData:
    def __init__(self, slave_id):
        self.id = slave_id
        n = slave_id
        self.hr = [0]*70
        self.ir = [0]*10
        self.co = [False]*20
        self.di = [False]*10

        # Initialize some float registers
        r = float_to_regs(50.0+n*5); self.hr[0]=r[0]; self.hr[1]=r[1]
        r = float_to_regs(55.0+n*3); self.hr[2]=r[0]; self.hr[3]=r[1]
        r = float_to_regs(60.0+n*2); self.hr[4]=r[0]; self.hr[5]=r[1]
        for i in range(10,68): self.hr[i] = 0xAAAA

        r = float_to_regs(3.0+n*0.5); self.ir[0]=r[0]; self.ir[1]=r[1]
        r = float_to_regs(24.0+n); self.ir[2]=r[0]; self.ir[3]=r[1]
        r = float_to_regs(28.0+n); self.ir[4]=r[0]; self.ir[5]=r[1]

        self.co[2]=True; self.co[4]=True; self.co[6]=True
        self.co[11]=True; self.co[13]=True; self.co[15]=True
        self.di[2]=True; self.di[4]=True; self.di[6]=True; self.di[8]=True

        # References to GUI widgets for refresh
        self.hr_tree = None
        self.ir_tree = None
        self.co_btns = {}
        self.di_btns = {}

    def make_context(self):
        return ModbusSlaveContext(
            di=ModbusSequentialDataBlock(0, [int(x) for x in self.di]),
            co=ModbusSequentialDataBlock(0, [int(x) for x in self.co]),
            hr=ModbusSequentialDataBlock(0, self.hr[:]),
            ir=ModbusSequentialDataBlock(0, self.ir[:]),
            zero_mode=True,
        )

# Main Application
class ModbusSlaveApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Modbus RTU Slave Simulator")
        self.geometry("900x680")
        self.configure(bg="#f5f5f5")

        self.slaves = {}
        self.mb_contexts = {}
        self.running = False
        self.start_time = None

        self._build_ui()
        self._add_slave(1)

        # Start auto refresh
        self._tick()
        self._refresh_gui()

        if not PYMODBUS_OK:
            self.log(f"[ERROR] {IMPORT_ERROR}", "error")

    # ---------------------- Reusable param functions ----------------------
    def read_float_param(self, sd, addr):
        hi, lo = sd.hr[addr], sd.hr[addr+1]
        return regs_to_float(hi, lo)

    def write_float_param(self, sd, addr, value):
        regs = float_to_regs(value)
        sd.hr[addr] = regs[0]
        sd.hr[addr+1] = regs[1]
        self._sync_context(sd)

    def read_coil_param(self, sd, idx):
        return sd.co[idx]

    def check_alarm(self, sd, threshold=100.0):
        for i in range(0, len(sd.hr), 2):
            val = self.read_float_param(sd, i)
            if val > threshold:
                self.log(f"[ALARM] Slave#{sd.id} HR[{i}]={val} > {threshold}", "warn")
                return True
        return False

    # ---------------------- Main master operation ----------------------
    def master_operation_func(self, sd):
        retries = 0
        alarm_state = False
        while retries <= 30 and not alarm_state:
            # Example read/write some floats
            for addr in range(0, 6, 2):
                val = self.read_float_param(sd, addr)
                self.log(f"Slave#{sd.id} HR[{addr}]={val:.2f}", "info")
                # Example write increment
                self.write_float_param(sd, addr, val+1.0)

            # Check alarm
            alarm_state = self.check_alarm(sd)

            retries += 1
            time.sleep(1)

    # ---------------------- GUI Refresh ----------------------
    def _refresh_gui(self):
        for sd in self.slaves.values():
            if sd.hr_tree:
                for item in sd.hr_tree.get_children():
                    sd.hr_tree.delete(item)
                for i in range(0, min(20,len(sd.hr))):
                    hi, lo = sd.hr[i], sd.hr[i+1] if i+1 < len(sd.hr) else 0
                    fv = regs_to_float(hi, lo) if i%2==0 else ""
                    sd.hr_tree.insert("", tk.END, values=(f"4{i:04d}", hi, f"0x{hi:04X}", fv, "R/W"))
            if sd.ir_tree:
                for item in sd.ir_tree.get_children():
                    sd.ir_tree.delete(item)
                for i in range(0, min(8,len(sd.ir))):
                    hi, lo = sd.ir[i], sd.ir[i+1] if i+1 < len(sd.ir) else 0
                    fv = regs_to_float(hi, lo) if i%2==0 else ""
                    sd.ir_tree.insert("", tk.END, values=(f"3{i:04d}", hi, f"0x{hi:04X}", fv, "RO"))
            for idx, btn in sd.co_btns.items():
                val = sd.co[idx]
                btn.config(bg="#27ae60" if val else "#bdc3c7", text="ON" if val else "OFF")
            for idx, btn in sd.di_btns.items():
                val = sd.di[idx]
                btn.config(bg="#27ae60" if val else "#bdc3c7", text="ON" if val else "OFF")
        self.after(500, self._refresh_gui)

    # ---------------------- Tick / Stats ----------------------
    def _tick(self):
        if self.running and self.start_time:
            s = int(time.time()-self.start_time)
            # Update uptime label if needed
        self.after(1000, self._tick)

    # ---------------------- Logging ----------------------
    def log(self, msg, tag=""):
        print(msg)  # simplified for demo

    # ---------------------- Sync to Modbus Context ----------------------
    def _sync_context(self, sd):
        if sd.id not in self.mb_contexts: return
        ctx = self.mb_contexts[sd.id]
        ctx.setValues(3, 0, sd.hr[:70])
        ctx.setValues(4, 0, sd.ir[:10])
        ctx.setValues(1, 0, [int(x) for x in sd.co])
        ctx.setValues(2, 0, [int(x) for x in sd.di])

# ---------------------- Run App ----------------------
if __name__ == "__main__":
    app = ModbusSlaveApp()
    app.mainloop()