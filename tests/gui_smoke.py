"""
GUI smoke test with simulated hardware. Drives the real tkinter dashboard by
calling its button handlers, then exports. Run:  python tests/gui_smoke.py <outdir>
(needs a display; on Linux CI use xvfb-run).
"""

import os
import sys
import tkinter as tk
from tkinter import filedialog, messagebox

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from dashboard import ReverseIndenterDashboard  # noqa: E402
from sim_hardware import SimDAQ, SimMotor, SimWorld  # noqa: E402

outdir = sys.argv[1] if len(sys.argv) > 1 else "."
errors = []
messagebox.showerror = lambda t, m, **k: errors.append((t, m))
messagebox.showinfo = lambda *a, **k: None
messagebox.showwarning = lambda *a, **k: None
messagebox.askyesno = lambda *a, **k: True
filedialog.asksaveasfilename = lambda **k: os.path.join(outdir, "SMOKE_RUN")

root = tk.Tk()
world = SimWorld(contact_steps=1100)
theme = sys.argv[2] if len(sys.argv) > 2 else "light"
shots = []
dash = ReverseIndenterDashboard(root, motor=SimMotor(world), daq=SimDAQ(world), theme=theme,
                                settings_path=os.path.join(outdir, "settings.json"))
dash.var_stroke_mm.set("1.0")
dash.var_stroke_time.set("0.5")
dash.var_dwell_time.set("0.0")
dash.var_cycles.set("2")

def shot(name):
    root.update()
    path = os.path.join(outdir, f"screen_{theme}_{name}.png")
    os.system(f"import -window root {path} 2>/dev/null || xwd -root -silent | convert xwd:- {path}")
    shots.append(path)


steps = [
    (400, lambda: shot("start")),
    (500, dash._on_tare),
    (1500, dash._on_toggle_live),
    (2500, dash._on_toggle_live),
    (3000, lambda: dash._on_jog(+1)),
    (6000, dash._on_return_home),
    (9000, dash._on_move_farthest),
    (14000, dash._on_start_cycle),
    (16500, lambda: shot("running")),
    (26000, lambda: shot("done")),
    (26500, dash._on_export),
    (27000, root.quit),
]
for ms, fn in steps:
    root.after(ms, fn)
root.after(40000, root.quit)   # watchdog
root.mainloop()

log = dash.txt_log.get("1.0", tk.END)
print(log)
print("errors:", errors)
print("interrupted moves:", world.interrupted_moves)
print("summary:", dash.lbl_result.cget("text"))
ok = (not errors and world.interrupted_moves == 0 and "[COMPLETE]" in log
      and os.path.exists(os.path.join(outdir, "SMOKE_RUN.csv")))
root.destroy()
print("SMOKE", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
