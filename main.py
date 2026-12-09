"""
main.py
Entry point for the Reverse Indenter Control & Acquisition System.

    python main.py          # real hardware (lab PC: TL3T on COM4 + NI USB-6218)
    python main.py --sim    # simulated stage, sample and DAQ (works on the Mac)
    python main.py --theme dark   # dark color scheme
"""

import argparse
import tkinter as tk

from dashboard import ReverseIndenterDashboard


def main() -> None:
    parser = argparse.ArgumentParser(description="Reverse Indenter Control")
    parser.add_argument("--sim", action="store_true",
                        help="use simulated hardware instead of COM4 / NI-DAQmx")
    parser.add_argument("--theme", choices=["light", "dark"], default="light",
                        help="color scheme (default: light)")
    args = parser.parse_args()

    root = tk.Tk()
    if args.sim:
        from sim_hardware import SimDAQ, SimMotor, SimWorld
        world = SimWorld()
        ReverseIndenterDashboard(root, motor=SimMotor(world), daq=SimDAQ(world),
                                 title_suffix="  [SIMULATED HARDWARE]", theme=args.theme)
    else:
        ReverseIndenterDashboard(root, theme=args.theme)
    root.mainloop()


if __name__ == "__main__":
    main()
