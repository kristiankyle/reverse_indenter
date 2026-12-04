"""
main.py
Entry point for the Reverse Indenter Control & Acquisition System.
"""

import tkinter as tk
from dashboard import ReverseIndenterDashboard


def main() -> None:
    root = tk.Tk()
    ReverseIndenterDashboard(root)
    root.mainloop()


if __name__ == "__main__":
    main()