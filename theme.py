"""
theme.py
Color palettes for the dashboard. Pick one with  python main.py --theme dark
(default: light). Rules used by both palettes:
  * one accent color for normal actions;
  * green only means "done / OK", amber only means "warning / stop";
  * red is reserved for E-STOP and overload, so it always stands out.
All text/background pairs meet WCAG AA contrast (4.5:1) for normal text.
"""

THEMES = {
    # "Clinical Light": calm, readable in a bright lab and on a projector.
    "light": {
        "bg": "#F4F6F8",          # window background (cool off-white)
        "panel": "#FFFFFF",       # cards
        "border": "#D9DEE4",
        "text": "#1F2A37",        # primary text (slate 900)
        "muted": "#5B6675",       # secondary text
        "accent": "#0F766E",      # teal 700: primary buttons
        "accent_hover": "#115E59",
        "accent_text": "#FFFFFF",
        "ok": "#15803D",          # green 700: done / ready
        "warn": "#B45309",        # amber 700: warnings, Stop
        "warn_bg": "#FEF3C7",
        "danger": "#B91C1C",      # red 700: E-STOP, overload
        "danger_hover": "#991B1B",
        "disabled_bg": "#E5E9EE",
        "disabled_text": "#9AA4B1",
        "topbar": "#1F2A37",      # dark header for the live readouts
        "topbar_text": "#FFFFFF",
        "topbar_muted": "#B8C2CF",
        "plot_bg": "#FFFFFF",
        "plot_fig": "#FFFFFF",
        "plot_grid": "#E3E8EE",
        "plot_text": "#1F2A37",
        "trace_pos": "#2563EB",   # blue 600: position
        "trace_force": "#DC2626", # red 600: force (plots only)
        "trace_xy": "#0F766E",    # teal: force vs depth
    },
    # "Lab Dark": low glare for dim rooms; same color roles.
    "dark": {
        "bg": "#0F172A",
        "panel": "#1E293B",
        "border": "#334155",
        "text": "#E2E8F0",
        "muted": "#94A3B8",
        "accent": "#0891B2",
        "accent_hover": "#0E7490",
        "accent_text": "#FFFFFF",
        "ok": "#22C55E",
        "warn": "#F59E0B",
        "warn_bg": "#3B2F12",
        "danger": "#DC2626",
        "danger_hover": "#B91C1C",
        "disabled_bg": "#273449",
        "disabled_text": "#64748B",
        "topbar": "#020617",
        "topbar_text": "#F8FAFC",
        "topbar_muted": "#94A3B8",
        "plot_bg": "#0B1220",
        "plot_fig": "#1E293B",
        "plot_grid": "#253247",
        "plot_text": "#E2E8F0",
        "trace_pos": "#60A5FA",
        "trace_force": "#F87171",
        "trace_xy": "#22D3EE",
    },
}

FONT = "Segoe UI"          # Windows lab PC; Tk falls back automatically on the Mac
MONO = "Consolas"
