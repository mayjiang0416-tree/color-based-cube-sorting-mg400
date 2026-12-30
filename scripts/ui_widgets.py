import tkinter as tk
from tkinter import ttk

class ScrollableTab(ttk.Frame):
    """Keep naturally sized controls reachable on small or scaled displays."""
    def __init__(self, parent):
        super().__init__(parent)
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.canvas = tk.Canvas(self, highlightthickness=0, width=1, height=1)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.vertical = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.vertical.grid(row=0, column=1, sticky="ns")
        self.horizontal = ttk.Scrollbar(self, orient="horizontal", command=self.canvas.xview)
        self.horizontal.grid(row=1, column=0, sticky="ew")
        self.canvas.configure(yscrollcommand=self.vertical.set, xscrollcommand=self.horizontal.set)
        self.content = ttk.Frame(self.canvas, padding=8)
        self.window_id = self.canvas.create_window(0, 0, window=self.content, anchor="nw")
        self.content.bind("<Configure>", self.resize_content)
        self.canvas.bind("<Configure>", self.resize_content)
        self.bind_all("<MouseWheel>", self.wheel, add="+")
        self.bind_all("<Button-4>", self.wheel, add="+")
        self.bind_all("<Button-5>", self.wheel, add="+")

    def resize_content(self, event=None):
        width = max(self.canvas.winfo_width(), self.content.winfo_reqwidth())
        height = max(self.canvas.winfo_height(), self.content.winfo_reqheight())
        self.canvas.itemconfigure(self.window_id, width=width, height=height)
        self.canvas.configure(scrollregion=(0, 0, width, height))

    def wheel(self, event):
        widget = event.widget
        # Tk's internal pop-down widgets arrive as Tcl paths, without Python wrappers.
        if isinstance(widget, str):
            return
        if not self.winfo_ismapped() or not str(widget).startswith(str(self) + "."):
            return
        # Tables and dropdowns keep their own native wheel behaviour.
        if widget.winfo_class() in ("Treeview", "TCombobox", "TSpinbox"):
            return
        delta = (-1 if event.num == 4 else 1) if getattr(event, "num", None) in (4, 5) else (-1 if event.delta > 0 else 1)
        self.canvas.yview_scroll(delta * 3, "units")
        return "break"
