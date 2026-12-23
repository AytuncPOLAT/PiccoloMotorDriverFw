"""Reusable Tk widgets and the background serial worker."""

import queue
import threading
import tkinter as tk
from tkinter import ttk


class CollapsiblePanel(ttk.Frame):
    """A titled panel whose body can be minimized by clicking its header.

    When packed, call `pack_panel(...)` instead of `pack(...)` so the panel
    releases its extra space while collapsed.
    """

    def __init__(self, parent, title: str, collapsed: bool = False, on_toggle=None, **kwargs):
        super().__init__(parent, relief="groove", borderwidth=2, padding=(4, 2), **kwargs)
        self._title = title
        self._on_toggle = on_toggle
        self._pack_options = None
        self.collapsed = collapsed

        self.header = ttk.Frame(self)
        self.header.pack(fill="x")
        self._toggle_button = ttk.Button(self.header, width=3, command=self.toggle, style="Toolbutton")
        self._toggle_button.pack(side="left")
        self._title_label = ttk.Label(self.header, text=title, font=("TkDefaultFont", 10, "bold"))
        self._title_label.pack(side="left", padx=(4, 0))
        self._title_label.bind("<Button-1>", lambda _e: self.toggle())
        # Widgets placed here stay visible in the header even when the panel is collapsed.
        self.header_extra = ttk.Frame(self.header)
        self.header_extra.pack(side="right")

        self.body = ttk.Frame(self)
        self._refresh()

    def pack_panel(self, **options):
        self._pack_options = dict(options)
        self.pack(**self._effective_pack_options())

    def _effective_pack_options(self):
        options = dict(self._pack_options)
        if self.collapsed:
            options["expand"] = False
            if options.get("fill") in ("both", "y"):
                options["fill"] = "x"
        return options

    def toggle(self):
        self.set_collapsed(not self.collapsed)

    def set_collapsed(self, collapsed: bool):
        self.collapsed = collapsed
        self._refresh()
        if self._on_toggle:
            self._on_toggle(self)

    def _refresh(self):
        self._toggle_button.configure(text="\u25B6" if self.collapsed else "\u25BC")
        if self.collapsed:
            self.body.pack_forget()
        else:
            self.body.pack(fill="both", expand=True, pady=(2, 0))
        if self._pack_options is not None:
            self.pack_configure(**self._effective_pack_options())


class ScrollableFrame(ttk.Frame):
    """Vertically scrollable container; put children into `.inner`."""

    def __init__(self, parent, **kwargs):
        super().__init__(parent, **kwargs)
        self._canvas = tk.Canvas(self, highlightthickness=0, borderwidth=0)
        self._scrollbar = ttk.Scrollbar(self, orient="vertical", command=self._canvas.yview)
        self.inner = ttk.Frame(self._canvas)
        self._window = self._canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self._canvas.configure(yscrollcommand=self._scrollbar.set)
        self._canvas.pack(side="left", fill="both", expand=True)
        self._scrollbar.pack(side="right", fill="y")

        self.inner.bind("<Configure>", lambda _e: self._canvas.configure(scrollregion=self._canvas.bbox("all")))
        self._canvas.bind("<Configure>", lambda e: self._canvas.itemconfigure(self._window, width=e.width))
        self.bind_all("<MouseWheel>", self._on_mousewheel, add="+")
        self.bind_all("<Button-4>", self._on_mousewheel, add="+")
        self.bind_all("<Button-5>", self._on_mousewheel, add="+")

    def _on_mousewheel(self, event):
        widget = self.winfo_containing(event.x_root, event.y_root)
        while widget is not None and widget is not self:
            widget = widget.master
        if widget is None:
            return
        if getattr(event, "num", None) == 4:
            step = -1
        elif getattr(event, "num", None) == 5:
            step = 1
        else:
            step = -1 if event.delta > 0 else 1
        self._canvas.yview_scroll(step * 3, "units")


class SerialWorker:
    """Runs serial jobs one at a time on a background thread.

    Results are delivered on the Tk thread through `process_results()`, which
    the application calls periodically from `root.after`.
    """

    def __init__(self):
        self._jobs = queue.Queue()
        self._results = queue.Queue()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="serial-worker", daemon=True)
        self._thread.start()

    def submit(self, job, on_success=None, on_error=None):
        self._jobs.put((job, on_success, on_error))

    def pending(self) -> int:
        return self._jobs.qsize()

    def _run(self):
        while not self._stop.is_set():
            try:
                job, on_success, on_error = self._jobs.get(timeout=0.1)
            except queue.Empty:
                continue
            if job is None:
                break
            try:
                result = job()
            except Exception as exc:  # delivered to the UI as an error callback
                self._results.put((on_error, exc))
            else:
                self._results.put((on_success, result))

    def process_results(self, max_items: int = 200):
        for _ in range(max_items):
            try:
                callback, value = self._results.get_nowait()
            except queue.Empty:
                return
            if callback is not None:
                callback(value)

    def stop(self, timeout: float = 2.0):
        self._stop.set()
        self._jobs.put((None, None, None))
        self._thread.join(timeout)
