"""
================================================================
 DYNAMIC TANK LEVEL CONTROL SIMULATOR  v3.3
 Single Window — Layout seperti Windows Explorer
 Panel Kiri : Control Panel (scrollable)
 Panel Kanan: Animasi Real-Time (matplotlib embedded)

 Cara jalankan di Spyder:
   Tools → Preferences → IPython Console → Graphics
   → Backend pilih "Tkinter"  lalu restart console
   Kemudian tekan F5

 Perubahan v3.3:
   - Window fully resizable ke semua arah (atas/bawah/kiri/kanan)
   - Grafik 4 panel: Level / Error / Fin+Fout / Disturbance
     - Disturbance mode: Step, Sine, dan Pulse (configurable)
         - Tombol Export CSV, Export PNG, dan Export JSON
     - Metrik PID otomatis: Rise Time, Overshoot, Settling Time
         - Visualisasi settling band 2% pada grafik level
         - Preset tuning PID: Conservative, Balanced, Aggressive
   - Layout grid konsisten di semua level widget
   - frm_right pakai grid agar matplotlib expand vertikal
   - Disturbance ditampilkan sebagai grafik tersendiri + fill
================================================================
 MODEL TANGKI:
   A * dh/dt = Fin(t) - Fout(t) - Dist(t)
   Fout = Cd * sqrt(h)
   Fin  = output PID controller
================================================================
"""

import numpy as np
import tkinter as tk
from tkinter import filedialog, messagebox
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import matplotlib.gridspec as gridspec
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.animation import FuncAnimation
import csv
import json
from datetime import datetime
import warnings
warnings.filterwarnings('ignore')


# ─────────────────────────────────────────────
#  PALET WARNA
# ─────────────────────────────────────────────
C = dict(
    bg       = '#0B1120',
    panel    = '#111827',
    panel2   = '#1F2937',
    border   = '#374151',
    accent   = '#38BDF8',
    green    = '#22C55E',
    yellow   = '#EAB308',
    red      = '#EF4444',
    orange   = '#F97316',
    purple   = '#A855F7',
    water    = '#3B82F6',
    water2   = '#60A5FA',
    text     = '#F1F5F9',
    text2    = '#94A3B8',
    slider_t = '#1E3A5F',
    head_bg  = '#0F172A',
)

WINDOW_SEC  = 60.0
DT          = 0.05
INTERVAL_MS = 60

PID_PRESETS = {
    'Conservative': {'Kp': 0.90, 'Ki': 0.15, 'Kd': 0.08},
    'Balanced':     {'Kp': 1.50, 'Ki': 0.30, 'Kd': 0.20},
    'Aggressive':   {'Kp': 2.40, 'Ki': 0.55, 'Kd': 0.30},
}


# ─────────────────────────────────────────────
#  MODEL FISIKA TANGKI + PID
# ─────────────────────────────────────────────
class TankSystem:
    def __init__(self):
        self.Kp  = 1.5;  self.Ki  = 0.3;  self.Kd  = 0.2
        self.A   = 2.0;  self.Cd  = 0.5;  self.h_max = 5.0
        self.SP  = 3.0
        self.dist_active = False
        self.dist_amp    = 0.0
        self.dist_freq   = 0.1        # Hz, untuk tipe sine
        self.dist_period = 8.0        # s, untuk tipe pulse
        self.dist_duty   = 50.0       # %, untuk tipe pulse
        self.dist_type   = 'step'     # 'step' | 'sine' | 'pulse'
        self.pid_model   = 'Standard'
        self.sp_change_t = 0.0
        self.reset()

    def reset(self):
        self.t        = 0.0
        self.h        = 0.5
        self.sp_change_t = 0.0
        self.integral = 0.0
        self.e_prev   = 0.0
        self.y_prev   = 0.0
        self.d_filt   = 0.0
        self.Fin      = 0.0
        self.Fout     = 0.0
        self.dist_now = 0.0
        n = int(WINDOW_SEC / DT) + 400
        self.t_h    = np.full(n, np.nan)
        self.h_h    = np.full(n, np.nan)
        self.sp_h   = np.full(n, np.nan)
        self.fin_h  = np.full(n, np.nan)
        self.fout_h = np.full(n, np.nan)
        self.e_h    = np.full(n, np.nan)
        self.dist_h = np.full(n, np.nan)
        self.ptr    = 0

    def _calc_disturbance(self):
        """Hitung nilai disturbance berdasarkan tipe yang dipilih."""
        if not self.dist_active or self.dist_amp == 0.0:
            return 0.0
        t = self.t
        if self.dist_type == 'step':
            return self.dist_amp
        elif self.dist_type == 'sine':
            return self.dist_amp * np.sin(2 * np.pi * self.dist_freq * t)
        elif self.dist_type == 'pulse':
            period = max(self.dist_period, 0.1)
            duty = np.clip(self.dist_duty / 100.0, 0.0, 1.0)
            phase  = t % period
            return self.dist_amp if phase < duty * period else 0.0
        return 0.0

    def step(self):
        dt = DT
        e  = self.SP - self.h
        m  = self.pid_model
        self.integral = np.clip(self.integral + e * dt, -30, 30)

        if m in ('Standard', 'Parallel'):
            deriv = (e - self.e_prev) / dt
            u = self.Kp*e + self.Ki*self.integral + self.Kd*deriv
        elif m == 'PI-D':
            deriv = (self.h - self.y_prev) / dt
            u = self.Kp*e + self.Ki*self.integral - self.Kd*deriv
        elif m == 'I-PD':
            deriv = (self.h - self.y_prev) / dt
            u = self.Ki*self.integral - self.Kp*self.h - self.Kd*deriv
        elif m == 'PID + Filter':
            N = 10.0
            raw_d = (e - self.e_prev) / dt
            self.d_filt += dt * (N * self.Kd * raw_d - N * self.d_filt)
            u = self.Kp*e + self.Ki*self.integral + self.d_filt
        else:
            deriv = (e - self.e_prev) / dt
            u = self.Kp*e + self.Ki*self.integral + self.Kd*deriv

        self.Fin      = float(np.clip(u, 0.0, 4.0))
        self.Fout     = self.Cd * np.sqrt(max(self.h, 0.0))
        self.dist_now = self._calc_disturbance()    # ← gunakan method baru

        dh_dt  = (self.Fin - self.Fout - self.dist_now) / self.A
        self.h = float(np.clip(self.h + dh_dt * dt, 0.0, self.h_max))

        i = self.ptr % len(self.t_h)
        self.t_h[i]    = self.t
        self.h_h[i]    = self.h
        self.sp_h[i]   = self.SP
        self.fin_h[i]  = self.Fin
        self.fout_h[i] = self.Fout
        self.e_h[i]    = e
        self.dist_h[i] = self.dist_now
        self.ptr += 1
        self.t   += dt
        self.e_prev = e
        self.y_prev = self.h

    def history(self):
        n   = len(self.t_h)
        idx = self.ptr % n
        def roll(a):
            return np.concatenate([a[idx:], a[:idx]])
        return (roll(self.t_h),   roll(self.h_h),
                roll(self.sp_h),  roll(self.fin_h),
                roll(self.fout_h),roll(self.e_h),
                roll(self.dist_h))


# ─────────────────────────────────────────────
#  APLIKASI UTAMA
# ─────────────────────────────────────────────
class App:
    def __init__(self):
        self.sys     = TankSystem()
        self.running = False
        self.anim    = None

        self.root = tk.Tk()
        self.root.title('🏭  Tank Level Control Simulator  v3.3')
        self.root.configure(bg=C['bg'])
        self.root.geometry('1440x900')
        self.root.minsize(1100, 680)
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)

        # Root grid: baris 1 (konten) mendapat semua sisa ruang
        self.root.grid_rowconfigure(0, weight=0)   # titlebar — fixed
        self.root.grid_rowconfigure(1, weight=1)   # konten   — expand
        self.root.grid_rowconfigure(2, weight=0)   # statusbar — fixed
        self.root.grid_columnconfigure(0, weight=1)

        self._build_titlebar()
        self._build_main()
        self._build_statusbar()

    # ══════════════════════════════════════════
    #  TITLE BAR  (row 0 — tidak expand)
    # ══════════════════════════════════════════
    def _build_titlebar(self):
        tb = tk.Frame(self.root, bg=C['head_bg'])
        tb.grid(row=0, column=0, sticky='ew')
        tb.grid_columnconfigure(1, weight=1)

        tk.Label(tb,
                 text='🏭  TANK  LEVEL  CONTROL  SIMULATOR  v3.3',
                 bg=C['head_bg'], fg=C['accent'],
                 font=('Courier New', 12, 'bold'),
                 padx=14, pady=8
                 ).grid(row=0, column=0, sticky='w')

        right = tk.Frame(tb, bg=C['head_bg'])
        right.grid(row=0, column=2, sticky='e', padx=12)

        self.lbl_clock = tk.Label(right, text='t = 0.00 s',
                                   bg=C['head_bg'], fg=C['text2'],
                                   font=('Courier New', 10))
        self.lbl_clock.pack(side='left', padx=10)

        self.lbl_status = tk.Label(right, text='⬤  IDLE',
                                    bg=C['head_bg'], fg=C['text2'],
                                    font=('Courier New', 10, 'bold'))
        self.lbl_status.pack(side='left', padx=6)

    # ══════════════════════════════════════════
    #  MAIN PANED WINDOW  (row 1 — expand nsew)
    # ══════════════════════════════════════════
    def _build_main(self):
        self.pane = tk.PanedWindow(
            self.root,
            orient=tk.HORIZONTAL,
            bg=C['accent'],
            sashwidth=5,
            sashrelief='flat',
            handlesize=0,
        )
        self.pane.grid(row=1, column=0, sticky='nsew')

        # Panel kiri
        self.frm_left = tk.Frame(self.pane, bg=C['panel'])
        self.frm_left.grid_rowconfigure(1, weight=1)
        self.frm_left.grid_columnconfigure(0, weight=1)
        self.pane.add(self.frm_left, minsize=300, stretch='never')

        # Panel kanan
        self.frm_right = tk.Frame(self.pane, bg=C['bg'])
        self.frm_right.grid_rowconfigure(1, weight=1)
        self.frm_right.grid_columnconfigure(0, weight=1)
        self.pane.add(self.frm_right, minsize=600, stretch='always')

        self._build_left_panel()
        self._build_right_panel()

    # ══════════════════════════════════════════
    #  PANEL KIRI — CONTROL
    # ══════════════════════════════════════════
    def _build_left_panel(self):
        p = self.frm_left

        # Header (row 0)
        hdr = tk.Frame(p, bg=C['panel2'])
        hdr.grid(row=0, column=0, sticky='ew')
        tk.Label(hdr, text='⚙  CONTROL  PANEL',
                 bg=C['panel2'], fg=C['accent'],
                 font=('Courier New', 9, 'bold'),
                 padx=10, pady=6
                 ).pack(side='left')

        # Scroll area (row 1 — expand nsew)
        outer = tk.Frame(p, bg=C['panel'])
        outer.grid(row=1, column=0, sticky='nsew')
        outer.grid_rowconfigure(0, weight=1)
        outer.grid_columnconfigure(0, weight=1)

        sc = tk.Canvas(outer, bg=C['panel'],
                       highlightthickness=0, bd=0)
        vsb = tk.Scrollbar(outer, orient='vertical', command=sc.yview)
        sc.configure(yscrollcommand=vsb.set)
        sc.grid(row=0, column=0, sticky='nsew')
        vsb.grid(row=0, column=1, sticky='ns')

        self.inner = tk.Frame(sc, bg=C['panel'])
        win_id = sc.create_window((0, 0), window=self.inner, anchor='nw')

        sc.bind('<Configure>',
                lambda e: sc.itemconfig(win_id, width=e.width))
        self.inner.bind('<Configure>',
                        lambda e: sc.configure(
                            scrollregion=sc.bbox('all')))
        sc.bind_all('<MouseWheel>',
                    lambda e: sc.yview_scroll(
                        int(-1 * (e.delta / 120)), 'units'))

        self.sl_vars = {}
        self.sl_value_labels = {}
        self._build_controls()

    def _build_controls(self):
        # ── Tombol utama ──
        self._section('▶  SIMULASI')
        frm_btn = tk.Frame(self.inner, bg=C['panel'])
        frm_btn.pack(fill='x', padx=8, pady=4)
        for txt, bg, abg, cmd in [
            ('▶ START', C['green'],  '#16A34A', self.start),
            ('⏸ STOP',  C['orange'], '#C2410C', self.stop),
            ('↺ RESET', C['accent'], '#0369A1', self.reset),
        ]:
            tk.Button(frm_btn, text=txt, bg=bg, fg='white',
                      activebackground=abg,
                      font=('Courier New', 9, 'bold'),
                      relief='flat', cursor='hand2',
                      padx=6, pady=5, command=cmd
                      ).pack(side='left', fill='x', expand=True, padx=2)

        frm_btn2 = tk.Frame(self.inner, bg=C['panel'])
        frm_btn2.pack(fill='x', padx=8, pady=(0, 4))
        tk.Button(
            frm_btn2,
            text='💾 EXPORT CSV',
            bg=C['purple'],
            fg='white',
            activebackground='#7E22CE',
            font=('Courier New', 9, 'bold'),
            relief='flat',
            cursor='hand2',
            padx=6,
            pady=5,
            command=self.export_csv,
        ).pack(side='left', fill='x', expand=True, padx=2)
        tk.Button(
            frm_btn2,
            text='🖼 EXPORT PNG',
            bg='#2563EB',
            fg='white',
            activebackground='#1D4ED8',
            font=('Courier New', 9, 'bold'),
            relief='flat',
            cursor='hand2',
            padx=6,
            pady=5,
            command=self.export_png,
        ).pack(side='left', fill='x', expand=True, padx=2)
        tk.Button(
            frm_btn2,
            text='🧾 EXPORT JSON',
            bg='#0EA5A5',
            fg='white',
            activebackground='#0F766E',
            font=('Courier New', 9, 'bold'),
            relief='flat',
            cursor='hand2',
            padx=6,
            pady=5,
            command=self.export_json,
        ).pack(side='left', fill='x', expand=True, padx=2)

        # ── Model + preset PID ──
        self._section('📋  MODEL  &  PRESET  PID')
        self.pid_var = tk.StringVar(value='Standard')
        frm_rb = tk.Frame(self.inner, bg=C['panel'])
        frm_rb.pack(fill='x', padx=10, pady=3)
        for i, m in enumerate(['Standard', 'PI-D', 'I-PD', 'PID + Filter']):
            tk.Radiobutton(
                frm_rb, text=m,
                variable=self.pid_var, value=m,
                bg=C['panel'], fg=C['text'],
                selectcolor=C['panel2'],
                activebackground=C['panel'],
                font=('Courier New', 8),
                command=self._change_model
            ).grid(row=i//2, column=i%2, sticky='w', padx=4, pady=1)

        frm_preset = tk.Frame(self.inner, bg=C['panel'])
        frm_preset.pack(fill='x', padx=8, pady=(0, 3))
        for name, bg, abg in [
            ('Conservative', '#334155', '#1E293B'),
            ('Balanced', C['accent'], '#0369A1'),
            ('Aggressive', '#B91C1C', '#991B1B'),
        ]:
            tk.Button(
                frm_preset,
                text=name,
                bg=bg,
                fg='white',
                activebackground=abg,
                font=('Courier New', 8, 'bold'),
                relief='flat',
                cursor='hand2',
                padx=5,
                pady=5,
                command=lambda n=name: self._apply_pid_preset(n),
            ).pack(side='left', fill='x', expand=True, padx=2)

        # ── Parameter inti (2 kolom) ──
        self._section('⚙  PARAMETER  PID / TANGKI')
        frm_core = tk.Frame(self.inner, bg=C['panel'])
        frm_core.pack(fill='x', padx=8, pady=2)
        frm_core.grid_columnconfigure(0, weight=1, uniform='core')
        frm_core.grid_columnconfigure(1, weight=1, uniform='core')

        col_pid = tk.Frame(frm_core, bg=C['panel'])
        col_plant = tk.Frame(frm_core, bg=C['panel'])
        col_pid.grid(row=0, column=0, sticky='nsew', padx=(0, 4))
        col_plant.grid(row=0, column=1, sticky='nsew', padx=(4, 0))

        tk.Label(col_pid, text='PID', bg=C['panel2'], fg=C['accent'],
                 font=('Courier New', 8, 'bold'), padx=6, pady=2).pack(fill='x', pady=(0, 2))
        self._slider('Kp', 'Kp', 0.1, 5.0, 1.5, 0.05,
                     parent=col_pid, label_w=10, scale_len=120)
        self._slider('Ki', 'Ki', 0.0, 2.0, 0.3, 0.01,
                     parent=col_pid, label_w=10, scale_len=120)
        self._slider('Kd', 'Kd', 0.0, 2.0, 0.2, 0.01,
                     parent=col_pid, label_w=10, scale_len=120)

        tk.Label(col_plant, text='PLANT', bg=C['panel2'], fg=C['accent'],
                 font=('Courier New', 8, 'bold'), padx=6, pady=2).pack(fill='x', pady=(0, 2))
        self._slider('A (m²)', 'A', 0.5, 10.0, 2.0, 0.1,
                     parent=col_plant, label_w=10, scale_len=120)
        self._slider('Cd', 'Cd', 0.1, 2.0, 0.5, 0.05,
                     parent=col_plant, label_w=10, scale_len=120)
        self._slider('Hmax (m)', 'h_max', 2.0, 10.0, 5.0, 0.5,
                     parent=col_plant, label_w=10, scale_len=120)

        # ── Setpoint ──
        self._section('🎯  SETPOINT')
        self._slider('SP Target (m)', 'SP', 0.5, 4.5, 3.0, 0.1,
                     parent=self.inner, label_w=14, scale_len=250)

        # ── Disturbance ──
        self._section('💥  DISTURBANCE')

        frm_dist = tk.Frame(self.inner, bg=C['panel'])
        frm_dist.pack(fill='x', padx=8, pady=2)
        frm_dist.grid_columnconfigure(0, weight=1, uniform='dist')
        frm_dist.grid_columnconfigure(1, weight=1, uniform='dist')

        col_dist_l = tk.Frame(frm_dist, bg=C['panel'])
        col_dist_r = tk.Frame(frm_dist, bg=C['panel'])
        col_dist_l.grid(row=0, column=0, sticky='nsew', padx=(0, 4))
        col_dist_r.grid(row=0, column=1, sticky='nsew', padx=(4, 0))

        self._slider('Amplitude', 'dist_amp', 0.0, 1.5, 0.0, 0.05,
                     parent=col_dist_l, label_w=10, scale_len=120)
        self._slider('Freq (Hz)', 'dist_freq', 0.01, 1.0, 0.1, 0.01,
                     parent=col_dist_l, label_w=10, scale_len=120)
        self._slider('Period (s)', 'dist_period', 1.0, 30.0, 8.0, 0.5,
                     parent=col_dist_r, label_w=10, scale_len=120)
        self._slider('Duty (%)', 'dist_duty', 5.0, 95.0, 50.0, 1.0,
                     parent=col_dist_r, label_w=10, scale_len=120)

        tk.Label(self.inner, text='  Tipe Disturbance:',
                 bg=C['panel'], fg=C['text2'],
                 font=('Courier New', 8)
                 ).pack(anchor='w', padx=10, pady=(2, 0))

        self.dist_type_var = tk.StringVar(value='step')
        frm_dtype = tk.Frame(self.inner, bg=C['panel'])
        frm_dtype.pack(fill='x', padx=10, pady=1)
        for i, (lbl, val) in enumerate([
            ('Step', 'step'),
            ('Sine', 'sine'),
            ('Pulse', 'pulse'),
        ]):
            tk.Radiobutton(
                frm_dtype, text=lbl, variable=self.dist_type_var, value=val,
                bg=C['panel'], fg=C['yellow'],
                selectcolor=C['panel2'], activebackground=C['panel'],
                font=('Courier New', 8),
                command=lambda: setattr(
                    self.sys, 'dist_type', self.dist_type_var.get())
            ).grid(row=0, column=i, sticky='w', padx=4)

        # Checkbox aktif/nonaktif
        self.dist_var = tk.BooleanVar(value=False)
        frm_d = tk.Frame(self.inner, bg=C['panel'])
        frm_d.pack(fill='x', padx=10, pady=3)

        self.cb_dist = tk.Checkbutton(
            frm_d, text='  ⚡ AKTIFKAN DISTURBANCE',
            variable=self.dist_var,
            bg=C['panel'], fg=C['yellow'],
            selectcolor=C['panel2'],
            activebackground=C['panel'],
            font=('Courier New', 9, 'bold'),
            command=self._toggle_disturbance
        )
        self.cb_dist.pack(side='left')

        # Indikator status disturbance
        self.lbl_dist_status = tk.Label(
            frm_d, text='OFF',
            bg=C['panel'], fg=C['text2'],
            font=('Courier New', 9, 'bold'))
        self.lbl_dist_status.pack(side='left', padx=8)

        # ── Real-time values (3 kolom ringkas) ──
        self._section('📊  NILAI  REAL-TIME')
        frm_rt = tk.Frame(self.inner, bg=C['panel2'])
        frm_rt.pack(fill='x', padx=8, pady=4)
        for c in range(6):
            frm_rt.grid_columnconfigure(c, weight=1)

        self.rt_labels = {}
        items = [
            ('h',    'Level  h',   C['water2']),
            ('SP',   'Setpoint',   C['orange']),
            ('e',    'Error    e', C['yellow']),
            ('Fin',  'Fin      ',  C['green']),
            ('Fout', 'Fout     ',  C['red']),
            ('dist', 'Dist     ',  C['purple']),
            ('Tr',   'Rise T   ',  C['accent']),
            ('Mp',   'Overshot ',  C['orange']),
            ('Ts',   'Settle T ',  C['green']),
        ]
        for i, (key, lbl, clr) in enumerate(items):
            r = i // 3
            g = i % 3
            c0 = g * 2
            tk.Label(frm_rt, text=lbl + ' :',
                     bg=C['panel2'], fg=C['text2'],
                     font=('Courier New', 8), anchor='w'
                     ).grid(row=r, column=c0, padx=(8, 2), pady=1, sticky='w')
            v = tk.Label(frm_rt, text='--',
                         bg=C['panel2'], fg=clr,
                         font=('Courier New', 9, 'bold'),
                         width=10, anchor='w')
            v.grid(row=r, column=c0 + 1, padx=(2, 8), pady=1, sticky='w')
            self.rt_labels[key] = v

        tk.Frame(self.inner, bg=C['panel'], height=8).pack()

    def _section(self, title, parent=None):
        host = self.inner if parent is None else parent
        frm = tk.Frame(host, bg=C['panel2'])
        frm.pack(fill='x', pady=(6, 0))
        tk.Label(frm, text=title,
                 bg=C['panel2'], fg=C['accent'],
                 font=('Courier New', 9, 'bold'),
                 padx=8, pady=3
                 ).pack(side='left')

    def _slider(self, label, key, lo, hi, init, res,
                parent=None, label_w=26, scale_len=185):
        host = self.inner if parent is None else parent
        frm = tk.Frame(host, bg=C['panel'])
        frm.pack(fill='x', padx=6, pady=2)

        var = tk.DoubleVar(value=init)
        self.sl_vars[key] = var

        tk.Label(frm, text=label,
                 bg=C['panel'], fg=C['text2'],
                 font=('Courier New', 8),
                 anchor='w', width=label_w
                 ).grid(row=0, column=0, sticky='w')

        val_lbl = tk.Label(frm, text=f'{init:.2f}',
                            bg=C['panel2'], fg=C['accent'],
                            font=('Courier New', 9, 'bold'),
                            width=6)
        val_lbl.grid(row=0, column=2, padx=(6, 0))
        self.sl_value_labels[key] = val_lbl

        tk.Scale(frm, variable=var,
                 from_=lo, to=hi, resolution=res,
                 orient='horizontal', length=scale_len,
                 bg=C['panel'], troughcolor=C['slider_t'],
                 activebackground=C['accent'],
                 highlightthickness=0, showvalue=False,
                 command=lambda v, l=val_lbl, k=key: (
                     l.config(text=f'{float(v):.2f}'),
                     self._apply(k, float(v))
                 )).grid(row=0, column=1, padx=4)

    def _apply(self, key, val):
        s = self.sys
        if key in {'Kp', 'Ki', 'Kd', 'A', 'Cd', 'dist_amp', 'dist_freq', 'dist_period', 'dist_duty'}:
            setattr(s, key, val)
        elif key == 'SP':
            s.SP = val
            s.sp_change_t = s.t
        elif key == 'h_max':
            s.h_max = val
            self._rebuild_tank_art()

    def _set_slider_value(self, key, value):
        if key in self.sl_vars:
            self.sl_vars[key].set(value)
            self._apply(key, value)
        if key in self.sl_value_labels:
            self.sl_value_labels[key].config(text=f'{value:.2f}')

    def _apply_pid_preset(self, preset_name):
        p = PID_PRESETS.get(preset_name)
        if not p:
            return
        self._set_slider_value('Kp', p['Kp'])
        self._set_slider_value('Ki', p['Ki'])
        self._set_slider_value('Kd', p['Kd'])

    def _toggle_disturbance(self):
        active = self.dist_var.get()
        self.sys.dist_active = active
        if active:
            self.lbl_dist_status.config(text='ON ⚡', fg=C['yellow'])
        else:
            self.lbl_dist_status.config(text='OFF', fg=C['text2'])

    def _change_model(self):
        self.sys.pid_model = self.pid_var.get()
        self.sys.integral  = 0.0
        self.sys.e_prev    = 0.0
        self.sys.d_filt    = 0.0

    def _compute_pid_metrics(self, t, h, e):
        s = self.sys
        target = s.SP
        t0 = s.sp_change_t
        if target <= 0:
            return np.nan, np.nan, np.nan

        m = t >= t0
        if not np.any(m):
            return np.nan, np.nan, np.nan

        tt = t[m]
        hh = h[m]
        ee = e[m]
        rel_t = tt - t0

        rise_th = 0.9 * target
        idx_r = np.where(hh >= rise_th)[0]
        rise_time = rel_t[idx_r[0]] if len(idx_r) else np.nan

        peak = np.max(hh)
        overshoot = max((peak - target) / target * 100.0, 0.0)

        band = max(0.02 * target, 0.01)
        out_idx = np.where(np.abs(ee) > band)[0]
        if len(out_idx) == 0:
            settling_time = 0.0
        elif out_idx[-1] + 1 < len(rel_t):
            settling_time = rel_t[out_idx[-1] + 1]
        else:
            settling_time = np.nan

        return rise_time, overshoot, settling_time

    # ══════════════════════════════════════════
    #  PANEL KANAN — MATPLOTLIB EMBEDDED
    # ══════════════════════════════════════════
    def _build_right_panel(self):
        p = self.frm_right

        # Header (row 0)
        hdr = tk.Frame(p, bg=C['panel2'])
        hdr.grid(row=0, column=0, sticky='ew')
        tk.Label(hdr, text='📈  LIVE  VISUALIZATION',
                 bg=C['panel2'], fg=C['accent'],
                 font=('Courier New', 9, 'bold'),
                 padx=10, pady=6
                 ).pack(side='left')

        # Matplotlib canvas (row 1 — expand nsew)
        self.fig = plt.Figure(facecolor=C['bg'])
        self.canvas_mpl = FigureCanvasTkAgg(self.fig, master=p)
        self.canvas_mpl.get_tk_widget().grid(
            row=1, column=0, sticky='nsew')

        self._build_figure_layout()

    def _build_figure_layout(self):
        fig = self.fig
        fig.clear()

        gs = gridspec.GridSpec(4, 2, figure=fig,
                               left=0.07, right=0.97,
                               top=0.95,  bottom=0.07,
                               hspace=0.70, wspace=0.38)

        # ── Tangki (kolom kiri, 4 baris) ──
        self.ax_tank = fig.add_subplot(gs[:, 0])
        self._style_ax(self.ax_tank, 'TANK  VIEW', '')
        self.ax_tank.set_xlim(0, 1)
        self.ax_tank.set_ylim(0, 1.05)
        self.ax_tank.set_xticks([])
        self.ax_tank.set_yticks([])

        # ── Grafik 1: Level h(t) ──
        self.ax_lv = fig.add_subplot(gs[0, 1])
        self._style_ax(self.ax_lv, 'LEVEL  h(t)', 'Level (m)')
        self.ln_h,  = self.ax_lv.plot([], [], color=C['water2'],
                                       lw=2,   label='h(t)')
        self.ln_sp, = self.ax_lv.plot([], [], color=C['orange'],
                                       lw=1.5, ls='--', label='SP')
        self.ln_band_up, = self.ax_lv.plot([], [], color='#22D3EE',
                           lw=1.0, ls=':', label='SP +2%')
        self.ln_band_lo, = self.ax_lv.plot([], [], color='#22D3EE',
                           lw=1.0, ls=':', label='SP -2%')
        self.lv_band_fill = None
        self.ax_lv.legend(loc='upper left', fontsize=7,
                           facecolor=C['panel'], edgecolor=C['border'],
                           labelcolor=C['text'])

        # ── Grafik 2: Error e(t) ──
        self.ax_er = fig.add_subplot(gs[1, 1])
        self._style_ax(self.ax_er, 'ERROR  e(t)', 'Error (m)')
        self.ln_e, = self.ax_er.plot([], [], color=C['yellow'], lw=1.5)
        self.ax_er.axhline(0, color=C['text2'], lw=0.7, ls=':')

        # ── Grafik 3: Fin & Fout ──
        self.ax_flow = fig.add_subplot(gs[2, 1])
        self._style_ax(self.ax_flow,
                       'ALIRAN  Fin(PID)  &  Fout(gravitasi)', 'Flow (m³/s)')
        self.ln_fin,  = self.ax_flow.plot([], [], color=C['green'],
                                           lw=1.8, label='Fin — aliran masuk (output PID)')
        self.ln_fout, = self.ax_flow.plot([], [], color=C['red'],
                                           lw=1.5, ls='--',
                                           label='Fout = Cd·√h  (keluar gravitasi)')
        self.ax_flow.legend(loc='upper left', fontsize=6.5,
                             facecolor=C['panel'], edgecolor=C['border'],
                             labelcolor=C['text'])
        self.ax_flow.axhline(0, color=C['text2'], lw=0.5, ls=':')

        # ── Grafik 4: Disturbance ──
        self.ax_dist = fig.add_subplot(gs[3, 1])
        self._style_ax(self.ax_dist,
                       'DISTURBANCE  Dist(t)  — gangguan eksternal', 'Dist (m³/s)')
        self.ln_dist, = self.ax_dist.plot([], [], color=C['purple'],
                                           lw=1.8, label='Disturbance aktif')
        self.ax_dist.axhline(0, color=C['text2'], lw=0.7, ls=':')
        self.ax_dist.set_xlabel('Waktu (s)', color=C['text2'], fontsize=8)
        self.ax_dist.legend(loc='upper left', fontsize=7,
                             facecolor=C['panel'], edgecolor=C['border'],
                             labelcolor=C['text'])

        self._build_tank_art()
        self.canvas_mpl.draw()

    def _style_ax(self, ax, title, ylabel):
        ax.set_facecolor(C['panel'])
        ax.tick_params(colors=C['text2'], labelsize=7.5)
        if ylabel:
            ax.set_ylabel(ylabel, color=C['text2'], fontsize=8)
        ax.set_title(title, color=C['accent'], fontsize=8.5,
                     fontweight='bold', fontfamily='monospace', pad=4)
        for sp in ax.spines.values():
            sp.set_color(C['border'])
            sp.set_linewidth(0.8)
        ax.grid(True, color='#1E3A5F', lw=0.6, ls=':')

    def _build_tank_art(self):
        ax = self.ax_tank
        s  = self.sys
        tw = 0.50;  tx = 0.25
        self._tank_tx = tx
        self._tank_tw = tw

        # Dinding
        for (x, y, w, h) in [
            (tx-0.018, 0.06,         0.018,       0.86),
            (tx+tw,    0.06,         0.018,       0.86),
            (tx-0.018, 0.06,         tw+0.036,    0.014),
        ]:
            ax.add_patch(patches.Rectangle(
                (x, y), w, h, color='#4B5563', zorder=4))

        # Skala kanan
        for lv in np.linspace(0, s.h_max, 6):
            yn = 0.074 + (lv / s.h_max) * 0.846
            ax.plot([tx+tw+0.018, tx+tw+0.044],
                    [yn, yn], color='#6B7280', lw=0.9, zorder=5)
            ax.text(tx+tw+0.052, yn, f'{lv:.1f}',
                    color='#9CA3AF', fontsize=7,
                    va='center', fontfamily='monospace')
        ax.text(tx+tw+0.13, 0.5, 'm', color='#6B7280',
                fontsize=7, va='center', fontfamily='monospace')

        # Air
        self.water_patch = patches.Rectangle(
            (tx, 0.074), tw, 0.0,
            color=C['water'], alpha=0.80, zorder=2)
        ax.add_patch(self.water_patch)

        # Refleksi
        self.refl_patch = patches.Rectangle(
            (tx+0.04, 0.074), 0.06, 0.0,
            color='white', alpha=0.08, zorder=3)
        ax.add_patch(self.refl_patch)

        # Gelombang permukaan
        self.wave_ln, = ax.plot([], [], color='white',
                                 lw=1.2, alpha=0.35, zorder=4)

        # Garis setpoint
        self.sp_ln, = ax.plot(
            [tx-0.018, tx+tw+0.018], [0.074, 0.074],
            color=C['orange'], lw=2, ls='--', zorder=6)
        self.sp_lbl = ax.text(
            tx-0.025, 0.074, 'SP',
            ha='right', va='center',
            color=C['orange'], fontsize=7.5,
            fontweight='bold', fontfamily='monospace')

        # Gauge kiri
        gx = tx - 0.16
        ax.add_patch(patches.Rectangle(
            (gx, 0.074), 0.055, 0.846,
            color='#1F2937', zorder=2,
            lw=1, edgecolor=C['border']))
        self.gauge = patches.Rectangle(
            (gx, 0.074), 0.055, 0.0,
            color=C['green'], alpha=0.9, zorder=3)
        ax.add_patch(self.gauge)
        for lv in np.linspace(0, s.h_max, 6):
            yn = 0.074 + (lv / s.h_max) * 0.846
            ax.plot([gx, gx+0.055], [yn, yn],
                    color=C['border'], lw=0.6, zorder=4)
        ax.text(gx+0.027, 0.030, 'LVL',
                ha='center', color='#6B7280',
                fontsize=6.5, fontfamily='monospace')

        # Pipa masuk
        self.pipe_in = patches.FancyArrow(
            tx+0.12, 0.97, 0, -0.05,
            width=0.045, head_width=0.065,
            head_length=0.02, length_includes_head=True,
            color=C['green'], zorder=6, alpha=0.85)
        ax.add_patch(self.pipe_in)
        ax.text(tx+0.12, 0.993, 'Fin',
                ha='center', color=C['green'],
                fontsize=7.5, fontweight='bold',
                fontfamily='monospace')

        # Pipa keluar
        ax.add_patch(patches.FancyArrow(
            tx+tw-0.10, 0.074, 0, -0.05,
            width=0.045, head_width=0.065,
            head_length=0.02, length_includes_head=True,
            color=C['red'], zorder=6, alpha=0.85))
        ax.text(tx+tw-0.10, 0.015, 'Fout',
                ha='center', color=C['red'],
                fontsize=7.5, fontweight='bold',
                fontfamily='monospace')

        # Judul tangki
        self.tank_title = ax.text(
            0.5, 0.98,
            f'A={s.A:.1f}m²  Cd={s.Cd:.2f}  Hmax={s.h_max:.1f}m',
            ha='center', va='top', transform=ax.transAxes,
            color=C['accent'], fontsize=8,
            fontweight='bold', fontfamily='monospace')

        # Readout digital level
        self.lbl_h_tank = ax.text(
            tx+tw/2, 0.5, '',
            ha='center', va='center',
            color='white', fontsize=13,
            fontweight='bold', fontfamily='monospace',
            zorder=7, alpha=0.85)

        # Ikon disturbance
        self.dist_icon = ax.text(
            tx+tw-0.05, 0.90, '',
            ha='center', va='center',
            color=C['purple'], fontsize=11,
            fontweight='bold', zorder=8)

    def _rebuild_tank_art(self):
        self.ax_tank.cla()
        self._style_ax(self.ax_tank, 'TANK  VIEW', '')
        self.ax_tank.set_xlim(0, 1)
        self.ax_tank.set_ylim(0, 1.05)
        self.ax_tank.set_xticks([])
        self.ax_tank.set_yticks([])
        self._build_tank_art()

    # ══════════════════════════════════════════
    #  STATUS BAR  (row 2 — tidak expand)
    # ══════════════════════════════════════════
    def _build_statusbar(self):
        sb = tk.Frame(self.root, bg=C['head_bg'])
        sb.grid(row=2, column=0, sticky='ew')

        self.sb_labels = {}
        for key, txt, clr in [
            ('h',    'h=--',     C['water2']),
            ('e',    'e=--',     C['yellow']),
            ('Fin',  'Fin=--',   C['green']),
            ('Fout', 'Fout=--',  C['red']),
            ('dist', 'Dist=--',  C['purple']),
            ('model','Standard', C['accent']),
        ]:
            lbl = tk.Label(sb, text=txt, bg=C['head_bg'], fg=clr,
                           font=('Courier New', 8), padx=10, pady=3)
            lbl.pack(side='left')
            tk.Label(sb, text='│', bg=C['head_bg'],
                     fg=C['border']).pack(side='left')
            self.sb_labels[key] = lbl

        tk.Label(sb,
                 text='Plant:  A·dh/dt = Fin − Cd·√h − Dist',
                 bg=C['head_bg'], fg=C['text2'],
                 font=('Courier New', 8)
                 ).pack(side='right', padx=12)

    # ══════════════════════════════════════════
    #  ANIMASI
    # ══════════════════════════════════════════
    def _animate(self, _frame):
        if not self.running:
            return

        steps = max(1, int(INTERVAL_MS / 1000 / DT))
        for _ in range(steps):
            self.sys.step()

        t, h, sp, fin, fout, e, dist = self.sys.history()
        mask = ~np.isnan(t)
        t    = t[mask];    h    = h[mask]
        sp   = sp[mask];   fin  = fin[mask]
        fout = fout[mask]; e    = e[mask]
        dist = dist[mask]
        if len(t) == 0:
            return

        t0   = max(t[-1] - WINDOW_SEC, 0)
        wm   = t >= t0
        tw   = t[wm]
        xlim = (tw[0] if wm.any() else 0, t[-1] + 1)

        # ── Grafik level ──
        self.ln_h.set_data(tw,  h[wm])
        self.ln_sp.set_data(tw, sp[wm])
        band = max(0.02 * self.sys.SP, 0.01)
        sp_w = sp[wm]
        self.ln_band_up.set_data(tw, sp_w + band)
        self.ln_band_lo.set_data(tw, sp_w - band)
        if self.lv_band_fill is not None:
            self.lv_band_fill.remove()
            self.lv_band_fill = None
        self.lv_band_fill = self.ax_lv.fill_between(
            tw, sp_w - band, sp_w + band,
            alpha=0.08, color='#22D3EE', zorder=0)
        self.ax_lv.set_xlim(xlim)
        self.ax_lv.set_ylim(-0.1, self.sys.h_max + 0.3)

        # ── Grafik error ──
        self.ln_e.set_data(tw, e[wm])
        self.ax_er.set_xlim(xlim)
        emax = max(abs(e[wm]).max() * 1.3, 0.3) if wm.any() else 1
        self.ax_er.set_ylim(-emax, emax)

        # ── Grafik Fin + Fout ──
        self.ln_fin.set_data(tw,  fin[wm])
        self.ln_fout.set_data(tw, fout[wm])
        self.ax_flow.set_xlim(xlim)
        fmax = max(fin[wm].max(), fout[wm].max(), 0.2) * 1.2 if wm.any() else 1
        self.ax_flow.set_ylim(-0.05, fmax)

        # ── Grafik Disturbance (+ shaded fill) ──
        dw = dist[wm]
        self.ln_dist.set_data(tw, dw)
        self.ax_dist.set_xlim(xlim)
        dmax = max(dw.max() * 1.4, 0.15) if wm.any() else 0.5
        self.ax_dist.set_ylim(-0.02, dmax)
        for coll in self.ax_dist.collections:
            coll.remove()
        self.ax_dist.fill_between(tw, dw, alpha=0.22, color=C['purple'])

        # ── Tangki animasi ──
        hn    = self.sys.h
        h_max = self.sys.h_max
        ratio = np.clip(hn / h_max, 0, 1)
        h_px  = 0.074 + ratio * 0.846
        tx    = self._tank_tx
        tw2   = self._tank_tw

        self.water_patch.set_height(ratio * 0.846)
        self.refl_patch.set_height(ratio * 0.846)

        wclr = (C['red']    if ratio > 0.88 else
                C['yellow'] if ratio > 0.68 else
                C['water'])
        self.water_patch.set_facecolor(wclr)
        self.gauge.set_height(ratio * 0.846)
        self.gauge.set_facecolor(wclr)

        wx  = np.linspace(tx, tx+tw2, 60)
        amp = 0.004 * (1 + self.sys.Fin * 0.5)
        wy  = h_px + amp * np.sin(wx * 25 + self.sys.t * 10)
        self.wave_ln.set_data(wx, wy)

        sp_px = 0.074 + np.clip(self.sys.SP / h_max, 0, 1) * 0.846
        self.sp_ln.set_ydata([sp_px, sp_px])
        self.sp_lbl.set_y(sp_px)

        self.lbl_h_tank.set_text(f'{hn:.2f}m')
        self.lbl_h_tank.set_y(
            max(0.12, h_px - 0.08) if ratio > 0.15 else 0.12)

        self.tank_title.set_text(
            f'A={self.sys.A:.1f}m²  '
            f'Cd={self.sys.Cd:.2f}  '
            f'Hmax={h_max:.1f}m')

        fa = np.clip(0.3 + self.sys.Fin / 4 * 0.7, 0.2, 1.0)
        self.pipe_in.set_alpha(fa)

        self.dist_icon.set_text(
            '⚡ DIST' if self.sys.dist_active else '')

        # ── Real-time labels ──
        err = self.sys.SP - self.sys.h
        try:
            tr, mp, ts = self._compute_pid_metrics(t, h, e)
            self.rt_labels['h'   ].config(text=f'{hn:.4f} m')
            self.rt_labels['SP'  ].config(text=f'{self.sys.SP:.2f} m')
            self.rt_labels['e'   ].config(text=f'{err:+.4f} m')
            self.rt_labels['Fin' ].config(text=f'{self.sys.Fin:.4f} m³/s')
            self.rt_labels['Fout'].config(text=f'{self.sys.Fout:.4f} m³/s')
            self.rt_labels['dist'].config(text=f'{self.sys.dist_now:.4f} m³/s')
            self.rt_labels['Tr'  ].config(text='--' if np.isnan(tr) else f'{tr:.2f} s')
            self.rt_labels['Mp'  ].config(text='--' if np.isnan(mp) else f'{mp:.2f} %')
            self.rt_labels['Ts'  ].config(text='--' if np.isnan(ts) else f'{ts:.2f} s')
        except Exception:
            pass

        # ── Status bar ──
        try:
            self.sb_labels['h'   ].config(text=f'h={hn:.3f}m')
            self.sb_labels['e'   ].config(text=f'e={err:+.3f}m')
            self.sb_labels['Fin' ].config(text=f'Fin={self.sys.Fin:.3f}')
            self.sb_labels['Fout'].config(text=f'Fout={self.sys.Fout:.3f}')
            self.sb_labels['dist'].config(
                text=f'Dist={self.sys.dist_now:.3f} ({self.sys.dist_type})')
            self.sb_labels['model'].config(text=self.sys.pid_model)
            self.lbl_clock.config(text=f't = {self.sys.t:.1f} s')
        except Exception:
            pass

        self.canvas_mpl.draw_idle()

    # ══════════════════════════════════════════
    #  KONTROL SIMULASI
    # ══════════════════════════════════════════
    def start(self):
        if self.running:
            return
        self.running = True
        self.lbl_status.config(text='⬤  RUNNING', fg=C['green'])
        self.anim = FuncAnimation(
            self.fig, self._animate,
            interval=INTERVAL_MS,
            blit=False,
            cache_frame_data=False
        )
        self.canvas_mpl.draw()

    def stop(self):
        self.running = False
        if self.anim:
            try:
                self.anim.event_source.stop()
            except Exception:
                pass
        self.lbl_status.config(text='⬤  STOPPED', fg=C['orange'])

    def reset(self):
        self.stop()
        self.sys.reset()
        for ln in [self.ln_h, self.ln_sp, self.ln_e,
                   self.ln_fin, self.ln_fout, self.ln_dist]:
            ln.set_data([], [])
        for coll in self.ax_dist.collections:
            coll.remove()
        self.water_patch.set_height(0)
        self.refl_patch.set_height(0)
        self.gauge.set_height(0)
        self.wave_ln.set_data([], [])
        self.lbl_h_tank.set_text('')
        self.dist_icon.set_text('')
        self.ln_band_up.set_data([], [])
        self.ln_band_lo.set_data([], [])
        if self.lv_band_fill is not None:
            self.lv_band_fill.remove()
            self.lv_band_fill = None
        self.canvas_mpl.draw_idle()
        self.lbl_status.config(text='⬤  IDLE', fg=C['text2'])

    def _build_export_payload(self):
        t, h, sp, fin, fout, e, dist = self.sys.history()
        mask = ~np.isnan(t)
        if not np.any(mask):
            return None

        t = t[mask]
        h = h[mask]
        sp = sp[mask]
        fin = fin[mask]
        fout = fout[mask]
        e = e[mask]
        dist = dist[mask]
        tr, mp, ts = self._compute_pid_metrics(t, h, e)

        return {
            'exported_at': datetime.now().isoformat(timespec='seconds'),
            'simulator_version': 'v3.3',
            'sampling': {'dt_s': DT, 'window_s': WINDOW_SEC, 'interval_ms': INTERVAL_MS},
            'model': {
                'pid_model': self.sys.pid_model,
                'Kp': self.sys.Kp,
                'Ki': self.sys.Ki,
                'Kd': self.sys.Kd,
                'A': self.sys.A,
                'Cd': self.sys.Cd,
                'h_max': self.sys.h_max,
                'setpoint': self.sys.SP,
            },
            'disturbance': {
                'active': self.sys.dist_active,
                'type': self.sys.dist_type,
                'amplitude': self.sys.dist_amp,
                'frequency_hz': self.sys.dist_freq,
                'period_s': self.sys.dist_period,
                'duty_pct': self.sys.dist_duty,
            },
            'metrics': {
                'rise_time_s': None if np.isnan(tr) else float(tr),
                'overshoot_pct': None if np.isnan(mp) else float(mp),
                'settling_time_s': None if np.isnan(ts) else float(ts),
            },
            'history': [
                {
                    'time_s': float(tt),
                    'level_h_m': float(hh),
                    'setpoint_m': float(ss),
                    'fin_m3_s': float(fi),
                    'fout_m3_s': float(fo),
                    'error_m': float(ee),
                    'disturbance_m3_s': float(dd),
                }
                for tt, hh, ss, fi, fo, ee, dd in zip(t, h, sp, fin, fout, e, dist)
            ],
        }

    def export_csv(self):
        t, h, sp, fin, fout, e, dist = self.sys.history()
        mask = ~np.isnan(t)
        if not np.any(mask):
            messagebox.showwarning('Export CSV', 'Belum ada data untuk diekspor.')
            return

        fp = filedialog.asksaveasfilename(
            defaultextension='.csv',
            filetypes=[('CSV Files', '*.csv'), ('All Files', '*.*')],
            title='Simpan data simulasi ke CSV',
            initialfile='tank_pid_data.csv',
        )
        if not fp:
            return

        try:
            with open(fp, 'w', newline='', encoding='utf-8') as f:
                wr = csv.writer(f)
                wr.writerow([
                    'time_s', 'level_h_m', 'setpoint_m',
                    'fin_m3_s', 'fout_m3_s', 'error_m', 'disturbance_m3_s'
                ])
                for row in zip(t[mask], h[mask], sp[mask], fin[mask], fout[mask], e[mask], dist[mask]):
                    wr.writerow([f'{v:.6f}' for v in row])
            messagebox.showinfo('Export CSV', f'Data berhasil disimpan:\n{fp}')
        except Exception as ex:
            messagebox.showerror('Export CSV', f'Gagal menyimpan file:\n{ex}')

    def export_png(self):
        fp = filedialog.asksaveasfilename(
            defaultextension='.png',
            filetypes=[('PNG Files', '*.png'), ('All Files', '*.*')],
            title='Simpan snapshot visualisasi ke PNG',
            initialfile='tank_pid_snapshot.png',
        )
        if not fp:
            return

        try:
            self.fig.savefig(fp, dpi=150, bbox_inches='tight')
            messagebox.showinfo('Export PNG', f'Gambar berhasil disimpan:\n{fp}')
        except Exception as ex:
            messagebox.showerror('Export PNG', f'Gagal menyimpan file:\n{ex}')

    def export_json(self):
        payload = self._build_export_payload()
        if payload is None:
            messagebox.showwarning('Export JSON', 'Belum ada data untuk diekspor.')
            return

        fp = filedialog.asksaveasfilename(
            defaultextension='.json',
            filetypes=[('JSON Files', '*.json'), ('All Files', '*.*')],
            title='Simpan data simulasi + metrik ke JSON',
            initialfile='tank_pid_report.json',
        )
        if not fp:
            return

        try:
            with open(fp, 'w', encoding='utf-8') as f:
                json.dump(payload, f, indent=2)
            messagebox.showinfo('Export JSON', f'Laporan berhasil disimpan:\n{fp}')
        except Exception as ex:
            messagebox.showerror('Export JSON', f'Gagal menyimpan file:\n{ex}')

    def _on_close(self):
        self.stop()
        plt.close('all')
        self.root.destroy()

    def run(self):
        self.root.mainloop()


# ─────────────────────────────────────────────
#  MAIN
# ─────────────────────────────────────────────
if __name__ == '__main__':
    app = App()
    app.run()
