"""
================================================================
 DYNAMIC TANK LEVEL CONTROL SIMULATOR
 Single Window — Layout seperti Windows Explorer
 Panel Kiri : Control Panel (Tkinter)
 Panel Kanan: Animasi Real-Time (matplotlib embedded)
 
 Cara jalankan di Spyder:
   Tools → Preferences → IPython Console → Graphics
   → Backend pilih "Tkinter"  lalu restart console
   Kemudian tekan F5
================================================================
 MODEL TANGKI:
   A * dh/dt = Fin(t) - Cd * sqrt(h)
   Fin diatur oleh PID controller
================================================================
"""

import numpy as np
import tkinter as tk
from tkinter import ttk
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import matplotlib.gridspec as gridspec
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.animation import FuncAnimation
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
    accent2  = '#0EA5E9',
    green    = '#22C55E',
    yellow   = '#EAB308',
    red      = '#EF4444',
    orange   = '#F97316',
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


# ─────────────────────────────────────────────
#  MODEL FISIKA TANGKI + PID
# ─────────────────────────────────────────────
class TankSystem:
    def __init__(self):
        self.Kp  = 1.5;  self.Ki  = 0.3;  self.Kd  = 0.2
        self.A   = 2.0;  self.Cd  = 0.5;  self.h_max = 5.0
        self.SP  = 3.0
        self.dist_active = False;  self.dist_amp = 0.0
        self.pid_model   = 'Standard'
        self.reset()

    def reset(self):
        self.t  = 0.0;  self.h  = 0.5
        self.integral = 0.0;  self.e_prev = 0.0
        self.y_prev   = 0.0;  self.d_filt = 0.0
        self.Fin = 0.0
        n = int(WINDOW_SEC / DT) + 400
        self.t_h  = np.full(n, np.nan)
        self.h_h  = np.full(n, np.nan)
        self.sp_h = np.full(n, np.nan)
        self.u_h  = np.full(n, np.nan)
        self.e_h  = np.full(n, np.nan)
        self.ptr  = 0

    def step(self):
        dt = DT
        e  = self.SP - self.h

        # ── PID model ──
        m = self.pid_model
        self.integral = np.clip(self.integral + e*dt, -30, 30)

        if m == 'Standard' or m == 'Parallel':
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
            self.d_filt += dt*(N*self.Kd*raw_d - N*self.d_filt)
            u = self.Kp*e + self.Ki*self.integral + self.d_filt

        else:
            deriv = (e - self.e_prev) / dt
            u = self.Kp*e + self.Ki*self.integral + self.Kd*deriv

        self.Fin = float(np.clip(u, 0.0, 4.0))

        # ── Dinamika tangki ──
        Fout  = self.Cd * np.sqrt(max(self.h, 0.0))
        dist  = self.dist_amp if self.dist_active else 0.0
        dh_dt = (self.Fin - Fout - dist) / self.A
        self.h = float(np.clip(self.h + dh_dt*dt, 0.0, self.h_max))

        # Simpan
        n = len(self.t_h)
        i = self.ptr % n
        self.t_h[i]=self.t; self.h_h[i]=self.h
        self.sp_h[i]=self.SP; self.u_h[i]=self.Fin; self.e_h[i]=e
        self.ptr += 1;  self.t += dt
        self.e_prev = e;  self.y_prev = self.h

    def history(self):
        n   = len(self.t_h)
        idx = self.ptr % n
        def roll(a): return np.concatenate([a[idx:], a[:idx]])
        return (roll(self.t_h), roll(self.h_h),
                roll(self.sp_h), roll(self.u_h), roll(self.e_h))


# ─────────────────────────────────────────────
#  APLIKASI UTAMA
# ─────────────────────────────────────────────
class App:
    def __init__(self):
        self.sys     = TankSystem()
        self.running = False
        self.anim    = None

        # ── Root window ──
        self.root = tk.Tk()
        self.root.title('🏭  Tank Level Control Simulator')
        self.root.configure(bg=C['bg'])
        self.root.geometry('1400x820')
        self.root.minsize(1100, 700)
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)

        self._build_titlebar()
        self._build_main()
        self._build_statusbar()

    # ══════════════════════════════════════════
    #  TITLE BAR
    # ══════════════════════════════════════════
    def _build_titlebar(self):
        tb = tk.Frame(self.root, bg=C['head_bg'], height=42)
        tb.pack(fill='x', side='top')
        tb.pack_propagate(False)

        tk.Label(tb, text='🏭',
                 bg=C['head_bg'], fg=C['accent'],
                 font=('Segoe UI Emoji', 16)
                 ).pack(side='left', padx=(12, 4))
        tk.Label(tb,
                 text='TANK  LEVEL  CONTROL  SIMULATOR',
                 bg=C['head_bg'], fg=C['accent'],
                 font=('Courier New', 13, 'bold')
                 ).pack(side='left', padx=4)

        # Indikator status (kanan)
        self.lbl_status = tk.Label(tb, text='⬤  IDLE',
                                    bg=C['head_bg'], fg=C['text2'],
                                    font=('Courier New', 10, 'bold'))
        self.lbl_status.pack(side='right', padx=16)

        # Jam simulasi
        self.lbl_clock = tk.Label(tb, text='t = 0.00 s',
                                   bg=C['head_bg'], fg=C['text2'],
                                   font=('Courier New', 10))
        self.lbl_clock.pack(side='right', padx=12)

    # ══════════════════════════════════════════
    #  MAIN PANED WINDOW (Explorer-style)
    # ══════════════════════════════════════════
    def _build_main(self):
        # PanedWindow = divider yang bisa digeser seperti Windows Explorer
        self.pane = tk.PanedWindow(
            self.root,
            orient=tk.HORIZONTAL,
            bg=C['accent'],          # warna divider
            sashwidth=5,
            sashrelief='flat',
            handlesize=0,
        )
        self.pane.pack(fill='both', expand=True)

        # ── Panel Kiri: Control ──
        self.frm_left = tk.Frame(self.pane, bg=C['panel'], width=340)
        self.pane.add(self.frm_left, minsize=280, stretch='never')

        # ── Panel Kanan: Visualisasi ──
        self.frm_right = tk.Frame(self.pane, bg=C['bg'])
        self.pane.add(self.frm_right, minsize=600, stretch='always')

        self._build_left_panel()
        self._build_right_panel()

    # ══════════════════════════════════════════
    #  PANEL KIRI — CONTROL
    # ══════════════════════════════════════════
    def _build_left_panel(self):
        p = self.frm_left

        # Header panel kiri
        hdr = tk.Frame(p, bg=C['panel2'], height=32)
        hdr.pack(fill='x')
        hdr.pack_propagate(False)
        tk.Label(hdr, text='⚙  CONTROL  PANEL',
                 bg=C['panel2'], fg=C['accent'],
                 font=('Courier New', 9, 'bold')
                 ).pack(side='left', padx=10, pady=6)

        # Scroll container
        outer = tk.Frame(p, bg=C['panel'])
        outer.pack(fill='both', expand=True)

        canvas = tk.Canvas(outer, bg=C['panel'],
                            highlightthickness=0, bd=0)
        vsb = tk.Scrollbar(outer, orient='vertical',
                            command=canvas.yview)
        canvas.configure(yscrollcommand=vsb.set)
        vsb.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)

        self.inner = tk.Frame(canvas, bg=C['panel'])
        win_id = canvas.create_window((0,0), window=self.inner,
                                       anchor='nw')

        def _resize(e):
            canvas.itemconfig(win_id, width=e.width)
        canvas.bind('<Configure>', _resize)
        self.inner.bind('<Configure>',
            lambda e: canvas.configure(
                scrollregion=canvas.bbox('all')))

        # Scroll dengan mouse wheel
        def _scroll(e):
            canvas.yview_scroll(int(-1*(e.delta/120)), 'units')
        canvas.bind_all('<MouseWheel>', _scroll)

        self.sl_vars = {}

        # ─── Tombol Start/Stop/Reset ───
        self._section('▶  SIMULASI')
        frm_btn = tk.Frame(self.inner, bg=C['panel'])
        frm_btn.pack(fill='x', padx=10, pady=6)

        btn_cfg = [
            ('▶ START',  C['green'],  '#16A34A', self.start),
            ('⏸ STOP',   C['orange'], '#C2410C', self.stop),
            ('↺ RESET',  C['accent'], '#0369A1', self.reset),
        ]
        for txt, bg, abg, cmd in btn_cfg:
            tk.Button(frm_btn, text=txt,
                      bg=bg, fg='white',
                      activebackground=abg,
                      font=('Courier New', 9, 'bold'),
                      relief='flat', cursor='hand2',
                      padx=6, pady=5,
                      command=cmd
                      ).pack(side='left', fill='x',
                             expand=True, padx=2)

        # ─── PID Model ───
        self._section('📋  MODEL  PID')
        self.pid_var = tk.StringVar(value='Standard')
        models = ['Standard','PI-D','I-PD','PID + Filter']
        frm_rb = tk.Frame(self.inner, bg=C['panel'])
        frm_rb.pack(fill='x', padx=14, pady=4)
        for i, m in enumerate(models):
            tk.Radiobutton(
                frm_rb, text=m,
                variable=self.pid_var, value=m,
                bg=C['panel'], fg=C['text'],
                selectcolor=C['panel2'],
                activebackground=C['panel'],
                font=('Courier New', 9),
                command=self._change_model
            ).grid(row=i//2, column=i%2, sticky='w', padx=4, pady=1)

        # ─── PID Gains ───
        self._section('⚙  PARAMETER  PID')
        self._slider('Kp — Proportional', 'Kp',  0.1, 5.0,  1.5, 0.05)
        self._slider('Ki — Integral',     'Ki',  0.0, 2.0,  0.3, 0.01)
        self._slider('Kd — Derivative',   'Kd',  0.0, 2.0,  0.2, 0.01)

        # ─── Parameter Tangki ───
        self._section('🏭  PARAMETER  TANGKI')
        self._slider('A   — Luas Penampang (m²)', 'A',     0.5, 10.0, 2.0, 0.1)
        self._slider('Cd  — Koef. Discharge',     'Cd',    0.1,  2.0, 0.5, 0.05)
        self._slider('H   — Tinggi Tangki (m)',   'h_max', 2.0, 10.0, 5.0, 0.5)

        # ─── Setpoint ───
        self._section('🎯  SETPOINT')
        self._slider('SP — Level Target (m)', 'SP', 0.5, 4.5, 3.0, 0.1)

        # ─── Disturbance ───
        self._section('💥  DISTURBANCE')
        self._slider('Amplitudo (m³/s)', 'dist_amp', 0.0, 1.5, 0.0, 0.05)
        self.dist_var = tk.BooleanVar(value=False)
        frm_d = tk.Frame(self.inner, bg=C['panel'])
        frm_d.pack(fill='x', padx=14, pady=4)
        tk.Checkbutton(
            frm_d, text='Aktifkan Disturbance',
            variable=self.dist_var,
            bg=C['panel'], fg=C['yellow'],
            selectcolor=C['panel2'],
            activebackground=C['panel'],
            font=('Courier New', 9, 'bold'),
            command=lambda: setattr(self.sys,'dist_active',
                                    self.dist_var.get())
        ).pack(side='left')

        # ─── Real-time Values ───
        self._section('📊  NILAI  REAL-TIME')
        frm_rt = tk.Frame(self.inner, bg=C['panel2'],
                           relief='flat', bd=0)
        frm_rt.pack(fill='x', padx=10, pady=6)

        self.rt_labels = {}
        rt_items = [
            ('h',    'Level  h',  C['water2']),
            ('SP',   'Setpoint',  C['orange']),
            ('e',    'Error   e', C['yellow']),
            ('Fin',  'Fin     ',  C['green']),
            ('Fout', 'Fout    ',  C['red']),
        ]
        for i, (key, lbl, clr) in enumerate(rt_items):
            tk.Label(frm_rt, text=lbl+' :',
                     bg=C['panel2'], fg=C['text2'],
                     font=('Courier New', 8), width=12, anchor='w'
                     ).grid(row=i, column=0, padx=(8,2), pady=2, sticky='w')
            v = tk.Label(frm_rt, text='--',
                         bg=C['panel2'], fg=clr,
                         font=('Courier New', 10, 'bold'),
                         width=12, anchor='w')
            v.grid(row=i, column=1, padx=(2,8), pady=2, sticky='w')
            self.rt_labels[key] = v

        # Spacer bawah
        tk.Frame(self.inner, bg=C['panel'], height=20).pack()

    def _section(self, title):
        frm = tk.Frame(self.inner, bg=C['panel2'], height=26)
        frm.pack(fill='x', pady=(10, 0))
        frm.pack_propagate(False)
        tk.Label(frm, text=title,
                 bg=C['panel2'], fg=C['accent'],
                 font=('Courier New', 9, 'bold'),
                 padx=10
                 ).pack(side='left', fill='y')

    def _slider(self, label, key, lo, hi, init, res):
        frm = tk.Frame(self.inner, bg=C['panel'])
        frm.pack(fill='x', padx=10, pady=3)

        var = tk.DoubleVar(value=init)
        self.sl_vars[key] = var

        tk.Label(frm, text=label,
                 bg=C['panel'], fg=C['text2'],
                 font=('Courier New', 8),
                 anchor='w', width=26
                 ).grid(row=0, column=0, sticky='w')

        val_lbl = tk.Label(frm, text=f'{init:.2f}',
                            bg=C['panel2'], fg=C['accent'],
                            font=('Courier New', 9, 'bold'),
                            width=6, relief='flat')
        val_lbl.grid(row=0, column=2, padx=(6,0))

        sl = tk.Scale(frm, variable=var,
                      from_=lo, to=hi, resolution=res,
                      orient='horizontal', length=190,
                      bg=C['panel'], troughcolor=C['slider_t'],
                      activebackground=C['accent'],
                      highlightthickness=0, showvalue=False,
                      command=lambda v, l=val_lbl, k=key: (
                          l.config(text=f'{float(v):.2f}'),
                          self._apply(k, float(v))
                      ))
        sl.grid(row=0, column=1, padx=4)

    def _apply(self, key, val):
        s = self.sys
        mapping = {
            'Kp': 'Kp','Ki': 'Ki','Kd': 'Kd',
            'A': 'A','Cd': 'Cd','SP': 'SP',
            'dist_amp': 'dist_amp',
        }
        if key in mapping:
            setattr(s, mapping[key], val)
        elif key == 'h_max':
            s.h_max = val
            self._rebuild_tank_art()

    def _change_model(self):
        self.sys.pid_model = self.pid_var.get()
        self.sys.integral  = 0.0
        self.sys.e_prev    = 0.0
        self.sys.d_filt    = 0.0

    # ══════════════════════════════════════════
    #  PANEL KANAN — MATPLOTLIB EMBEDDED
    # ══════════════════════════════════════════
    def _build_right_panel(self):
        p = self.frm_right

        # Header panel kanan
        hdr = tk.Frame(p, bg=C['panel2'], height=32)
        hdr.pack(fill='x')
        hdr.pack_propagate(False)
        tk.Label(hdr, text='📈  LIVE  VISUALIZATION',
                 bg=C['panel2'], fg=C['accent'],
                 font=('Courier New', 9, 'bold')
                 ).pack(side='left', padx=10, pady=6)

        # Matplotlib figure
        self.fig = plt.Figure(facecolor=C['bg'], tight_layout=False)
        self.fig.subplots_adjust(
            left=0.07, right=0.97,
            top=0.94,  bottom=0.08,
            hspace=0.55, wspace=0.35
        )

        self.canvas_mpl = FigureCanvasTkAgg(self.fig, master=p)
        self.canvas_mpl.get_tk_widget().pack(
            fill='both', expand=True, padx=0, pady=0
        )

        self._build_figure_layout()

    def _build_figure_layout(self):
        fig = self.fig
        fig.clear()

        gs = gridspec.GridSpec(3, 2, figure=fig,
                               left=0.07, right=0.97,
                               top=0.94,  bottom=0.08,
                               hspace=0.60, wspace=0.38)

        # ── Tangki animasi (kolom kiri, 3 baris) ──
        self.ax_tank = fig.add_subplot(gs[:, 0])
        self._style_ax(self.ax_tank, 'TANK  VIEW', '', yticks=False)
        self.ax_tank.set_xlim(0, 1)
        self.ax_tank.set_ylim(0, 1.05)
        self.ax_tank.set_xticks([])
        self.ax_tank.set_yticks([])

        # ── Grafik level ──
        self.ax_lv = fig.add_subplot(gs[0, 1])
        self._style_ax(self.ax_lv, 'LEVEL  h(t)', 'Level (m)')
        self.ln_h,  = self.ax_lv.plot([], [], color=C['water2'], lw=2,
                                       label='h(t)')
        self.ln_sp, = self.ax_lv.plot([], [], color=C['orange'],  lw=1.5,
                                       ls='--', label='SP')
        self.ax_lv.legend(loc='upper left', fontsize=7.5,
                           facecolor=C['panel'], edgecolor=C['border'],
                           labelcolor=C['text'])

        # ── Grafik error ──
        self.ax_er = fig.add_subplot(gs[1, 1])
        self._style_ax(self.ax_er, 'ERROR  e(t)', 'Error (m)')
        self.ln_e,  = self.ax_er.plot([], [], color=C['yellow'], lw=1.5)
        self.ax_er.axhline(0, color=C['text2'], lw=0.7, ls=':')

        # ── Grafik Fin ──
        self.ax_u  = fig.add_subplot(gs[2, 1])
        self._style_ax(self.ax_u, 'ALIRAN  MASUK  Fin(t)', 'Fin (m³/s)')
        self.ln_u,  = self.ax_u.plot([], [], color=C['green'], lw=1.5)
        self.ax_u.set_xlabel('Waktu (s)', color=C['text2'], fontsize=8)

        self._build_tank_art()
        self.canvas_mpl.draw()

    def _style_ax(self, ax, title, ylabel, yticks=True):
        ax.set_facecolor(C['panel'])
        ax.tick_params(colors=C['text2'], labelsize=7.5)
        if ylabel:
            ax.set_ylabel(ylabel, color=C['text2'], fontsize=8)
        ax.set_title(title, color=C['accent'], fontsize=8.5,
                     fontweight='bold', fontfamily='monospace', pad=5)
        for sp in ax.spines.values():
            sp.set_color(C['border'])
            sp.set_linewidth(0.8)
        ax.grid(True, color='#1E3A5F', lw=0.6, ls=':')

    def _build_tank_art(self):
        ax  = self.ax_tank
        s   = self.sys
        tw  = 0.50;  tx = 0.25
        self._tank_tx = tx;  self._tank_tw = tw

        # Dinding
        wall_clr = '#4B5563'
        for rect in [
            (tx-0.018, 0.06, 0.018, 0.86),   # kiri
            (tx+tw,    0.06, 0.018, 0.86),   # kanan
            (tx-0.018, 0.06, tw+0.036, 0.014), # bawah
        ]:
            ax.add_patch(patches.Rectangle(
                (rect[0], rect[1]), rect[2], rect[3],
                color=wall_clr, zorder=4))

        # Skala
        for lv in np.linspace(0, s.h_max, 6):
            yn = 0.074 + (lv/s.h_max)*0.846
            ax.plot([tx+tw+0.018, tx+tw+0.042],
                    [yn, yn], color='#6B7280', lw=0.9, zorder=5)
            ax.text(tx+tw+0.05, yn, f'{lv:.1f}',
                    color='#9CA3AF', fontsize=7, va='center',
                    fontfamily='monospace')

        # Label m
        ax.text(tx+tw+0.13, 0.5, 'm', color='#6B7280',
                fontsize=7, va='center', fontfamily='monospace')

        # Air patch
        self.water_patch = patches.Rectangle(
            (tx, 0.074), tw, 0.0,
            color=C['water'], alpha=0.80, zorder=2)
        ax.add_patch(self.water_patch)

        # Highlight refleksi
        self.refl_patch = patches.Rectangle(
            (tx+0.04, 0.074), 0.06, 0.0,
            color='white', alpha=0.08, zorder=3)
        ax.add_patch(self.refl_patch)

        # Gelombang
        self.wave_ln, = ax.plot([], [], color='white',
                                 lw=1.2, alpha=0.35, zorder=4)

        # Setpoint line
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
            color='#1F2937', zorder=2, lw=1,
            edgecolor=C['border']))
        self.gauge = patches.Rectangle(
            (gx, 0.074), 0.055, 0.0,
            color=C['green'], alpha=0.9, zorder=3)
        ax.add_patch(self.gauge)

        # Garis gauge
        for lv in np.linspace(0, s.h_max, 6):
            yn = 0.074 + (lv/s.h_max)*0.846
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
        ax.text(tx+0.12, 0.992, 'Fin',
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

        # Judul dinamis
        self.tank_title = ax.text(
            0.5, 0.98,
            f'A={s.A:.1f}m²  Cd={s.Cd:.2f}  Hmax={s.h_max:.1f}m',
            ha='center', va='top', transform=ax.transAxes,
            color=C['accent'], fontsize=8,
            fontweight='bold', fontfamily='monospace')

        # Level digital di tengah tangki
        self.lbl_h_tank = ax.text(
            tx+tw/2, 0.5, '',
            ha='center', va='center',
            color='white', fontsize=13,
            fontweight='bold', fontfamily='monospace',
            zorder=7, alpha=0.85)

    def _rebuild_tank_art(self):
        self.ax_tank.cla()
        self._style_ax(self.ax_tank, 'TANK  VIEW', '', yticks=False)
        self.ax_tank.set_xlim(0, 1)
        self.ax_tank.set_ylim(0, 1.05)
        self.ax_tank.set_xticks([])
        self.ax_tank.set_yticks([])
        self._build_tank_art()

    # ══════════════════════════════════════════
    #  STATUS BAR BAWAH
    # ══════════════════════════════════════════
    def _build_statusbar(self):
        sb = tk.Frame(self.root, bg=C['head_bg'], height=24)
        sb.pack(fill='x', side='bottom')
        sb.pack_propagate(False)

        self.sb_labels = {}
        items = [
            ('h',    'h=--',     C['water2']),
            ('e',    'e=--',     C['yellow']),
            ('Fin',  'Fin=--',   C['green']),
            ('Fout', 'Fout=--',  C['red']),
            ('model','Std',      C['accent']),
        ]
        for key, txt, clr in items:
            lbl = tk.Label(sb, text=txt,
                           bg=C['head_bg'], fg=clr,
                           font=('Courier New', 8),
                           padx=10)
            lbl.pack(side='left')
            tk.Label(sb, text='│', bg=C['head_bg'],
                     fg=C['border']).pack(side='left')
            self.sb_labels[key] = lbl

        tk.Label(sb,
                 text='Plant: A·dh/dt = Fin − Cd·√h',
                 bg=C['head_bg'], fg=C['text2'],
                 font=('Courier New', 8)
                 ).pack(side='right', padx=10)

    # ══════════════════════════════════════════
    #  ANIMASI
    # ══════════════════════════════════════════
    def _animate(self, frame):
        if not self.running:
            return

        for _ in range(max(1, int(INTERVAL_MS/1000/DT))):
            self.sys.step()

        t, h, sp, u, e = self.sys.history()
        mask = ~np.isnan(t)
        t,h,sp,u,e = t[mask],h[mask],sp[mask],u[mask],e[mask]
        if len(t) == 0:
            return

        # Window waktu
        t0  = max(t[-1] - WINDOW_SEC, 0)
        wm  = t >= t0
        tw  = t[wm];  hw = h[wm];  spw = sp[wm]
        uw  = u[wm];  ew = e[wm]

        # ── Grafik level ──
        self.ln_h.set_data(tw, hw)
        self.ln_sp.set_data(tw, spw)
        h_max = self.sys.h_max
        xlim  = (tw[0] if len(tw) else 0, t[-1]+1)
        self.ax_lv.set_xlim(xlim)
        self.ax_lv.set_ylim(-0.1, h_max+0.3)

        # ── Grafik error ──
        self.ln_e.set_data(tw, ew)
        self.ax_er.set_xlim(xlim)
        emax = max(abs(ew).max()*1.3, 0.3) if len(ew) else 1
        self.ax_er.set_ylim(-emax, emax)

        # ── Grafik Fin ──
        self.ln_u.set_data(tw, uw)
        self.ax_u.set_xlim(xlim)
        self.ax_u.set_ylim(-0.1, 4.3)

        # ── Animasi tangki ──
        hn    = self.sys.h
        ratio = np.clip(hn / h_max, 0, 1)
        h_px  = 0.074 + ratio * 0.846
        tx    = self._tank_tx;  tw2 = self._tank_tw

        self.water_patch.set_height(ratio * 0.846)
        self.refl_patch.set_height(ratio * 0.846)

        # Warna air
        if ratio > 0.88:
            wclr = C['red']
        elif ratio > 0.68:
            wclr = C['yellow']
        else:
            wclr = C['water']
        self.water_patch.set_facecolor(wclr)
        self.gauge.set_height(ratio * 0.846)
        self.gauge.set_facecolor(wclr)

        # Gelombang
        wx  = np.linspace(tx, tx+tw2, 60)
        amp = 0.004 * (1 + self.sys.Fin * 0.5)
        wy  = h_px + amp*np.sin(wx*25 + self.sys.t*10)
        self.wave_ln.set_data(wx, wy)

        # Setpoint tangki
        sp_ratio = np.clip(self.sys.SP/h_max, 0, 1)
        sp_px    = 0.074 + sp_ratio*0.846
        self.sp_ln.set_ydata([sp_px, sp_px])
        self.sp_lbl.set_y(sp_px)

        # Level digital
        self.lbl_h_tank.set_text(f'{hn:.2f}m')
        self.lbl_h_tank.set_y(max(0.12, h_px - 0.08)
                               if ratio > 0.15 else 0.12)

        # Judul tangki
        self.tank_title.set_text(
            f'A={self.sys.A:.1f}m²  '
            f'Cd={self.sys.Cd:.2f}  '
            f'Hmax={h_max:.1f}m')

        # ── Pipe Fin — alpha berubah sesuai aliran ──
        fa = np.clip(0.3 + self.sys.Fin/4*0.7, 0.2, 1.0)
        self.pipe_in.set_alpha(fa)

        # ── Update RT labels (panel kiri) ──
        Fout = self.sys.Cd * np.sqrt(max(self.sys.h, 0))
        err  = self.sys.SP - self.sys.h
        try:
            self.rt_labels['h'  ].config(text=f'{hn:.4f} m')
            self.rt_labels['SP' ].config(text=f'{self.sys.SP:.2f} m')
            self.rt_labels['e'  ].config(text=f'{err:+.4f} m')
            self.rt_labels['Fin'].config(text=f'{self.sys.Fin:.4f} m³/s')
            self.rt_labels['Fout'].config(text=f'{Fout:.4f} m³/s')
        except Exception:
            pass

        # ── Status bar ──
        try:
            self.sb_labels['h'   ].config(text=f'h={hn:.3f}m')
            self.sb_labels['e'   ].config(text=f'e={err:+.3f}m')
            self.sb_labels['Fin' ].config(text=f'Fin={self.sys.Fin:.3f}')
            self.sb_labels['Fout'].config(text=f'Fout={Fout:.3f}')
            self.sb_labels['model'].config(text=self.sys.pid_model)
            self.lbl_clock.config(text=f't = {self.sys.t:.1f} s')
        except Exception:
            pass

        self.canvas_mpl.draw_idle()

    # ══════════════════════════════════════════
    #  KONTROL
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
            try: self.anim.event_source.stop()
            except Exception: pass
        self.lbl_status.config(text='⬤  STOPPED', fg=C['orange'])

    def reset(self):
        self.stop()
        self.sys.reset()
        for ln in [self.ln_h, self.ln_sp, self.ln_e, self.ln_u]:
            ln.set_data([], [])
        self.water_patch.set_height(0)
        self.refl_patch.set_height(0)
        self.gauge.set_height(0)
        self.wave_ln.set_data([], [])
        self.lbl_h_tank.set_text('')
        self.canvas_mpl.draw_idle()
        self.lbl_status.config(text='⬤  IDLE', fg=C['text2'])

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
