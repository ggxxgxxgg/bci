#!/usr/bin/env python3
"""FADE 测试上位机（Bleak + Tkinter）。

用途：
  - 扫描带 FADE/FADD 服务的设备
  - 连接并显示 GATT 服务、特征、handle、属性、MTU
  - 发送 cmd=8 / cmd=3 / cmd=5 / cmd=4
  - 订阅 FAD2（JSON 回执）和 FAD3（421 字节 EMG）
  - 统计包率、1 秒样本率、逐包瞬时样本率、无效包、tick 增量、丢样估计

运行：
  python tools/fade_test_host.py
  python tools/fade_test_host.py --selftest
  python tools/fade_test_host.py --scan-seconds 15

只依赖 bleak；GUI 使用 Python 自带的 tkinter。
"""
from __future__ import annotations

import argparse
import asyncio
import colorsys
import inspect
import json
import queue
import random
import string
import threading
import time
import tkinter as tk
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from tkinter import font as tkfont
from tkinter import ttk

from bleak import BleakClient, BleakScanner

SERVICE_FADE = "0000fade-0000-1000-8000-00805f9b34fb"
SERVICE_FADD = "0000fadd-0000-1000-8000-00805f9b34fb"
CMD_UUID     = "0000fad1-0000-1000-8000-00805f9b34fb"
RESP_UUID    = "0000fad2-0000-1000-8000-00805f9b34fb"
EMG_UUID     = "0000fad3-0000-1000-8000-00805f9b34fb"

TARGET_SERVICES = {SERVICE_FADE.lower(), SERVICE_FADD.lower()}
TICKS_PER_SECOND = 1_000_000
DEFAULT_SAMPLE_RATE_HZ = 500


@dataclass(frozen=True)
class ParseResult:
    valid: bool
    error: str | None
    length: int
    segments: int
    first_tick: int | None
    last_tick: int | None
    samples: tuple[tuple[float, ...], ...] = ()


def parse_fade_packet(data: bytes, expected_channels: int = 16) -> ParseResult:
    """严格解析 421 字节 FAD3 包；与 src/emg/parser.py 的结构一致。"""
    raw = bytes(data)
    if not raw:
        return ParseResult(False, "empty", 0, 0, None, None)
    if raw[0] != 0x02:
        return ParseResult(False, "invalid_header", len(raw), 0, None, None)

    offset = 1
    ticks: list[int] = []
    samples: list[tuple[float, ...]] = []
    while offset < len(raw):
        if offset + 10 > len(raw):
            return ParseResult(False, "truncated_segment_header", len(raw), len(ticks), None, None)

        tick = int.from_bytes(raw[offset : offset + 8], "big", signed=False)
        offset += 8
        channel_count = int.from_bytes(raw[offset : offset + 2], "big", signed=False)
        offset += 2

        if channel_count == 0:
            return ParseResult(False, "zero_channel_count", len(raw), len(ticks), None, None)
        if channel_count > 64:
            return ParseResult(False, "channel_count_over_limit", len(raw), len(ticks), None, None)
        if channel_count != int(expected_channels):
            return ParseResult(
                False,
                "unexpected_channel_count_%d" % channel_count,
                len(raw),
                len(ticks),
                None,
                None,
            )

        required = channel_count * 2
        if offset + required > len(raw):
            return ParseResult(False, "truncated_channel_data", len(raw), len(ticks), None, None)

        values = []
        for _ in range(channel_count):
            raw_u16 = int.from_bytes(raw[offset : offset + 2], "big", signed=False)
            offset += 2
            values.append((raw_u16 - 32768) * 0.195)
        samples.append(tuple(values))
        ticks.append(tick)

    if not ticks:
        return ParseResult(False, "no_segments", len(raw), 0, None, None)
    return ParseResult(
        True, None, len(raw), len(ticks), ticks[0], ticks[-1], tuple(samples)
    )


def _selftest() -> int:
    def build(first_tick: int, segments: int = 10, channels: int = 16, step: int = 1000) -> bytes:
        out = bytearray([0x02])
        for index in range(segments):
            out += (first_tick + index * step).to_bytes(8, "big")
            out += channels.to_bytes(2, "big")
            for channel in range(channels):
                out += (32768 + channel).to_bytes(2, "big")
        return bytes(out)

    packet = build(1_000_000)
    tests = []
    result = parse_fade_packet(packet)
    tests.append(
        (
            "valid_421",
            result.valid
            and result.length == 421
            and result.segments == 10
            and len(result.samples) == 10
            and len(result.samples[0]) == 16
            and result.samples[0][0] == 0.0,
        )
    )
    tests.append(("ticks", result.first_tick == 1_000_000 and result.last_tick == 1_009_000))
    tests.append(("truncated", not parse_fade_packet(packet[:-1]).valid))
    tests.append(("bad_header", not parse_fade_packet(b"\x03" + packet[1:]).valid))
    tests.append(("bad_channels", not parse_fade_packet(build(1, channels=15)).valid))
    tests.append(("two_khz_ticks", parse_fade_packet(build(1_000_000, step=500)).valid))

    failed = [name for name, ok in tests if not ok]
    for name, ok in tests:
        print("%-20s %s" % (name, "PASS" if ok else "FAIL"))
    print("\n%d/%d checks passed" % (len(tests) - len(failed), len(tests)))
    return 0 if not failed else 1



class WaveformWindow(tk.Toplevel):
    """独立的 16 通道波形窗口，避免主窗口高度不足。"""

    def __init__(self, host):
        super().__init__(host.root)
        self.host = host
        self.title("FADE 16 通道波形")
        self.geometry("1200x720")
        self.minsize(800, 500)
        self.paused = False
        self.auto = tk.BooleanVar(value=True)
        self.status_var = tk.StringVar(value="等待数据")
        self._traces: list[int] = []
        self._zero: list[int] = []
        self._labels: list[int] = []

        toolbar = ttk.Frame(self, padding=6)
        toolbar.pack(side="top", fill="x")
        self.btn_pause = ttk.Button(
            toolbar, text="暂停波形", style="Cmd.TButton", command=self._toggle_pause
        )
        self.btn_pause.pack(side="left", padx=(0, 6))
        ttk.Button(
            toolbar, text="清空波形", style="Cmd.TButton", command=self._clear
        ).pack(side="left", padx=(0, 6))
        ttk.Checkbutton(toolbar, text="自动缩放", variable=self.auto).pack(
            side="left", padx=(0, 12)
        )
        ttk.Label(toolbar, textvariable=self.status_var, style="Unit.TLabel").pack(
            side="left"
        )

        self.canvas = tk.Canvas(self, bg="#0B1220", highlightthickness=0)
        self.canvas.pack(side="top", fill="both", expand=True)
        self._init_canvas()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(60, self._draw)

    def _init_canvas(self) -> None:
        for ch in range(16):
            red, green, blue = colorsys.hsv_to_rgb(ch / 16.0, 0.55, 1.0)
            color = "#%02x%02x%02x" % (int(red * 255), int(green * 255), int(blue * 255))
            self._zero.append(
                self.canvas.create_line(0, 0, 0, 0, fill="#1E293B", width=1)
            )
            self._traces.append(
                self.canvas.create_line(0, 0, 0, 0, fill=color, width=1.6)
            )
            self._labels.append(
                self.canvas.create_text(
                    0,
                    0,
                    text="CH%02d" % ch,
                    anchor="e",
                    fill="#94A3B8",
                    font=(self.host.mono, 8),
                )
            )

    def _draw(self) -> None:
        if not self.winfo_exists():
            return
        if self.host.closing:
            self.destroy()
            return
        if not self.paused:
            try:
                self._render()
            except Exception as exc:
                self.status_var.set("波形绘制错误：%s" % exc)
        self.after(60, self._draw)

    def _render(self) -> None:
        canvas = self.canvas
        width = canvas.winfo_width()
        height = canvas.winfo_height()
        if width < 80 or height < 80:
            return

        left = 62
        right = 10
        top = 8
        bottom = 8
        plot_w = max(1, width - left - right)
        plot_h = max(1, height - top - bottom)
        lane = plot_h / 16.0
        samples = self.host.wave_samples
        sample_count = len(samples)

        for ch in range(16):
            center = top + lane * (ch + 0.5)
            canvas.coords(self._zero[ch], left, center, left + plot_w, center)
            canvas.coords(self._labels[ch], left - 8, center)

        if sample_count < 2:
            for trace in self._traces:
                canvas.coords(trace, 0, 0, 0, 0)
            self.status_var.set("样本 %d | 等待数据" % sample_count)
            return

        max_points = max(100, int(plot_w * 1.2))
        step = max(1, sample_count // max_points)
        selected = list(samples)[::step]
        if selected[-1] != samples[-1]:
            selected.append(samples[-1])
        count = len(selected)
        if count < 2:
            return

        xs = [left + (plot_w * index / (count - 1.0)) for index in range(count)]
        max_abs = 0.0
        for row in selected:
            for value in row:
                magnitude = abs(value)
                if magnitude > max_abs:
                    max_abs = magnitude

        if self.auto.get():
            scale = max(50.0, max_abs * 1.15)
        else:
            scale = 500.0

        half = lane * 0.42
        for ch in range(16):
            center = top + lane * (ch + 0.5)
            low = top + lane * ch + 1.0
            high = top + lane * (ch + 1) - 1.0
            coords: list[float] = []
            for x, row in zip(xs, selected):
                value = row[ch] if ch < len(row) else 0.0
                y = center - (value / scale) * half
                if y < low:
                    y = low
                elif y > high:
                    y = high
                coords.extend((x, y))
            canvas.coords(self._traces[ch], *coords)

        rate = self.host._last_sample_rate
        if rate < 100.0:
            # 刚连接时统计还没稳定，用配置采样率兜底。
            rate = float(self.host.expected_hz)
        seconds = sample_count / rate if rate > 0 else 0.0
        self.status_var.set(
            "样本 %d | 窗口 %.2f s | 缩放 ±%.0f µV"
            % (sample_count, seconds, scale)
        )

    def _toggle_pause(self) -> None:
        self.paused = not self.paused
        self.btn_pause.configure(
            text="继续波形" if self.paused else "暂停波形"
        )

    def _clear(self) -> None:
        self.host.wave_samples.clear()
        self.status_var.set("波形已清空")
        self._render()

    def on_close(self) -> None:
        self.host.wave_window = None
        self.destroy()

class FadeTestHost:
    def __init__(self, root: tk.Tk, scan_seconds: float = 10.0):
        self.root = root
        self.scan_seconds = float(scan_seconds)
        self.queue: queue.Queue = queue.Queue()
        self.closing = False

        # 只在 BLE 线程里访问
        self.loop: asyncio.AbstractEventLoop | None = None
        self.lock: asyncio.Lock | None = None
        self.loop_ready = threading.Event()
        self.client: BleakClient | None = None
        self.scanner: BleakScanner | None = None
        self.scan_stop: asyncio.Event | None = None
        self.devices: dict[str, object] = {}
        self.rows: dict[str, dict] = {}
        self.cmd_char = None
        self.resp_char = None
        self.emg_char = None
        self.connected = False
        self.scanning = False
        self.connecting = False
        self.busy = False
        self.resp_subscribed = False
        self.emg_subscribed = False
        self.address = ""
        self.mtu = 0
        self.expected_hz = DEFAULT_SAMPLE_RATE_HZ
        self._manual_disconnect = False
        self._first_packet_logged = False
        self._last_first_tick: int | None = None
        self._arrival_times: deque[float] = deque()
        self._previous_valid_arrival: float | None = None
        self._instant_sample_rate: float | None = None
        self._last_stats_emit = 0.0
        self.stats = self._blank_stats()

        # 波形数据只在 GUI 线程访问；BLE 回调通过 queue 发过来。
        self.wave_samples: deque[tuple[float, ...]] = deque(maxlen=6000)
        self.wave_paused = False
        self.wave_auto_var = tk.BooleanVar(value=True)
        self.wave_status_var = tk.StringVar(value="等待数据")
        self.wave_window = None
        self._last_sample_rate = 0.0
        self._instant_rate_text = "—"

        self._build_ui()
        self._start_ble_thread()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(50, self._poll)

    # ------------------------------------------------------------------ UI
    def _choose_font(self) -> str:
        families = set(tkfont.families(self.root))
        for name in (
            "PingFang SC",
            "Hiragino Sans GB",
            "Heiti SC",
            "Microsoft YaHei",
            "Noto Sans CJK SC",
            "Arial Unicode MS",
            "Helvetica",
        ):
            if name in families:
                return name
        return "Helvetica"

    def _choose_mono(self) -> str:
        families = set(tkfont.families(self.root))
        for name in ("Menlo", "Consolas", "Courier New", "Monaco", "TkFixedFont"):
            if name in families:
                return name
        return "TkFixedFont"

    def _build_ui(self) -> None:
        self.family = self._choose_font()
        self.mono = self._choose_mono()
        for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont"):
            try:
                tkfont.nametofont(name).configure(family=self.family, size=13)
            except tk.TclError:
                pass

        style = ttk.Style(self.root)
        style.configure("Title.TLabel", font=(self.family, 24, "bold"))
        style.configure("Sub.TLabel", font=(self.family, 11), foreground="#64748B")
        style.configure("State.TLabel", font=(self.family, 14, "bold"), foreground="#0D9488")
        style.configure("Value.TLabel", font=(self.family, 17, "bold"))
        style.configure("Unit.TLabel", font=(self.family, 10), foreground="#64748B")
        style.configure("Cmd.TButton", font=(self.family, 13), padding=(9, 7))
        style.configure("Treeview", font=(self.family, 12), rowheight=28)
        style.configure("Treeview.Heading", font=(self.family, 12, "bold"))

        self.root.title("FADE 测试上位机")
        self.root.geometry("1240x980")
        self.root.minsize(980, 760)
        main = ttk.Frame(self.root, padding=12)
        main.grid(row=0, column=0, sticky="nsew")
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main.columnconfigure(0, weight=1)
        main.rowconfigure(4, weight=1)

        header = ttk.Frame(main)
        header.grid(row=0, column=0, sticky="ew")
        header.columnconfigure(1, weight=1)
        ttk.Label(header, text="FADE 测试上位机", style="Title.TLabel").grid(
            row=0, column=0, sticky="w"
        )
        ttk.Label(
            header,
            text="扫描 → 连接 → 配置 → 开始 → 看包率 / tick / 解析错误",
            style="Sub.TLabel",
        ).grid(row=1, column=0, sticky="w", pady=(2, 0))

        right = ttk.Frame(header)
        right.grid(row=0, column=2, rowspan=2, sticky="e")
        ttk.Label(right, text="采样率").grid(row=0, column=0, padx=(0, 6))
        self.sample_rate_var = tk.StringVar(value=str(DEFAULT_SAMPLE_RATE_HZ))
        ttk.Combobox(
            right,
            textvariable=self.sample_rate_var,
            values=("500", "1000", "2000"),
            width=7,
            state="readonly",
        ).grid(row=0, column=1, padx=(0, 16))
        self.state_var = tk.StringVar(value="未连接")
        ttk.Label(right, textvariable=self.state_var, style="State.TLabel").grid(
            row=0, column=2
        )

        body = ttk.Frame(main)
        body.grid(row=1, column=0, sticky="nsew", pady=(12, 0))
        body.columnconfigure(0, weight=3, minsize=380)
        body.columnconfigure(1, weight=2, minsize=520)
        body.rowconfigure(0, weight=1)

        device_frame = ttk.LabelFrame(body, text="设备", padding=8)
        device_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        device_frame.columnconfigure(0, weight=1)
        device_frame.rowconfigure(0, weight=1)

        columns = ("name", "address", "rssi", "fade")
        self.tree = ttk.Treeview(
            device_frame, columns=columns, show="headings", height=7, selectmode="browse"
        )
        for column, title, width in (
            ("name", "名称", 220),
            ("address", "地址", 330),
            ("rssi", "RSSI", 70),
            ("fade", "服务", 80),
        ):
            self.tree.heading(column, text=title)
            self.tree.column(column, width=width, anchor="w")
        self.tree.grid(row=0, column=0, sticky="nsew")
        scrollbar = ttk.Scrollbar(device_frame, orient="vertical", command=self.tree.yview)
        scrollbar.grid(row=0, column=1, sticky="ns")
        self.tree.configure(yscrollcommand=scrollbar.set)
        self.tree.bind("<<TreeviewSelect>>", self._on_tree_select)

        scan_buttons = ttk.Frame(device_frame)
        scan_buttons.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        self.btn_scan = ttk.Button(
            scan_buttons, text="扫描 %.0f 秒" % self.scan_seconds, style="Cmd.TButton",
            command=self.on_scan,
        )
        self.btn_scan.pack(side="left", padx=(0, 6))
        self.btn_stop_scan = ttk.Button(
            scan_buttons, text="停止扫描", style="Cmd.TButton", command=self.on_stop_scan
        )
        self.btn_stop_scan.pack(side="left", padx=(0, 6))
        self.btn_connect = ttk.Button(
            scan_buttons, text="连接选中", style="Cmd.TButton", command=self.on_connect
        )
        self.btn_connect.pack(side="left", padx=(0, 6))
        self.btn_disconnect = ttk.Button(
            scan_buttons, text="断开", style="Cmd.TButton", command=self.on_disconnect
        )
        self.btn_disconnect.pack(side="left")

        status_frame = ttk.LabelFrame(body, text="链路与数据", padding=8)
        status_frame.grid(row=0, column=1, sticky="nsew")
        for column in range(3):
            status_frame.columnconfigure(column, weight=1, uniform="status")

        self.stats_vars = {}
        fields = (
            ("conn", "连接状态"),
            ("mtu", "ATT MTU"),
            ("packets", "包数"),
            ("rate", "包率 pkt/s"),
            ("sample_rate", "1 秒样本率 Hz"),
            ("instant_sample_rate", "瞬时样本率 Hz"),
            ("valid", "有效包"),
            ("invalid", "无效包"),
            ("tick_anomalies", "tick 异常"),
            ("last_len", "最后长度"),
            ("last_tick", "最后 tick"),
            ("tick_delta", "tick 增量"),
            ("missing", "丢样估计"),
            ("heartbeats", "心跳回执"),
            ("segments", "最后段数"),
            ("last_error", "最近错误"),
        )
        for index, (key, title) in enumerate(fields):
            row = index // 3
            column = index % 3
            frame = ttk.Frame(status_frame)
            if key == "last_error":
                frame.grid(row=row, column=0, columnspan=3, sticky="ew", padx=6, pady=5)
            else:
                frame.grid(row=row, column=column, sticky="new", padx=6, pady=5)
            ttk.Label(frame, text=title, style="Unit.TLabel").pack(anchor="w")
            var = tk.StringVar(value="—")
            self.stats_vars[key] = var
            value = ttk.Label(
                frame,
                textvariable=var,
                style="TLabel" if key == "last_error" else "Value.TLabel",
                wraplength=150,
                justify="left",
            )
            value.pack(fill="x")
            frame.bind(
                "<Configure>",
                lambda event, label=value: label.configure(wraplength=max(1, event.width - 4)),
            )

        command_frame = ttk.Frame(main)
        command_frame.grid(row=2, column=0, sticky="ew", pady=(12, 0))
        self.btn_config = ttk.Button(
            command_frame, text="配置 cmd=8", style="Cmd.TButton", command=self.on_config
        )
        self.btn_start = ttk.Button(
            command_frame, text="开始 cmd=3", style="Cmd.TButton", command=self.on_start
        )
        self.btn_stop = ttk.Button(
            command_frame, text="停止 cmd=5", style="Cmd.TButton", command=self.on_stop
        )
        self.btn_heartbeat = ttk.Button(
            command_frame, text="心跳 cmd=4", style="Cmd.TButton", command=self.on_heartbeat
        )
        self.btn_clear = ttk.Button(
            command_frame, text="清空日志", style="Cmd.TButton", command=self.on_clear_log
        )
        self.btn_save = ttk.Button(
            command_frame, text="保存日志", style="Cmd.TButton", command=self.on_save_log
        )
        self.btn_wave = ttk.Button(
            command_frame, text="波形窗口", style="Cmd.TButton", command=self.on_open_waveform
        )
        for button in (
            self.btn_config,
            self.btn_start,
            self.btn_stop,
            self.btn_heartbeat,
            self.btn_clear,
            self.btn_save,
            self.btn_wave,
        ):
            button.pack(side="left", padx=(0, 7))

        custom_frame = ttk.Frame(main)
        custom_frame.grid(row=3, column=0, sticky="ew", pady=(8, 0))
        custom_frame.columnconfigure(1, weight=1)
        ttk.Label(custom_frame, text="自定义 JSON").grid(row=0, column=0, padx=(0, 6))
        self.custom_var = tk.StringVar(value='{"cmd":7,"req":300}')
        custom_entry = ttk.Entry(custom_frame, textvariable=self.custom_var)
        custom_entry.grid(row=0, column=1, sticky="ew")
        custom_entry.bind("<Return>", lambda _event: self.on_send_custom())
        self.btn_custom = ttk.Button(
            custom_frame, text="发送", style="Cmd.TButton", command=self.on_send_custom
        )
        self.btn_custom.grid(row=0, column=2, padx=(6, 0))

        log_frame = ttk.LabelFrame(main, text="日志", padding=6)
        log_frame.grid(row=4, column=0, sticky="nsew", pady=(10, 0))
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = tk.Text(
            log_frame,
            height=12,
            wrap="word",
            state="disabled",
            bg="#0F172A",
            fg="#E2E8F0",
            insertbackground="#E2E8F0",
            font=(self.mono, 11),
            padx=8,
            pady=6,
        )
        self.log_text.grid(row=0, column=0, sticky="nsew")
        log_scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        log_scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=log_scroll.set)
        self.log_lines: list[str] = []
        self.ui_state = {
            "connected": False,
            "connecting": False,
            "scanning": False,
            "busy": False,
            "mtu": 0,
            "address": "",
        }
        self.selected_address: str | None = None
        self._refresh_buttons()
        self._append_log("就绪：先点「扫描」，再选中带 FADE 标记的设备。")

    # --------------------------------------------------------------- BLE loop
    def _start_ble_thread(self) -> None:
        thread = threading.Thread(target=self._ble_thread_main, name="fade-ble", daemon=True)
        thread.start()

    def _ble_thread_main(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self.loop = loop
        self.lock = asyncio.Lock()
        self.loop_ready.set()
        self._stats_task = loop.create_task(self._stats_loop())
        try:
            loop.run_forever()
        finally:
            pending = asyncio.all_tasks(loop)
            for task in pending:
                task.cancel()
            if pending:
                loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
            loop.close()

    async def _stats_loop(self) -> None:
        """即使没有新包，也定期刷新包率，让卡流时界面能显示 0。"""
        try:
            while True:
                await asyncio.sleep(0.5)
                self._emit("stats", self._stats_snapshot())
        except asyncio.CancelledError:
            raise

    def _submit(self, coro) -> None:
        if not self.loop_ready.wait(2.0) or self.loop is None:
            self._append_log("BLE 线程尚未就绪")
            if inspect.iscoroutine(coro):
                coro.close()
            return
        asyncio.run_coroutine_threadsafe(coro, self.loop)

    def _emit(self, kind: str, payload=None) -> None:
        self.queue.put((kind, payload))

    def _emit_state(self) -> None:
        self._emit(
            "state",
            {
                "connected": self.connected,
                "connecting": self.connecting,
                "scanning": self.scanning,
                "busy": self.busy,
                "mtu": self.mtu,
                "address": self.address,
                "emg_subscribed": self.emg_subscribed,
            },
        )

    def _append_log(self, message: str) -> None:
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        line = "%s  %s" % (stamp, message)
        self.log_lines.append(line)
        self.log_text.configure(state="normal")
        self.log_text.insert("end", line + "\n")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")
        if len(self.log_lines) > 5000:
            del self.log_lines[:1000]

    def _poll(self) -> None:
        if self.closing:
            return
        try:
            while True:
                kind, payload = self.queue.get_nowait()
                if kind == "log":
                    self._append_log(str(payload))
                elif kind == "devices":
                    self._apply_devices(payload)
                elif kind == "stats":
                    self._apply_stats(payload)
                elif kind == "state":
                    self._apply_state(payload)
                elif kind == "wave":
                    if not self.wave_paused:
                        for row in payload:
                            self.wave_samples.append(row)
        except queue.Empty:
            pass

        instant_rate = self._instant_sample_rate
        text = (
            "%.1f" % instant_rate
            if instant_rate is not None and self.ui_state.get("emg_subscribed")
            else "—"
        )
        if text != self._instant_rate_text:
            self.stats_vars["instant_sample_rate"].set(text)
            self._instant_rate_text = text
        self.root.after(50, self._poll)

    def _apply_devices(self, rows: list[dict]) -> None:
        selected = self.selected_address
        self.tree.delete(*self.tree.get_children())
        for row in rows:
            item = self.tree.insert(
                "",
                "end",
                values=(
                    row.get("name", "unknown"),
                    row.get("address", ""),
                    row.get("rssi", ""),
                    row.get("fade", ""),
                ),
            )
            if row.get("address") == selected:
                self.tree.selection_set(item)
                self.tree.focus(item)

    def _apply_stats(self, stats: dict) -> None:
        self.stats_vars["packets"].set(str(stats.get("packets", 0)))
        self.stats_vars["rate"].set("%.1f" % float(stats.get("rate", 0.0)))
        self.stats_vars["sample_rate"].set("%.0f" % float(stats.get("sample_rate", 0.0)))
        self.stats_vars["valid"].set(str(stats.get("valid", 0)))
        self.stats_vars["invalid"].set(str(stats.get("invalid", 0)))
        self.stats_vars["tick_anomalies"].set(str(stats.get("tick_anomalies", 0)))
        self.stats_vars["last_len"].set(
            "%d B" % int(stats.get("last_len", 0))
        )
        self.stats_vars["segments"].set(str(stats.get("segments", 0)))
        self.stats_vars["last_tick"].set(str(stats.get("last_tick", "—")))
        self.stats_vars["tick_delta"].set(str(stats.get("tick_delta", "—")))
        self.stats_vars["missing"].set(str(stats.get("missing", 0)))
        self.stats_vars["heartbeats"].set(str(stats.get("heartbeats", 0)))
        self.stats_vars["last_error"].set(stats.get("last_error") or "—")
        self._last_sample_rate = float(stats.get("sample_rate", 0.0) or 0.0)

    def _apply_state(self, state: dict) -> None:
        self.ui_state.update(state)
        if state.get("connected"):
            text = "已连接"
        elif state.get("connecting"):
            text = "连接中…"
        elif state.get("scanning"):
            text = "扫描中…"
        else:
            text = "未连接"
        self.state_var.set(text)
        self.stats_vars["conn"].set(text)
        mtu = int(state.get("mtu") or 0)
        self.stats_vars["mtu"].set(str(mtu) if mtu else "—")
        self._refresh_buttons()

    def _refresh_buttons(self) -> None:
        connected = bool(self.ui_state.get("connected"))
        scanning = bool(self.ui_state.get("scanning"))
        connecting = bool(self.ui_state.get("connecting"))
        busy = bool(self.ui_state.get("busy"))
        can_scan = not connected and not scanning and not connecting
        can_connect = bool(self.selected_address) and not connected and not scanning and not connecting
        command_ok = connected and not busy

        def toggle(button, enabled: bool) -> None:
            button.state(["!disabled"] if enabled else ["disabled"])

        toggle(self.btn_scan, can_scan)
        toggle(self.btn_stop_scan, scanning)
        toggle(self.btn_connect, can_connect)
        toggle(self.btn_disconnect, connected and not busy)
        for button in (
            self.btn_config,
            self.btn_start,
            self.btn_stop,
            self.btn_heartbeat,
            self.btn_custom,
        ):
            toggle(button, command_ok)

    def _on_tree_select(self, _event=None) -> None:
        selection = self.tree.selection()
        if not selection:
            self.selected_address = None
        else:
            values = self.tree.item(selection[0], "values")
            self.selected_address = str(values[1]) if values else None
        self._refresh_buttons()

    # ------------------------------------------------------------- GUI actions
    def on_scan(self) -> None:
        if self.ui_state.get("connected") or self.ui_state.get("scanning"):
            return
        self.ui_state["busy"] = True
        self.ui_state["scanning"] = True
        self._refresh_buttons()
        self._append_log("开始扫描…")
        self._submit(self._scan())

    def on_stop_scan(self) -> None:
        self._append_log("正在停止扫描…")
        self._submit(self._stop_scan())

    def on_connect(self) -> None:
        address = self.selected_address
        if not address:
            self._append_log("请先在设备列表里选中一行。")
            return
        self.ui_state["busy"] = True
        self.ui_state["connecting"] = True
        self._refresh_buttons()
        self._append_log("连接 %s …" % address)
        self._submit(self._connect(address))

    def on_disconnect(self) -> None:
        if not self.ui_state.get("connected"):
            return
        self.ui_state["busy"] = True
        self._refresh_buttons()
        self._submit(self._disconnect())

    def on_config(self) -> None:
        if not self.ui_state.get("connected") or self.ui_state.get("busy"):
            return
        try:
            rate = int(self.sample_rate_var.get())
        except ValueError:
            rate = DEFAULT_SAMPLE_RATE_HZ
        self.ui_state["busy"] = True
        self._refresh_buttons()
        self._submit(self._send_config(rate))

    def on_start(self) -> None:
        if not self.ui_state.get("connected") or self.ui_state.get("busy"):
            return
        self.ui_state["busy"] = True
        self._refresh_buttons()
        self._submit(self._send_start())

    def on_stop(self) -> None:
        if not self.ui_state.get("connected") or self.ui_state.get("busy"):
            return
        self.ui_state["busy"] = True
        self._refresh_buttons()
        self._submit(self._send_stop())

    def on_heartbeat(self) -> None:
        if not self.ui_state.get("connected") or self.ui_state.get("busy"):
            return
        self.ui_state["busy"] = True
        self._refresh_buttons()
        self._submit(self._send_heartbeat())

    def on_send_custom(self) -> None:
        if not self.ui_state.get("connected") or self.ui_state.get("busy"):
            return
        text = self.custom_var.get().strip()
        try:
            payload = json.loads(text)
        except ValueError as exc:
            self._append_log("自定义 JSON 无效：%s" % exc)
            return
        if not isinstance(payload, dict):
            self._append_log("自定义 JSON 必须是对象。")
            return
        self.ui_state["busy"] = True
        self._refresh_buttons()
        self._submit(self._send_custom(payload))

    def on_open_waveform(self) -> None:
        if self.wave_window is not None and self.wave_window.winfo_exists():
            self.wave_window.deiconify()
            self.wave_window.lift()
            return
        self.wave_window = WaveformWindow(self)

    def on_clear_log(self) -> None:
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")
        self.log_lines.clear()

    def on_save_log(self) -> None:
        output = Path("output")
        output.mkdir(parents=True, exist_ok=True)
        path = output / ("fade-test-%s.log" % datetime.now().strftime("%Y%m%d-%H%M%S"))
        path.write_text("\n".join(self.log_lines) + "\n", encoding="utf-8")
        self._append_log("日志已保存：%s" % path)

    # --------------------------------------------------------------- BLE work
    async def _scan(self) -> None:
        async with self.lock:
            self.scanning = True
            self.busy = True
            self.rows.clear()
            self.devices.clear()
            self.scan_stop = asyncio.Event()
            self._emit("devices", [])
            self._emit_state()

            def on_detection(device, advertisement) -> None:
                try:
                    uuids = {
                        str(value).lower()
                        for value in (getattr(advertisement, "service_uuids", None) or [])
                    }
                    matched = bool(uuids & TARGET_SERVICES)
                    address = str(device.address)
                    name = advertisement.local_name or device.name or "unknown"
                    row = {
                        "name": name,
                        "address": address,
                        "rssi": getattr(advertisement, "rssi", ""),
                        "fade": "FADE" if matched else "",
                        "target": matched,
                    }
                    self.devices[address] = device
                    self.rows[address] = row
                    rows = sorted(
                        self.rows.values(),
                        key=lambda item: (not item["target"], -int(item["rssi"] or -999)),
                    )
                    self._emit("devices", [dict(item) for item in rows])
                except Exception as exc:
                    self._emit("log", "扫描回调异常：%r" % (exc,))

            scanner = BleakScanner(
                detection_callback=on_detection,
                scanning_mode="active",
            )
            self.scanner = scanner
            try:
                await scanner.start()
                try:
                    await asyncio.wait_for(self.scan_stop.wait(), timeout=self.scan_seconds)
                except asyncio.TimeoutError:
                    pass
            except Exception as exc:
                self._emit("log", "扫描失败：%s" % exc)
            finally:
                try:
                    await scanner.stop()
                except Exception:
                    pass
                self.scanner = None
                self.scanning = False
                self.busy = False
                self._emit("log", "扫描结束，共 %d 个设备" % len(self.rows))
                self._emit_state()

    async def _stop_scan(self) -> None:
        if self.scan_stop is not None:
            self.scan_stop.set()

    async def _connect(self, address: str) -> None:
        async with self.lock:
            self.connecting = True
            self.busy = True
            self._emit_state()
            device = self.devices.get(address)
            if device is None:
                self._emit("log", "设备不在本次扫描结果中，请重新扫描。")
                self.connecting = False
                self.busy = False
                self._emit_state()
                return

            client: BleakClient | None = None
            try:
                client = BleakClient(
                    device,
                    disconnected_callback=self._on_disconnected,
                    timeout=20.0,
                )
                await client.connect()
                if not client.is_connected:
                    raise RuntimeError("BleakClient.connect 返回但未连接")
                self.client = client

                # Bleak 1.x 的 BleakGATTServiceCollection 没有 __len__，
                # 先转成 list，避免 "object has no len()"。
                services = list(client.services)
                if not services and hasattr(client, "get_services"):
                    try:
                        await client.get_services()
                    except Exception:
                        pass
                    services = list(client.services)
                self._emit("log", "已连接 %s" % address)
                self._emit("log", "服务数量: %d" % len(services))
                for service in services:
                    self._emit("log", "  服务 %s" % service.uuid)

                self.cmd_char = self._find_characteristic(CMD_UUID)
                self.resp_char = self._find_characteristic(RESP_UUID)
                self.emg_char = self._find_characteristic(EMG_UUID)
                missing = [
                    name
                    for name, char in (
                        ("FAD1", self.cmd_char),
                        ("FAD2", self.resp_char),
                        ("FAD3", self.emg_char),
                    )
                    if char is None
                ]
                if missing:
                    raise RuntimeError("缺少特征：%s" % ", ".join(missing))

                self._emit(
                    "log",
                    "FAD1 handle=%s props=%s"
                    % (getattr(self.cmd_char, "handle", "?"), self.cmd_char.properties),
                )
                self._emit(
                    "log",
                    "FAD2 handle=%s props=%s"
                    % (getattr(self.resp_char, "handle", "?"), self.resp_char.properties),
                )
                self._emit(
                    "log",
                    "FAD3 handle=%s props=%s"
                    % (getattr(self.emg_char, "handle", "?"), self.emg_char.properties),
                )

                try:
                    await client.start_notify(self.resp_char, self._on_response)
                    self.resp_subscribed = True
                    self._emit("log", "FAD2 已订阅")
                except Exception as exc:
                    self.resp_subscribed = False
                    self._emit("log", "FAD2 订阅失败：%s" % exc)

                if not client.is_connected:
                    raise RuntimeError("订阅后链路已断开")
                self.mtu = int(getattr(client, "mtu_size", 0) or 0)
                self.address = address
                self.connected = True
                self.connecting = False
                self.busy = False
                self._reset_stats()
                self._emit("log", "MTU = %s" % (self.mtu or "unknown"))
                if self.mtu and self.mtu < 424:
                    self._emit(
                        "log",
                        "警告：MTU < 424，421 字节 FAD3 通知可能发不出去。",
                    )
                self._emit_state()
            except Exception as exc:
                self._emit("log", "连接失败：%s" % exc)
                if client is not None:
                    try:
                        await client.disconnect()
                    except Exception:
                        pass
                self.client = None
                self.connected = False
                self.connecting = False
                self.busy = False
                self.mtu = 0
                self.address = ""
                self._emit_state()

    def _find_characteristic(self, uuid: str):
        matches = []
        for service in self.client.services:
            for characteristic in service.characteristics:
                if characteristic.uuid.lower() == uuid.lower():
                    if service.uuid.lower() == SERVICE_FADE.lower():
                        return characteristic
                    matches.append(characteristic)
        return matches[0] if matches else None

    async def _disconnect(self) -> None:
        async with self.lock:
            self.busy = True
            client = self.client
            self._manual_disconnect = True
            if client is not None and client.is_connected:
                if self.emg_subscribed and self.emg_char is not None:
                    try:
                        await client.stop_notify(self.emg_char)
                    except Exception:
                        pass
                if self.resp_subscribed and self.resp_char is not None:
                    try:
                        await client.stop_notify(self.resp_char)
                    except Exception:
                        pass
                try:
                    await client.disconnect()
                except Exception:
                    pass
            self.client = None
            self.connected = False
            self.emg_subscribed = False
            self.resp_subscribed = False
            self.busy = False
            self.mtu = 0
            self.address = ""
            self._manual_disconnect = False
            self._emit("log", "已断开")
            self._emit_state()

    def _on_disconnected(self, _client) -> None:
        self.connected = False
        self.connecting = False
        self.busy = False
        self.emg_subscribed = False
        self.resp_subscribed = False
        self.client = None
        if not self._manual_disconnect:
            self._emit("log", "连接已断开（设备侧或链路）")
        self._emit_state()

    async def _write_json_locked(self, payload: dict, label: str) -> None:
        if not self.client or not self.cmd_char:
            raise RuntimeError("尚未连接")
        encoded = json.dumps(
            payload, separators=(",", ":"), ensure_ascii=True
        ).encode("utf-8")
        properties = {
            str(value).lower() for value in (getattr(self.cmd_char, "properties", None) or [])
        }
        response = "write-without-response" not in properties
        self._emit("log", "→ %s  %s" % (label, encoded.decode("utf-8")))
        await self.client.write_gatt_char(self.cmd_char, encoded, response=response)

    async def _send_config(self, rate: int) -> None:
        async with self.lock:
            self.busy = True
            try:
                self.expected_hz = int(rate)
                await self._write_json_locked(
                    {
                        "cmd": 8,
                        "req": 100,
                        "sr": int(rate),
                        "u": True,
                        "m": True,
                        "d": True,
                        "h": False,
                    },
                    "cmd=8",
                )
                self._emit("log", "配置已发送，预期 %d Hz" % rate)
            except Exception as exc:
                self._emit("log", "配置失败：%s" % exc)
            finally:
                self.busy = False
                self._emit_state()

    async def _send_start(self) -> None:
        async with self.lock:
            self.busy = True
            try:
                if not self.client or not self.emg_char:
                    raise RuntimeError("尚未连接或缺少 FAD3")
                self._reset_stats()
                self._emit("stats", self._stats_snapshot())
                await self._write_json_locked({"cmd": 3, "req": 201}, "cmd=3")
                await asyncio.sleep(0.3)
                if not self.emg_subscribed:
                    await self.client.start_notify(self.emg_char, self._on_emg)
                    self.emg_subscribed = True
                    self._emit("log", "FAD3 已订阅，等待第一个有效包…")
            except Exception as exc:
                self._emit("log", "开始失败：%s" % exc)
            finally:
                self.busy = False
                self._emit_state()

    async def _send_stop(self) -> None:
        async with self.lock:
            self.busy = True
            try:
                if not self.client:
                    return
                await self._write_json_locked({"cmd": 5, "req": 202}, "cmd=5")
                await asyncio.sleep(0.1)
                if self.emg_subscribed and self.emg_char is not None:
                    try:
                        await self.client.stop_notify(self.emg_char)
                    except Exception:
                        pass
                    self.emg_subscribed = False
                    self._emit("log", "FAD3 已退订")
            except Exception as exc:
                self._emit("log", "停止失败：%s" % exc)
            finally:
                self.busy = False
                self._emit("stats", self._stats_snapshot())
                self._emit_state()

    async def _send_heartbeat(self) -> None:
        async with self.lock:
            self.busy = True
            try:
                secret = "".join(
                    random.choices(string.ascii_letters + string.digits, k=8)
                )
                await self._write_json_locked(
                    {"cmd": 4, "secret": secret, "ts": int(time.time() * 1000)},
                    "cmd=4",
                )
            except Exception as exc:
                self._emit("log", "心跳失败：%s" % exc)
            finally:
                self.busy = False
                self._emit_state()

    async def _send_custom(self, payload: dict) -> None:
        async with self.lock:
            self.busy = True
            try:
                await self._write_json_locked(payload, "custom")
            except Exception as exc:
                self._emit("log", "自定义发送失败：%s" % exc)
            finally:
                self.busy = False
                self._emit_state()

    # ------------------------------------------------------------- callbacks
    def _on_response(self, _sender, data: bytearray) -> None:
        text = bytes(data).decode("utf-8", errors="replace")
        self.stats["responses"] += 1
        try:
            payload = json.loads(text)
        except ValueError:
            self._emit("log", "FAD2 非 JSON：%r" % text)
            return
        if isinstance(payload, dict) and payload.get("req") == 4:
            self.stats["heartbeats"] += 1
        self._emit("log", "FAD2  %s" % text)

    def _on_emg(self, _sender, data: bytearray) -> None:
        if not self.emg_subscribed:
            return
        now = time.monotonic()
        self._arrival_times.append(now)
        while self._arrival_times and now - self._arrival_times[0] > 1.0:
            self._arrival_times.popleft()

        self.stats["packets"] += 1
        self.stats["last_len"] = len(data)
        result = parse_fade_packet(bytes(data))
        if not result.valid:
            self.stats["invalid"] += 1
            self.stats["last_error"] = result.error or "invalid"
            if self.stats["invalid"] <= 5:
                self._emit(
                    "log",
                    "无效 FAD3 包 #%d：%s（%d 字节）"
                    % (self.stats["invalid"], result.error, len(data)),
                )
        else:
            self.stats["valid"] += 1
            previous = self._previous_valid_arrival
            if previous is not None and now > previous:
                self._instant_sample_rate = result.segments / (now - previous)
            self._previous_valid_arrival = now
            self.stats["segments"] = result.segments
            self.stats["last_tick"] = result.first_tick
            if result.samples:
                self._emit("wave", result.samples)
            if not self._first_packet_logged:
                self._first_packet_logged = True
                self._emit(
                    "log",
                    "首个有效 FAD3 包：%d 字节，%d 段，首 tick=%s"
                    % (result.length, result.segments, result.first_tick),
                )

            if self._last_first_tick is not None and result.first_tick is not None:
                delta = int(result.first_tick) - int(self._last_first_tick)
                self.stats["tick_delta"] = delta
                step = max(1, TICKS_PER_SECOND // max(1, int(self.expected_hz)))
                if delta <= 0 or delta % step != 0:
                    self.stats["tick_anomalies"] += 1
                    if self.stats["tick_anomalies"] == 1:
                        self._emit(
                            "log",
                            "tick 增量异常：%d（预期是 %d 的整数倍）"
                            % (delta, step),
                        )
                else:
                    missing = max(0, delta // step - result.segments)
                    self.stats["missing"] += missing
            self._last_first_tick = result.first_tick

        now = time.monotonic()
        if now - self._last_stats_emit >= 0.1:
            self._last_stats_emit = now
            self._emit("stats", self._stats_snapshot())

    # ---------------------------------------------------------------- stats
    @staticmethod
    def _blank_stats() -> dict:
        return {
            "packets": 0,
            "valid": 0,
            "invalid": 0,
            "tick_anomalies": 0,
            "last_len": 0,
            "segments": 0,
            "last_tick": "—",
            "tick_delta": "—",
            "missing": 0,
            "heartbeats": 0,
            "responses": 0,
            "last_error": "",
        }

    def _reset_stats(self) -> None:
        self.stats = self._blank_stats()
        self._arrival_times.clear()
        self._previous_valid_arrival = None
        self._instant_sample_rate = None
        self._last_first_tick = None
        self._first_packet_logged = False
        self._last_stats_emit = 0.0

    def _stats_snapshot(self) -> dict:
        now = time.monotonic()
        while self._arrival_times and now - self._arrival_times[0] > 1.0:
            self._arrival_times.popleft()
        snapshot = dict(self.stats)
        rate = float(len(self._arrival_times))
        snapshot["rate"] = rate
        snapshot["sample_rate"] = rate * int(snapshot.get("segments") or 0)
        return snapshot

    # -------------------------------------------------------------- shutdown
    async def _shutdown(self) -> None:
        if self.scan_stop is not None:
            self.scan_stop.set()
        async with self.lock:
            client = self.client
            if client is not None:
                try:
                    if self.emg_subscribed and self.emg_char is not None:
                        await client.stop_notify(self.emg_char)
                except Exception:
                    pass
                try:
                    if self.resp_subscribed and self.resp_char is not None:
                        await client.stop_notify(self.resp_char)
                except Exception:
                    pass
                try:
                    await client.disconnect()
                except Exception:
                    pass
            self.client = None
            self.connected = False
            self.emg_subscribed = False
            self.resp_subscribed = False

    def on_close(self) -> None:
        if self.closing:
            return
        self.closing = True
        if self.wave_window is not None and self.wave_window.winfo_exists():
            self.wave_window.destroy()
            self.wave_window = None
        self._append_log("正在关闭…")
        try:
            if self.loop is not None and self.loop.is_running():
                future = asyncio.run_coroutine_threadsafe(self._shutdown(), self.loop)
                future.add_done_callback(
                    lambda _future: self.loop.call_soon_threadsafe(self.loop.stop)
                )
        except Exception:
            pass
        self.root.after(800, self.root.destroy)


def main() -> int:
    parser = argparse.ArgumentParser(description="FADE 测试上位机")
    parser.add_argument("--selftest", action="store_true", help="只运行解析器自检")
    parser.add_argument(
        "--scan-seconds", type=float, default=10.0, help="每次扫描时长（秒）"
    )
    args = parser.parse_args()
    if args.selftest:
        return _selftest()

    root = tk.Tk()
    FadeTestHost(root, scan_seconds=args.scan_seconds)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
