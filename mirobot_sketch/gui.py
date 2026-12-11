"""
Mirobot Sketch — 사진 -> 스케치 -> 로봇용 획(stroke) 데이터 GUI
===============================================================
사진을 열고 이미지 종류를 고르면 추천 설정이 들어갑니다. 결과는 A4 종이 위에
실제 크기와 펜 굵기로 미리 보여 주고, 예상 시간과 로봇 시뮬레이션(관절 한계)
결과를 함께 표시합니다. 내보낸 JSON은 그대로 robot/draw_executor.py에 넣습니다.

    mirobot-sketch                         (저장소에서는 python CV/gui_sketch.py)
    mirobot-draw <저장한.json>             (dry-run)
    mirobot-draw <저장한.json> --execute   (실제 드로잉)

화면: CustomTkinter (pip install customtkinter)
처리 로직: sketch_pipeline.py / paper_mapping.py / presets.py
명령줄 버전: make_strokes.py
"""

import gc
import logging
import json
import queue
import sys
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox

import matplotlib
import numpy as np
from matplotlib import font_manager
from matplotlib.collections import LineCollection

try:
    import customtkinter as ctk
except ImportError:  # 설치 안내 후 종료
    print("CustomTkinter가 필요합니다:  pip install customtkinter")
    raise

from . import autotune
from . import draw_executor as de
from . import limits, robot_status
from . import paper_mapping as pm
from . import paths, presets, stages, ui_scale
from . import sketch_pipeline as sp
from .session import SUMMARY_WIDEST, SketchSession
from .stage_view import BigView, ParamControls, ProposalBar, StageStrip, text_height
from .theme import ACCENT, BAD, BG, BORDER, CARD, MUTED, OK, SURFACE, TEXT, WARN, FilledButton, configure_widgets

# 한글이 네모로 깨지지 않도록 설치된 한글 글꼴 사용 (Windows: 맑은 고딕)
FONT = "Malgun Gothic"
for _font in ("Malgun Gothic", "AppleGothic", "NanumGothic", "Noto Sans CJK KR"):
    if any(f.name == _font for f in font_manager.fontManager.ttflist):
        FONT = _font
        matplotlib.rcParams["font.family"] = _font
        break
matplotlib.rcParams["axes.unicode_minus"] = False


TYPE_KEYS = list(presets.IMAGE_TYPES)                          # photo / illustration / manga
TYPE_LABELS = [presets.IMAGE_TYPES[k]["label"] for k in TYPE_KEYS]
DETAIL_KEYS = ["low", "medium", "high"]
DETAIL_LABELS = ["낮음", "보통", "높음"]
LABEL_MAX = 400            # 편집 단계 번호 딱지 최대 개수 (화면을 덮지 않고 빠르게)
RECOMPUTE_DELAY_MS = 300   # 값을 바꾸고 이만큼 조용하면 다시 계산 (슬라이더를 끄는 동안 계속 계산하지 않게)
SIDEBAR_W = 340            # 왼쪽 설정 패널 폭 (배율 1.0 단위, 배율에 따라 같이 커짐)
MAXIMIZE_BELOW_W = 1800    # 화면이 이보다 좁으면(노트북 등) 최대화로 시작
STATS_SIDE_MIN_W = 900     # 오른쪽 작업 영역이 이보다 넓으면 요약 카드를 큰 보기 옆에 세로로 (배율 1.0 단위)
STATS_SIDE_W = 250         # 옆에 세운 요약 카드 열의 폭


def font(size=13, weight="normal"):
    return ctk.CTkFont(family=FONT, size=size, weight=weight)


class Card(ctk.CTkFrame):
    """제목이 있는 둥근 카드."""

    def __init__(self, master, title=None, **kw):
        super().__init__(master, fg_color=CARD, corner_radius=16, border_width=1, border_color=BORDER, **kw)
        if title:
            ctk.CTkLabel(self, text=title, font=font(14, "bold"), text_color=TEXT,
                         anchor="w").pack(fill="x", padx=16, pady=(14, 8))


class StatCard(ctk.CTkFrame):
    """아래쪽 요약 카드: 제목 / 큰 값 / 설명. 설명 칸은 줄 수와 상관없이 높이가 같음
    (설명이 1줄↔3줄로 바뀔 때 카드 줄이 커졌다 줄면서 위의 큰 보기까지 흔들리지 않게)."""

    def __init__(self, master, title):
        super().__init__(master, fg_color=CARD, corner_radius=14, border_width=1, border_color=BORDER)
        self.heading = ctk.CTkLabel(self, text=title, font=font(12), text_color=MUTED, anchor="w", justify="left")
        self.heading.pack(fill="x", padx=16, pady=(10, 0))
        self._value_font = font(23, "bold")
        self.value = ctk.CTkLabel(self, text="—", font=self._value_font, text_color=TEXT,
                                  anchor="w", justify="left")
        self.value.pack(fill="x", padx=16)
        self._sub_font = font(12)
        self.sub = ctk.CTkLabel(self, text="", font=self._sub_font, text_color=MUTED, anchor="nw", justify="left",
                                wraplength=230, height=text_height(self._sub_font, 2))
        self.sub.pack(fill="x", padx=16, pady=(0, 10))
        self._width = None
        self.bind("<Configure>", self._resize_content, add="+")

    def _resize_content(self, event):
        width = max(60, int(event.width / self._get_widget_scaling()) - 32)
        if width == self._width:      # 높이만 바뀐 경우: 다시 맞출 것이 없음
            return
        self._width = width
        narrow = width < 160
        for label in (self.heading, self.value):    # 좁은 카드에서도 잘리지 않고 줄바꿈
            label.configure(wraplength=width)
        self.sub.configure(wraplength=width, height=text_height(self._sub_font, 4 if narrow else 2))
        size = 18 if narrow else 23
        if self._value_font.cget("size") != size:
            self._value_font.configure(size=size)

    def set(self, value, sub="", color=None):
        self.value.configure(text=value, text_color=color or TEXT)
        self.sub.configure(text=sub)


# 파이썬이 스레드를 바꾸는 간격. 로봇 시뮬레이션(역기구학)처럼 작은 numpy 연산을 끝없이 반복하는 작업 스레드가
# 기본 간격(5 ms)에서는 화면(메인) 스레드에 잠금(GIL)을 거의 넘기지 않아 창이 몇 초씩 멈췄다
# (120 mm 그림 시뮬레이션 38초 동안 화면 갱신 1,900회 중 33회, 최대 6.2초 멈춤 -> 0.5 ms에서 1,330회, 최대 1초 미만).
GIL_SWITCH_INTERVAL_S = 0.0005


class SketchApp:
    def __init__(self, root):
        sys.setswitchinterval(GIL_SWITCH_INTERVAL_S)
        configure_widgets()
        self.root = root
        self._closing = False
        self._ui_after = self._usb_after = self._icon_after = None
        self.root.title("Mirobot Sketch")
        self._fit_to_screen()
        self.root.configure(fg_color=BG)
        self._set_icon()

        self.cfg = de.load_config()
        self._robot_usb_scan_busy = False
        self.robot_port_label = "USB 자동 감지"
        # 이미지·설정·결과·편집 기록은 세션 하나에 둠 (화면 버튼과 에이전트 도구가 함께 사용)
        self.session = SketchSession(self.cfg)
        self.busy = False
        self._agent_busy = False
        self._tuning = False           # 자동 세팅이 후보를 돌리는 중 (조절·재계산·사진 열기·그리기 잠금)
        self.stage_id = "source"
        self._workers = 0              # 돌고 있는 재계산 스레드 수
        self._recompute_after = None   # 예약된 재계산 (after id)
        self._load_seq = 0               # 사진 열기 순번 (늦게 끝난 예전 사진 읽기는 버림)
        self._recompute_pending = False  # 에이전트 작업 중 들어온 재계산 요청 (끝나면 실행)
        self.drawing = False             # 로봇으로 그리는 중 (조절·편집·재계산 잠금)
        self.draw_window = None
        self.rviz_setup_window = None
        # 작업 스레드 -> 화면: Tkinter는 스레드에 안전하지 않으므로 작업 스레드는 큐에
        # 할 일만 넣고, 메인 스레드가 주기적으로 꺼내 실행한다.
        self._ui_queue = queue.Queue()

        self._build_ui()
        self.apply_type_preset()
        self._init_agent()
        self._poll_ui_queue()
        self._usb_after = self.root.after(0, self._poll_robot_usb)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    # 세션에서 읽는 값
    @property
    def result(self):
        return self.session.result

    @property
    def sim_result(self):
        return self.session.sim["raw"] if self.session.sim else None

    @property
    def img_path(self):
        return self.session.image_path

    def ui(self, fn, *args):
        """에이전트 패널 등 다른 모듈이 화면 갱신을 요청할 때 사용 (스레드 안전)."""
        self._ui(fn, *args)

    def _ui(self, fn, *args):
        """작업 스레드에서 화면 갱신을 요청할 때 사용."""
        self._ui_queue.put((fn, args))

    def _poll_ui_queue(self):
        if self._closing:
            return
        try:
            while True:
                fn, args = self._ui_queue.get_nowait()
                try:
                    fn(*args)
                except Exception:
                    logging.getLogger(__name__).exception("화면 갱신 실패")
        except queue.Empty:
            pass
        if not self._closing:
            self._ui_after = self.root.after(50, self._poll_ui_queue)

    # ------------------------------------------------------------------ 창
    def _set_icon(self):
        """창·작업표시줄 아이콘 (assets/make_icon.py로 생성). 없으면 기본 아이콘."""
        try:
            if sys.platform.startswith("win") and paths.asset("app_icon.ico").exists():
                # CustomTkinter가 시작 직후 자기 아이콘으로 덮어써서 조금 뒤에 다시 설정
                self._icon_after = self.root.after(
                    250, lambda: self.root.iconbitmap(str(paths.asset("app_icon.ico"))))
            if paths.asset("app_icon_256.png").exists():
                self._icon_img = tk.PhotoImage(file=str(paths.asset("app_icon_256.png")))
                self.root.iconphoto(True, self._icon_img)
        except tk.TclError:
            pass

    # ------------------------------------------------------------------ 창 크기·배율
    def _fit_to_screen(self):
        """작업 영역에 맞춰 창을 열고(노트북 크기 화면이면 최대화) 그 크기로 위젯 배율을 정한다.
        그 뒤로는 창 크기를 바꿀 때마다 ui_scale.Zoom이 배율을 다시 맞춘다."""
        root = self.root
        x, y, area_w, area_h = ui_scale.work_area(root)
        scale = ui_scale.window_scaling(root)
        avail_w, avail_h = area_w / scale, area_h / scale
        width, height = int(min(1560, avail_w - 40)), int(min(960, avail_h - 64))
        left = x + max(0, (area_w - round(width * scale)) // 2)
        top = y + max(0, (area_h - round(height * scale)) // 3)
        root.geometry(f"{width}x{height}+{left}+{top}")
        root.minsize(int(min(ui_scale.BASE_W * ui_scale.MIN_ZOOM, avail_w - 40)),
                     int(min(ui_scale.BASE_H * ui_scale.MIN_ZOOM, avail_h - 64)))
        self.zoom = ui_scale.Zoom(root, on_change=self._on_zoom)
        self._max_after = None
        if avail_w < MAXIMIZE_BELOW_W:
            # CustomTkinter는 Windows에서 창을 처음 보일 때(deiconify) 최대화를 풀어 버려서, 창이 뜬 뒤에 최대화
            self._max_after = root.after(100, self._maximize)
            width, height = avail_w, avail_h - 32          # 제목 표시줄을 뺀 최대화 크기 (Configure가 정확한 값으로 고침)
        self.zoom.apply_for_size(width, height)

    def _maximize(self):
        self._max_after = None
        if self.root.state() != "normal":                  # 숨겨 둔 창(테스트 등)은 그대로
            return
        try:
            self.root.state("zoomed")
        except tk.TclError:                                 # X11: state zoomed 대신 속성
            try:
                self.root.attributes("-zoomed", True)
            except tk.TclError:
                pass

    def _on_zoom(self):
        label = getattr(self, "zoom_label", None)
        if label is not None:
            label.configure(text=f"{round(self.zoom.user * 100)}%")

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        self.root.grid_columnconfigure(1, weight=1)
        self.root.grid_rowconfigure(1, weight=1)

        # --- 머리글: 브랜드 / 연결 상태 · 에이전트 · 화면 크기 · 테마
        header = ctk.CTkFrame(self.root, fg_color=CARD, corner_radius=0)
        header.grid(row=0, column=0, columnspan=3, sticky="ew", pady=(0, 10))
        brand = ctk.CTkFrame(header, fg_color="transparent")
        brand.pack(side="left", padx=24, pady=8)
        if paths.asset("app_icon_256.png").exists():
            from PIL import Image
            logo = ctk.CTkImage(Image.open(paths.asset("app_icon_256.png")), size=(40, 40))
            ctk.CTkLabel(brand, image=logo, text="").pack(side="left", padx=(0, 12))
        title = ctk.CTkFrame(brand, fg_color="transparent")
        title.pack(side="left")
        ctk.CTkLabel(title, text="Mirobot Sketch", font=font(22, "bold"), anchor="w").pack(anchor="w")
        ctk.CTkLabel(title, text="사진에서 시작하는 로봇 드로잉 스튜디오", font=font(12),
                     text_color=MUTED, anchor="w").pack(anchor="w")
        self.mode = ctk.CTkSegmentedButton(header, values=["라이트", "다크"], command=self.set_mode,
                                          font=font(13), height=36)
        self.mode.set("다크" if ctk.get_appearance_mode() == "Dark" else "라이트")
        self.mode.pack(side="right", padx=(0, 24))
        # 화면 크기: 창 크기에 맞춘 자동 배율에 곱하는 값 (Ctrl+= / Ctrl+- / Ctrl+0)
        zoom = ctk.CTkFrame(header, fg_color=BG, corner_radius=10)
        zoom.pack(side="right", padx=(12, 12))
        ctk.CTkLabel(zoom, text="화면 크기", font=font(12), text_color=MUTED).pack(side="left", padx=(12, 4))
        small = dict(width=34, height=32, font=font(16, "bold"), fg_color="transparent", hover_color=SURFACE,
                     text_color=TEXT)
        ctk.CTkButton(zoom, text="−", command=lambda: self.zoom.step(-1), **small).pack(side="left", pady=4)
        self.zoom_label = ctk.CTkButton(zoom, text="", command=lambda: self.zoom.step(0), width=54, height=32,
                                        font=font(13, "bold"), fg_color="transparent", hover_color=SURFACE,
                                        text_color=TEXT)
        self.zoom_label.pack(side="left", pady=4)
        ctk.CTkButton(zoom, text="+", command=lambda: self.zoom.step(1), **small).pack(side="left", padx=(0, 6), pady=4)
        self._on_zoom()
        self.agent_btn = ctk.CTkButton(header, text="✦ 에이전트", command=self.toggle_agent, font=font(13, "bold"),
                                       height=38, width=120, fg_color="transparent", border_width=1,
                                       text_color=TEXT, hover_color=SURFACE)
        self.agent_btn.pack(side="right")
        connection = ctk.CTkFrame(header, fg_color=BG, corner_radius=10)
        connection.pack(side="right", padx=(0, 12), pady=16)
        self.robot_usb_status = ctk.CTkLabel(connection, text="USB: 확인 중", font=font(12), text_color=MUTED)
        self.robot_usb_status.pack(side="right", padx=(8, 12), pady=6)
        self.robot_controller_status = ctk.CTkLabel(connection, text="제어기 상태: 미확인", font=font(12),
                                                    text_color=MUTED)
        self.robot_controller_status.pack(side="left", padx=(12, 8), pady=6)

        # --- 왼쪽 설정 패널: 위는 스크롤되는 설정, 아래 실행 카드는 항상 보임
        sidebar = ctk.CTkFrame(self.root, fg_color="transparent")
        sidebar.grid(row=1, column=0, sticky="ns", padx=(18, 8), pady=(0, 12))
        sidebar.grid_rowconfigure(0, weight=1)
        sidebar.grid_columnconfigure(0, weight=1)
        side = ctk.CTkScrollableFrame(sidebar, width=SIDEBAR_W, fg_color="transparent",
                                     scrollbar_button_color=BORDER)
        side.grid(row=0, column=0, sticky="nsew")
        self.side = side
        wrap = SIDEBAR_W - 36

        c1 = Card(side, "01   사진과 추천 설정")
        c1.pack(fill="x", pady=(0, 12))
        self.open_btn = FilledButton(c1, text="+  이미지 열기", command=self.open_image,
                                     font=font(15, "bold"), height=46)
        self.open_btn.pack(fill="x", padx=14)
        self.path_label = ctk.CTkLabel(c1, text="선택된 파일 없음", font=font(12), text_color=MUTED,
                                       wraplength=wrap, anchor="w", justify="left")
        self.path_label.pack(fill="x", padx=14, pady=(2, 6))
        ctk.CTkLabel(c1, text="이미지 종류", font=font(13, "bold"), anchor="w").pack(fill="x", padx=14)
        self.type_seg = ctk.CTkSegmentedButton(c1, values=TYPE_LABELS, command=lambda _: self.apply_type_preset(),
                                               font=font(13), height=38)
        self.type_seg.set(presets.IMAGE_TYPES["illustration"]["label"])
        self.type_seg.pack(fill="x", padx=14, pady=(4, 2))
        # 종류마다 설명이 1~3줄이라 세 줄 높이로 고정 (종류를 바꿀 때 아래 칸들이 위아래로 밀리지 않게)
        self.type_hint = ctk.CTkLabel(c1, text="", font=font(12), text_color=MUTED, wraplength=wrap,
                                      anchor="nw", justify="left", height=text_height(font(12), 3))
        self.type_hint.pack(fill="x", padx=14, pady=(2, 8))
        ctk.CTkLabel(c1, text="선의 상세도", font=font(13, "bold"), anchor="w").pack(fill="x", padx=14)
        self.detail_seg = ctk.CTkSegmentedButton(c1, values=DETAIL_LABELS, command=lambda _: self.apply_detail_preset(),
                                                 font=font(13), height=38)
        self.detail_seg.set("높음")
        self.detail_seg.pack(fill="x", padx=14, pady=(4, 8))
        self.auto_btn = ctk.CTkButton(c1, text=f"자동 세팅 (목표 {autotune.TARGET_MIN:g}분)", font=font(13),
                                      height=36, command=self.run_auto_tune)
        self.auto_btn.pack(fill="x", padx=14, pady=(0, 14))

        self.ctrl_card = Card(side)
        self.ctrl_card.pack(fill="x", pady=(0, 10))
        self.ctrl_title = ctk.CTkLabel(self.ctrl_card, text="", font=font(14, "bold"), anchor="w")
        self.ctrl_title.pack(fill="x", padx=16, pady=(14, 2))
        self.ctrl_empty = ctk.CTkLabel(self.ctrl_card, text="이 단계에는 조절할 값이 없습니다. "
                                                            "위쪽 단계 띠에서 다른 단계를 고르세요.",
                                       font=font(12), text_color=MUTED, wraplength=wrap, anchor="w", justify="left")
        self.controls = None
        self._controls_cache = {}       # 단계별 조절 칸: 한 번 만들어 두고 보이기/숨기기만 함 (단계 전환이 빠르도록)

        # 실행 카드는 스크롤 밖에 두어 조절 칸이 길어도 늘 보이게
        c3 = Card(sidebar, "03   검증 및 드로잉")
        c3.grid(row=1, column=0, sticky="ew", padx=(6, 14), pady=(10, 0))
        actions = ctk.CTkFrame(c3, fg_color="transparent")
        actions.pack(fill="x", padx=14, pady=(0, 2))
        self.run_btn = ctk.CTkButton(actions, text="↻  다시 계산", command=lambda: self._schedule_recompute(0),
                                     width=110, font=font(13), height=38, fg_color=SURFACE,
                                     hover_color=BORDER, text_color=TEXT)
        self.run_btn.pack(side="left", fill="x", expand=True, padx=(0, 6))
        self.sim_btn = ctk.CTkButton(actions, text="시뮬레이션 검증", command=self.simulate, width=150,
                                     font=font(13, "bold"), height=38, fg_color="transparent", border_width=1,
                                     text_color=TEXT, hover_color=SURFACE)
        self.sim_btn.pack(side="left", fill="x", expand=True)
        self.draw_btn = FilledButton(c3, text="로봇으로 그리기", command=self.open_draw_window,
                                     font=font(16, "bold"), height=50)
        self.draw_btn.pack(fill="x", padx=14, pady=(8, 4))
        # RViz(3D 재생)는 고급 기능이라 접어 둠: 처음 쓰는 사람에게 주요 실행 버튼과 같은 층에 두지 않는다
        self._adv_row = ctk.CTkFrame(c3, fg_color="transparent")
        self._adv_row.pack(fill="x", padx=14, pady=(4, 4))
        ctk.CTkButton(self._adv_row, text="JSON 내보내기", command=self.export_strokes, font=font(13), height=34,
                      width=100, fg_color="transparent", hover_color=SURFACE, border_width=1, text_color=TEXT
                      ).pack(side="left", fill="x", expand=True, padx=(0, 6))
        self._adv_open = False
        self.adv_btn = ctk.CTkButton(self._adv_row, text="고급: RViz 3D ▸", command=self._toggle_advanced,
                                     font=font(13), height=34, width=100, fg_color="transparent",
                                     hover_color=SURFACE, border_width=1, text_color=MUTED)
        self.adv_btn.pack(side="left", fill="x", expand=True)
        self.adv_frame = ctk.CTkFrame(c3, fg_color="transparent")
        self.traj_btn = ctk.CTkButton(self.adv_frame, text="RViz 3D로 보기", command=self.view_rviz, font=font(13),
                                      height=34, fg_color="transparent", border_width=1, text_color=TEXT,
                                      state="disabled")
        self.traj_btn.pack(fill="x", pady=(0, 4))
        ctk.CTkButton(self.adv_frame, text="RViz 3D 환경 설치·확인…", command=self.open_rviz_setup, font=font(13),
                      height=34, fg_color="transparent", border_width=1, text_color=TEXT).pack(fill="x", pady=(0, 4))
        lim = limits.executor_region(self.cfg).x_max * 2
        plim = limits.pending_region(self.cfg).x_max * 2
        self._paper_note = f"파랑: 펜 범위 {lim:.0f}mm  ·  주황: 공중 확인 범위 최대 {plim:.0f}mm"

        # --- 오른쪽: 단계 띠 + 큰 보기 + 요약 카드
        right = ctk.CTkFrame(self.root, fg_color="transparent")
        right.grid(row=1, column=1, sticky="nsew", padx=(8, 18), pady=(0, 12))
        right.grid_columnconfigure(0, weight=1)
        right.grid_rowconfigure(2, weight=1)
        workspace = ctk.CTkFrame(right, fg_color="transparent")
        workspace.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        ctk.CTkLabel(workspace, text="드로잉 워크스페이스", font=font(18, "bold")).pack(side="left")
        nav = dict(height=34, width=110, font=font(13), fg_color="transparent", border_width=1,
                   text_color=TEXT, hover_color=SURFACE)
        # 버튼 이름에 키(←/→)를 함께 적어 둠 (좁은 창에서 따로 쓴 안내가 잘리지 않게)
        self.next_stage_btn = ctk.CTkButton(workspace, text="다음 단계  →", command=lambda: self._step_stage(1), **nav)
        self.next_stage_btn.pack(side="right")
        self.prev_stage_btn = ctk.CTkButton(workspace, text="←  이전 단계", command=lambda: self._step_stage(-1), **nav)
        self.prev_stage_btn.pack(side="right", padx=6)
        self.strip = StageStrip(right, stages.ALL_STAGES, self.select_stage, font,
                                titles={st.id: stages.stage_title(st.id) for st in stages.ALL_STAGES},
                                widest=SUMMARY_WIDEST)
        self.strip.grid(row=1, column=0, sticky="ew", pady=(0, 10))
        body = ctk.CTkFrame(right, fg_color="transparent")
        body.grid(row=2, column=0, sticky="nsew")
        body.grid_columnconfigure(0, weight=1)
        body.grid_rowconfigure(0, weight=1)
        self.view_card = Card(body)
        self.view_card.grid(row=0, column=0, sticky="nsew")
        self.view = BigView(self.view_card, font, self._theme_colors)
        self.view.pack(fill="both", expand=True, padx=2, pady=2)
        self.view.empty_open_btn.configure(command=self.open_image)
        self.show_numbers = tk.BooleanVar(value=True)
        self.show_cands = tk.BooleanVar(value=False)
        for text, var in (("번호", self.show_numbers), ("버린 선", self.show_cands)):
            ctk.CTkCheckBox(self.view.options_frame, text=text, variable=var, font=font(13), width=20,
                            command=self.view.redraw).pack(side="left", padx=4)
        self.view.on_view_change = self.view.redraw     # 확대·이동하면 보이는 획만 번호를 다시 붙임
        self.proposal_bar = ProposalBar(self.view_card, font, self._apply_proposals, self._discard_proposals)

        # 요약 카드: 오른쪽이 넓으면 큰 보기 옆에 세로로, 좁으면 아래에 가로로 (_layout_stats)
        self.stats = ctk.CTkFrame(body, fg_color="transparent")
        self.st_strokes = StatCard(self.stats, "획 / 명령")
        self.st_size = StatCard(self.stats, "그림 크기")
        self.st_time = StatCard(self.stats, "예상 시간")
        self.st_sim = StatCard(self.stats, "로봇 시뮬레이션")
        self._reset_stats()
        self._right, self._stats_side = right, None
        self._layout_stats()
        right.bind("<Configure>", self._layout_stats, add="+")

        # --- 맨 아래 상태 줄: 어느 버튼으로 시작한 작업이든 진행 막대와 지금 하는 일을 같은 자리에
        statusbar = ctk.CTkFrame(self.root, fg_color=CARD, corner_radius=0)
        statusbar.grid(row=2, column=0, columnspan=3, sticky="ew")
        self.progress = ctk.CTkProgressBar(statusbar, mode="determinate", width=200, height=8)
        self.progress.pack(side="left", padx=(24, 16), pady=16)
        self.progress.set(0)
        # 상태 문구는 1~2줄을 오가므로 2줄 높이를 잡아 둠 (문구가 바뀔 때마다 상태 줄이 커졌다 줄며 위 화면 전체가 들썩이지 않게)
        status_font = font(13)
        self.status = ctk.CTkLabel(statusbar, text="이미지를 열어 주세요.", font=status_font, text_color=ACCENT,
                                   wraplength=900, anchor="w", justify="left", height=text_height(status_font, 2))
        self.status.pack(side="left", fill="x", expand=True, padx=(0, 24), pady=6)
        ui_scale.follow_width(self.status, statusbar, 280)
        self._build_controls()
        self.strip.select(self.stage_id)
        self._sync_stage_nav()
        # 화면 크기: Ctrl+= 크게, Ctrl+- 작게, Ctrl+0 처음 크기
        for seq, step in (("<Control-equal>", 1), ("<Control-plus>", 1), ("<Control-KP_Add>", 1),
                          ("<Control-minus>", -1), ("<Control-KP_Subtract>", -1), ("<Control-0>", 0)):
            self.root.bind(seq, lambda _e, d=step: self.zoom.step(d))
        # 단계 이동: ←/→ (글자를 입력하는 칸에서는 커서 이동이므로 건드리지 않음)
        self.root.bind("<Left>", lambda e: self._key_stage(e, -1))
        self.root.bind("<Right>", lambda e: self._key_stage(e, 1))

    def _key_stage(self, event, step):
        if isinstance(event.widget, (tk.Entry, tk.Text)):
            return
        self._step_stage(step)

    def _step_stage(self, step):
        ids = [st.id for st in stages.ALL_STAGES]
        k = min(len(ids) - 1, max(0, ids.index(self.stage_id) + step))
        if ids[k] != self.stage_id:
            self.select_stage(ids[k])

    def _sync_stage_nav(self):
        ids = [st.id for st in stages.ALL_STAGES]
        k = ids.index(self.stage_id)
        self.prev_stage_btn.configure(state="normal" if k > 0 else "disabled")
        self.next_stage_btn.configure(state="normal" if k < len(ids) - 1 else "disabled")

    def _layout_stats(self, event=None):
        """오른쪽이 넓으면(가로로 긴 화면) 요약 카드를 큰 보기 옆에 세로로 쌓아 큰 보기 높이를 지키고,
        좁으면(에이전트 패널을 열었거나 세로로 긴 창) 아래에 가로로 늘어놓는다."""
        width = (event.width if event is not None else self._right.winfo_width()) / self._right._get_widget_scaling()
        side = width >= STATS_SIDE_MIN_W
        if side == self._stats_side:
            return
        self._stats_side = side
        cards = (self.st_strokes, self.st_size, self.st_time, self.st_sim)
        self.stats.grid_forget()
        for i, card in enumerate(cards):
            card.grid_forget()
            self.stats.grid_columnconfigure(i, weight=0, uniform="")
            self.stats.grid_rowconfigure(i, weight=0, uniform="")
        last = len(cards) - 1
        if side:
            # 폭을 고정해야 카드 설명이 그 폭에서 줄바꿈됨 (안 그러면 긴 설명 한 줄 길이만큼 열이 넓어짐)
            self.stats.configure(width=STATS_SIDE_W)
            self.stats.grid_propagate(False)
            self.stats.grid_columnconfigure(0, weight=1)
            self.stats.grid(row=0, column=1, sticky="ns", padx=(12, 0))
            for i, card in enumerate(cards):
                self.stats.grid_rowconfigure(i, weight=1)      # 남는 높이만 나눔: 설명이 긴 카드도 잘리지 않게
                card.grid(row=i, column=0, sticky="nsew", pady=(0 if i == 0 else 4, 0 if i == last else 4))
        else:
            self.stats.grid_propagate(True)
            self.stats.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(12, 0))
            for i, card in enumerate(cards):
                self.stats.grid_columnconfigure(i, weight=1, uniform="stat")
                card.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else 5, 0 if i == last else 5))

    def _toggle_advanced(self):
        self._adv_open = not self._adv_open
        if self._adv_open:
            self.adv_frame.pack(fill="x", padx=14, pady=(0, 3), after=self._adv_row)
        else:
            self.adv_frame.pack_forget()
        self.adv_btn.configure(text="고급: RViz 3D " + ("▾" if self._adv_open else "▸"))

    # ---------------------------------------------------------- 그림 테마
    def _theme_colors(self):
        dark = ctk.get_appearance_mode() == "Dark"
        return (BG[1], TEXT[1]) if dark else (BG[0], TEXT[0])

    def set_mode(self, value):
        ctk.set_appearance_mode("Light" if value == "라이트" else "Dark")
        self.view.redraw()

    # -------------------------------------------------------------- 프리셋·조절 칸
    def _type_key(self):
        return TYPE_KEYS[TYPE_LABELS.index(self.type_seg.get())]

    def _detail_key(self):
        return DETAIL_KEYS[DETAIL_LABELS.index(self.detail_seg.get())]

    def _build_controls(self):
        """현재 단계의 조절 칸을 보임. 단계마다 한 번만 만들고(이후엔 숨겼다 보이기) 다른 단계에서 바뀐 값은 맞춰 넣는다.
        (예전에는 단계를 바꿀 때마다 부수고 다시 만들어 0.2~0.3초가 걸렸다.)"""
        if self.controls is not None:
            self.controls.pack_forget()
        st = stages.STAGE_BY_ID[self.stage_id]
        specs = [self.session.param_specs()[p.key] for p in st.params]
        self.ctrl_title.configure(text=f"02   단계 조절  ·  {st.label}")
        if specs:
            self.ctrl_empty.pack_forget()
        else:
            self.ctrl_empty.pack(fill="x", padx=16, pady=(2, 14))
        ctl = self._controls_cache.get(self.stage_id)
        if ctl is None:
            ctl = self._controls_cache[self.stage_id] = ParamControls(
                self.ctrl_card, specs, self.session.params, self._on_param, font)
        else:
            ctl.set_values(self.session.params)
        self.controls = ctl
        if specs:                   # 빈 조절 칸(설정 없는 단계)은 놓지 않음: 빈 프레임도 기본 높이를 차지함
            ctl.pack(fill="x", pady=(0, 12))
        ctl.set_enabled(not self._locked())

    def _reveal_controls(self):
        """단계를 고르면 왼쪽 조절 칸이 보이도록 설정 목록을 굴림 (작은 화면에서 조절 칸이 아래로 밀려 있어도)."""
        canvas = self.side._parent_canvas
        total = max(self.side.winfo_height(), 1)
        top = self.ctrl_card.winfo_y() / total
        bottom = (self.ctrl_card.winfo_y() + self.ctrl_card.winfo_height()) / total
        first, last = canvas.yview()
        if bottom > last:
            canvas.yview_moveto(min(top, bottom - (last - first)))
        elif top < first:
            canvas.yview_moveto(top)

    def apply_type_preset(self):
        t = presets.IMAGE_TYPES[self._type_key()]
        self.type_hint.configure(text=t["why"])
        self.session.apply_preset(self._type_key())
        self._sync_controls_from_session()
        self._schedule_recompute(0)      # 누르는 선택이라 슬라이더처럼 기다릴 필요 없음

    def apply_detail_preset(self):
        self.session.apply_preset(detail=self._detail_key())
        self._sync_controls_from_session()
        self._schedule_recompute(0)

    def _locked(self):
        """세션을 다른 쪽(에이전트·로봇 그리기·자동 세팅)이 쓰는 중이면 True: 조절과 재계산을 받지 않음."""
        return self._agent_busy or self.drawing or self._tuning

    def _on_param(self, key, value):
        if self._locked():
            return
        self.session.update_params({key: value})
        self._schedule_recompute()

    # ---------------------------------------------------------------- 동작
    def open_image(self):
        path = filedialog.askopenfilename(
            initialdir=str(paths.input_dir()),
            filetypes=[("Image files", "*.jpg *.jpeg *.png *.jfif *.bmp *.webp")])
        if path:
            self.load_image(path)

    def load_image(self, path):
        """큰 사진은 읽기(디코딩)만 수백 ms라 작업 스레드에서 읽고, 다 읽으면 화면을 한 번에 새 사진으로 바꿈."""
        self._load_seq += 1
        seq = self._load_seq
        self._worker_started("사진 여는 중...")

        def work():
            try:
                images = SketchSession.read_image(path)
            except ValueError as e:
                self._ui(messagebox.showerror, "오류", str(e))
                self._set_status("사진을 열지 못했습니다.")
            else:
                self._ui(self._show_new_image, seq, path, images)
            finally:
                self._ui(self._worker_done)

        threading.Thread(target=work, daemon=True).start()

    def _show_new_image(self, seq, path, images):
        """새 사진: 이름·원본·띠·숫자를 한 번에 바꾸고 (지난 사진의 썸네일·숫자는 지움) 곧바로 계산 시작."""
        if seq != self._load_seq:
            return
        self.session.set_image(path, images)
        self.traj_btn.configure(state="disabled")
        self.path_label.configure(text=Path(path).name)
        self.strip.clear()
        self.strip.set_thumbnail("source", self.session.color)
        self._reset_stats()
        self.refresh_proposals(redraw=False)
        self.select_stage("source")
        if self._recompute_after is not None:
            self.root.after_cancel(self._recompute_after)
        # 예약하지 않고 바로 시작: 사진 읽기 작업이 끝나기 전에 계산이 붙어야 '계산 중' 표시가 끊기지 않음
        self._start_recompute()

    def _reset_stats(self):
        self.st_strokes.set("—", "이미지를 열면 자동으로 계산")
        self.st_size.set("—", "A4 종이 기준 · mm")
        self.st_time.set("—", "그리기와 이동 시간을 포함")
        self.st_sim.set("미검증", "드로잉 전 관절 한계 확인")

    def select_stage(self, stage_id):
        self.stage_id = stage_id
        self.strip.select(stage_id)
        self._sync_stage_nav()
        self._build_controls()
        self._show_stage()
        if stage_id != "source":          # 사진을 막 연 때(원본)는 01 카드를 그대로 둠
            self.root.after_idle(self._reveal_controls)

    def _show_stage(self):
        s = self.session
        st = stages.STAGE_BY_ID[self.stage_id]
        title = stages.stage_title(self.stage_id)
        change = s.stage_change(self.stage_id)
        self.view.set_info(st.desc + (f"\n{change}" if change else ""), self._compare_target())
        self.view.set_note(self._paper_note if self.stage_id == "paper" else "")
        if s.result is None:
            if s.color is not None:
                self.view.show(f"{title} (계산 전)", s.color)
            return
        overlay = None if self.stage_id in ("source", "paper") else s.result["color"]   # 구도를 자른 작업 이미지
        if self.stage_id == "edit":
            blank = np.full((*s.result["base"].shape, 3), 255, np.uint8)
            self.view.show(f"{title} (빨강=사라짐 · 초록=생김)", blank, overlay, draw_extra=self._draw_edit)
        else:
            self.view.show(title, s.render(self.stage_id), overlay)
        # 번호·버린 선 체크박스는 편집 단계에서만 보임
        self.view.show_options(self.stage_id == "edit")

    def _compare_target(self):
        """이전 단계 (제목, 그림 함수). 그림 크기가 같은 단계끼리만 (원본·종이는 비교 없음)."""
        ids = [st.id for st in stages.ALL_STAGES]
        k = ids.index(self.stage_id)
        if self.session.result is None or k == 0 or self.stage_id == "paper":
            return None
        prev = ids[k - 1]
        return stages.stage_title(prev), lambda: self.session.render(prev)

    def _draw_edit(self, ax):
        """편집 단계 벡터 그림. 선은 색마다 LineCollection 하나로(제안이 수천 개여도 빠르게), 번호 딱지는
        보이는 범위 안에서 제안 먼저 최대 LABEL_MAX개."""
        s = self.session
        ink = "#374151"   # 편집 그림은 흰 바탕(종이)이라 테마와 상관없이 진한 회색
        x0, y0, x1, y1 = self.view.view_rect()
        px_per_unit = ax.get_window_extent().width / max(x1 - x0, 1e-6)
        views = s.proposal_views() if s.proposals else []
        proposed = {v["id"] for v in views}
        strokes, cands, labels = [], [], []
        for i, e in sorted(s.table.items()):
            if e["kind"] == "stroke":
                strokes.append(e["poly"])
                if i not in proposed:
                    labels.append((i, e["poly"], ink))
            elif e["kind"] == "candidate" and self.show_cands.get():
                cands.append(e["poly"])
                if i not in proposed:
                    labels.append((i, e["poly"], "#9ca3af"))
        ax.add_collection(LineCollection(strokes, colors=ink, linewidths=0.9))
        if cands:
            ax.add_collection(LineCollection(cands, colors="#9ca3af", linewidths=0.8, linestyles="dashed"))
        before = [v["before"] for v in views if v["before"] is not None]
        after = [v["after"] for v in views if v["after"] is not None]
        if before:
            ax.add_collection(LineCollection(before, colors="#dc2626", linewidths=2.6))
        if after:
            ax.add_collection(LineCollection(after, colors="#16a34a", linewidths=2.6))

        def in_view(poly):
            mid = poly[len(poly) // 2]
            return x0 <= mid[0] <= x1 and y0 <= mid[1] <= y1, mid

        n = 0
        for v in views:   # 제안 딱지 우선
            if n >= LABEL_MAX:
                break
            poly = v["after"] if v["after"] is not None else v["before"]
            ok, mid = in_view(poly)
            if ok:
                ax.text(mid[0], mid[1], str(v["id"]), fontsize=9, fontweight="bold", clip_on=True,
                        color="white", bbox={"boxstyle": "round,pad=0.2", "lw": 0,
                                             "fc": "#16a34a" if v["after"] is not None else "#dc2626"})
                n += 1
        if self.show_numbers.get():
            for i, poly, color in labels:
                if n >= LABEL_MAX:
                    break
                ok, mid = in_view(poly)
                if ok and np.hypot(*np.diff(poly, axis=0).T).sum() * px_per_unit >= 20:
                    ax.text(mid[0], mid[1], str(i), fontsize=8, color=color, clip_on=True)
                    n += 1

    def refresh_proposals(self, redraw=True):
        views = self.session.proposal_views() if self.session.proposals else []
        if views:
            self.proposal_bar.set_views(views, self.session.proposal_epoch)
            self.proposal_bar.pack(fill="x", padx=8, pady=(0, 8))
        else:
            self.proposal_bar.pack_forget()
        if redraw and self.stage_id == "edit":
            self.view.redraw()

    def _apply_proposals(self, exclude):
        """적용(순서 정하기·미리보기 다시 그리기)은 획이 많으면 오래 걸려 작업 스레드에서."""
        if self.drawing:
            messagebox.showinfo("알림", "로봇이 그리는 중에는 편집을 적용할 수 없습니다.")
            return
        self._worker_started("편집 적용 중...")

        def work():
            try:
                out = self.session.apply_proposals(exclude=exclude)
                msg = f"편집 {len(out['applied'])}건 적용. {out['note']}".strip()
                self._ui(self._show_result, self.session.result, msg)
            except Exception as e:  # SessionError 포함 (예: 모든 획 삭제)
                self._ui(messagebox.showerror, "적용 실패", str(e))
                self._set_status("적용하지 못했습니다.")
            finally:
                self._ui(self._worker_done)

        threading.Thread(target=work, daemon=True).start()

    def run_auto_tune(self):
        """사진에 맞춰 목표 시간 안에서 인물이 가장 닮아 보이는 잔선 정리·명암 설정을 찾음 (작업 스레드)."""
        if self.img_path is None or self.session.result is None:
            messagebox.showinfo("알림", "먼저 사진을 열고 계산이 끝나기를 기다려 주세요.")
            return
        if self._locked() or self._workers:
            messagebox.showinfo("알림", "계산·에이전트 작업·로봇 그리기가 끝난 뒤에 자동 세팅을 눌러 주세요.")
            return
        self._set_tuning(True)
        self.progress.configure(mode="indeterminate")
        self.progress.start()
        self._workers += 1
        self._set_status("자동 세팅: 후보를 돌려 보는 중 (끝날 때까지 설정이 잠깁니다)...")

        def work():
            msg = None
            try:
                rep = autotune.tune(self.session, progress=lambda i, text: self._set_status(f"자동 세팅: {text}"))
                msg = autotune.summary(rep)
            except Exception as e:  # SessionError 포함 (tune이 원래 설정으로 되돌려 둠)
                self._ui(messagebox.showerror, "자동 세팅 실패", str(e))
            finally:
                def done():
                    self._set_tuning(False)
                    self._sync_controls_from_session()
                    if msg is not None:
                        self._show_result(self.session.result, msg)
                    else:
                        self._set_status("자동 세팅을 하지 못해 원래 설정으로 되돌렸습니다.")
                        self._schedule_recompute(0)
                    self._worker_done()
                self._ui(done)

        threading.Thread(target=work, daemon=True).start()

    def _set_tuning(self, on):
        """자동 세팅 중에는 조절 칸·종류/상세도·사진 열기·그리기·시뮬레이션을 잠금 (후보를 돌리는 세션을 바꾸지 않게)."""
        self._tuning = bool(on)
        locked = self._locked()
        state = "disabled" if locked else "normal"
        for ctl in self._controls_cache.values():
            ctl.set_enabled(not locked)
        for w in (self.type_seg, self.detail_seg, self.auto_btn, self.open_btn, self.view.empty_open_btn, self.draw_btn):
            w.configure(state=state)
        self.run_btn.configure(state="disabled" if locked or self.busy else "normal")
        self.sim_btn.configure(state="disabled" if locked or self.busy else "normal")
        if not locked and self._recompute_pending:
            self._recompute_pending = False
            self._schedule_recompute(0)

    def _discard_proposals(self):
        self.session.discard_proposals()
        self.refresh_proposals()

    def _sync_controls_from_session(self):
        """에이전트·프리셋이 세션 설정을 바꿨을 때 화면 선택·조절 칸을 맞춤."""
        s = self.session
        self.type_seg.set(presets.IMAGE_TYPES[s.image_type]["label"])
        self.type_hint.configure(text=presets.IMAGE_TYPES[s.image_type]["why"])
        self.detail_seg.set(DETAIL_LABELS[DETAIL_KEYS.index(s.detail)])
        for ctl in self._controls_cache.values():      # 보이지 않는 단계의 조절 칸도 함께 맞춤
            ctl.set_values(s.params)

    def _refresh_from_session(self, what="result"):
        if what == "proposals":
            self.refresh_proposals()
            return
        self._sync_controls_from_session()
        if self.session.result is not None:
            self._show_result(self.session.result, status="에이전트가 결과를 바꿨습니다.")
        if self.session.sim:
            self._show_sim(self.session.sim["summary"])

    def agent_busy(self, busy):
        """에이전트가 작업 중이거나 로봇이 그리는 중이면 처리·조절·시뮬레이션을 잠금 (같은 세션을 동시에 바꾸지 않게)."""
        self._agent_busy = busy
        locked = self._locked()
        if busy:      # 왜 잠겼는지 알려 줌 (끝나면 결과 표시가 상태 문구를 새로 씀)
            self._set_status("에이전트가 작업하는 동안 설정·시뮬레이션이 잠깁니다. 끝나면 자동으로 풀려요.")
        elif not self.drawing and self.result is not None:
            self._set_status("에이전트 작업이 끝났습니다.")
        state = "disabled" if locked or self.busy else "normal"
        self.run_btn.configure(state=state)
        self.sim_btn.configure(state=state)
        for ctl in self._controls_cache.values():
            ctl.set_enabled(not locked)
        for seg in (self.type_seg, self.detail_seg):
            seg.configure(state="disabled" if locked else "normal")
        if not locked and self._recompute_pending:
            self._recompute_pending = False
            self._schedule_recompute(0)

    def _start_busy(self, text, determinate=False):
        self.busy = True
        self.run_btn.configure(state="disabled")
        self.sim_btn.configure(state="disabled")
        if determinate:      # 진행률을 아는 작업 (로봇 시뮬레이션)
            self.progress.stop()
            self.progress.configure(mode="determinate")
            self.progress.set(0)
        else:
            self.progress.configure(mode="indeterminate")
            self.progress.start()
        self._set_status(text)

    def _end_busy(self):
        def done():
            self.busy = False
            self.progress.stop()
            self.progress.configure(mode="determinate")
            self.progress.set(0)
            state = "disabled" if self._locked() else "normal"
            self.run_btn.configure(state=state)
            self.sim_btn.configure(state=state)
        self._ui(done)

    def _schedule_recompute(self, delay_ms=RECOMPUTE_DELAY_MS):
        if self.img_path is None:
            return
        if self._recompute_after is not None:
            self.root.after_cancel(self._recompute_after)
        self._recompute_after = self.root.after(delay_ms, self._start_recompute)

    def _start_recompute(self):
        self._recompute_after = None
        if self.img_path is None:
            return
        if self._locked():
            self._recompute_pending = True   # 에이전트·드로잉·자동 세팅이 끝나면 다시 계산
            return
        self.strip.set_stale(self.session.dirty_stages())
        self._worker_started("배경 제거 중 (rembg, 한 번만 오래 걸림)..." if self.session.needs_rembg() else "계산 중...")
        threading.Thread(target=self._recompute_worker, daemon=True).start()

    def _recompute_worker(self):
        try:
            r = self.session.run()          # None이면 더 새로운 설정의 계산이 뒤따름
            if r is not None:
                self._ui(self._show_result, r)
        except Exception as e:  # SessionError 포함: 화면에 보여 줌
            self._set_status(f"오류: {e}")
        finally:
            self._ui(self._worker_done)

    def _worker_started(self, text):
        """미리보기를 바꿀 작업 시작: 화면 배치는 그대로 두고 큰 보기 위에 '계산 중'만 띄움."""
        if self._workers == 0:
            self.progress.configure(mode="indeterminate")
            self.progress.start()
        self._workers += 1
        self._set_status(text)
        self.view.set_loading(text)

    def _worker_done(self):
        self._workers -= 1
        if self._workers == 0:
            self.progress.stop()
            self.progress.configure(mode="determinate")
            self.progress.set(0)
            self.strip.set_stale(())
            self.view.set_loading(None)

    def _show_result(self, r, status="완료. 로봇 시뮬레이션으로 관절 한계를 확인해 보세요."):
        self.traj_btn.configure(state="normal")
        for st in stages.ALL_STAGES:
            self.strip.set_thumbnail(st.id, self.session.render(st.id))
        self.strip.set_summaries(self.session.stage_summaries())
        self._show_stage()
        t, pl = r["timing"], r["placement"]
        self.st_strokes.set(f"{t['stroke_count']}획", f"명령 {t['command_count']}개")
        size_color = BAD if r["out_of_pending"] else (WARN if r["out_of_limits"] else None)
        size_note = ("공중 확인 범위도 넘음: 크기를 줄이세요" if r["out_of_pending"]
                     else "펜 범위 밖: 공중 모드로 확인" if r["out_of_limits"] else "펜으로 그릴 수 있는 범위 안")
        self.st_size.set(f"{pl['drawing_width_mm']:.0f}×{pl['drawing_height_mm']:.0f} mm", size_note, size_color)
        self.st_time.set(f"{t['total_s'] / 60:.1f}분",
                         f"그리기 {t['draw_s'] / 60:.1f} · 이동 {t['travel_s'] / 60:.1f} · "
                         f"펜 올림/내림 {t['pen_lift_s'] / 60:.1f}({t['up_clearance_mm']:g}mm) · "
                         f"지연 {t['latency_s'] / 60:.1f}(가정)")
        self.st_sim.set("—", "시뮬레이션 버튼으로 검사")
        edits = len(self.session.edit_log)
        notice, self.session.notice = self.session.notice, ""
        self._set_status(status + (f" (획 편집 {edits}건)" if edits else "") + (f"\n{notice}" if notice else ""))
        self.refresh_proposals(redraw=False)      # 위 _show_stage가 이미 그림 (편집 단계를 두 번 그리지 않음)

    def simulate(self):
        if not self.result:
            messagebox.showwarning("알림", "먼저 이미지를 열어 주세요.")
            return
        if self.busy or self._agent_busy:
            return
        self._start_busy("로봇 시뮬레이션 중... 0% (관절이 한계를 넘는지 확인합니다. 그림에 따라 10~30초)", determinate=True)
        self.st_sim.set("검사 중", "")
        threading.Thread(target=self._sim_worker, daemon=True).start()

    def _sim_progress(self, done, total):
        self.progress.set(done / max(total, 1))
        self._set_status(f"로봇 시뮬레이션 중... {100 * done // max(total, 1)}% "
                         "(관절이 한계를 넘는지 확인합니다)")

    def _sim_worker(self):
        last = [-1]

        def progress(done, total):          # 퍼센트가 바뀔 때만 화면에 알림 (큐가 넘치지 않게)
            pct = 100 * done // max(total, 1)
            if pct != last[0]:
                last[0] = pct
                self._ui(self._sim_progress, done, total)

        try:
            self._ui(self._show_sim, self.session.simulate(progress=progress))
        except Exception as e:
            self._ui(messagebox.showerror, "시뮬레이션 오류", str(e))
        finally:
            self._end_busy()

    def _show_sim(self, summary):
        head = summary["verdict"].split(":")[0]
        color = OK if head == "PASS" else (WARN if head == "WARN" else BAD)
        self.st_sim.set(head, f"한계까지 최소 여유 {summary['min_margin_deg']:.1f}° ({summary['axis']})", color)
        self.traj_btn.configure(state="normal")
        self._set_status("시뮬레이션 완료")

    def export_strokes(self):
        if not self.result:
            messagebox.showwarning("알림", "먼저 이미지를 열어 주세요.")
            return
        path = filedialog.asksaveasfilename(initialdir=str(paths.output_dir()), defaultextension=".json",
                                            filetypes=[("JSON", "*.json")])
        if not path:
            return
        r = self.result
        metrics = sp.stroke_metrics(r["strokes_mm"], start=(0.0, 0.0))
        metrics["estimated_time"] = r["timing"]
        source = {
            "image": r["path"],
            "image_size_px": [int(r["base"].shape[1]), int(r["base"].shape[0])],
            "params": {**r["params"], "type": self._type_key(), "detail": self._detail_key(), "tool": "gui_sketch"},
        }
        pm.save_strokes_json(path, pm.build_strokes_document(r["strokes_mm"], r["placement"], metrics, source))
        extra = " --pending-limits" if r["out_of_limits"] else ""
        messagebox.showinfo("완료", f"저장됨: {path}\n\n앱에서 바로 그리려면 '로봇으로 그리기'를 쓰세요.\n"
                                  f"명령줄로 그리려면: mirobot-draw \"{path}\"{extra}")

    def view_rviz(self):
        """시뮬레이션(아직이면 먼저 실행) → 관절 궤적 저장 → WSL에서 RViz 재생 창 열기."""
        if not self.result:
            messagebox.showwarning("알림", "먼저 이미지를 열어 주세요.")
            return
        if self.busy or self._agent_busy:
            return
        self._start_busy("RViz 준비 중..." if self.sim_result else "시뮬레이션 후 RViz를 엽니다...")
        self.traj_btn.configure(state="disabled")
        threading.Thread(target=self._rviz_worker, daemon=True).start()

    def _rviz_worker(self):
        from . import mirobot_sim as ms
        from . import rviz_launch
        try:
            if not self.sim_result:
                self._ui(self._show_sim, self.session.simulate())
            traj_path = paths.output_dir() / "rviz_traj.json"
            doc = ms.trajectory_doc(self.sim_result, self.cfg, Path(self.result["path"]).name)
            traj_path.write_text(json.dumps(doc, ensure_ascii=False), encoding="utf-8")
            self._set_status("WSL에서 RViz를 여는 중... (처음엔 10~20초 걸릴 수 있음)")
            self._rviz_proc = rviz_launch.launch(traj_path, speed=20)
            self._set_status(f"RViz 창에서 20배속으로 반복 재생합니다. 창을 닫으면 멈춥니다.\n궤적: {traj_path}")
        except rviz_launch.RvizUnavailable as e:
            self._set_status("RViz를 열 수 없습니다.")
            self._ui(self._offer_rviz_setup, str(e))
        except Exception as e:
            self._ui(messagebox.showerror, "RViz 오류", str(e))
        finally:
            self._end_busy()
            self._ui(lambda: self.traj_btn.configure(state="normal" if self.result else "disabled"))

    def _set_status(self, text):
        self._ui(lambda: self.status.configure(text=text))

    def _poll_robot_usb(self):
        """백그라운드에서 포트 목록만 확인합니다. 시리얼 포트는 열지 않습니다."""
        if self._closing:
            return
        if not self._robot_usb_scan_busy:
            self._robot_usb_scan_busy = True
            threading.Thread(target=self._query_robot_usb, daemon=True).start()
        self._usb_after = self.root.after(3000, self._poll_robot_usb)

    def _query_robot_usb(self):
        try:
            choice = robot_status.detect_robot_port(self.cfg.get("port"))
        except Exception:
            text, color, label = "USB: 확인 실패", WARN, "USB 확인 실패"
        else:
            if choice.port:
                text = f"USB: {choice.port} " + ("자동 감지" if choice.source == "auto" else "감지")
                color, label = OK, choice.port
            elif choice.source == "ambiguous":
                text, color, label = f"USB: 로봇 포트 여러 개 ({', '.join(choice.candidates)})", WARN, "포트 여러 개"
            else:
                text, color, label = "USB: 로봇 미감지", BAD, "USB 미감지"
        self._ui(self._show_robot_usb, text, color, label)
        self._ui(self._finish_robot_usb_scan)

    def _show_robot_usb(self, text, color, label):
        self.robot_usb_status.configure(text=text, text_color=color)
        self.robot_port_label = label
        if self.draw_window is not None and self.draw_window.winfo_exists():
            self.draw_window.set_robot_port(label)

    def _finish_robot_usb_scan(self):
        self._robot_usb_scan_busy = False

    def set_robot_controller_status(self, state=None, recent=False):
        """실제 드로잉에서 이미 열린 링크로 확인한 컨트롤러 상태를 표시합니다."""
        text = robot_status.controller_status_text(state, recent=recent)
        if not state:
            color = MUTED
        elif state == "Idle":
            color = OK
        elif state in ("Alarm", "연결 실패", "응답 없음"):
            color = BAD
        elif state in ("연결 중", "그리는 중"):
            color = ACCENT
        else:
            color = WARN
        self.robot_controller_status.configure(text=text, text_color=color)

    # ---------------------------------------------------------------- 에이전트
    def _init_agent(self):
        """오른쪽 에이전트 패널과 CLI용 로컬 브리지. 실패해도 앱의 나머지 기능은 그대로 동작."""
        self.agent_panel = self.bridge = None
        self._agent_visible = False
        try:
            from .agent.bridge import BridgeServer
            from .agent.panel import AgentPanel
            from .agent.tools import AgentToolbox
        except ImportError as e:
            self.agent_btn.configure(state="disabled", text=f"에이전트 없음 ({e.name})")
            return
        self.toolbox = AgentToolbox(self.session, on_change=lambda what: self._ui(self._refresh_from_session, what))
        self.bridge = BridgeServer(self.toolbox).start()
        icon = None
        if paths.asset("app_icon_256.png").exists():
            from PIL import Image
            icon = ctk.CTkImage(Image.open(paths.asset("app_icon_256.png")), size=(26, 26))
        self.agent_panel = AgentPanel(self.root, self, self.toolbox, self.bridge, font, icon_image=icon,
                                      on_close=self.toggle_agent)

    def toggle_agent(self):
        if self.agent_panel is None:
            return
        self._agent_visible = not self._agent_visible
        if self._agent_visible:
            self.agent_panel.grid(row=1, column=2, sticky="ns", padx=(0, 18), pady=(0, 18))
            self.agent_btn.configure(fg_color=ACCENT, text_color=("#ffffff", "#10131c"))
        else:
            self.agent_panel.grid_remove()
            self.agent_btn.configure(fg_color="transparent", text_color=TEXT)

    # ---------------------------------------------------------------- RViz 3D 환경 설치 도우미
    def open_rviz_setup(self):
        if self.rviz_setup_window is not None and self.rviz_setup_window.winfo_exists():
            self.rviz_setup_window.focus()
            return self.rviz_setup_window
        from .rviz_setup_window import RvizSetupWindow
        self.rviz_setup_window = RvizSetupWindow(self, font)
        return self.rviz_setup_window

    def _offer_rviz_setup(self, message):
        if messagebox.askyesno("RViz 3D 보기", message + "\n\n지금 설치 도우미를 열까요?"):
            self.open_rviz_setup()

    # ---------------------------------------------------------------- 로봇으로 그리기
    def open_draw_window(self, launch_rviz=None):
        if not self.result:
            messagebox.showwarning("알림", "먼저 이미지를 처리하세요.")
            return None
        if self._tuning:
            messagebox.showinfo("알림", "자동 세팅이 끝난 뒤에 그려 주세요.")
            return None
        if self.draw_window is not None and self.draw_window.winfo_exists():
            self.draw_window.focus()
            return self.draw_window
        from .draw_window import DrawWindow
        self.draw_window = DrawWindow(self, self.session, self.cfg, font, launch_rviz=launch_rviz)
        return self.draw_window

    def reset_for_next_drawing(self):
        """그림이 끝까지 그려진 뒤: 사진과 작업 내용을 비우고 새 그림을 그릴 수 있는 처음 상태로 돌린다."""
        if self._recompute_after is not None:
            self.root.after_cancel(self._recompute_after)
            self._recompute_after = None
        self._recompute_pending = False
        self._load_seq += 1                       # 읽고 있던 사진은 버림
        self.session.reset()
        self.path_label.configure(text="선택된 파일 없음")
        self.strip.clear()
        self.view.clear()
        self.proposal_bar.pack_forget()
        self._reset_stats()
        self.traj_btn.configure(state="disabled")
        self.stage_id = "source"
        self.strip.select("source")
        self._sync_stage_nav()
        self._build_controls()
        if self.agent_panel is not None and not self.agent_panel.busy:
            self.agent_panel.new_chat()           # 지난 그림 이야기는 지움
        self._set_status("그림이 끝났습니다. 종이를 바꾸고 새 사진을 열어 주세요.")

    def set_drawing(self, on):
        """실행 중에는 조절 칸·편집·재계산·에이전트 편집 도구를 잠금 (그리는 획이 바뀌지 않게)."""
        self.drawing = bool(on)
        self.session.set_drawing_lock(self.drawing)
        self.agent_busy(self._agent_busy)
        self.draw_btn.configure(state="disabled" if self.drawing else "normal")
        self.open_btn.configure(state="disabled" if self.drawing else "normal")
        self.view.empty_open_btn.configure(state="disabled" if self.drawing else "normal")
        # 메인 'RViz 3D로 보기'는 run_rviz.sh가 떠 있는 따라가기 화면을 정리(pkill)하므로 그리는 중엔 잠금
        self.traj_btn.configure(state="disabled" if self.drawing or not self.result else "normal")
        if not self.drawing:
            self.st_time.set(f"{self.result['timing']['total_s'] / 60:.1f}분" if self.result else "—",
                             self.st_time.sub.cget("text"))

    def show_draw_progress(self, acked, total):
        self.st_time.value.configure(text=f"{100 * acked // max(total, 1)}% 진행")

    def _on_close(self):
        if self.draw_window is not None and self.draw_window.winfo_exists():
            if not self.draw_window.close():
                return
        if self.agent_panel is not None:
            for b in self.agent_panel.backends.values():
                b.cancel()
        if self.bridge is not None:
            self.bridge.stop()
        self._closing = True
        self.zoom.cancel()
        for after_id in (self._ui_after, self._usb_after, self._icon_after, self._recompute_after, self._max_after):
            if after_id is not None:
                try:
                    self.root.after_cancel(after_id)
                except tk.TclError:
                    pass
        self.root.destroy()
        # 닫힌 창의 tk 객체(글꼴·변수·이미지)를 메인 스레드에서 바로 정리. 두면 나중에 작업 스레드의 가비지 컬렉션이
        # 정리하다 "main thread is not in main loop" 경고를 내거나, 이미 닫힌 인터프리터를 기다리며 멈출 수 있음
        self.controls = None
        self._controls_cache.clear()
        gc.collect()


APP_ID = "YoobinKim.MirobotSketch"  # 작업표시줄 묶음·고정용 앱 ID (바로가기/설치 프로그램과 같은 값)


def main():
    if sys.platform.startswith("win"):
        # 파이썬으로 실행해도 작업표시줄에 python 아이콘이 아니라 이 앱 아이콘으로 따로 표시되게 함
        try:
            import ctypes
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(APP_ID)
        except (AttributeError, OSError):
            pass
    ctk.set_appearance_mode("Light")
    sp.preload_heavy_modules()                  # 창을 띄우기 전에 (첫 계산 중 화면이 멈추지 않게)
    root = ctk.CTk()
    app = SketchApp(root)
    if "--setup-rviz" in sys.argv[1:]:          # 설치 프로그램의 "RViz 3D 환경도 설치" 선택
        root.after(500, app.open_rviz_setup)
    root.mainloop()


if __name__ == "__main__":
    main()
