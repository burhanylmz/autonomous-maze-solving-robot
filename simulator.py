#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
=========================================================================================
 OTONOM LABIRENT COZEN ROBOT - FIZIK SIMULATORU VE YER KONTROL ISTASYONU (GCS)
=========================================================================================
Mimari:
  1. Gomulu C / SIL (Software-in-the-Loop) Mikrodenetleyici Cekirdegi (firmware/robot_firmware.c)
     - Sistemde C derleyicisiにより .dll/.so derlenmisse ctypes ile dogrudan C binary kosar.
     - Derleyici yoksa birebir bit-duzeyinde C Firmware Emulatoru (Zero-Dependency) devreye girer.
  2. 2B Diferansiyel Surus Fizik & Raycasting LiDAR/ToF Sensor Motoru
  3. Canli Telemetri Paneli (PID Osiloskop Grafigi, STM32 RAM Haritasi, FSM Durumu, PWM)
=========================================================================================
"""

import ctypes
import math
import os
import random
import sys
import tkinter as tk
from tkinter import ttk

# ============================================================================
# 1. SABITLER VE GOMULU BIT MASKELERI (robot_firmware.h ile birebir ayni)
# ============================================================================
MAZE_SIZE = 12
CELL_SIZE_MM = 180.0

DIR_NORTH = 0
DIR_EAST  = 1
DIR_SOUTH = 2
DIR_WEST  = 3

WALL_NORTH       = (1 << 0)  # 0x01
WALL_EAST        = (1 << 1)  # 0x02
WALL_SOUTH       = (1 << 2)  # 0x04
WALL_WEST        = (1 << 3)  # 0x08
CELL_VISITED     = (1 << 4)  # 0x10
CELL_ON_SHORTEST = (1 << 5)  # 0x20

STATE_IDLE               = 0
STATE_EXPLORING_TO_GOAL  = 1
STATE_RETURNING_TO_START = 2
STATE_FAST_RUN_ASTAR     = 3
STATE_MISSION_COMPLETE   = 4

STATE_NAMES = {
    STATE_IDLE:               "IDLE (BEKLEMEDE)",
    STATE_EXPLORING_TO_GOAL:  "FAZ 1: SENSORLERLE KESIF (FLOOD-FILL -> HEDEF)",
    STATE_RETURNING_TO_START: "FAZ 2: HARITA DOGRULAMA (BASLANGICA DONUS)",
    STATE_FAST_RUN_ASTAR:     "FAZ 3: A* OPTIMAL EN KISA YOL YUKSEK HIZLI KOSU",
    STATE_MISSION_COMPLETE:   "GOREV TAMAMLANDI (HEDEF & OPTIMAL ROTA DOGRULANDI)"
}

DX = [0, 1, 0, -1]
DY = [-1, 0, 1, 0]
OPPOSITE_WALL = [WALL_SOUTH, WALL_WEST, WALL_NORTH, WALL_EAST]


# ============================================================================
# 2. CTYPES C STRUCT TANIMLARI & SAF C FIRMWARE EMULATORU (HIBRIT KOPRU)
# ============================================================================
class PID_Controller_C(ctypes.Structure):
    _fields_ = [
        ("kp", ctypes.c_float),
        ("ki", ctypes.c_float),
        ("kd", ctypes.c_float),
        ("integral_sum", ctypes.c_float),
        ("prev_error", ctypes.c_float),
        ("output_limit", ctypes.c_float),
    ]


class HAL_Sensors_C(ctypes.Structure):
    _fields_ = [
        ("dist_front_mm", ctypes.c_float),
        ("dist_left_mm", ctypes.c_float),
        ("dist_right_mm", ctypes.c_float),
        ("dist_diag_left_mm", ctypes.c_float),
        ("dist_diag_right_mm", ctypes.c_float),
        ("gyro_yaw_deg", ctypes.c_float),
    ]


class HAL_Actuators_C(ctypes.Structure):
    _fields_ = [
        ("pwm_left", ctypes.c_float),
        ("pwm_right", ctypes.c_float),
        ("linear_vel_mms", ctypes.c_float),
        ("angular_vel_degs", ctypes.c_float),
        ("pid_error", ctypes.c_float),
        ("pid_correction", ctypes.c_float),
    ]


class RobotECU_C(ctypes.Structure):
    _fields_ = [
        ("grid_x", ctypes.c_int32),
        ("grid_y", ctypes.c_int32),
        ("heading", ctypes.c_int32),
        ("start_x", ctypes.c_int32),
        ("start_y", ctypes.c_int32),
        ("goal_x", ctypes.c_int32),
        ("goal_y", ctypes.c_int32),
        ("fsm_state", ctypes.c_int32),
        ("known_walls", (ctypes.c_uint8 * MAZE_SIZE) * MAZE_SIZE),
        ("flood_map", (ctypes.c_uint16 * MAZE_SIZE) * MAZE_SIZE),
        ("astar_g_cost", (ctypes.c_uint16 * MAZE_SIZE) * MAZE_SIZE),
        ("astar_f_cost", (ctypes.c_uint16 * MAZE_SIZE) * MAZE_SIZE),
        ("step_count", ctypes.c_uint32),
        ("explored_cells_count", ctypes.c_uint32),
        ("shortest_path_length", ctypes.c_uint32),
        ("flood_fill_recalc_count", ctypes.c_uint32),
        ("wall_pid", PID_Controller_C),
        ("sensors", HAL_Sensors_C),
        ("actuators", HAL_Actuators_C),
    ]


class EmbeddedFirmwareBridge:
    """
    Varsa derlenmis `robot_firmware.dll` / `.so` C kutuphanesini yukler.
    Derleyici olmayan bilgisayarlarda `firmware/robot_firmware.c` icindeki C fonksiyonlarinin
    birebir ayni deterministik bit-seviyesi karsiligini calistirir.
    """
    def __init__(self):
        self.ecu = RobotECU_C()
        self.c_lib = None
        self.mode_label = "SIL Emulated C Firmware (STM32 Cortex-M4 Profile)"
        self._try_load_c_dll()

    def _try_load_c_dll(self):
        base_dir = os.path.dirname(os.path.abspath(__file__))
        candidates = [
            os.path.join(base_dir, "firmware", "robot_firmware.dll"),
            os.path.join(base_dir, "firmware", "robot_firmware.so"),
        ]
        for path in candidates:
            if os.path.exists(path):
                try:
                    lib = ctypes.CDLL(path)
                    lib.Firmware_Init.argtypes = [ctypes.POINTER(RobotECU_C), ctypes.c_int32, ctypes.c_int32, ctypes.c_int32, ctypes.c_int32]
                    lib.Firmware_StepDecisionCycle.argtypes = [ctypes.POINTER(RobotECU_C), ctypes.c_bool, ctypes.c_bool, ctypes.c_bool]
                    lib.Firmware_ComputePID.argtypes = [ctypes.POINTER(PID_Controller_C), ctypes.c_float, ctypes.c_float]
                    lib.Firmware_ComputePID.restype = ctypes.c_float
                    self.c_lib = lib
                    self.mode_label = "Native Compiled C DLL (robot_firmware.c)"
                    break
                except Exception:
                    self.c_lib = None

    def init_firmware(self, start_x, start_y, goal_x, goal_y):
        if self.c_lib:
            self.c_lib.Firmware_Init(ctypes.byref(self.ecu), start_x, start_y, goal_x, goal_y)
            return

        ecu = self.ecu
        ecu.grid_x, ecu.grid_y = start_x, start_y
        ecu.heading = DIR_NORTH
        ecu.start_x, ecu.start_y = start_x, start_y
        ecu.goal_x, ecu.goal_y = goal_x, goal_y
        ecu.fsm_state = STATE_EXPLORING_TO_GOAL

        ecu.step_count = 0
        ecu.explored_cells_count = 1
        ecu.shortest_path_length = 0
        ecu.flood_fill_recalc_count = 0

        ecu.wall_pid.kp = 1.85
        ecu.wall_pid.ki = 0.08
        ecu.wall_pid.kd = 0.65
        ecu.wall_pid.integral_sum = 0.0
        ecu.wall_pid.prev_error = 0.0
        ecu.wall_pid.output_limit = 45.0

        for y in range(MAZE_SIZE):
            for x in range(MAZE_SIZE):
                b = 0
                if y == 0:             b |= WALL_NORTH
                if x == MAZE_SIZE - 1: b |= WALL_EAST
                if y == MAZE_SIZE - 1: b |= WALL_SOUTH
                if x == 0:             b |= WALL_WEST
                ecu.known_walls[y][x] = b
                ecu.flood_map[y][x] = 999
                ecu.astar_g_cost[y][x] = 999
                ecu.astar_f_cost[y][x] = 999

        ecu.known_walls[start_y][start_x] |= CELL_VISITED
        self.run_flood_fill(goal_x, goal_y)

    def update_walls_from_sensors(self, wall_front, wall_left, wall_right):
        ecu = self.ecu
        x, y, h = ecu.grid_x, ecu.grid_y, ecu.heading
        dirs = [h, (h + 1) % 4, (h + 3) % 4]
        readings = [wall_front, wall_right, wall_left]

        if (ecu.known_walls[y][x] & CELL_VISITED) == 0:
            ecu.known_walls[y][x] |= CELL_VISITED
            ecu.explored_cells_count += 1

        for is_wall, d in zip(readings, dirs):
            if is_wall:
                ecu.known_walls[y][x] |= (1 << d)
                nx, ny = x + DX[d], y + DY[d]
                if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE:
                    ecu.known_walls[ny][nx] |= OPPOSITE_WALL[d]

    def run_flood_fill(self, target_x, target_y):
        ecu = self.ecu
        for y in range(MAZE_SIZE):
            for x in range(MAZE_SIZE):
                ecu.flood_map[y][x] = 999

        ecu.flood_map[target_y][target_x] = 0
        queue = [(target_x, target_y)]
        head = 0
        ecu.flood_fill_recalc_count += 1

        while head < len(queue):
            cx, cy = queue[head]
            head += 1
            curr_d = ecu.flood_map[cy][cx]
            walls = ecu.known_walls[cy][cx]

            for d in range(4):
                if (walls & (1 << d)) == 0:
                    nx, ny = cx + DX[d], cy + DY[d]
                    if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE:
                        if ecu.flood_map[ny][nx] > curr_d + 1:
                            ecu.flood_map[ny][nx] = curr_d + 1
                            queue.append((nx, ny))

    def compute_astar_shortest_path(self):
        ecu = self.ecu
        closed_set = [[False] * MAZE_SIZE for _ in range(MAZE_SIZE)]
        open_set = [[False] * MAZE_SIZE for _ in range(MAZE_SIZE)]
        parent_dir = [[-1] * MAZE_SIZE for _ in range(MAZE_SIZE)]

        for y in range(MAZE_SIZE):
            for x in range(MAZE_SIZE):
                ecu.astar_g_cost[y][x] = 999
                ecu.astar_f_cost[y][x] = 999
                ecu.known_walls[y][x] &= (~CELL_ON_SHORTEST & 0xFF)

        sx, sy = ecu.start_x, ecu.start_y
        gx, gy = ecu.goal_x, ecu.goal_y
        ecu.astar_g_cost[sy][sx] = 0
        ecu.astar_f_cost[sy][sx] = abs(gx - sx) + abs(gy - sy)
        open_set[sy][sx] = True

        while True:
            best_x, best_y = -1, -1
            min_f = 999
            for y in range(MAZE_SIZE):
                for x in range(MAZE_SIZE):
                    if open_set[y][x] and not closed_set[y][x] and ecu.astar_f_cost[y][x] < min_f:
                        min_f = ecu.astar_f_cost[y][x]
                        best_x, best_y = x, y

            if best_x == -1 or (best_x == gx and best_y == gy):
                break

            open_set[best_y][best_x] = False
            closed_set[best_y][best_x] = True

            for d in range(4):
                if (ecu.known_walls[best_y][best_x] & (1 << d)) == 0:
                    nx, ny = best_x + DX[d], best_y + DY[d]
                    if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE and not closed_set[ny][nx]:
                        tentative_g = ecu.astar_g_cost[best_y][best_x] + 1
                        if tentative_g < ecu.astar_g_cost[ny][nx]:
                            h_cost = abs(gx - nx) + abs(gy - ny)
                            parent_dir[ny][nx] = d
                            ecu.astar_g_cost[ny][nx] = tentative_g
                            ecu.astar_f_cost[ny][nx] = tentative_g + h_cost
                            open_set[ny][nx] = True

        cx, cy = gx, gy
        length = 0
        ecu.known_walls[cy][cx] |= CELL_ON_SHORTEST
        while not (cx == sx and cy == sy) and length < (MAZE_SIZE * MAZE_SIZE):
            pdir = parent_dir[cy][cx]
            if pdir < 0:
                break
            cx -= DX[pdir]
            cy -= DY[pdir]
            ecu.known_walls[cy][cx] |= CELL_ON_SHORTEST
            length += 1
        ecu.shortest_path_length = length

    def decide_next_heading(self):
        ecu = self.ecu
        x, y = ecu.grid_x, ecu.grid_y
        walls = ecu.known_walls[y][x]
        best_dir = ecu.heading
        best_val = 9999

        priority_dirs = [
            ecu.heading,
            (ecu.heading + 1) % 4,
            (ecu.heading + 3) % 4,
            (ecu.heading + 2) % 4,
        ]
        for d in priority_dirs:
            if (walls & (1 << d)) == 0:
                nx, ny = x + DX[d], y + DY[d]
                if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE:
                    val = ecu.flood_map[ny][nx]
                    if val < best_val:
                        best_val = val
                        best_dir = d
        return best_dir

    def compute_pid(self, error, dt):
        if self.c_lib:
            return float(self.c_lib.Firmware_ComputePID(ctypes.byref(self.ecu.wall_pid), error, dt))

        pid = self.ecu.wall_pid
        if dt <= 0.0001:
            dt = 0.01
        pid.integral_sum = max(-25.0, min(25.0, pid.integral_sum + error * dt))
        derivative = (error - pid.prev_error) / dt
        pid.prev_error = error
        out = (pid.kp * error) + (pid.ki * pid.integral_sum) + (pid.kd * derivative)
        return max(-pid.output_limit, min(pid.output_limit, out))

    def step_decision_cycle(self, wall_front, wall_left, wall_right):
        if self.c_lib:
            self.c_lib.Firmware_StepDecisionCycle(ctypes.byref(self.ecu), wall_front, wall_left, wall_right)
            return

        ecu = self.ecu
        if ecu.fsm_state == STATE_MISSION_COMPLETE:
            return

        self.update_walls_from_sensors(wall_front, wall_left, wall_right)

        if ecu.fsm_state == STATE_EXPLORING_TO_GOAL:
            if ecu.grid_x == ecu.goal_x and ecu.grid_y == ecu.goal_y:
                self.compute_astar_shortest_path()
                ecu.fsm_state = STATE_RETURNING_TO_START
                self.run_flood_fill(ecu.start_x, ecu.start_y)
            else:
                self.run_flood_fill(ecu.goal_x, ecu.goal_y)
        elif ecu.fsm_state == STATE_RETURNING_TO_START:
            if ecu.grid_x == ecu.start_x and ecu.grid_y == ecu.start_y:
                self.compute_astar_shortest_path()
                ecu.fsm_state = STATE_FAST_RUN_ASTAR
                self.run_flood_fill(ecu.goal_x, ecu.goal_y)
            else:
                self.run_flood_fill(ecu.start_x, ecu.start_y)
        elif ecu.fsm_state == STATE_FAST_RUN_ASTAR:
            if ecu.grid_x == ecu.goal_x and ecu.grid_y == ecu.goal_y:
                self.compute_astar_shortest_path()
                ecu.fsm_state = STATE_MISSION_COMPLETE
                return
            self.run_flood_fill(ecu.goal_x, ecu.goal_y)

        next_dir = self.decide_next_heading()
        ecu.heading = next_dir
        ecu.grid_x += DX[next_dir]
        ecu.grid_y += DY[next_dir]
        ecu.step_count += 1

        if ecu.fsm_state == STATE_FAST_RUN_ASTAR and ecu.grid_x == ecu.goal_x and ecu.grid_y == ecu.goal_y:
            self.compute_astar_shortest_path()
            ecu.fsm_state = STATE_MISSION_COMPLETE


# ============================================================================
# 3. GERCEK DUNYA LABIRENT URETICISI (DFS + COKLU YOL / BRAID MAZE)
# ============================================================================
def generate_physical_maze(size=MAZE_SIZE, seed=None):
    """
    Rastgele ama her zaman cozumlu, ayrica A* ile Flood-Fill farkini gostermek icin
    alternatif koridorlar (loop/braid) iceren gercek fiziksel labirent uretir.
    """
    rng = random.Random(seed)
    walls = [[WALL_NORTH | WALL_EAST | WALL_SOUTH | WALL_WEST for _ in range(size)] for _ in range(size)]
    visited = [[False for _ in range(size)] for _ in range(size)]

    def carve(cx, cy):
        visited[cy][cx] = True
        dirs = [0, 1, 2, 3]
        rng.shuffle(dirs)
        for d in dirs:
            nx, ny = cx + DX[d], cy + DY[d]
            if 0 <= nx < size and 0 <= ny < size and not visited[ny][nx]:
                walls[cy][cx] &= ~((1 << d) & 0xFF)
                walls[ny][nx] &= ~(OPPOSITE_WALL[d] & 0xFF)
                carve(nx, ny)

    # Baslangic (0, size-1) sol alt koseden cikis noktasini garantiye al
    carve(0, size - 1)

    # Micromouse yarismalarindaki gibi alternatif kavsaklar ac (%18 ic duvar kaldirma)
    for y in range(1, size - 1):
        for x in range(1, size - 1):
            if rng.random() < 0.18:
                d = rng.choice([0, 1, 2, 3])
                nx, ny = x + DX[d], y + DY[d]
                if 0 <= nx < size and 0 <= ny < size:
                    walls[y][x] &= ~((1 << d) & 0xFF)
                    walls[ny][nx] &= ~(OPPOSITE_WALL[d] & 0xFF)

    return walls


# ============================================================================
# 4. YER KONTROL ISTASYONU (GCS) VE FIZIK SIMULATORU ARAYUZU
# ============================================================================
class MazeRobotSimulatorApp:
    def __init__(self, root):
        self.root = root
        self.root.title("ASELSAN / Robotik Projesi - Gömülü C (Flood-Fill + A* + PID) Otonom Labirent Robotu Simülatörü")
        self.root.geometry("1420x860")
        self.root.configure(bg="#0d1117")

        self.firmware = EmbeddedFirmwareBridge()

        # Baslangic (Sol Alt: 0, 11) ve Hedef (Sag Ust: 11, 0) - kullanici tiklayarak da degistirebilir
        self.start_pos = (0, MAZE_SIZE - 1)
        self.goal_pos = (MAZE_SIZE - 1, 0)
        self.maze_seed = 42
        self.true_walls = generate_physical_maze(MAZE_SIZE, seed=self.maze_seed)

        # Surekli (Continuous) 2B Fizik Degiskenleri (Hucre ici yumusak hareket & PID)
        self.robot_px = 0.0
        self.robot_py = 0.0
        self.robot_angle_deg = -90.0  # Kuzey = -90 derece (ekran koordinati)
        self.target_px = 0.0
        self.target_py = 0.0
        self.target_angle_deg = -90.0
        self.sub_step_progress = 1.0  # 1.0 oldugunda yeni hucre karari alinir
        self.lateral_offset_mm = 0.0  # Koridor merkezinden sapma (PID testi icin bozucu etki)

        self.is_running = True
        self.sim_speed_multiplier = 1.0
        self.pid_history = [0.0] * 120
        self.pwm_left_history = [50.0] * 120
        self.pwm_right_history = [50.0] * 120
        self.trail_points = []
        self.laser_rays = []

        self._build_ui()
        self.reset_simulation(new_maze=False)
        self._schedule_loop()

    def _build_ui(self):
        # Ust Baslik ve Durum Cubugu
        header = tk.Frame(self.root, bg="#161b22", pady=8, padx=14)
        header.pack(fill=tk.X)

        tk.Label(
            header,
            text="OTONOM LABİRENT ÇÖZEN ROBOT — GÖMÜLÜ SİSTEM (SIL) & YER KONTROL İSTASYONU",
            fg="#58a6ff", bg="#161b22", font=("Consolas", 14, "bold")
        ).pack(side=tk.LEFT)

        self.lbl_engine = tk.Label(
            header,
            text=f"ECU Engine: {self.firmware.mode_label}",
            fg="#3fb950", bg="#161b22", font=("Consolas", 10, "bold")
        )
        self.lbl_engine.pack(side=tk.RIGHT)

        # AnaGovde: Sol (Fiziksel Dunya + LiDAR), Orta (STM32 RAM / Flood-Fill & A* Haritasi), Sag (Telemetri & PID)
        main_frame = tk.Frame(self.root, bg="#0d1117", padx=10, pady=6)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # 1. SOL PANEL: Fiziksel Labirent ve 5-Isinli LiDAR/ToF Sensor Simülasyonu
        left_panel = tk.Frame(main_frame, bg="#161b22", bd=1, relief=tk.SOLID)
        left_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=5)

        tk.Label(
            left_panel,
            text="1. FİZİKSEL DÜNYA & 5-IŞINLI ToF / LiDAR SENSÖR SİMÜLASYONU",
            fg="#f0f6fc", bg="#21262d", font=("Consolas", 10, "bold"), pady=5
        ).pack(fill=tk.X)

        self.canvas_size = 470
        self.cell_px = self.canvas_size / MAZE_SIZE
        self.phys_canvas = tk.Canvas(
            left_panel, width=self.canvas_size, height=self.canvas_size,
            bg="#090d16", highlightthickness=0
        )
        self.phys_canvas.pack(padx=10, pady=8)
        self.phys_canvas.bind("<Button-1>", self._on_left_click_set_goal)
        self.phys_canvas.bind("<Button-3>", self._on_right_click_toggle_wall)

        tk.Label(
            left_panel,
            text="Sol Tık: Hedef (Bitiş) Hücresini Değiştir | Sağ Tık: Dinamik Duvar Ekle/Kaldır",
            fg="#8b949e", bg="#161b22", font=("Consolas", 8)
        ).pack(pady=2)

        # 2. ORTA PANEL: Robotun Mikrodenetleyici RAM'indeki Kesfedilen Harita + Flood-Fill + A*
        mid_panel = tk.Frame(main_frame, bg="#161b22", bd=1, relief=tk.SOLID)
        mid_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=5)

        tk.Label(
            mid_panel,
            text="2. MİKRODENETLEYİCİ BELLEĞİ (STM32 RAM: FLOOD-FILL & A* ROTA)",
            fg="#f0f6fc", bg="#21262d", font=("Consolas", 10, "bold"), pady=5
        ).pack(fill=tk.X)

        self.ecu_canvas = tk.Canvas(
            mid_panel, width=self.canvas_size, height=self.canvas_size,
            bg="#090d16", highlightthickness=0
        )
        self.ecu_canvas.pack(padx=10, pady=8)

        tk.Label(
            mid_panel,
            text="Sayılar: Flood-Fill Potansiyel Değeri | Altın Çizgi: Hesaplanan A* En Kısa Yol",
            fg="#8b949e", bg="#161b22", font=("Consolas", 8)
        ).pack(pady=2)

        # 3. SAG PANEL: Telemetri, Sensor Barlari, PID Osiloskop ve Kontrol Butonlari
        right_panel = tk.Frame(main_frame, bg="#161b22", width=390, bd=1, relief=tk.SOLID)
        right_panel.pack(side=tk.RIGHT, fill=tk.BOTH, padx=5)
        right_panel.pack_propagate(False)

        tk.Label(
            right_panel,
            text="3. CANLI GÖMÜLÜ TELEMETRİ & PID OSİLOSKOP",
            fg="#f0f6fc", bg="#21262d", font=("Consolas", 10, "bold"), pady=5
        ).pack(fill=tk.X)

        self.telemetry_text = tk.Label(
            right_panel, text="", justify=tk.LEFT, anchor="nw",
            fg="#c9d1d9", bg="#0d1117", font=("Consolas", 9), padx=10, pady=8
        )
        self.telemetry_text.pack(fill=tk.X, padx=8, pady=6)

        # PID ve Motor PWM Osiloskop Canvas
        tk.Label(
            right_panel,
            text="PID Koridor Ortalama Hatası e(t) & Tekerlek PWM Sinyalleri",
            fg="#58a6ff", bg="#161b22", font=("Consolas", 9, "bold")
        ).pack(pady=(4, 2))

        self.scope_canvas = tk.Canvas(right_panel, width=365, height=165, bg="#05080f", highlightthickness=1, highlightbackground="#30363d")
        self.scope_canvas.pack(padx=8, pady=4)

        # Kontrol Dugmeleri
        ctrl_frame = tk.Frame(right_panel, bg="#161b22", padx=8, pady=6)
        ctrl_frame.pack(fill=tk.X)

        btn_style = {"font": ("Consolas", 9, "bold"), "bd": 0, "pady": 6, "cursor": "hand2"}

        self.btn_play = tk.Button(
            ctrl_frame, text="⏸ Duraklat / Devam", bg="#238636", fg="white",
            command=self.toggle_pause, **btn_style
        )
        self.btn_play.pack(fill=tk.X, pady=3)

        tk.Button(
            ctrl_frame, text="🎲 Yeni Rastgele Labirent Üret", bg="#1f6feb", fg="white",
            command=lambda: self.reset_simulation(new_maze=True), **btn_style
        ).pack(fill=tk.X, pady=3)

        tk.Button(
            ctrl_frame, text="🔄 Aynı Labirenti Sıfırdan Çöz", bg="#30363d", fg="#f0f6fc",
            command=lambda: self.reset_simulation(new_maze=False), **btn_style
        ).pack(fill=tk.X, pady=3)

        tk.Button(
            ctrl_frame, text="⚡ Bozucu Etki Ver (PID Koridor Testi)", bg="#9e6a03", fg="white",
            command=self.inject_pid_disturbance, **btn_style
        ).pack(fill=tk.X, pady=3)

        # Hiz Slider
        speed_frame = tk.Frame(ctrl_frame, bg="#161b22")
        speed_frame.pack(fill=tk.X, pady=4)
        tk.Label(speed_frame, text="Simülasyon Hızı:", fg="#c9d1d9", bg="#161b22", font=("Consolas", 9)).pack(side=tk.LEFT)
        self.speed_scale = tk.Scale(
            speed_frame, from_=0.3, to=4.0, resolution=0.1, orient=tk.HORIZONTAL,
            bg="#161b22", fg="#58a6ff", highlightthickness=0, troughcolor="#0d1117",
            command=self._on_speed_change
        )
        self.speed_scale.set(1.2)
        self.speed_scale.pack(side=tk.RIGHT, fill=tk.X, expand=True)

        # Alt Durum Bandi (FSM Asama Gostergesi)
        self.status_banner = tk.Label(
            self.root, text="", fg="#ffffff", bg="#1f6feb",
            font=("Consolas", 11, "bold"), pady=6
        )
        self.status_banner.pack(fill=tk.X, side=tk.BOTTOM)

    def _on_speed_change(self, val):
        self.sim_speed_multiplier = float(val)

    def toggle_pause(self):
        self.is_running = not self.is_running
        self.btn_play.configure(
            text="▶ Devam Et" if not self.is_running else "⏸ Duraklat",
            bg="#da3633" if not self.is_running else "#238636"
        )

    def inject_pid_disturbance(self):
        """Robota yanal bir fiziksel itme/kayma uygular; PID kontrolcunun merkeze geri toplamasini gosterir."""
        self.lateral_offset_mm = random.choice([-48.0, 48.0])

    def _on_left_click_set_goal(self, event):
        gx = int(event.x // self.cell_px)
        gy = int(event.y // self.cell_px)
        if 0 <= gx < MAZE_SIZE and 0 <= gy < MAZE_SIZE and (gx, gy) != self.start_pos:
            self.goal_pos = (gx, gy)
            self.reset_simulation(new_maze=False)

    def _on_right_click_toggle_wall(self, event):
        cx = int(event.x // self.cell_px)
        cy = int(event.y // self.cell_px)
        if not (0 <= cx < MAZE_SIZE and 0 <= cy < MAZE_SIZE):
            return
        # Hucre icinde en yakin kenari bul ve duvari ac/kapat
        lx = (event.x % self.cell_px) / self.cell_px
        ly = (event.y % self.cell_px) / self.cell_px
        distances = [(ly, DIR_NORTH), (1.0 - lx, DIR_EAST), (1.0 - ly, DIR_SOUTH), (lx, DIR_WEST)]
        _, d = min(distances, key=lambda item: item[0])
        nx, ny = cx + DX[d], cy + DY[d]
        if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE:
            self.true_walls[cy][cx] ^= (1 << d)
            self.true_walls[ny][nx] ^= OPPOSITE_WALL[d]

    def reset_simulation(self, new_maze=False):
        if new_maze:
            self.maze_seed = random.randint(1, 99999)
            self.true_walls = generate_physical_maze(MAZE_SIZE, seed=self.maze_seed)

        sx, sy = self.start_pos
        gx, gy = self.goal_pos
        self.firmware.init_firmware(sx, sy, gx, gy)

        self.robot_px = (sx + 0.5) * self.cell_px
        self.robot_py = (sy + 0.5) * self.cell_px
        self.target_px = self.robot_px
        self.target_py = self.robot_py
        self.robot_angle_deg = -90.0
        self.target_angle_deg = -90.0
        self.sub_step_progress = 1.0
        self.lateral_offset_mm = 18.0  # Baslangicta hafif sapma ile PID'nin devreye girdigini goster
        self.trail_points = [(self.robot_px, self.robot_py)]

    def _read_physical_walls_at(self, gx, gy, heading):
        """Fiziksel dunyadaki gercek duvarlari ToF sensorleriyle okur."""
        cell_w = self.true_walls[gy][gx]
        dir_front = heading
        dir_right = (heading + 1) % 4
        dir_left  = (heading + 3) % 4

        w_front = bool(cell_w & (1 << dir_front))
        w_left  = bool(cell_w & (1 << dir_left))
        w_right = bool(cell_w & (1 << dir_right))
        return w_front, w_left, w_right

    def _cast_lidar_rays(self):
        """Robotun merkezinden 5 adet (-90, -45, 0, +45, +90 derece) lazer mesafe isini atar."""
        rays = []
        angles_rel = [-90.0, -45.0, 0.0, 45.0, 90.0]
        max_range_px = self.cell_px * 2.2

        for rel in angles_rel:
            ang_rad = math.radians(self.robot_angle_deg + rel)
            cos_a, sin_a = math.cos(ang_rad), math.sin(ang_rad)
            hit_x, hit_y = self.robot_px, self.robot_py
            dist_px = max_range_px

            for step in range(2, int(max_range_px), 3):
                tx = self.robot_px + cos_a * step
                ty = self.robot_py + sin_a * step
                if tx <= 2 or ty <= 2 or tx >= self.canvas_size - 2 or ty >= self.canvas_size - 2:
                    hit_x, hit_y = tx, ty
                    dist_px = step
                    break

                cx = int(tx // self.cell_px)
                cy = int(ty // self.cell_px)
                if 0 <= cx < MAZE_SIZE and 0 <= cy < MAZE_SIZE:
                    local_x = tx - (cx * self.cell_px)
                    local_y = ty - (cy * self.cell_px)
                    w = self.true_walls[cy][cx]
                    margin = 3.2
                    if ((w & WALL_NORTH) and local_y < margin) or \
                       ((w & WALL_SOUTH) and local_y > self.cell_px - margin) or \
                       ((w & WALL_WEST)  and local_x < margin) or \
                       ((w & WALL_EAST)  and local_x > self.cell_px - margin):
                        hit_x, hit_y = tx, ty
                        dist_px = step
                        break
            else:
                hit_x = self.robot_px + cos_a * max_range_px
                hit_y = self.robot_py + sin_a * max_range_px

            dist_mm = (dist_px / self.cell_px) * CELL_SIZE_MM
            rays.append((hit_x, hit_y, dist_mm))

        # Sensor yapisini guncelle
        if len(rays) == 5:
            s = self.firmware.ecu.sensors
            s.dist_left_mm = rays[0][2]
            s.dist_diag_left_mm = rays[1][2]
            s.dist_front_mm = rays[2][2]
            s.dist_diag_right_mm = rays[3][2]
            s.dist_right_mm = rays[4][2]
            s.gyro_yaw_deg = self.robot_angle_deg

        self.laser_rays = rays

    def _update_physics_and_ecu(self):
        ecu = self.firmware.ecu
        dt = 0.035 * self.sim_speed_multiplier

        if ecu.fsm_state == STATE_MISSION_COMPLETE:
            self._cast_lidar_rays()
            return

        # Hiz carpani: A* Fast Run asamasinda robot 1.75x daha hizli kosar
        speed_boost = 1.75 if ecu.fsm_state == STATE_FAST_RUN_ASTAR else 1.0
        step_inc = 0.14 * self.sim_speed_multiplier * speed_boost

        if self.sub_step_progress >= 1.0:
            # Hucre merkezindeyiz: Sensorleri oku ve Gomulu C Karar Dongusunu calistir
            prev_x, prev_y = ecu.grid_x, ecu.grid_y
            w_front, w_left, w_right = self._read_physical_walls_at(prev_x, prev_y, ecu.heading)

            self.firmware.step_decision_cycle(w_front, w_left, w_right)

            # Yeni hedef hucre koordinati ve acisi
            self.start_step_px = (prev_x + 0.5) * self.cell_px
            self.start_step_py = (prev_y + 0.5) * self.cell_px
            self.target_px = (ecu.grid_x + 0.5) * self.cell_px
            self.target_py = (ecu.grid_y + 0.5) * self.cell_px

            heading_to_angle = {DIR_NORTH: -90.0, DIR_EAST: 0.0, DIR_SOUTH: 90.0, DIR_WEST: 180.0}
            self.target_angle_deg = heading_to_angle[ecu.heading]
            self.sub_step_progress = 0.0

            # Koridor donuslerinde kucuk dogal sapma olustur (PID'nin aktif calismasini gostermek icin)
            self.lateral_offset_mm += random.uniform(-9.0, 9.0)

        # Hucreler arasi interpolasyon ve PID Koridor Ortalama Kontrolu
        self.sub_step_progress = min(1.0, self.sub_step_progress + step_inc)
        t = self.sub_step_progress

        # PID Hesabi: Hedef yanal hata = 0.0 mm (koridor tam merkezi)
        pid_error = self.lateral_offset_mm
        correction = self.firmware.compute_pid(pid_error, dt)
        self.lateral_offset_mm -= correction * 0.28  # PID duzeltmesi hatayi sifira ceker

        # Tekerlek PWM ve Kinematik Telemetri
        base_pwm = 78.0 if ecu.fsm_state == STATE_FAST_RUN_ASTAR else 52.0
        pwm_l = max(-100.0, min(100.0, base_pwm - correction * 0.65))
        pwm_r = max(-100.0, min(100.0, base_pwm + correction * 0.65))

        ecu.actuators.pid_error = pid_error
        ecu.actuators.pid_correction = correction
        ecu.actuators.pwm_left = pwm_l
        ecu.actuators.pwm_right = pwm_r
        ecu.actuators.linear_vel_mms = base_pwm * 4.2
        ecu.actuators.angular_vel_degs = correction * 2.5

        self.pid_history.append(pid_error)
        self.pwm_left_history.append(pwm_l)
        self.pwm_right_history.append(pwm_r)
        if len(self.pid_history) > 120:
            self.pid_history.pop(0)
            self.pwm_left_history.pop(0)
            self.pwm_right_history.pop(0)

        # Aciyi yumusak dondur
        diff_ang = (self.target_angle_deg - self.robot_angle_deg + 180.0) % 360.0 - 180.0
        self.robot_angle_deg += diff_ang * min(1.0, t * 2.5)

        # Yanal sapmayi dik vektor olarak pozisyona ekle
        perp_rad = math.radians(self.robot_angle_deg + 90.0)
        offset_px = (self.lateral_offset_mm / CELL_SIZE_MM) * self.cell_px * 0.35

        self.robot_px = self.start_step_px + (self.target_px - self.start_step_px) * t + math.cos(perp_rad) * offset_px
        self.robot_py = self.start_step_py + (self.target_py - self.start_step_py) * t + math.sin(perp_rad) * offset_px

        self.trail_points.append((self.robot_px, self.robot_py))
        if len(self.trail_points) > 450:
            self.trail_points.pop(0)

        self._cast_lidar_rays()

    def _draw_all(self):
        ecu = self.firmware.ecu
        cp = self.cell_px

        # ====================================================================
        # PANEL 1: FIZIKSEL DUNYA & LIDAR SENSORLERI
        # ====================================================================
        self.phys_canvas.delete("all")

        # Baslangic ve Hedef Hucreleri
        sx, sy = self.start_pos
        gx, gy = self.goal_pos
        self.phys_canvas.create_rectangle(sx*cp+3, sy*cp+3, (sx+1)*cp-3, (sy+1)*cp-3, fill="#123d24", outline="#2ea043", width=2)
        self.phys_canvas.create_text((sx+0.5)*cp, (sy+0.5)*cp, text="START", fill="#3fb950", font=("Consolas", 8, "bold"))

        self.phys_canvas.create_rectangle(gx*cp+3, gy*cp+3, (gx+1)*cp-3, (gy+1)*cp-3, fill="#49161b", outline="#f85149", width=2)
        self.phys_canvas.create_text((gx+0.5)*cp, (gy+0.5)*cp, text="GOAL", fill="#ff7b72", font=("Consolas", 8, "bold"))

        # Izgara Cizgileri
        for y in range(MAZE_SIZE):
            for x in range(MAZE_SIZE):
                x0, y0 = x * cp, y * cp
                self.phys_canvas.create_rectangle(x0, y0, x0 + cp, y0 + cp, outline="#161f2c")

        # Robotun Gectigi Iz (Trail)
        if len(self.trail_points) > 2:
            flat_pts = [coord for pt in self.trail_points for coord in pt]
            trail_color = "#f2cc60" if ecu.fsm_state == STATE_FAST_RUN_ASTAR else "#1f6feb"
            self.phys_canvas.create_line(*flat_pts, fill=trail_color, width=2, smooth=True)

        # Fiziksel Gercek Duvarlar
        for y in range(MAZE_SIZE):
            for x in range(MAZE_SIZE):
                w = self.true_walls[y][x]
                x0, y0, x1, y1 = x * cp, y * cp, (x + 1) * cp, (y + 1) * cp
                if w & WALL_NORTH:
                    self.phys_canvas.create_line(x0, y0, x1, y0, fill="#58a6ff", width=3)
                if w & WALL_EAST:
                    self.phys_canvas.create_line(x1, y0, x1, y1, fill="#58a6ff", width=3)
                if w & WALL_SOUTH:
                    self.phys_canvas.create_line(x0, y1, x1, y1, fill="#58a6ff", width=3)
                if w & WALL_WEST:
                    self.phys_canvas.create_line(x0, y0, x0, y1, fill="#58a6ff", width=3)

        # 5-Isinli LiDAR / ToF Lazer Cizgileri
        for hx, hy, dist_mm in self.laser_rays:
            ray_col = "#ff4d4d" if dist_mm < 110.0 else "#39d353"
            self.phys_canvas.create_line(self.robot_px, self.robot_py, hx, hy, fill=ray_col, width=1, dash=(3, 2))
            self.phys_canvas.create_oval(hx-2.5, hy-2.5, hx+2.5, hy+2.5, fill=ray_col, outline="")

        # Diferansiyel Suruslu Robot Govdesi ve Tekerlekleri
        r_radius = cp * 0.28
        ang_rad = math.radians(self.robot_angle_deg)
        self.phys_canvas.create_oval(
            self.robot_px - r_radius, self.robot_py - r_radius,
            self.robot_px + r_radius, self.robot_py + r_radius,
            fill="#d2a8ff" if ecu.fsm_state == STATE_FAST_RUN_ASTAR else "#58a6ff",
            outline="#ffffff", width=2
        )
        # Yon oku (Burun)
        nx = self.robot_px + math.cos(ang_rad) * (r_radius * 1.15)
        ny = self.robot_py + math.sin(ang_rad) * (r_radius * 1.15)
        self.phys_canvas.create_line(self.robot_px, self.robot_py, nx, ny, fill="#ffffff", width=3)

        # ====================================================================
        # PANEL 2: MIKRODENETLEYICI RAM HARITASI (FLOOD-FILL + A* EN KISA YOL)
        # ====================================================================
        self.ecu_canvas.delete("all")
        shortest_centers = []

        for y in range(MAZE_SIZE):
            for x in range(MAZE_SIZE):
                x0, y0, x1, y1 = x * cp, y * cp, (x + 1) * cp, (y + 1) * cp
                kw = ecu.known_walls[y][x]
                fval = ecu.flood_map[y][x]
                visited = bool(kw & CELL_VISITED)
                on_short = bool(kw & CELL_ON_SHORTEST)

                if on_short:
                    bg_col = "#3b2e08"
                    shortest_centers.append(((x + 0.5) * cp, (y + 0.5) * cp))
                elif visited:
                    bg_col = "#13233a"
                else:
                    bg_col = "#090d16"

                self.ecu_canvas.create_rectangle(x0, y0, x1, y1, fill=bg_col, outline="#161f2c")

                # Flood-Fill Potansiyel Degeri
                txt_col = "#f2cc60" if on_short else ("#79c0ff" if visited else "#484f58")
                disp_val = str(fval) if fval < 999 else "∞"
                self.ecu_canvas.create_text((x + 0.5) * cp, (y + 0.5) * cp, text=disp_val, fill=txt_col, font=("Consolas", 9, "bold" if visited else "normal"))

                # Sadece Robotun Kesfettigi Duvarlar (Kirmizi/Turuncu)
                wall_col = "#ff7b72" if visited else "#30363d"
                w_width = 3 if visited else 1
                if kw & WALL_NORTH:
                    self.ecu_canvas.create_line(x0, y0, x1, y0, fill=wall_col, width=w_width)
                if kw & WALL_EAST:
                    self.ecu_canvas.create_line(x1, y0, x1, y1, fill=wall_col, width=w_width)
                if kw & WALL_SOUTH:
                    self.ecu_canvas.create_line(x0, y1, x1, y1, fill=wall_col, width=w_width)
                if kw & WALL_WEST:
                    self.ecu_canvas.create_line(x0, y0, x0, y1, fill=wall_col, width=w_width)

        # ECU Haritasinda Robotun Konumu
        rx0, ry0 = ecu.grid_x * cp + 6, ecu.grid_y * cp + 6
        rx1, ry1 = (ecu.grid_x + 1) * cp - 6, (ecu.grid_y + 1) * cp - 6
        self.ecu_canvas.create_oval(rx0, ry0, rx1, ry1, outline="#3fb950", width=2)

        # ====================================================================
        # PANEL 3: CANLI TELEMETRI & PID OSILOSKOP GRAFIGI
        # ====================================================================
        total_cells = MAZE_SIZE * MAZE_SIZE
        cov_pct = (ecu.explored_cells_count / total_cells) * 100.0
        s = ecu.sensors
        a = ecu.actuators
        heading_names = ["KUZEY (N)", "DOĞU (E)", "GÜNEY (S)", "BATI (W)"]

        telem_str = (
            f"--- [ MİKRODENETLEYİCİ (ECU) DURUMU ] ---\n"
            f"FSM Fazı       : {ecu.fsm_state} ({STATE_NAMES.get(ecu.fsm_state, '')[:24]})\n"
            f"Hücre Konumu   : X={ecu.grid_x:02d}, Y={ecu.grid_y:02d} | Yön: {heading_names[ecu.heading]}\n"
            f"Başlangıç/Hedef: ({ecu.start_x},{ecu.start_y}) -> ({ecu.goal_x},{ecu.goal_y})\n"
            f"Atılan Adım    : {ecu.step_count} hücre\n"
            f"Keşfedilen Alan: {ecu.explored_cells_count}/{total_cells} hücre (%{cov_pct:.1f})\n"
            f"Flood-Fill Döngü: {ecu.flood_fill_recalc_count} kez yeniden hesaplandı\n"
            f"A* Optimal Rota: {ecu.shortest_path_length if ecu.shortest_path_length > 0 else 'Hesaplanıyor...'} hücre\n\n"
            f"--- [ 5-IŞINLI ToF / LiDAR SENSÖRLERİ ] ---\n"
            f"Ön Mesafe (0°) : {s.dist_front_mm:6.1f} mm\n"
            f"Sol (-90°/-45°): {s.dist_left_mm:5.1f} mm / {s.dist_diag_left_mm:5.1f} mm\n"
            f"Sağ (+90°/+45°): {s.dist_right_mm:5.1f} mm / {s.dist_diag_right_mm:5.1f} mm\n\n"
            f"--- [ PID KORİDOR KONTROL & MOTOR PWM ] ---\n"
            f"PID Katsayıları: Kp={ecu.wall_pid.kp:.2f} Ki={ecu.wall_pid.ki:.2f} Kd={ecu.wall_pid.kd:.2f}\n"
            f"Yanal Hata e(t): {a.pid_error:+6.2f} mm\n"
            f"PID Çıktı u(t) : {a.pid_correction:+6.2f}\n"
            f"Sol / Sağ PWM  : %{a.pwm_left:5.1f}  |  %{a.pwm_right:5.1f}\n"
            f"Doğrusal Hız v : {a.linear_vel_mms:5.1f} mm/s"
        )
        self.telemetry_text.configure(text=telem_str)

        # PID Osiloskop Cizimi
        self.scope_canvas.delete("all")
        sw, sh = 365, 165
        mid_y = sh / 2
        self.scope_canvas.create_line(0, mid_y, sw, mid_y, fill="#30363d", dash=(2, 2))

        if len(self.pid_history) > 2:
            pts_err = []
            pts_pwml = []
            pts_pwmr = []
            for idx, (err, pl, pr) in enumerate(zip(self.pid_history, self.pwm_left_history, self.pwm_right_history)):
                px = (idx / 120.0) * sw
                py_err = max(8, min(sh - 8, mid_y - (err * 1.4)))
                py_l = max(8, min(sh - 8, sh - (pl / 100.0) * (sh - 20)))
                py_r = max(8, min(sh - 8, sh - (pr / 100.0) * (sh - 20)))
                pts_err.extend([px, py_err])
                pts_pwml.extend([px, py_l])
                pts_pwmr.extend([px, py_r])

            self.scope_canvas.create_line(*pts_pwml, fill="#2ea043", width=1)
            self.scope_canvas.create_line(*pts_pwmr, fill="#1f6feb", width=1)
            self.scope_canvas.create_line(*pts_err, fill="#ff7b72", width=2)

        self.scope_canvas.create_text(8, 10, anchor="nw", text="— Kırmızı: PID Yanal Hata e(t)  — Yeşil/Mavi: Sol/Sağ PWM", fill="#8b949e", font=("Consolas", 8))

        # Alt Banner
        banner_colors = {
            STATE_EXPLORING_TO_GOAL:  "#1f6feb",
            STATE_RETURNING_TO_START: "#8957e5",
            STATE_FAST_RUN_ASTAR:     "#d29922",
            STATE_MISSION_COMPLETE:   "#238636",
        }
        self.status_banner.configure(
            text=f"DURUM: {STATE_NAMES.get(ecu.fsm_state, '')}  |  Adım: {ecu.step_count}  |  A* En Kısa Yol: {ecu.shortest_path_length} Hücre",
            bg=banner_colors.get(ecu.fsm_state, "#1f6feb")
        )

    def _schedule_loop(self):
        if self.is_running:
            self._update_physics_and_ecu()
        self._draw_all()
        self.root.after(30, self._schedule_loop)


if __name__ == "__main__":
    # Headless/test modu kontrolu (--self-test parametresi ile otomatik dogrulama)
    if "--self-test" in sys.argv:
        bridge = EmbeddedFirmwareBridge()
        maze = generate_physical_maze(MAZE_SIZE, seed=42)
        bridge.init_firmware(0, MAZE_SIZE - 1, MAZE_SIZE - 1, 0)
        max_steps = 1500
        for _ in range(max_steps):
            ecu = bridge.ecu
            if ecu.fsm_state == STATE_MISSION_COMPLETE:
                break
            cell_w = maze[ecu.grid_y][ecu.grid_x]
            h = ecu.heading
            wf = bool(cell_w & (1 << h))
            wr = bool(cell_w & (1 << ((h + 1) % 4)))
            wl = bool(cell_w & (1 << ((h + 3) % 4)))
            bridge.step_decision_cycle(wf, wl, wr)
        ecu = bridge.ecu
        print(f"[SELF-TEST OK] Engine: {bridge.mode_label}")
        print(f"[SELF-TEST OK] Final FSM State: {STATE_NAMES[ecu.fsm_state]}")
        print(f"[SELF-TEST OK] Total Steps: {ecu.step_count}, Explored Cells: {ecu.explored_cells_count}/{MAZE_SIZE*MAZE_SIZE}, A* Shortest Path: {ecu.shortest_path_length} cells")
        sys.exit(0 if ecu.fsm_state == STATE_MISSION_COMPLETE else 1)

    root = tk.Tk()
    app = MazeRobotSimulatorApp(root)
    root.mainloop()
