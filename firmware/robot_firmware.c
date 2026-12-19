/**
 * @file    robot_firmware.c
 * @brief   Autonomous Maze-Solving Robot Embedded C Firmware Implementation
 * @details Implements:
 *          1. Dynamic Flood-Fill (Wavefront Propagation) with Ring-Buffer Queue (No Heap/Malloc)
 *          2. A* (A-Star) Manhattan Heuristic Shortest Path Solver
 *          3. Discrete PID Wall-Centering & Heading Controller with Anti-Windup
 *          4. Multi-Stage Finite State Machine (Explore -> Return -> High-Speed A* Sprint)
 */

#include "robot_firmware.h"

/* Yon Vektorleri: Kuzey(0, -1), Dogu(+1, 0), Guney(0, +1), Bati(-1, 0) */
static const int32_t DX[4] = { 0,  1,  0, -1 };
static const int32_t DY[4] = {-1,  0,  1,  0 };
static const uint8_t OPPOSITE_WALL[4] = { WALL_SOUTH, WALL_WEST, WALL_NORTH, WALL_EAST };

/* Statik Halka Kuyruk (Ring Buffer) Yapisi - Gomulu sistemlerde malloc yerine kullanilir */
typedef struct {
    int8_t x[MAX_QUEUE_SIZE];
    int8_t y[MAX_QUEUE_SIZE];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
} StaticQueue_t;

static void Queue_Init(StaticQueue_t* q) {
    q->head = 0;
    q->tail = 0;
    q->count = 0;
}

static void Queue_Push(StaticQueue_t* q, int8_t x, int8_t y) {
    if (q->count < MAX_QUEUE_SIZE) {
        q->x[q->tail] = x;
        q->y[q->tail] = y;
        q->tail = (uint16_t)((q->tail + 1U) % MAX_QUEUE_SIZE);
        q->count++;
    }
}

static bool Queue_Pop(StaticQueue_t* q, int8_t* x, int8_t* y) {
    if (q->count == 0U) {
        return false;
    }
    *x = q->x[q->head];
    *y = q->y[q->head];
    q->head = (uint16_t)((q->head + 1U) % MAX_QUEUE_SIZE);
    q->count--;
    return true;
}

static int32_t AbsInt(int32_t v) {
    return (v < 0) ? -v : v;
}

/**
 * @brief Mikrodenetleyici RAM'ini, PID katsayilarini ve sinir duvarlarini baslatir
 */
EXPORT_API void Firmware_Init(RobotECU_t* ecu, int32_t start_x, int32_t start_y, int32_t goal_x, int32_t goal_y) {
    int32_t x, y;
    ecu->grid_x = start_x;
    ecu->grid_y = start_y;
    ecu->heading = DIR_NORTH;
    ecu->start_x = start_x;
    ecu->start_y = start_y;
    ecu->goal_x = goal_x;
    ecu->goal_y = goal_y;
    ecu->fsm_state = STATE_EXPLORING_TO_GOAL;

    ecu->step_count = 0U;
    ecu->explored_cells_count = 1U;
    ecu->shortest_path_length = 0U;
    ecu->flood_fill_recalc_count = 0U;

    /* PID Katsayilari (Ziegler-Nichols / Gomulu Koridor Ortalama Ayari) */
    ecu->wall_pid.kp = 1.85f;
    ecu->wall_pid.ki = 0.08f;
    ecu->wall_pid.kd = 0.65f;
    ecu->wall_pid.integral_sum = 0.0f;
    ecu->wall_pid.prev_error = 0.0f;
    ecu->wall_pid.output_limit = 45.0f;

    /* Labirent Hafizasini Sifirla ve Sadece Dis Cerceve Duvarlarini Yukle */
    for (y = 0; y < MAZE_SIZE; y++) {
        for (x = 0; x < MAZE_SIZE; x++) {
            uint8_t boundary = 0U;
            if (y == 0)             boundary |= WALL_NORTH;
            if (x == MAZE_SIZE - 1) boundary |= WALL_EAST;
            if (y == MAZE_SIZE - 1) boundary |= WALL_SOUTH;
            if (x == 0)             boundary |= WALL_WEST;
            ecu->known_walls[y][x] = boundary;
            ecu->flood_map[y][x] = 999U;
            ecu->astar_g_cost[y][x] = 999U;
            ecu->astar_f_cost[y][x] = 999U;
        }
    }

    ecu->known_walls[start_y][start_x] |= CELL_VISITED;
    Firmware_RunFloodFill(ecu, ecu->goal_x, ecu->goal_y);
}

/**
 * @brief ToF / IR / LiDAR Sensorlerinden gelen duvar bilgisini bitmask olarak RAM'e isler.
 *        Simetri kurali geregi komsu hucrenin karsi duvarini da otomatik gunceller.
 */
EXPORT_API void Firmware_UpdateWallsFromSensors(RobotECU_t* ecu, bool wall_front, bool wall_left, bool wall_right) {
    int32_t x = ecu->grid_x;
    int32_t y = ecu->grid_y;
    int32_t h = ecu->heading;

    int32_t dir_front = h;
    int32_t dir_right = (h + 1) % 4;
    int32_t dir_left  = (h + 3) % 4;

    bool readings[3] = { wall_front, wall_right, wall_left };
    int32_t dirs[3]  = { dir_front,  dir_right,  dir_left  };
    int32_t i;

    if ((ecu->known_walls[y][x] & CELL_VISITED) == 0U) {
        ecu->known_walls[y][x] |= CELL_VISITED;
        ecu->explored_cells_count++;
    }

    for (i = 0; i < 3; i++) {
        if (readings[i]) {
            int32_t d = dirs[i];
            int32_t nx = x + DX[d];
            int32_t ny = y + DY[d];

            ecu->known_walls[y][x] |= (uint8_t)(1U << d);
            if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
                ecu->known_walls[ny][nx] |= OPPOSITE_WALL[d];
            }
        }
    }
}

/**
 * @brief Flood-Fill (Su Baskini) Dalga Yayilim Algoritmasi
 *        Hedef (target_x, target_y) noktasina 0 degeri verir ve tum erisilebilir
 *        komsulara dalga dalga potansiyel enerji (uzaklik) yayar.
 */
EXPORT_API void Firmware_RunFloodFill(RobotECU_t* ecu, int32_t target_x, int32_t target_y) {
    StaticQueue_t queue;
    int32_t x, y, d;
    int8_t cx, cy;

    Queue_Init(&queue);
    for (y = 0; y < MAZE_SIZE; y++) {
        for (x = 0; x < MAZE_SIZE; x++) {
            ecu->flood_map[y][x] = 999U;
        }
    }

    ecu->flood_map[target_y][target_x] = 0U;
    Queue_Push(&queue, (int8_t)target_x, (int8_t)target_y);
    ecu->flood_fill_recalc_count++;

    while (Queue_Pop(&queue, &cx, &cy)) {
        uint16_t current_dist = ecu->flood_map[cy][cx];
        uint8_t walls = ecu->known_walls[cy][cx];

        for (d = 0; d < 4; d++) {
            /* Bu yonde kesfedilmis bir duvar yoksa komsuya dalga yay */
            if ((walls & (1U << d)) == 0U) {
                int32_t nx = (int32_t)cx + DX[d];
                int32_t ny = (int32_t)cy + DY[d];
                if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
                    if (ecu->flood_map[ny][nx] > current_dist + 1U) {
                        ecu->flood_map[ny][nx] = (uint16_t)(current_dist + 1U);
                        Queue_Push(&queue, (int8_t)nx, (int8_t)ny);
                    }
                }
            }
        }
    }
}

/**
 * @brief A* (A-Star) En Kisa Yol Algoritmasi (f(n) = g(n) + h(n))
 *        Kesfedilen harita uzerinde Baslangic ile Hedef arasindaki en optimal
 *        rotayi cikarir ve CELL_ON_SHORTEST bayragi ile isaretler.
 */
EXPORT_API void Firmware_ComputeAStarShortestPath(RobotECU_t* ecu) {
    uint8_t closed_set[MAZE_SIZE][MAZE_SIZE];
    uint8_t open_set[MAZE_SIZE][MAZE_SIZE];
    int8_t parent_dir[MAZE_SIZE][MAZE_SIZE];
    int32_t x, y, d;

    for (y = 0; y < MAZE_SIZE; y++) {
        for (x = 0; x < MAZE_SIZE; x++) {
            closed_set[y][x] = 0U;
            open_set[y][x] = 0U;
            parent_dir[y][x] = -1;
            ecu->astar_g_cost[y][x] = 999U;
            ecu->astar_f_cost[y][x] = 999U;
            ecu->known_walls[y][x] &= (uint8_t)(~CELL_ON_SHORTEST);
        }
    }

    ecu->astar_g_cost[ecu->start_y][ecu->start_x] = 0U;
    ecu->astar_f_cost[ecu->start_y][ecu->start_x] =
        (uint16_t)(AbsInt(ecu->goal_x - ecu->start_x) + AbsInt(ecu->goal_y - ecu->start_y));
    open_set[ecu->start_y][ecu->start_x] = 1U;

    while (true) {
        int32_t best_x = -1, best_y = -1;
        uint16_t min_f = 999U;

        for (y = 0; y < MAZE_SIZE; y++) {
            for (x = 0; x < MAZE_SIZE; x++) {
                if (open_set[y][x] && !closed_set[y][x] && ecu->astar_f_cost[y][x] < min_f) {
                    min_f = ecu->astar_f_cost[y][x];
                    best_x = x;
                    best_y = y;
                }
            }
        }

        if (best_x == -1 || (best_x == ecu->goal_x && best_y == ecu->goal_y)) {
            break;
        }

        open_set[best_y][best_x] = 0U;
        closed_set[best_y][best_x] = 1U;

        for (d = 0; d < 4; d++) {
            if ((ecu->known_walls[best_y][best_x] & (1U << d)) == 0U) {
                int32_t nx = best_x + DX[d];
                int32_t ny = best_y + DY[d];
                if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE && !closed_set[ny][nx]) {
                    uint16_t tentative_g = (uint16_t)(ecu->astar_g_cost[best_y][best_x] + 1U);
                    if (tentative_g < ecu->astar_g_cost[ny][nx]) {
                        uint16_t h_cost = (uint16_t)(AbsInt(ecu->goal_x - nx) + AbsInt(ecu->goal_y - ny));
                        parent_dir[ny][nx] = (int8_t)d;
                        ecu->astar_g_cost[ny][nx] = tentative_g;
                        ecu->astar_f_cost[ny][nx] = (uint16_t)(tentative_g + h_cost);
                        open_set[ny][nx] = 1U;
                    }
                }
            }
        }
    }

    /* Geri Izleme (Backtracking) ile En Kisa Yolu Isaretle */
    {
        int32_t cx = ecu->goal_x;
        int32_t cy = ecu->goal_y;
        uint32_t length = 0U;
        ecu->known_walls[cy][cx] |= CELL_ON_SHORTEST;

        while (!(cx == ecu->start_x && cy == ecu->start_y) && length < (MAZE_SIZE * MAZE_SIZE)) {
            int8_t pdir = parent_dir[cy][cx];
            if (pdir < 0) break;
            cx -= DX[(int32_t)pdir];
            cy -= DY[(int32_t)pdir];
            ecu->known_walls[cy][cx] |= CELL_ON_SHORTEST;
            length++;
        }
        ecu->shortest_path_length = length;
    }
}

/**
 * @brief Mevcut hucreden hangi yone gidilecegine karar verir.
 *        Flood-Fill gradyan inisi (en dusuk potansiyelli komsu) kullanir;
 *        esitlik durumunda duz gitmeyi (donus maliyeti olmamasi icin) tercih eder.
 */
EXPORT_API int32_t Firmware_DecideNextHeading(RobotECU_t* ecu) {
    int32_t x = ecu->grid_x;
    int32_t y = ecu->grid_y;
    uint8_t walls = ecu->known_walls[y][x];
    int32_t best_dir = ecu->heading;
    uint16_t best_val = 9999U;
    int32_t i;

    /* Oncelik sirasi: Duz, Sag, Sol, Geri */
    int32_t priority_dirs[4];
    priority_dirs[0] = ecu->heading;
    priority_dirs[1] = (ecu->heading + 1) % 4;
    priority_dirs[2] = (ecu->heading + 3) % 4;
    priority_dirs[3] = (ecu->heading + 2) % 4;

    for (i = 0; i < 4; i++) {
        int32_t d = priority_dirs[i];
        if ((walls & (1U << d)) == 0U) {
            int32_t nx = x + DX[d];
            int32_t ny = y + DY[d];
            if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
                uint16_t val = ecu->flood_map[ny][nx];
                if (val < best_val) {
                    best_val = val;
                    best_dir = d;
                }
            }
        }
    }
    return best_dir;
}

/**
 * @brief Ayrik Zamanli (Discrete-Time) PID Kontrolcu Hesaplamasi
 *        u(t) = Kp*e(t) + Ki*\int e(t)dt + Kd*(de(t)/dt)
 */
EXPORT_API float Firmware_ComputePID(PID_Controller_t* pid, float error, float dt) {
    float derivative, output;
    if (dt <= 0.0001f) dt = 0.01f;

    pid->integral_sum += error * dt;
    /* Integral Anti-Windup Sinirlamasi */
    if (pid->integral_sum > 25.0f)  pid->integral_sum = 25.0f;
    if (pid->integral_sum < -25.0f) pid->integral_sum = -25.0f;

    derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;

    output = (pid->kp * error) + (pid->ki * pid->integral_sum) + (pid->kd * derivative);
    if (output > pid->output_limit)  output = pid->output_limit;
    if (output < -pid->output_limit) output = -pid->output_limit;

    return output;
}

/**
 * @brief Her Hucre Merkezinde Calisan Gomulu Karar Dongusu (FSM + Flood-Fill + A*)
 */
EXPORT_API void Firmware_StepDecisionCycle(RobotECU_t* ecu, bool wall_front, bool wall_left, bool wall_right) {
    int32_t next_dir;

    if (ecu->fsm_state == STATE_MISSION_COMPLETE) {
        return;
    }

    /* 1. Sensorlerden Duvarlari Oku ve Harita Bellegini Guncelle */
    Firmware_UpdateWallsFromSensors(ecu, wall_front, wall_left, wall_right);

    /* 2. FSM Durumuna Gore Hedef Kontrolu ve Flood-Fill Yenileme */
    if (ecu->fsm_state == STATE_EXPLORING_TO_GOAL) {
        if (ecu->grid_x == ecu->goal_x && ecu->grid_y == ecu->goal_y) {
            /* Hedefe ulasildi! Simdi A* hesapla ve Baslangica donus fazina gec */
            Firmware_ComputeAStarShortestPath(ecu);
            ecu->fsm_state = STATE_RETURNING_TO_START;
            Firmware_RunFloodFill(ecu, ecu->start_x, ecu->start_y);
        } else {
            Firmware_RunFloodFill(ecu, ecu->goal_x, ecu->goal_y);
        }
    } else if (ecu->fsm_state == STATE_RETURNING_TO_START) {
        if (ecu->grid_x == ecu->start_x && ecu->grid_y == ecu->start_y) {
            /* Baslangica donuldu! Simdi kesfedilmis en kisa yoldan Yuksek Hizli A* Sprint! */
            Firmware_ComputeAStarShortestPath(ecu);
            ecu->fsm_state = STATE_FAST_RUN_ASTAR;
            Firmware_RunFloodFill(ecu, ecu->goal_x, ecu->goal_y);
        } else {
            Firmware_RunFloodFill(ecu, ecu->start_x, ecu->start_y);
        }
    } else if (ecu->fsm_state == STATE_FAST_RUN_ASTAR) {
        if (ecu->grid_x == ecu->goal_x && ecu->grid_y == ecu->goal_y) {
            Firmware_ComputeAStarShortestPath(ecu);
            ecu->fsm_state = STATE_MISSION_COMPLETE;
            return;
        }
        Firmware_RunFloodFill(ecu, ecu->goal_x, ecu->goal_y);
    }

    /* 3. Bir Sonraki Hucreye Karar Ver ve Ilerle */
    next_dir = Firmware_DecideNextHeading(ecu);
    ecu->heading = next_dir;
    ecu->grid_x += DX[next_dir];
    ecu->grid_y += DY[next_dir];
    ecu->step_count++;

    /* Son adimda hedefe vardiysa durumu aninda guncelle */
    if (ecu->fsm_state == STATE_FAST_RUN_ASTAR &&
        ecu->grid_x == ecu->goal_x && ecu->grid_y == ecu->goal_y) {
        Firmware_ComputeAStarShortestPath(ecu);
        ecu->fsm_state = STATE_MISSION_COMPLETE;
    }
}
