/**
 * @file    robot_firmware.h
 * @brief   Autonomous Maze-Solving Robot Embedded Firmware Header (HAL + Navigation + PID)
 * @details Designed in compliance with Embedded C best practices (No dynamic heap allocation,
 *          deterministic execution, fixed-width integers, hardware abstraction layer).
 *          Target Architecture: ARM Cortex-M (STM32) / SIL (Software-in-the-Loop) Simulation.
 */

#ifndef ROBOT_FIRMWARE_H
#define ROBOT_FIRMWARE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef _WIN32
  #define EXPORT_API __declspec(dllexport)
#else
  #define EXPORT_API
#endif

/* ============================================================================
 * 1. SABITLER VE LABIRENT KONFIGURASYONU (STATIC MEMORY ALLOCATION)
 * ============================================================================ */
#define MAZE_SIZE           12      /* 12x12 Hucreli Labirent */
#define MAX_QUEUE_SIZE      256     /* Flood-Fill / BFS Halka Kuyruk Boyutu */
#define CELL_SIZE_MM        180.0f  /* Standart Micromouse Hucre Boyutu (180 mm) */

/* Yon Bit Maskeleri (4-Bit Wall Encoding) */
#define DIR_NORTH           0
#define DIR_EAST            1
#define DIR_SOUTH           2
#define DIR_WEST            3

#define WALL_NORTH          (1U << DIR_NORTH) /* 0x01 (0001) */
#define WALL_EAST           (1U << DIR_EAST)  /* 0x02 (0010) */
#define WALL_SOUTH          (1U << DIR_SOUTH) /* 0x04 (0100) */
#define WALL_WEST           (1U << DIR_WEST)  /* 0x08 (1000) */
#define CELL_VISITED        (1U << 4)         /* 0x10 (10000) - Kesfedildi bayragi */
#define CELL_ON_SHORTEST    (1U << 5)         /* 0x20 - En kisa yol bayragi */

/* ============================================================================
 * 2. SONLU DURUM MAKINESI (FINITE STATE MACHINE - FSM)
 * ============================================================================ */
typedef enum {
    STATE_IDLE = 0,
    STATE_EXPLORING_TO_GOAL,    /* 1. Asama: Flood-Fill + Sensorlerle Hedefi Bulma */
    STATE_RETURNING_TO_START,   /* 2. Asama: Alternatif yollari kesfederek Baslangica Donus */
    STATE_FAST_RUN_ASTAR,       /* 3. Asama: A* / Flood-Fill En Kisa Yoldan Yuksek Hizli Kosu */
    STATE_MISSION_COMPLETE      /* Gorev Tamamlandi */
} RobotState_t;

/* ============================================================================
 * 3. DONANIM SOYUTLAMA KATMANI (HAL) & TELEMETRI YAPILARI
 * ============================================================================ */

/**
 * @brief Sanal veya Fiziksel Time-of-Flight (ToF / LiDAR) Mesafe Sensor Verileri
 */
typedef struct {
    float dist_front_mm;        /* On ToF/LiDAR sensoru (mm) */
    float dist_left_mm;         /* Sol 90 derece sensoru (mm) */
    float dist_right_mm;        /* Sag 90 derece sensoru (mm) */
    float dist_diag_left_mm;    /* Sol 45 derece capraz sensoru (mm) */
    float dist_diag_right_mm;   /* Sag 45 derece capraz sensoru (mm) */
    float gyro_yaw_deg;         /* IMU / Enkoder Oryantasyon Acisi (Derece) */
} HAL_Sensors_t;

/**
 * @brief Diferansiyel Surus Motor Kontrol Ciktisi (PWM & Kinematik)
 */
typedef struct {
    float pwm_left;             /* Sol Tekerlek PWM (-100.0 .. +100.0 %) */
    float pwm_right;            /* Sag Tekerlek PWM (-100.0 .. +100.0 %) */
    float linear_vel_mms;       /* Dogrusal Hiz v (mm/s) */
    float angular_vel_degs;     /* Acisal Hiz w (deg/s) */
    float pid_error;            /* Anlik PID Yanal/Acisal Hata */
    float pid_correction;       /* PID Kontrolcu Duzeltme Sinyali (u(t)) */
} HAL_Actuators_t;

/**
 * @brief PID Kontrolcu Durum Yapisi
 */
typedef struct {
    float kp;                   /* Oransal Kazanc (Proportional) */
    float ki;                   /* Integral Kazanci (Integral) */
    float kd;                   /* Turevsel Kazanc (Derivative) */
    float integral_sum;         /* Integral Birikimi (Anti-windup sinirli) */
    float prev_error;           /* Bir onceki periyot hatasi e(k-1) */
    float output_limit;         /* Maksimum duzeltme sinyali siniri */
} PID_Controller_t;

/**
 * @brief Robotun Mikrodenetleyici RAM'indeki (ECU) Tam Durum Bellegi
 */
typedef struct {
    /* Konum ve Durum */
    int32_t grid_x;
    int32_t grid_y;
    int32_t heading;            /* 0: Kuzey, 1: Dogu, 2: Guney, 3: Bati */
    int32_t start_x;
    int32_t start_y;
    int32_t goal_x;
    int32_t goal_y;
    RobotState_t fsm_state;

    /* Gomulu Hafiza Haritalari (Robotun kendi kesfettigi dunya) */
    uint8_t  known_walls[MAZE_SIZE][MAZE_SIZE];   /* Bitmask: Duvarlar ve Ziyaret */
    uint16_t flood_map[MAZE_SIZE][MAZE_SIZE];     /* Flood-Fill Potansiyel Degerleri */
    uint16_t astar_g_cost[MAZE_SIZE][MAZE_SIZE];  /* A* Gercek Maliyet g(n) */
    uint16_t astar_f_cost[MAZE_SIZE][MAZE_SIZE];  /* A* Toplam Maliyet f(n) = g(n) + h(n) */

    /* Telemetri ve Performans Sayaclari */
    uint32_t step_count;
    uint32_t explored_cells_count;
    uint32_t shortest_path_length;
    uint32_t flood_fill_recalc_count;

    /* Alt Katmanlar */
    PID_Controller_t wall_pid;
    HAL_Sensors_t    sensors;
    HAL_Actuators_t  actuators;
} RobotECU_t;

/* ============================================================================
 * 4. DISA AKTARILAN GOMULU API FONKSIYONLARI
 * ============================================================================ */
EXPORT_API void Firmware_Init(RobotECU_t* ecu, int32_t start_x, int32_t start_y, int32_t goal_x, int32_t goal_y);
EXPORT_API void Firmware_UpdateWallsFromSensors(RobotECU_t* ecu, bool wall_front, bool wall_left, bool wall_right);
EXPORT_API void Firmware_RunFloodFill(RobotECU_t* ecu, int32_t target_x, int32_t target_y);
EXPORT_API void Firmware_ComputeAStarShortestPath(RobotECU_t* ecu);
EXPORT_API int32_t Firmware_DecideNextHeading(RobotECU_t* ecu);
EXPORT_API float Firmware_ComputePID(PID_Controller_t* pid, float error, float dt);
EXPORT_API void Firmware_StepDecisionCycle(RobotECU_t* ecu, bool wall_front, bool wall_left, bool wall_right);

#endif /* ROBOT_FIRMWARE_H */
