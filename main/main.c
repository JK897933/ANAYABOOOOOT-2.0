#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hal/usb_serial_jtag_ll.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"
#include <fcntl.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static const char *TAG = "ROBOT_3GDL_GATO_S3";

// ==============================================================================
// 0. SALIDA SERIAL DUAL ULTRA-CONFIABLE (UART0 + USB SERIAL/JTAG NATIVO COM12)
// ==============================================================================
static void serial_send_raw(const char *buf, size_t len) {
  if (!buf || len == 0)
    return;
  // Salida estándar stdout VFS: ESP-IDF enruta limpiamente a UART0 y al
  // USB Serial/JTAG nativo secundario (COM12) sin corromper ni duplicar el FIFO.
  fwrite(buf, 1, len, stdout);
  fflush(stdout);
}

static void serial_printf(const char *fmt, ...) {
  char s_buf[256];
  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(s_buf, sizeof(s_buf), fmt, args);
  va_end(args);
  if (len > 0) {
    if ((size_t)len > sizeof(s_buf) - 1)
      len = sizeof(s_buf) - 1;
    serial_send_raw(s_buf, (size_t)len);
  }
}
#define printf serial_printf

// ==============================================================================
// 1. CONFIGURACIÓN DE 3 BUSES I2C DEDICADOS E INDEPENDIENTES (ESP32-S3)
//    ➔ 3 ENCODERS AS5600 12-BIT (SIN MULTIPLEXOR)
// ==============================================================================
// Encoder 1 (Motor 1 - Base / Yaw / Eje 1)
#define ENC1_SDA_IO GPIO_NUM_1
#define ENC1_SCL_IO GPIO_NUM_2

// Encoder 2 (Motor 2 - Hombro / Shoulder / Eje 2)
#define ENC2_SDA_IO GPIO_NUM_8
#define ENC2_SCL_IO GPIO_NUM_9

// Encoder 3 (Motor 3 - Codo / Elbow / Eje 3)
#define ENC3_SDA_IO GPIO_NUM_10
#define ENC3_SCL_IO GPIO_NUM_11

// Dirección I2C fija del sensor AS5600
#define AS5600_I2C_ADDR 0x36

// Registros de lectura del sensor magnético AS5600
#define AS5600_REG_STATUS 0x0B
#define AS5600_REG_RAW_ANGLE 0x0C // 0x0C (MSB), 0x0D (LSB)
#define AS5600_REG_ANGLE 0x0E     // 0x0E (MSB), 0x0F (LSB)
#define AS5600_REG_AGC 0x1A       // Automatic Gain Control (0-255)
#define AS5600_REG_MAGNITUDE 0x1B // 0x1B (MSB), 0x1C (LSB)

// Máscaras de Estado del Imán (Registro 0x0B STATUS)
#define AS5600_STATUS_MD_BIT (1 << 5) // Magnet Detected (Óptimo)
#define AS5600_STATUS_ML_BIT (1 << 4) // Magnet Low (Débil / Lejos)
#define AS5600_STATUS_MH_BIT (1 << 3) // Magnet High (Saturado / Muy Cerca)

#define NUM_MOTORS 3
#define NUM_AXES NUM_MOTORS
#define NUM_CELLS 9

// ==============================================================================
// 2. CONFIGURACIÓN DE PINES Y TIMERS DE LOS 3 DRIVERS TB6600 (ESP32-S3)
//    ➔ MODO CÁTODO COMÚN (PUL-, DIR-, ENA- A GND ESP32-S3)
// ==============================================================================
// Motor 1 (M1 - Base)
#define M1_PIN_PUL GPIO_NUM_4
#define M1_PIN_DIR GPIO_NUM_5
#define M1_PIN_ENA GPIO_NUM_6

// Motor 2 (M2 - Hombro)
#define M2_PIN_PUL GPIO_NUM_15
#define M2_PIN_DIR GPIO_NUM_16
#define M2_PIN_ENA GPIO_NUM_17

// Motor 3 (M3 - Codo)
#define M3_PIN_PUL GPIO_NUM_12
#define M3_PIN_DIR GPIO_NUM_13
#define M3_PIN_ENA GPIO_NUM_14

// Efector Final: Pinza con Servo SG90 (PWM 50 Hz por LEDC en GPIO 7)
#define PIN_TOOL_GRIPPER GPIO_NUM_7
#define SERVO_LEDC_TIMER LEDC_TIMER_0
#define SERVO_LEDC_MODE LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_CHANNEL LEDC_CHANNEL_0
#define SERVO_LEDC_RES LEDC_TIMER_14_BIT
#define SERVO_FREQ_HZ 50
#define SERVO_ANGLE_OPEN_DEG 30.0f
#define SERVO_ANGLE_CLOSE_DEG 0.0f

// Switches de Límite para Homing (Activos en BAJO con Pull-Up interno a GND)
#define SW_HOME_M1_IO GPIO_NUM_18
#define SW_HOME_M2_IO GPIO_NUM_21
#define SW_HOME_M3_IO GPIO_NUM_38

// Configuración de micropasos de los drivers TB6600:
// 4 Micropasos (800 pulsos/rev) -> SW1=ON, SW2=OFF, SW3=OFF
// Corriente nominal 1.5A RMS / 1.7A Pico -> SW4=ON, SW5=ON, SW6=OFF
#define STEPPER_MICROSTEPS_PER_REV 800.0f

// ==============================================================================
// 3. PERSISTENCIA EN MEMORIA FLASH NVS (CALIBRACIÓN Y POSICIONES)
// ==============================================================================
#define NVS_NAMESPACE "as5600_cfg"
#define NVS_KEY_ZERO_PREFIX "zero_off_" // zero_off_1, zero_off_2, zero_off_3
#define NVS_KEY_POS_PREFIX "pos_m"      // pos_m1_1..5, etc.
#define MAX_PRESET_SLOTS 5

// ==============================================================================
// 4. ESTRUCTURAS DE DATOS Y VARIABLES GLOBALES (CINEMÁTICA REDUCTOR 31:1)
// ==============================================================================
#define GEAR_RATIO_CYCLOIDAL                                                   \
  31.0f // 31 vueltas de motor NEMA 17 = 1 vuelta de articulación (360°)

typedef struct {
  uint16_t raw_angle;        // 0 a 4095 (12 bits del AS5600)
  float raw_deg;             // 0.00° a 359.91° en rotor del motor NEMA 17
  float angle_deg;           // Ángulo en eje de motor
  int32_t full_turns;        // Vueltas completas de motor NEMA 17 acumuladas
  float multiturn_total_deg; // Grados totales acumulados del motor (turns * 360
                             // + raw)
  float joint_angle_deg; // Ángulo de salida del reductor 31:1 normalizado (0 a
                         // 360°)
  float calibrated_deg;  // Ángulo continuo del reductor con offset de cero
                         // aplicado
  float motor_turns_count; // Contador de vueltas del motor NEMA 17 (0.0 a 31.0)
  uint8_t status_reg;      // Registro STATUS (0x0B)
  bool magnet_detected;    // MD
  bool magnet_too_weak;    // ML
  bool magnet_too_strong;  // MH
  uint8_t agc;             // Ganancia AGC (0 - 255)
  uint16_t magnitude;      // Magnitud CORDIC
  bool valid;              // Comunicación I2C exitosa
} as5600_reading_t;

typedef enum {
  MOTOR_STATE_DISABLED = 0,
  MOTOR_STATE_IN_POSITION,
  MOTOR_STATE_MOVING_CW,
  MOTOR_STATE_MOVING_CCW,
  MOTOR_STATE_BRAKING
} motor_state_t;

typedef struct {
  float j1;
  float j2;
  float j3;
} robot_pose_t;

// Variables de Calibración y Control (Eje de salida del Reductor 31:1)
static float g_gear_ratio[NUM_MOTORS] = {
    GEAR_RATIO_CYCLOIDAL, GEAR_RATIO_CYCLOIDAL, GEAR_RATIO_CYCLOIDAL};
static float g_zero_offset_deg[NUM_MOTORS] = {0.0f, 0.0f, 0.0f};
static float g_zero_raw_deg[NUM_MOTORS] = {0.0f, 0.0f, 0.0f};
static float g_target_deg[NUM_MOTORS] = {0.0f, 0.0f, 0.0f};
static bool g_motor_enabled[NUM_MOTORS] = {
    false, false, false}; // Inicio seguro: motores sin torque al arrancar
static float g_saved_slots[NUM_MOTORS][MAX_PRESET_SLOTS] = {
    {0.0f, 45.0f, 90.0f, 180.0f, 270.0f},
    {0.0f, 45.0f, 90.0f, 180.0f, 270.0f},
    {0.0f, 45.0f, 90.0f, 180.0f, 270.0f}};

// Parámetros de Rampas Trapezoidales para Control en Lazo Abierto (100 Hz)
static float g_max_speed_hz = 2600.0f;
static float g_min_speed_hz = 35.0f;
static float g_accel_hz_per_sec = 2600.0f;

// Límites angulares de seguridad configurables (salida del reductor en grados)
// Límites del robot:
// M1 (Base):   [-180.0°, +180.0°] (Giro completo 360°)
// M2 (Hombro): [-90.0°,  +95.0°]
// M3 (Codo):   [-90.0°, +100.0°]
static float g_limit_min_deg[NUM_MOTORS] = {-360.0f, -360.0f, -360.0f};
static float g_limit_max_deg[NUM_MOTORS] = {360.0f, 360.0f, 360.0f};

// Telemetría y Estado Compartido
static as5600_reading_t g_last_reading[NUM_MOTORS] = {0};
static motor_state_t g_motor_state[NUM_MOTORS] = {
    MOTOR_STATE_DISABLED, MOTOR_STATE_DISABLED, MOTOR_STATE_DISABLED};
static int32_t g_current_speed_hz[NUM_MOTORS] = {0, 0, 0};
static float g_current_error[NUM_MOTORS] = {0.0f, 0.0f, 0.0f};
static bool g_gripper_active = false;
static SemaphoreHandle_t g_data_mutex = NULL;

// ==============================================================================
// 4b. CONTROL EN LAZO ABIERTO POR MICROPASOS (GPTimer 40 kHz) + HOMING CON
// SWITCHES
// ------------------------------------------------------------------------------
// Los encoders AS5600 se leen únicamente para telemetría/información (no PID).
// La posición de cada eje se controla por conteo exacto de micropasos (DDS).
// ==============================================================================
#define OL_TICK_HZ 40000
#define OL_MAX_STEP_HZ 3000
#define OL_CTRL_PERIOD_MS 10

typedef struct {
  volatile int32_t pos;       // Posición actual en micropasos (0 = Home)
  volatile int32_t target;    // Objetivo en micropasos
  volatile uint32_t speed_hz; // Velocidad comandada
  volatile int run_dir;       // 1 = positivo (CW), 0 = negativo (CCW)
  volatile bool zero_req;     // Solicitud de establecer 0 en ISR
  uint32_t phase;
  uint8_t pulse_high;
  uint8_t dir_settle;
  int dir_level;
} ol_axis_t;

static ol_axis_t g_ol_axis[NUM_MOTORS] = {{.run_dir = 1, .dir_level = -1},
                                          {.run_dir = 1, .dir_level = -1},
                                          {.run_dir = 1, .dir_level = -1}};
static gptimer_handle_t g_ol_timer = NULL;
static const gpio_num_t g_ol_pul_pins[NUM_MOTORS] = {M1_PIN_PUL, M2_PIN_PUL,
                                                     M3_PIN_PUL};
static const gpio_num_t g_ol_dir_pins[NUM_MOTORS] = {M1_PIN_DIR, M2_PIN_DIR,
                                                     M3_PIN_DIR};
// Inversión de polaridad física de DIR (1 = invertir pin DIR respecto a sentido lógico):
// M1: 1, M2: 0, M3: 1 -> M2 y M3 van juntos hacia atrás en run_dir=1 (hacia switches Home)
static const int g_ol_dir_invert[NUM_MOTORS] = {1, 0, 1};
static const gpio_num_t g_home_sw_pins[NUM_MOTORS] = {
    SW_HOME_M1_IO, SW_HOME_M2_IO, SW_HOME_M3_IO};
static volatile bool g_homing_active = false;
static volatile bool g_homing_abort = false;
static volatile uint16_t g_sw_low_cnt[NUM_MOTORS] = {0, 0, 0};
static volatile bool g_sw_debounced[NUM_MOTORS] = {false, false, false};

static inline float ol_steps_per_deg(int i) {
  float ratio = (i >= 0 && i < NUM_MOTORS && g_gear_ratio[i] > 0.001f)
                    ? g_gear_ratio[i]
                    : GEAR_RATIO_CYCLOIDAL;
  return (STEPPER_MICROSTEPS_PER_REV * ratio) / 360.0f;
}

static inline float ol_pos_deg(int i) {
  return (float)g_ol_axis[i].pos / ol_steps_per_deg(i);
}

static inline bool limit_switch_is_pressed(int motor_idx) {
  if (motor_idx < 0 || motor_idx >= NUM_MOTORS)
    return false;
  // Usa la lectura filtrada (3.0 ms continuos en LOW) para inmunidad total contra ruido EMI de TB6600
  return g_sw_debounced[motor_idx];
}

static bool IRAM_ATTR ol_step_isr(gptimer_handle_t timer,
                                  const gptimer_alarm_event_data_t *edata,
                                  void *user_ctx) {
  for (int i = 0; i < NUM_MOTORS; i++) {
    // Filtro antirrebote/anti-EMI simétrico por eje (integrador 0..120 ticks = 3.0 ms)
    // Inmune a picos de 25 us tanto en estado libre como durante la retención de 3 s
    if (gpio_get_level(g_home_sw_pins[i]) == 0) {
      if (g_sw_low_cnt[i] < 120) {
        g_sw_low_cnt[i]++;
      } else {
        g_sw_debounced[i] = true;
      }
    } else {
      if (g_sw_low_cnt[i] > 0) {
        g_sw_low_cnt[i]--;
      } else {
        g_sw_debounced[i] = false;
      }
    }

    ol_axis_t *a = &g_ol_axis[i];
    if (a->zero_req) {
      a->pos = 0;
      a->target = 0;
      a->speed_hz = 0;
      a->phase = 0;
      a->zero_req = false;
    }
    if (a->pulse_high) {
      gpio_set_level(g_ol_pul_pins[i], 0);
      a->pulse_high = 0;
      continue;
    }
    uint32_t spd = a->speed_hz;
    if (spd == 0) {
      a->phase = 0;
      continue;
    }
    int dir = a->run_dir;
    // Protección de paro total por hardware (con filtro anti-EMI de 200us) en M2 y M3:
    // Si el switch está presionado de forma estable, bloquear cualquier paso hacia atrás (dir == 1).
    // Solo permitir movimiento hacia adelante (dir == 0) para despegar del switch.
    if ((i == 1 || i == 2) && dir == 1 && g_sw_debounced[i]) {
      a->speed_hz = 0;
      a->target = a->pos;
      a->phase = 0;
      continue;
    }
    int hw_dir = dir ^ g_ol_dir_invert[i];
    if (hw_dir != a->dir_level) {
      gpio_set_level(g_ol_dir_pins[i], hw_dir);
      a->dir_level = hw_dir;
      a->dir_settle = 2;
      continue;
    }
    if (a->dir_settle) {
      a->dir_settle--;
      continue;
    }
    int32_t pos = a->pos;
    int32_t tgt = a->target;
    if (dir ? (pos >= tgt) : (pos <= tgt)) {
      continue;
    }
    if (spd > OL_MAX_STEP_HZ)
      spd = OL_MAX_STEP_HZ;
    a->phase += spd;
    if (a->phase >= OL_TICK_HZ) {
      a->phase -= OL_TICK_HZ;
      gpio_set_level(g_ol_pul_pins[i], 1);
      a->pulse_high = 1;
      a->pos = dir ? (pos + 1) : (pos - 1);
    }
  }
  return false;
}

static void ol_set_zero(int i) {
  if (i < 0 || i >= NUM_MOTORS)
    return;
  g_ol_axis[i].speed_hz = 0;
  g_ol_axis[i].zero_req = true;
  for (int k = 0; k < 200 && g_ol_axis[i].zero_req; k++) {
    esp_rom_delay_us(10);
  }
  if (g_ol_axis[i].zero_req) {
    g_ol_axis[i].pos = 0;
    g_ol_axis[i].target = 0;
    g_ol_axis[i].phase = 0;
    g_ol_axis[i].zero_req = false;
  }
}

// Posiciones calculadas para el Tablero de 3x3 del Gato (J1, J2, J3) en Z=-29.1
// cm (mesa) Adaptadas estrictamente a M1 [-60, 60], M2 [-60, 60], M3 [0, 45]:
static robot_pose_t g_cell_poses[NUM_CELLS] = {
    {3.42f, -34.87f, 0.00f},   // Casilla 1 (Fila 1, Col 1)
    {0.00f, -34.92f, 0.00f},   // Casilla 2 (Fila 1, Col 2)
    {-3.42f, -34.87f, 0.00f},  // Casilla 3 (Fila 1, Col 3)
    {3.63f, -45.20f, 16.66f},  // Casilla 4 (Fila 2, Col 1)
    {0.00f, -45.86f, 17.83f},  // Casilla 5 (Fila 2, Col 2 - Centro Tablero)
    {-3.63f, -45.20f, 16.66f}, // Casilla 6 (Fila 2, Col 3)
    {3.88f, -58.76f, 39.33f},  // Casilla 7 (Fila 3, Col 1)
    {0.00f, -59.11f, 39.87f},  // Casilla 8 (Fila 3, Col 2)
    {-3.88f, -58.76f, 39.33f}  // Casilla 9 (Fila 3, Col 3)
};

// Posiciones de Aproximación Elevada (Hover) en Z=-25.0 cm
static robot_pose_t g_cell_hover_poses[NUM_CELLS] = {
    {3.42f, -31.10f, 0.00f},   // Casilla 1 Hover
    {0.00f, -31.15f, 0.00f},   // Casilla 2 Hover
    {-3.42f, -31.10f, 0.00f},  // Casilla 3 Hover
    {3.63f, -44.70f, 23.70f},  // Casilla 4 Hover
    {0.00f, -44.80f, 23.70f},  // Casilla 5 Hover
    {-3.63f, -44.70f, 23.70f}, // Casilla 6 Hover
    {3.88f, -56.70f, 43.60f},  // Casilla 7 Hover
    {0.00f, -56.80f, 43.60f},  // Casilla 8 Hover
    {-3.88f, -56.70f, 43.60f}  // Casilla 9 Hover
};

static robot_pose_t g_home_pose = {0.0f, 0.0f, 0.0f};
static robot_pose_t g_pick_pose = {-14.47f, -36.40f,
                                   0.00f}; // Dispensador de Fichas

// Mapeo de pines para los 3 buses I2C dedicados
typedef struct {
  gpio_num_t sda_io;
  gpio_num_t scl_io;
} i2c_bus_pins_t;

static i2c_bus_pins_t g_encoder_buses[NUM_MOTORS] = {
    {.sda_io = ENC1_SDA_IO, .scl_io = ENC1_SCL_IO},
    {.sda_io = ENC2_SDA_IO, .scl_io = ENC2_SCL_IO},
    {.sda_io = ENC3_SDA_IO, .scl_io = ENC3_SCL_IO}};

// ==============================================================================
// 5. CONTROLADOR I2C DE BAJO NIVEL INDEPENDIENTE POR PINES (OPEN-DRAIN +
// PULLUP)
//    ➔ ~50 kHz CON RECUPERACIÓN DE BUS Y AUTO-DETECCIÓN DE INVERSIÓN SDA/SCL
// ==============================================================================
static inline void soft_i2c_delay(void) {
  esp_rom_delay_us(
      12); // ~40 kHz óptimo para resistencias pull-up internas y tiempo RC
}

static inline void soft_i2c_scl_high(gpio_num_t scl) {
  gpio_set_level(scl, 1);
  int timeout = 100;
  while (!gpio_get_level(scl) && timeout--) {
    esp_rom_delay_us(1);
  }
  soft_i2c_delay();
}

static inline void soft_i2c_scl_low(gpio_num_t scl) {
  gpio_set_level(scl, 0);
  soft_i2c_delay();
}

static inline void soft_i2c_sda_high(gpio_num_t sda) {
  gpio_set_level(sda, 1);
  int timeout = 100;
  while (!gpio_get_level(sda) && timeout--) {
    esp_rom_delay_us(1);
  }
  soft_i2c_delay();
}

static inline void soft_i2c_sda_low(gpio_num_t sda) {
  gpio_set_level(sda, 0);
  soft_i2c_delay();
}

static void soft_i2c_bus_recover(gpio_num_t sda, gpio_num_t scl) {
  gpio_set_level(sda, 1);
  esp_rom_delay_us(10);
  for (int i = 0; i < 9; i++) {
    if (gpio_get_level(sda))
      break;
    gpio_set_level(scl, 0);
    esp_rom_delay_us(10);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(10);
  }
  // Condición STOP
  gpio_set_level(sda, 0);
  esp_rom_delay_us(10);
  gpio_set_level(scl, 1);
  esp_rom_delay_us(10);
  gpio_set_level(sda, 1);
  esp_rom_delay_us(10);
}

static esp_err_t soft_i2c_init_bus(gpio_num_t sda, gpio_num_t scl) {
  uint64_t mask = (1ULL << sda) | (1ULL << scl);
  gpio_config_t conf = {
      .pin_bit_mask = mask,
      .mode = GPIO_MODE_INPUT_OUTPUT_OD,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  esp_err_t err = gpio_config(&conf);
  if (err != ESP_OK)
    return err;
  gpio_set_level(sda, 1);
  gpio_set_level(scl, 1);
  esp_rom_delay_us(50);
  soft_i2c_bus_recover(sda, scl);
  return ESP_OK;
}

static void soft_i2c_start(gpio_num_t sda, gpio_num_t scl) {
  soft_i2c_sda_high(sda);
  soft_i2c_scl_high(scl);
  soft_i2c_sda_low(sda);
  soft_i2c_scl_low(scl);
}

static void soft_i2c_stop(gpio_num_t sda, gpio_num_t scl) {
  soft_i2c_sda_low(sda);
  soft_i2c_scl_high(scl);
  soft_i2c_sda_high(sda);
}

static bool soft_i2c_write_byte(gpio_num_t sda, gpio_num_t scl, uint8_t byte) {
  for (int i = 0; i < 8; i++) {
    if (byte & 0x80) {
      soft_i2c_sda_high(sda);
    } else {
      soft_i2c_sda_low(sda);
    }
    soft_i2c_scl_high(scl);
    soft_i2c_scl_low(scl);
    byte <<= 1;
  }
  // Leer ACK: liberar SDA sin bloquear si el esclavo ya lo tiene en LOW
  gpio_set_level(sda, 1);
  soft_i2c_delay();
  soft_i2c_scl_high(scl);
  bool ack = (gpio_get_level(sda) == 0);
  soft_i2c_scl_low(scl);
  return ack;
}

static uint8_t soft_i2c_read_byte(gpio_num_t sda, gpio_num_t scl, bool ack) {
  uint8_t byte = 0;
  gpio_set_level(sda, 1); // Liberar SDA para lectura
  soft_i2c_delay();
  for (int i = 0; i < 8; i++) {
    soft_i2c_scl_high(scl);
    byte = (byte << 1) | (gpio_get_level(sda) ? 1 : 0);
    soft_i2c_scl_low(scl);
  }
  if (ack) {
    soft_i2c_sda_low(sda);
  } else {
    soft_i2c_sda_high(sda);
  }
  soft_i2c_scl_high(scl);
  soft_i2c_scl_low(scl);
  gpio_set_level(sda, 1);
  return byte;
}

static esp_err_t as5600_read_bytes_bus(gpio_num_t sda, gpio_num_t scl,
                                       uint8_t reg_addr, uint8_t *data,
                                       size_t len) {
  // Verificar que el bus no esté en corto a GND antes de iniciar (evita falsos
  // ACK en 0x00)
  gpio_set_level(sda, 1);
  gpio_set_level(scl, 1);
  esp_rom_delay_us(15);
  if (gpio_get_level(sda) == 0) {
    soft_i2c_bus_recover(sda, scl);
    if (gpio_get_level(sda) == 0) {
      return ESP_ERR_INVALID_STATE;
    }
  }
  if (gpio_get_level(scl) == 0) {
    return ESP_ERR_INVALID_STATE;
  }

  soft_i2c_start(sda, scl);
  if (!soft_i2c_write_byte(sda, scl, (AS5600_I2C_ADDR << 1) | 0)) {
    soft_i2c_stop(sda, scl);
    return ESP_ERR_NOT_FOUND;
  }
  if (!soft_i2c_write_byte(sda, scl, reg_addr)) {
    soft_i2c_stop(sda, scl);
    return ESP_FAIL;
  }
  soft_i2c_start(sda, scl);
  if (!soft_i2c_write_byte(sda, scl, (AS5600_I2C_ADDR << 1) | 1)) {
    soft_i2c_stop(sda, scl);
    return ESP_ERR_NOT_FOUND;
  }
  for (size_t i = 0; i < len; i++) {
    bool ack = (i + 1 < len);
    data[i] = soft_i2c_read_byte(sda, scl, ack);
  }
  soft_i2c_stop(sda, scl);
  return ESP_OK;
}

static esp_err_t as5600_read_u16_bus(gpio_num_t sda, gpio_num_t scl,
                                     uint8_t reg_addr, uint16_t *val) {
  uint8_t buf[2] = {0};
  esp_err_t err = as5600_read_bytes_bus(sda, scl, reg_addr, buf, 2);
  if (err == ESP_OK) {
    *val = ((uint16_t)(buf[0] & 0x0F) << 8) | (uint16_t)buf[1];
  }
  return err;
}

static inline float normalize_angle_deg(float deg) {
  deg = fmodf(deg, 360.0f);
  if (deg < 0.0f) {
    deg += 360.0f;
  }
  return deg;
}

// Variables estáticas de seguimiento multi-vuelta y filtrado de los encoders
// AS5600
static float s_prev_raw_deg[NUM_MOTORS] = {0.0f, 0.0f, 0.0f};
static int32_t s_accum_turns[NUM_MOTORS] = {0, 0, 0};
static bool s_first_read[NUM_MOTORS] = {true, true, true};
static float s_filtered_deg[NUM_MOTORS] = {0.0f, 0.0f, 0.0f};
static as5600_reading_t s_last_valid[NUM_MOTORS] = {0};
static int s_consecutive_errs[NUM_MOTORS] = {0};

// Resetea el conteo de vueltas acumuladas para sincronización limpia de Cero
// absoluto en Flash
static void as5600_reset_zero_calibration(int motor_idx) {
  if (motor_idx >= 0 && motor_idx < NUM_MOTORS) {
    float raw = g_last_reading[motor_idx].valid
                    ? g_last_reading[motor_idx].raw_deg
                    : s_last_valid[motor_idx].raw_deg;
    float ratio = g_gear_ratio[motor_idx] > 0.001f ? g_gear_ratio[motor_idx]
                                                   : GEAR_RATIO_CYCLOIDAL;
    g_zero_raw_deg[motor_idx] = raw;
    g_zero_offset_deg[motor_idx] = raw / ratio;
    s_accum_turns[motor_idx] = 0;
    s_prev_raw_deg[motor_idx] = raw;
    s_first_read[motor_idx] = false;
    s_filtered_deg[motor_idx] = 0.0f;
  }
}

static esp_err_t as5600_read_motor(int motor_idx, as5600_reading_t *out) {
  memset(out, 0, sizeof(as5600_reading_t));
  if (motor_idx < 0 || motor_idx >= NUM_MOTORS) {
    out->valid = false;
    return ESP_ERR_INVALID_ARG;
  }

  gpio_num_t sda = g_encoder_buses[motor_idx].sda_io;
  gpio_num_t scl = g_encoder_buses[motor_idx].scl_io;

  // 1. Registro STATUS (0x0B) (con auto-detección en caliente si SDA y SCL
  // están invertidos)
  uint8_t status = 0;
  esp_err_t err =
      as5600_read_bytes_bus(sda, scl, AS5600_REG_STATUS, &status, 1);
  if (err != ESP_OK) {
    err = as5600_read_bytes_bus(scl, sda, AS5600_REG_STATUS, &status, 1);
    if (err == ESP_OK) {
      g_encoder_buses[motor_idx].sda_io = scl;
      g_encoder_buses[motor_idx].scl_io = sda;
      sda = g_encoder_buses[motor_idx].sda_io;
      scl = g_encoder_buses[motor_idx].scl_io;
    } else {
      // Rechazo de glitch transitorio I2C (tolera micro-incomunicaciones de
      // hasta 0.20s = 10 ciclos @ 50Hz)
      s_consecutive_errs[motor_idx]++;
      if (s_consecutive_errs[motor_idx] <= 10 &&
          s_last_valid[motor_idx].valid) {
        *out = s_last_valid[motor_idx];
        return ESP_OK;
      }
      *out = s_last_valid[motor_idx];
      out->valid = false;
      return err;
    }
  }
  out->status_reg = status;
  out->magnet_detected = (status & AS5600_STATUS_MD_BIT) != 0;
  out->magnet_too_weak = (status & AS5600_STATUS_ML_BIT) != 0;
  out->magnet_too_strong = (status & AS5600_STATUS_MH_BIT) != 0;

  // 2. Registro RAW_ANGLE (0x0C)
  uint16_t raw = 0;
  err = as5600_read_u16_bus(sda, scl, AS5600_REG_RAW_ANGLE, &raw);
  if (err != ESP_OK) {
    s_consecutive_errs[motor_idx]++;
    if (s_consecutive_errs[motor_idx] <= 10 && s_last_valid[motor_idx].valid) {
      *out = s_last_valid[motor_idx];
      return ESP_OK;
    }
    *out = s_last_valid[motor_idx];
    out->valid = false;
    return err;
  }
  s_consecutive_errs[motor_idx] = 0;

  out->raw_angle = raw;
  out->raw_deg = ((float)raw * 360.0f) / 4096.0f;
  out->angle_deg = out->raw_deg;

  // 3. Desenvolvimiento multi-vuelta continuo de las 31 revoluciones del NEMA
  // 17
  if (s_first_read[motor_idx]) {
    s_prev_raw_deg[motor_idx] = out->raw_deg;
    s_first_read[motor_idx] = false;

    // Sincronización circular precisa +-180° motor respecto al cero calibrado
    // en NVS:
    float motor_diff = out->raw_deg - g_zero_raw_deg[motor_idx];
    while (motor_diff > 180.0f)
      motor_diff -= 360.0f;
    while (motor_diff < -180.0f)
      motor_diff += 360.0f;

    float raw_diff = out->raw_deg - g_zero_raw_deg[motor_idx];
    s_accum_turns[motor_idx] =
        (int32_t)roundf((motor_diff - raw_diff) / 360.0f);
  } else {
    float diff = out->raw_deg - s_prev_raw_deg[motor_idx];
    if (diff > 180.0f) {
      s_accum_turns[motor_idx]--;
    } else if (diff < -180.0f) {
      s_accum_turns[motor_idx]++;
    }
    s_prev_raw_deg[motor_idx] = out->raw_deg;
  }

  out->full_turns = s_accum_turns[motor_idx];
  out->multiturn_total_deg = ((float)out->full_turns * 360.0f) + out->raw_deg;

  // 4. Cinemática del Reductor 31:1 (31 vueltas de motor = 360° en la
  // articulación de salida)
  float ratio = g_gear_ratio[motor_idx];
  if (ratio <= 0.001f)
    ratio = GEAR_RATIO_CYCLOIDAL;
  float uncalibrated_joint_deg = out->multiturn_total_deg / ratio;
  float instant_calibrated =
      uncalibrated_joint_deg - g_zero_offset_deg[motor_idx];

  // Filtro Digital IIR / EMA Pasa-Bajas adaptativo:
  // Para M3 (Codo con holgura o brazo flojo): Alpha = 0.20 para suprimir
  // micro-vibraciones mecánicas Para M1 y M2: Alpha = 0.60
  float alpha = (motor_idx == 2) ? 0.20f : 0.60f;
  if (s_first_read[motor_idx] || s_filtered_deg[motor_idx] == 0.0f) {
    s_filtered_deg[motor_idx] = instant_calibrated;
  } else {
    s_filtered_deg[motor_idx] = (alpha * instant_calibrated) +
                                ((1.0f - alpha) * s_filtered_deg[motor_idx]);
  }
  out->calibrated_deg = s_filtered_deg[motor_idx];
  out->joint_angle_deg = out->calibrated_deg; // Ángulo continuo con signo real
                                              // (sin mutilar a 0-360)
  out->motor_turns_count =
      (out->multiturn_total_deg - (g_zero_offset_deg[motor_idx] * ratio)) /
      360.0f;

  // 5. Ganancia AGC (0x1A) y Magnitud CORDIC (0x1B)
  uint8_t agc = 0;
  as5600_read_bytes_bus(sda, scl, AS5600_REG_AGC, &agc, 1);
  out->agc = agc;

  uint16_t mag = 0;
  as5600_read_u16_bus(sda, scl, AS5600_REG_MAGNITUDE, &mag);
  out->magnitude = mag;

  out->valid = true;
  s_last_valid[motor_idx] = *out;
  return ESP_OK;
}

// ==============================================================================
// 6. INICIALIZACIÓN DRIVERS TB6600 (LAZO ABIERTO GPTIMER 40 kHz + SWITCHES
// HOME)
// ==============================================================================
static esp_err_t gripper_set_angle(float angle_deg) {
  if (angle_deg < 0.0f) angle_deg = 0.0f;
  if (angle_deg > 180.0f) angle_deg = 180.0f;
  // SG90 estándar estable: 600 us (0 deg) a 2400 us (180 deg) en periodo de 20,000 us (50 Hz)
  float pulse_us = 600.0f + (angle_deg / 180.0f) * 1800.0f;
  uint32_t max_duty = (1U << SERVO_LEDC_RES) - 1;
  uint32_t duty = (uint32_t)((pulse_us / 20000.0f) * (float)max_duty);
  esp_err_t err = ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty);
  if (err == ESP_OK) {
    err = ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
  }
  return err;
}

static void gripper_set_state(bool close_pinza) {
  g_gripper_active = close_pinza;
  gripper_set_angle(close_pinza ? SERVO_ANGLE_CLOSE_DEG : SERVO_ANGLE_OPEN_DEG);
}

static esp_err_t gripper_servo_init(void) {
  gpio_reset_pin(PIN_TOOL_GRIPPER);
  ledc_timer_config_t timer_conf = {
      .speed_mode = SERVO_LEDC_MODE,
      .timer_num = SERVO_LEDC_TIMER,
      .duty_resolution = SERVO_LEDC_RES,
      .freq_hz = SERVO_FREQ_HZ,
      .clk_cfg = LEDC_USE_XTAL_CLK, // Cristal exacto 40 MHz (evita deriva del RC interno)
  };
  esp_err_t err = ledc_timer_config(&timer_conf);
  if (err != ESP_OK) return err;

  ledc_channel_config_t ch_conf = {
      .gpio_num = PIN_TOOL_GRIPPER,
      .speed_mode = SERVO_LEDC_MODE,
      .channel = SERVO_LEDC_CHANNEL,
      .intr_type = LEDC_INTR_DISABLE,
      .timer_sel = SERVO_LEDC_TIMER,
      .duty = 0,
      .hpoint = 0,
  };
  err = ledc_channel_config(&ch_conf);
  if (err != ESP_OK) return err;

  gripper_set_state(false); // Iniciar con pinza abierta
  return ESP_OK;
}

static esp_err_t steppers_hardware_init(void) {
  uint64_t pin_mask = (1ULL << M1_PIN_PUL) | (1ULL << M1_PIN_DIR) |
                      (1ULL << M1_PIN_ENA) | (1ULL << M2_PIN_PUL) |
                      (1ULL << M2_PIN_DIR) | (1ULL << M2_PIN_ENA) |
                      (1ULL << M3_PIN_PUL) | (1ULL << M3_PIN_DIR) |
                      (1ULL << M3_PIN_ENA);

  gpio_config_t io_conf = {
      .pin_bit_mask = pin_mask,
      .mode = GPIO_MODE_OUTPUT,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_ENABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  esp_err_t err = gpio_config(&io_conf);
  if (err != ESP_OK)
    return err;

  gpio_set_level(M1_PIN_PUL, 0);
  gpio_set_level(M2_PIN_PUL, 0);
  gpio_set_level(M3_PIN_PUL, 0);
  gpio_set_level(M1_PIN_DIR, 0);
  gpio_set_level(M1_PIN_ENA, 0); // 0 = ENA activo cátodo común (Energizado con
                                 // torque firme al arranque)
  gpio_set_level(M2_PIN_DIR, 0);
  gpio_set_level(M2_PIN_ENA, 0);
  gpio_set_level(M3_PIN_DIR, 0);
  gpio_set_level(M3_PIN_ENA, 0);
  ESP_ERROR_CHECK(gripper_servo_init());
  for (int i = 0; i < NUM_MOTORS; i++) {
    g_ol_axis[i].dir_level = -1;
    g_ol_axis[i].run_dir = 0;
  }

  // Configurar 3 Switches de Límite para Homing (Pull-Up interno, activo en
  // BAJO)
  uint64_t sw_mask = (1ULL << SW_HOME_M1_IO) | (1ULL << SW_HOME_M2_IO) |
                     (1ULL << SW_HOME_M3_IO);
  gpio_config_t sw_conf = {
      .pin_bit_mask = sw_mask,
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  err = gpio_config(&sw_conf);
  if (err != ESP_OK)
    return err;

  // GPTimer a 1 MHz con alarma cada 25 us (40 kHz) -> generador de pulsos STEP
  // en lazo abierto
  gptimer_config_t tcfg = {
      .clk_src = GPTIMER_CLK_SRC_DEFAULT,
      .direction = GPTIMER_COUNT_UP,
      .resolution_hz = 1000000,
  };
  err = gptimer_new_timer(&tcfg, &g_ol_timer);
  if (err != ESP_OK)
    return err;
  gptimer_event_callbacks_t cbs = {.on_alarm = ol_step_isr};
  err = gptimer_register_event_callbacks(g_ol_timer, &cbs, NULL);
  if (err != ESP_OK)
    return err;
  gptimer_alarm_config_t alarm = {
      .alarm_count = 1000000 / OL_TICK_HZ,
      .reload_count = 0,
      .flags.auto_reload_on_alarm = true,
  };
  err = gptimer_set_alarm_action(g_ol_timer, &alarm);
  if (err != ESP_OK)
    return err;
  err = gptimer_enable(g_ol_timer);
  if (err != ESP_OK)
    return err;
  return gptimer_start(g_ol_timer);
}

static void stepper_set_hw_speed(int motor_idx, uint32_t speed_hz, int dir) {
  if (motor_idx < 0 || motor_idx >= NUM_MOTORS)
    return;
  if (speed_hz < 10) {
    g_ol_axis[motor_idx].speed_hz = 0;
  } else {
    if (speed_hz > OL_MAX_STEP_HZ)
      speed_hz = OL_MAX_STEP_HZ;
    g_ol_axis[motor_idx].run_dir = dir ? 1 : 0;
    g_ol_axis[motor_idx].speed_hz = speed_hz;
  }
}

static void stepper_set_enable(int motor_idx, bool enable) {
  if (motor_idx < 0 || motor_idx >= NUM_MOTORS)
    return;
  static const int ena_pins[NUM_MOTORS] = {M1_PIN_ENA, M2_PIN_ENA, M3_PIN_ENA};
  gpio_set_level(ena_pins[motor_idx],
                 enable ? 0 : 1); // 0 = ENA activo cátodo común
}

// ==============================================================================
// 7. PERSISTENCIA NVS (OFFSETS DE CERO Y RANURAS DE MEMORIA)
// ==============================================================================
static void nvs_load_settings(void) {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
  if (err == ESP_OK) {
    for (int m = 0; m < NUM_MOTORS; m++) {
      float ratio =
          g_gear_ratio[m] > 0.001f ? g_gear_ratio[m] : GEAR_RATIO_CYCLOIDAL;
      char key[20];
      snprintf(key, sizeof(key), "zero_raw_%d", m + 1);
      int32_t raw_millideg = 0;
      if (nvs_get_i32(handle, key, &raw_millideg) == ESP_OK) {
        g_zero_raw_deg[m] = (float)raw_millideg / 1000.0f;
        g_zero_offset_deg[m] = g_zero_raw_deg[m] / ratio;
      } else {
        snprintf(key, sizeof(key), "zero_off_%d", m + 1);
        int32_t raw_offset = 0;
        if (nvs_get_i32(handle, key, &raw_offset) == ESP_OK) {
          g_zero_offset_deg[m] = (float)raw_offset / 100.0f;
          g_zero_raw_deg[m] = g_zero_offset_deg[m] * ratio;
        } else {
          snprintf(key, sizeof(key), "zero_j%d", m + 1);
          if (nvs_get_i32(handle, key, &raw_offset) == ESP_OK) {
            g_zero_offset_deg[m] = (float)raw_offset / 100.0f;
            g_zero_raw_deg[m] = g_zero_offset_deg[m] * ratio;
          }
        }
      }
      ESP_LOGI(TAG,
               "Motor %d Offset de Cero recuperado: Raw=%.2f deg | "
               "Reductor=%.2f deg",
               m + 1, g_zero_raw_deg[m], g_zero_offset_deg[m]);

      // Cargar Límites de Seguridad de NVS si existen
      char key_min[20], key_max[20];
      snprintf(key_min, sizeof(key_min), "lim_min_%d", m + 1);
      snprintf(key_max, sizeof(key_max), "lim_max_%d", m + 1);
      int32_t raw_lmin = 0, raw_lmax = 0;
      if (nvs_get_i32(handle, key_min, &raw_lmin) == ESP_OK) {
        g_limit_min_deg[m] = (float)raw_lmin / 100.0f;
      }
      if (nvs_get_i32(handle, key_max, &raw_lmax) == ESP_OK) {
        g_limit_max_deg[m] = (float)raw_lmax / 100.0f;
      }
      // Sanitización de límites amplios (360° M1, 180° M2/M3)
      if (m == 0) {
        if (g_limit_min_deg[0] < -180.0f)
          g_limit_min_deg[0] = -180.0f;
        if (g_limit_max_deg[0] > 180.0f)
          g_limit_max_deg[0] = 180.0f;
      } else if (m == 1) {
        if (g_limit_min_deg[1] < -90.0f)
          g_limit_min_deg[1] = -90.0f;
        if (g_limit_max_deg[1] > 90.0f)
          g_limit_max_deg[1] = 90.0f;
      } else if (m == 2) {
        if (g_limit_min_deg[2] < -90.0f)
          g_limit_min_deg[2] = -90.0f;
        if (g_limit_max_deg[2] > 90.0f)
          g_limit_max_deg[2] = 90.0f;
      }
      ESP_LOGI(TAG, "Motor %d Límites de Seguridad NVS: [%.1f, %.1f] deg",
               m + 1, g_limit_min_deg[m], g_limit_max_deg[m]);

      for (int s = 0; s < MAX_PRESET_SLOTS; s++) {
        snprintf(key, sizeof(key), "pos_m%d_%d", m + 1, s + 1);
        int32_t raw_slot = 0;
        if (nvs_get_i32(handle, key, &raw_slot) == ESP_OK) {
          g_saved_slots[m][s] = (float)raw_slot / 100.0f;
        }
      }
    }
    nvs_close(handle);
  }
}

static void nvs_save_limits(int motor_idx, float min_deg, float max_deg) {
  if (motor_idx < 0 || motor_idx >= NUM_MOTORS)
    return;
  if (min_deg > max_deg) {
    float tmp = min_deg;
    min_deg = max_deg;
    max_deg = tmp;
  }
  g_limit_min_deg[motor_idx] = min_deg;
  g_limit_max_deg[motor_idx] = max_deg;

  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    char key_min[20], key_max[20];
    snprintf(key_min, sizeof(key_min), "lim_min_%d", motor_idx + 1);
    snprintf(key_max, sizeof(key_max), "lim_max_%d", motor_idx + 1);
    nvs_set_i32(handle, key_min, (int32_t)roundf(min_deg * 100.0f));
    nvs_set_i32(handle, key_max, (int32_t)roundf(max_deg * 100.0f));
    nvs_commit(handle);
    nvs_close(handle);
    ESP_LOGI(TAG,
             "Motor %d Límites de Seguridad guardados en NVS: [%.1f, %.1f] deg",
             motor_idx + 1, min_deg, max_deg);
  }
}

static void nvs_save_zero_offset(int motor_idx, float raw_deg) {
  if (motor_idx < 0 || motor_idx >= NUM_MOTORS)
    return;
  float ratio = g_gear_ratio[motor_idx] > 0.001f ? g_gear_ratio[motor_idx]
                                                 : GEAR_RATIO_CYCLOIDAL;
  g_zero_raw_deg[motor_idx] = raw_deg;
  g_zero_offset_deg[motor_idx] = raw_deg / ratio;

  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    char key[20];
    snprintf(key, sizeof(key), "zero_raw_%d", motor_idx + 1);
    int32_t raw_millideg = (int32_t)roundf(raw_deg * 1000.0f);
    nvs_set_i32(handle, key, raw_millideg);

    snprintf(key, sizeof(key), "zero_off_%d", motor_idx + 1);
    int32_t raw_offset = (int32_t)roundf(g_zero_offset_deg[motor_idx] * 100.0f);
    nvs_set_i32(handle, key, raw_offset);

    // Guardar réplica compatible
    snprintf(key, sizeof(key), "zero_j%d", motor_idx + 1);
    nvs_set_i32(handle, key, raw_offset);

    nvs_commit(handle);
    nvs_close(handle);
    ESP_LOGI(
        TAG,
        "Motor %d nuevo Offset guardado en NVS: Raw=%.2f deg (Joint=%.2f deg)",
        motor_idx + 1, raw_deg, g_zero_offset_deg[motor_idx]);
  }
}

static void nvs_save_all_zero_offsets(const float raw_angles[NUM_MOTORS]) {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    for (int m = 0; m < NUM_MOTORS; m++) {
      float ratio =
          g_gear_ratio[m] > 0.001f ? g_gear_ratio[m] : GEAR_RATIO_CYCLOIDAL;
      g_zero_raw_deg[m] = raw_angles[m];
      g_zero_offset_deg[m] = raw_angles[m] / ratio;

      char key[20];
      snprintf(key, sizeof(key), "zero_raw_%d", m + 1);
      int32_t raw_millideg = (int32_t)roundf(raw_angles[m] * 1000.0f);
      nvs_set_i32(handle, key, raw_millideg);

      snprintf(key, sizeof(key), "zero_off_%d", m + 1);
      int32_t raw_offset = (int32_t)roundf(g_zero_offset_deg[m] * 100.0f);
      nvs_set_i32(handle, key, raw_offset);

      snprintf(key, sizeof(key), "zero_j%d", m + 1);
      nvs_set_i32(handle, key, raw_offset);
    }
    nvs_commit(handle);
    nvs_close(handle);
    ESP_LOGI(TAG,
             "Offsets de Cero NVS guardados para los 3 motores: Raw=[%.2f, "
             "%.2f, %.2f] deg | Joint=[%.2f, %.2f, %.2f] deg",
             raw_angles[0], raw_angles[1], raw_angles[2], g_zero_offset_deg[0],
             g_zero_offset_deg[1], g_zero_offset_deg[2]);
  }
}

static void nvs_save_slot_position(int motor_idx, int slot, float angle_deg) {
  if (motor_idx < 0 || motor_idx >= NUM_MOTORS)
    return;
  if (slot < 1 || slot > MAX_PRESET_SLOTS)
    return;
  g_saved_slots[motor_idx][slot - 1] = angle_deg;

  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    char key[20];
    snprintf(key, sizeof(key), "pos_m%d_%d", motor_idx + 1, slot);
    int32_t raw_val = (int32_t)roundf(angle_deg * 100.0f);
    nvs_set_i32(handle, key, raw_val);
    nvs_commit(handle);
    nvs_close(handle);
    ESP_LOGI(TAG, "Motor %d Posición %.2f deg guardada en Slot %d NVS",
             motor_idx + 1, angle_deg, slot);
  }
}

// ==============================================================================
// 8. TAREA DE CONTROL EN LAZO CERRADO SUAVE A 50 HZ (3 MOTORES INDEPENDIENTES)
// ==============================================================================
// ==============================================================================
// 8. TAREA DE CONTROL EN LAZO ABIERTO POR MICROPASOS (100 HZ) + LECTURA AS5600
// SOLO INFO
// ==============================================================================
static void steppers_control_task(void *pvParameters) {
  const float dt = (float)OL_CTRL_PERIOD_MS / 1000.0f;
  float cur_speed[NUM_MOTORS] = {0.0f, 0.0f, 0.0f};
  bool was_enabled[NUM_MOTORS] = {true, true, true};
  TickType_t last_wake = xTaskGetTickCount();

  while (1) {
    for (int i = 0; i < NUM_MOTORS; i++) {
      ol_axis_t *a = &g_ol_axis[i];
      // Leer encoder AS5600 únicamente para telemetría / información (NO para
      // PID)
      as5600_reading_t r;
      as5600_read_motor(i, &r);

      float target = 0.0f;
      bool enabled = false;
      float lim_min = -180.0f, lim_max = 180.0f;
      float vmax = g_max_speed_hz, vmin = g_min_speed_hz,
            accel = g_accel_hz_per_sec;

      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        g_last_reading[i] = r;
        target = g_target_deg[i];
        enabled = g_motor_enabled[i];
        lim_min = g_limit_min_deg[i];
        lim_max = g_limit_max_deg[i];
        vmax = g_max_speed_hz;
        vmin = g_min_speed_hz;
        accel = g_accel_hz_per_sec;
        xSemaphoreGive(g_data_mutex);
      } else {
        continue;
      }

      // Si el Homing con switches está activo, ceder el control de pulsos a
      // homing_sequence_task
      if (g_homing_active) {
        cur_speed[i] = 0.0f;
        continue;
      }

      if (vmax > OL_MAX_STEP_HZ)
        vmax = OL_MAX_STEP_HZ;
      if (vmin < 20.0f)
        vmin = 20.0f;
      if (vmin > vmax)
        vmin = vmax;
      if (accel < 100.0f)
        accel = 100.0f;

      // Sin acotamiento por límites de software (regidos por switches físicos M1/M2/M3)
      (void)lim_min;
      (void)lim_max;

      int32_t pos = a->pos;

      if (!enabled) {
        a->speed_hz = 0;
        a->target = pos;
        cur_speed[i] = 0.0f;
        if (was_enabled[i]) {
          stepper_set_enable(i, false);
          was_enabled[i] = false;
        }
        if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
          g_target_deg[i] = ol_pos_deg(i);
          g_current_speed_hz[i] = 0;
          g_current_error[i] = 0.0f;
          g_motor_state[i] = MOTOR_STATE_DISABLED;
          xSemaphoreGive(g_data_mutex);
        }
        continue;
      }
      if (!was_enabled[i]) {
        stepper_set_enable(i, true);
        was_enabled[i] = true;
      }

      int32_t tgt_steps = (int32_t)lroundf(target * ol_steps_per_deg(i));
      int32_t err = tgt_steps - pos;
      motor_state_t st = MOTOR_STATE_IN_POSITION;

      // Hard-stop direccional en M2 y M3 usando lectura con filtro anti-EMI:
      // Si el switch trasero está presionado, bloquear avance hacia atrás (err > 0)
      // sin borrar el cero de referencia, permitiendo solo avanzar hacia adelante (err < 0).
      if ((i == 1 || i == 2) && err > 0 && g_sw_debounced[i]) {
        err = 0;
        tgt_steps = pos;
        if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
          g_target_deg[i] = ol_pos_deg(i);
          xSemaphoreGive(g_data_mutex);
        }
      }

      if (err == 0) {
        cur_speed[i] = 0.0f;
        a->speed_hz = 0;
        a->target = tgt_steps;
      } else {
        int dir = (err > 0) ? 1 : 0;
        if (cur_speed[i] > 0.0f && dir != a->run_dir) {
          // Inversión de sentido: frenado suave antes de cambiar de dirección
          cur_speed[i] -= accel * dt * 1.5f;
          if (cur_speed[i] <= vmin) {
            cur_speed[i] = 0.0f;
            a->speed_hz = 0;
          } else {
            int32_t coast =
                (int32_t)((cur_speed[i] * cur_speed[i]) / (2.0f * accel)) + 1;
            a->target = a->run_dir ? (pos + coast) : (pos - coast);
            a->speed_hz = (uint32_t)cur_speed[i];
          }
          st = MOTOR_STATE_BRAKING;
        } else {
          // Perfil trapezoidal: acelera, crucero y frena justo al llegar al
          // objetivo
          float dist = fabsf((float)err);
          float v_brake = sqrtf(2.0f * accel * dist);
          float v_goal = (v_brake < vmax) ? v_brake : vmax;
          if (cur_speed[i] < v_goal) {
            cur_speed[i] += accel * dt;
            if (cur_speed[i] > v_goal)
              cur_speed[i] = v_goal;
          } else {
            cur_speed[i] = v_goal;
          }
          if (cur_speed[i] < vmin)
            cur_speed[i] = vmin;
          a->target = tgt_steps;
          a->run_dir = dir;
          a->speed_hz = (uint32_t)cur_speed[i];
          st = dir ? MOTOR_STATE_MOVING_CW : MOTOR_STATE_MOVING_CCW;
        }
      }

      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        g_current_error[i] = (float)err / ol_steps_per_deg(i);
        g_current_speed_hz[i] =
            (st == MOTOR_STATE_IN_POSITION)
                ? 0
                : (int32_t)(a->run_dir ? cur_speed[i] : -cur_speed[i]);
        g_motor_state[i] = st;
        xSemaphoreGive(g_data_mutex);
      }
    }
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(OL_CTRL_PERIOD_MS) > 0
                                    ? pdMS_TO_TICKS(OL_CTRL_PERIOD_MS)
                                    : 1);
  }
}

// ==============================================================================
// 8b. SECUENCIA DE HOMING AUTOMÁTICO CON 3 SWITCHES DE LÍMITE (M3 -> M2 -> M1)
//     Busca hacia ángulo negativo (CCW), retrocede ligeramente y fija 0.0°
// ==============================================================================
// Verifica que el switch de límite permanezca presionado de forma continua
// durante hold_us (3.0 s) antes de confirmar que el eje realmente está en Home.
static bool homing_confirm_switch_hold(int ax, int64_t hold_us) {
  int64_t t0 = esp_timer_get_time();
  while (!g_homing_abort && (esp_timer_get_time() - t0) < hold_us) {
    if (!limit_switch_is_pressed(ax)) {
      return false;
    }
    vTaskDelay(1);
  }
  return (!g_homing_abort && limit_switch_is_pressed(ax));
}

static void homing_sequence_task(void *pvParameters) {
  if (g_homing_active) {
    vTaskDelete(NULL);
    return;
  }
  g_homing_active = true;
  g_homing_abort = false;
  ESP_LOGI(TAG, "Iniciando Homing automático con switches (M3 -> M2 -> M1)...");

  for (int m = 0; m < NUM_MOTORS; m++) {
    g_ol_axis[m].speed_hz = 0;
    stepper_set_enable(m, true);
    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      g_motor_enabled[m] = true;
      xSemaphoreGive(g_data_mutex);
    }
  }
  vTaskDelay(pdMS_TO_TICKS(50));

  bool all_ok = true;

  // --------------------------------------------------------------------------
  // FASE 1: Secuencial M3 (Codo) -> luego M2 (Hombro) hacia atrás (run_dir = 1)
  //         Espera indefinidamente hasta tocar cada switch (funciona tanto si
  //         conectas primero 24V como si conectas primero la ESP32 y luego 24V).
  //         Hard-stop instantáneo en ISR + cancelable con STOP / MOTORES LIBRES.
  // --------------------------------------------------------------------------
  const int seq_axes[2] = {2, 1}; // 1° M3 (Codo), 2° M2 (Hombro)
  for (int s = 0; s < 2 && all_ok && !g_homing_abort; s++) {
    int ax = seq_axes[s];
    ol_axis_t *a = &g_ol_axis[ax];
    float spd_per_deg = ol_steps_per_deg(ax);

    bool confirmed = false;
    if (limit_switch_is_pressed(ax)) {
      ESP_LOGI(TAG, "Switch M%d activo al inicio; verificando 3.0 s continuo...", ax + 1);
      confirmed = homing_confirm_switch_hold(ax, 3000000LL);
      if (confirmed) {
        ESP_LOGI(TAG, "Switch Home M%d confirmado (3.0 s presionado).", ax + 1);
      } else if (!g_homing_abort) {
        ESP_LOGW(TAG, "Switch M%d no se mantuvo 3.0 s; iniciando búsqueda...", ax + 1);
      }
    }

    if (!confirmed && !g_homing_abort) {
      uint32_t ramp_hz = 80;
      a->run_dir = 1;
      a->target = a->pos + 10000;
      a->speed_hz = ramp_hz;

      int deb = 0;
      while (!g_homing_abort) {
        if (ramp_hz < 450) {
          ramp_hz += 25;
          if (ramp_hz > 450)
            ramp_hz = 450;
        }
        if (limit_switch_is_pressed(ax)) {
          deb++;
          if (deb >= 2) {
            a->speed_hz = 0;
            ESP_LOGI(TAG, "Switch Home M%d detectado; comprobando 3.0 s presionado...", ax + 1);
            if (homing_confirm_switch_hold(ax, 3000000LL)) {
              ESP_LOGI(TAG, "Switch Home M%d confirmado (3.0 s presionado).", ax + 1);
              confirmed = true;
              break;
            }
            if (!g_homing_abort) {
              ESP_LOGW(TAG, "Switch M%d se soltó antes de 3.0 s; reanudando búsqueda...", ax + 1);
              deb = 0;
              ramp_hz = 80;
              a->run_dir = 1;
              a->target = a->pos + 10000;
              a->speed_hz = ramp_hz;
            }
          }
        } else {
          deb = 0;
          a->target = a->pos + 10000;
          a->speed_hz = ramp_hz;
        }
        vTaskDelay(1); // 10 ms reales (CONFIG_FREERTOS_HZ=100)
      }
      a->speed_hz = 0;
      vTaskDelay(pdMS_TO_TICKS(60));
    }

    if (g_homing_abort) {
      all_ok = false;
      break;
    }

    // Home universal: NO retroceder; quedarse detenido presionando el switch (SW=1)
    a->speed_hz = 0;
    vTaskDelay(pdMS_TO_TICKS(60));

    if (g_homing_abort) {
      all_ok = false;
      break;
    }

    ol_set_zero(ax);
    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      g_target_deg[ax] = 0.0f;
      g_current_error[ax] = 0.0f;
      g_current_speed_hz[ax] = 0;
      g_motor_state[ax] = MOTOR_STATE_IN_POSITION;
      as5600_reset_zero_calibration(ax);
      xSemaphoreGive(g_data_mutex);
    }
    ESP_LOGI(TAG, "Homing M%d completado sobre switch (SW=1) y fijado en 0.00°.", ax + 1);
  }

  // --------------------------------------------------------------------------
  // FASE 2: M1 (Base circular) - barrido oscilatorio simétrico creciente
  //         (±15°, ±35°, ±65°, ±100°, ±140°, ±180°) centrado en la posición
  //         inicial: cubre los 360° completos SIN pasarse hacia un solo lado.
  // --------------------------------------------------------------------------
  if (all_ok && !g_homing_abort) {
    int i = 0;
    ol_axis_t *a = &g_ol_axis[0];
    float spd_per_deg = ol_steps_per_deg(0);

    bool found = false;
    if (limit_switch_is_pressed(0)) {
      ESP_LOGI(TAG, "Switch M1 activo al inicio; verificando 3.0 s continuo...");
      found = homing_confirm_switch_hold(0, 3000000LL);
      if (found) {
        ESP_LOGI(TAG, "Switch Home M1 confirmado (3.0 s presionado).");
      } else if (!g_homing_abort) {
        ESP_LOGW(TAG, "Switch M1 no se mantuvo 3.0 s; iniciando barrido...");
      }
    }
    int hit_dir = 0;
    int32_t center_pos = a->pos;

    const float sweep_amps[6] = {15.0f, 35.0f, 65.0f, 100.0f, 140.0f, 180.0f};
    for (int s = 0; s < 6 && !found && !g_homing_abort; s++) {
      const int dirs[2] = {0, 1}; // 0 = Izquierda (-), 1 = Derecha (+)
      for (int d_idx = 0; d_idx < 2 && !found && !g_homing_abort; d_idx++) {
        int dir = dirs[d_idx];
        int32_t offset = (int32_t)lroundf(sweep_amps[s] * spd_per_deg);
        a->run_dir = dir;
        a->target = (dir == 0) ? (center_pos - offset) : (center_pos + offset);
        uint32_t m1_hz = 100;
        a->speed_hz = m1_hz;

        int deb_m1 = 0;
        int64_t seg_start_us = esp_timer_get_time();
        while (!g_homing_abort &&
               (esp_timer_get_time() - seg_start_us) < 60000000LL) {
          if (m1_hz < 500) {
            m1_hz += 30;
            if (m1_hz > 500)
              m1_hz = 500;
            a->speed_hz = m1_hz;
          }
          if (limit_switch_is_pressed(0)) {
            deb_m1++;
            if (deb_m1 >= 2) {
              a->speed_hz = 0;
              ESP_LOGI(TAG, "Switch Home M1 detectado; comprobando 3.0 s presionado...");
              if (homing_confirm_switch_hold(0, 3000000LL)) {
                found = true;
                hit_dir = dir;
                ESP_LOGI(TAG, "Switch Home M1 confirmado (3.0 s presionado).");
                break;
              }
              if (!g_homing_abort) {
                ESP_LOGW(TAG, "Switch M1 se soltó antes de 3.0 s; reanudando barrido...");
                deb_m1 = 0;
                m1_hz = 100;
                a->run_dir = dir;
                a->speed_hz = m1_hz;
              }
            }
          } else {
            deb_m1 = 0;
          }
          if (dir ? (a->pos >= a->target) : (a->pos <= a->target)) {
            break;
          }
          vTaskDelay(1);
        }
        a->speed_hz = 0;
        vTaskDelay(pdMS_TO_TICKS(50));
      }
    }

    if (!found) {
      ESP_LOGE(
          TAG,
          "Timeout en Homing oscilatorio de M1: switch GPIO %d no detectado.",
          g_home_sw_pins[0]);
      printf("$ALARM,HOMING_TIMEOUT,M1*00\r\n");
      all_ok = false;
    } else {
      // Home universal: NO retroceder; quedarse detenido presionando el switch M1 (SW=1)
      (void)hit_dir;
      a->speed_hz = 0;
      vTaskDelay(pdMS_TO_TICKS(60));

      ol_set_zero(i);
      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_target_deg[i] = 0.0f;
        g_current_error[i] = 0.0f;
        g_current_speed_hz[i] = 0;
        g_motor_state[i] = MOTOR_STATE_IN_POSITION;
        as5600_reset_zero_calibration(i);
        xSemaphoreGive(g_data_mutex);
      }
      ESP_LOGI(TAG, "Homing M1 completado sobre switch (SW=1) y fijado en 0.00°.");
    }
  }

  if (!all_ok) {
    // Si hubo timeout en algún eje, fijar target a la posición actual para evitar retroceso brusco
    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      for (int m = 0; m < NUM_MOTORS; m++) {
        g_target_deg[m] = ol_pos_deg(m);
        g_ol_axis[m].target = g_ol_axis[m].pos;
      }
      xSemaphoreGive(g_data_mutex);
    }
  }
  g_homing_active = false;
  if (all_ok) {
    printf("$ACK,0,HOMING_OK*00\r\n");
    ESP_LOGI(TAG, "Homing completo de los 3 ejes finalizado con éxito.");
  }
  vTaskDelete(NULL);
}

// ==============================================================================
// 9. SECUENCIA DE JUGADA DEL GATO (PICK AND PLACE AUTOMÁTICO CON ELEVACIÓN
// HOVER)
// ==============================================================================
static void play_cell_sequence_task(void *pvParameters) {
  int cell_idx = (int)(intptr_t)pvParameters;
  if (cell_idx < 0 || cell_idx >= NUM_CELLS) {
    vTaskDelete(NULL);
    return;
  }

  ESP_LOGI(TAG, "Iniciando Pick & Place suave en Casilla %d del Gato...",
           cell_idx + 1);

  // 1. Ir a posición de aproximación sobre el dispensador (Pick Hover)
  if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_target_deg[0] = g_pick_pose.j1;
    g_target_deg[1] = g_pick_pose.j2 - 15.0f; // Elevado sobre dispensador
    g_target_deg[2] = g_pick_pose.j3;
    g_motor_enabled[0] = true;
    g_motor_enabled[1] = true;
    g_motor_enabled[2] = true;
    xSemaphoreGive(g_data_mutex);
  }
  vTaskDelay(pdMS_TO_TICKS(1400));

  // 2. Descender al Dispensador de Fichas (Pick)
  if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_target_deg[0] = g_pick_pose.j1;
    g_target_deg[1] = g_pick_pose.j2;
    g_target_deg[2] = g_pick_pose.j3;
    xSemaphoreGive(g_data_mutex);
  }
  vTaskDelay(pdMS_TO_TICKS(1000));

  // 3. Cerrar Pinza Servo SG90 para sujetar ficha
  gripper_set_state(true);
  vTaskDelay(pdMS_TO_TICKS(500));

  // 4. Elevar ficha del dispensador (Pick Hover)
  if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_target_deg[1] = g_pick_pose.j2 - 15.0f;
    xSemaphoreGive(g_data_mutex);
  }
  vTaskDelay(pdMS_TO_TICKS(1000));

  // 5. Mover a la altura de aproximación (Hover Z=8cm) sobre la casilla destino
  if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_target_deg[0] = g_cell_hover_poses[cell_idx].j1;
    g_target_deg[1] = g_cell_hover_poses[cell_idx].j2;
    g_target_deg[2] = g_cell_hover_poses[cell_idx].j3;
    xSemaphoreGive(g_data_mutex);
  }
  vTaskDelay(pdMS_TO_TICKS(1600));

  // 6. Descender a la posición de colocación de la casilla en el tablero
  // (Z=3cm)
  if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_target_deg[0] = g_cell_poses[cell_idx].j1;
    g_target_deg[1] = g_cell_poses[cell_idx].j2;
    g_target_deg[2] = g_cell_poses[cell_idx].j3;
    xSemaphoreGive(g_data_mutex);
  }
  vTaskDelay(pdMS_TO_TICKS(1000));

  // 7. Abrir Pinza Servo SG90 para liberar ficha
  gripper_set_state(false);
  vTaskDelay(pdMS_TO_TICKS(500));

  // 8. Retraer a altura Hover para evitar colisiones con las fichas del tablero
  if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_target_deg[0] = g_cell_hover_poses[cell_idx].j1;
    g_target_deg[1] = g_cell_hover_poses[cell_idx].j2;
    g_target_deg[2] = g_cell_hover_poses[cell_idx].j3;
    xSemaphoreGive(g_data_mutex);
  }
  vTaskDelay(pdMS_TO_TICKS(1200));

  // 9. Retornar a postura HOME
  if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_target_deg[0] = g_home_pose.j1;
    g_target_deg[1] = g_home_pose.j2;
    g_target_deg[2] = g_home_pose.j3;
    xSemaphoreGive(g_data_mutex);
  }

  ESP_LOGI(TAG, "Jugada en Casilla %d completada con éxito.", cell_idx + 1);
  vTaskDelete(NULL);
}

// ==============================================================================
// 10. APP_MAIN (INICIALIZACIÓN, PARSER DE COMANDOS Y TELEMETRÍA)
// ==============================================================================
void app_main(void) {
  // Deshabilitar detector de brownout por hardware para evitar bucle de
  // reinicios continuos por caídas de tensión en cables USB largos o
  // protoboards
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  ESP_LOGI(TAG, "==========================================================");
  ESP_LOGI(TAG,
           "   ROBOT 3 GDL JUGADOR DE GATO (ESP32-S3 + 3x TB6600 + 3x AS5600)");
  ESP_LOGI(TAG, "   - 3 Buses I2C Dedicados (Sin Mux):");
  ESP_LOGI(TAG, "     * M1: SDA=GPIO 1, SCL=GPIO 2  (Base)");
  ESP_LOGI(TAG, "     * M2: SDA=GPIO 8, SCL=GPIO 9  (Hombro)");
  ESP_LOGI(TAG, "     * M3: SDA=GPIO 10, SCL=GPIO 11 (Codo)");
  ESP_LOGI(TAG, "   - Drivers TB6600 (Lazo Abierto GPTimer 40 kHz):");
  ESP_LOGI(TAG,
           "     * M1: PUL=GPIO 4, DIR=GPIO 5, ENA=GPIO 6   | SW_HOME=GPIO 18");
  ESP_LOGI(
      TAG,
      "     * M2: PUL=GPIO 15, DIR=GPIO 16, ENA=GPIO 17 | SW_HOME=GPIO 21");
  ESP_LOGI(
      TAG,
      "     * M3: PUL=GPIO 12, DIR=GPIO 13, ENA=GPIO 14 | SW_HOME=GPIO 38");
  ESP_LOGI(TAG, "   - Herramienta Gripper: GPIO 7");
  ESP_LOGI(TAG, "==========================================================");

  g_data_mutex = xSemaphoreCreateMutex();

  // 1. Inicializar Memoria Flash NVS
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);
  nvs_load_settings();

  // 2. Inicializar los 3 Buses I2C Dedicados para los Encoders AS5600 (con
  // auto-detección de inversión SDA/SCL)
  int detected_count = 0;
  for (int m = 0; m < NUM_MOTORS; m++) {
    ESP_ERROR_CHECK(soft_i2c_init_bus(g_encoder_buses[m].sda_io,
                                      g_encoder_buses[m].scl_io));
    int sda_lvl = gpio_get_level(g_encoder_buses[m].sda_io);
    int scl_lvl = gpio_get_level(g_encoder_buses[m].scl_io);
    uint8_t probe_st = 0;
    esp_err_t probe_err = as5600_read_bytes_bus(
        g_encoder_buses[m].sda_io, g_encoder_buses[m].scl_io, AS5600_REG_STATUS,
        &probe_st, 1);

    // Si no responde, probar si SDA y SCL están invertidos en ese mismo par de
    // pines
    if (probe_err != ESP_OK) {
      gpio_num_t swapped_sda = g_encoder_buses[m].scl_io;
      gpio_num_t swapped_scl = g_encoder_buses[m].sda_io;
      esp_err_t swap_err = as5600_read_bytes_bus(
          swapped_sda, swapped_scl, AS5600_REG_STATUS, &probe_st, 1);
      if (swap_err == ESP_OK) {
        g_encoder_buses[m].sda_io = swapped_sda;
        g_encoder_buses[m].scl_io = swapped_scl;
        probe_err = ESP_OK;
        ESP_LOGI(TAG,
                 "Encoder Motor %d detectado con SDA/SCL invertidos -> "
                 "auto-corregido a SDA=GPIO %d | SCL=GPIO %d",
                 m + 1, swapped_sda, swapped_scl);
      }
    }

    if (probe_err == ESP_OK) {
      detected_count++;
      ESP_LOGI(TAG,
               "Encoder Motor %d (AS5600) OK en SDA=GPIO %d (%d) | SCL=GPIO %d "
               "(%d) (STATUS=0x%02X)",
               m + 1, g_encoder_buses[m].sda_io, sda_lvl,
               g_encoder_buses[m].scl_io, scl_lvl, probe_st);
    } else {
      ESP_LOGW(TAG,
               "Encoder Motor %d NO responde en SDA=GPIO %d (nivel=%d) | "
               "SCL=GPIO %d (nivel=%d) (Revise conexiones)",
               m + 1, g_encoder_buses[m].sda_io, sda_lvl,
               g_encoder_buses[m].scl_io, scl_lvl);
    }
  }

  // Escáner de diagnóstico en GPIOs I2C si falta algún encoder
  if (detected_count < NUM_MOTORS) {
    ESP_LOGI(TAG, "Escaneando pines I2C en busca de sensores AS5600 (0x36)...");
    const gpio_num_t scan_pins[] = {GPIO_NUM_1, GPIO_NUM_2,  GPIO_NUM_8,
                                    GPIO_NUM_9, GPIO_NUM_10, GPIO_NUM_11};
    const int num_scan = sizeof(scan_pins) / sizeof(scan_pins[0]);
    for (int i = 0; i < num_scan; i++) {
      if (gpio_get_level(scan_pins[i]) == 0)
        continue;
      for (int j = 0; j < num_scan; j++) {
        if (i == j || gpio_get_level(scan_pins[j]) == 0)
          continue;
        uint8_t st_val = 0;
        if (as5600_read_bytes_bus(scan_pins[i], scan_pins[j], AS5600_REG_STATUS,
                                  &st_val, 1) == ESP_OK) {
          ESP_LOGI(TAG,
                   ">>> ENCONTRADO AS5600 (0x36) en SDA=GPIO %d | SCL=GPIO %d "
                   "(STATUS=0x%02X) <<<",
                   scan_pins[i], scan_pins[j], st_val);
        }
      }
    }
  }

  // 3. Inicializar Hardware de los 3 Drivers Steppers (LEDC PWM Independiente)
  ESP_ERROR_CHECK(steppers_hardware_init());
  for (int i = 0; i < NUM_MOTORS; i++) {
    stepper_set_hw_speed(i, 0, 0);
    stepper_set_enable(i, true);
  }
  ESP_LOGI(
      TAG,
      "Drivers Steppers TB6600 inicializados con torque de retención firme.");

  // Pre-leer encoders para información inicial; la posición de control arranca
  // en 0.0° (micropasos)
  for (int m = 0; m < NUM_MOTORS; m++) {
    as5600_reading_t r = {0};
    as5600_read_motor(m, &r);
    g_last_reading[m] = r;
    g_target_deg[m] = 0.0f;
    ol_set_zero(m);
    g_motor_enabled[m] =
        true; // Motores energizados y firmes en su postura actual
  }

  // 4. Periférico UART (115200 Baudios, 8N1, Buffer Circular 1024 Bytes)
  const uart_config_t uart_config = {
      .baud_rate = 115200,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .source_clk = UART_SCLK_DEFAULT,
  };
  uart_param_config(UART_NUM_0, &uart_config);
  uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);

  // 5. Tarea de Control en Core 1 a 100 Hz
  xTaskCreatePinnedToCore(steppers_control_task, "steppers_ctrl", 4096, NULL, 5,
                          NULL, 1);

  // 6. Auto-Homing al conectar/energizar la ESP32-S3 (M3/M2 hacia atrás + M1 barrido ±10°..±180°)
  vTaskDelay(pdMS_TO_TICKS(300));
  // Auto-Homing al arrancar deshabilitado para evitar conflictos al conectar o liberar torque
  // xTaskCreatePinnedToCore(homing_sequence_task, "homing_sw", 4096, NULL, 6, NULL, 1);

  char rx_buf[128];
  int rx_idx = 0;
  bool in_frame = false;
  uint32_t err_checksum_count = 0;
  uint32_t err_overflow_count = 0;
  uint32_t err_out_of_range_count = 0;

  int telemetry_timer = 0;

  while (1) {
    // --- A. Lectura No Bloqueante de UART0 y USB Serial/JTAG (COM nativo
    // ESP32-S3) ---
    uint8_t ch = 0;
    int len = uart_read_bytes(UART_NUM_0, &ch, 1, 0);
    if (len <= 0) {
      len = (int)usb_serial_jtag_ll_read_rxfifo(&ch, 1);
    }
    while (len > 0) {
      if (ch == '$') {
        in_frame = true;
        rx_idx = 0;
      } else if (in_frame) {
        if (ch == '\r' || ch == '\n') {
          if (rx_idx > 0) {
            rx_buf[rx_idx] = '\0';
            in_frame = false;

            // Validación de Integridad por Checksum XOR
            char *star_ptr = strrchr(rx_buf, '*');
            if (star_ptr != NULL) {
              *star_ptr = '\0';
              char *payload = rx_buf;
              char *received_cs_str = star_ptr + 1;
              uint32_t received_cs =
                  (uint32_t)strtoul(received_cs_str, NULL, 16);

              uint8_t calc_cs = 0;
              for (size_t k = 0; k < strlen(payload); k++) {
                calc_cs ^= (uint8_t)payload[k];
              }

              if (calc_cs != (uint8_t)received_cs) {
                err_checksum_count++;
                printf("$NACK,0,ERR_CHECKSUM,CALC_%02X*00\r\n", calc_cs);
                fflush(stdout);
              } else {
                int seq = 0;
                int motor_id = 0;
                char cmd[16] = {0};
                float p1 = 0, p2 = 0, p3 = 0;
                int parsed = sscanf(payload, "PKT,%d,%d,%15[^,],%f,%f,%f", &seq,
                                    &motor_id, cmd, &p1, &p2, &p3);

                if (parsed >= 3) {
                  // 1. Movimiento Sincronizado Simultáneo (3 Motores en grados
                  // de Reductor 31:1)
                  if (strcmp(cmd, "POS_ALL") == 0 ||
                      strcmp(cmd, "ANGLES") == 0 ||
                      strcmp(cmd, "MOVE_ALL") == 0 ||
                      strcmp(cmd, "SYNC") == 0) {
                    float t1 = p1;
                    float t2 = p2;
                    float t3 = p3;

                    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                        pdTRUE) {
                      g_target_deg[0] = t1;
                      g_motor_enabled[0] = true;
                      g_target_deg[1] = t2;
                      g_motor_enabled[1] = true;
                      g_target_deg[2] = t3;
                      g_motor_enabled[2] = true;
                      xSemaphoreGive(g_data_mutex);
                    }
                    printf("$ACK,%d,POS_ALL_OK,%.2f,%.2f,%.2f*00\r\n", seq, t1,
                           t2, t3);

                    // 2. Movimiento Individual de Motor (en grados de Reductor
                    // 31:1)
                  } else if (strcmp(cmd, "POS") == 0 ||
                             strcmp(cmd, "GOTO") == 0) {
                    float target = p1;
                    if (motor_id >= 1 && motor_id <= NUM_MOTORS) {
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        g_target_deg[motor_id - 1] = target;
                        g_motor_enabled[motor_id - 1] = true;
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,POS_OK,M%d,%.2f*00\r\n", seq, motor_id,
                             target);
                    } else if (motor_id == 0) {
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        for (int m = 0; m < NUM_MOTORS; m++) {
                          g_target_deg[m] = target;
                          g_motor_enabled[m] = true;
                        }
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,POS_OK,ALL,%.2f*00\r\n", seq, target);
                    } else {
                      err_out_of_range_count++;
                      printf("$NACK,%d,ERR_INVALID_MOTOR*00\r\n", seq);
                    }

                    // 2b. Movimiento por Vueltas de Motor NEMA 17 (31 vueltas =
                    // 360° Reductor)
                  } else if (strcmp(cmd, "TURNS") == 0) {
                    float turns = p1;
                    float target = (turns / GEAR_RATIO_CYCLOIDAL) * 360.0f;
                    if (motor_id >= 1 && motor_id <= NUM_MOTORS) {
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        g_target_deg[motor_id - 1] = target;
                        g_motor_enabled[motor_id - 1] = true;
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,TURNS_OK,M%d,%.2f_TURNS,%.2f_DEG*00\r\n",
                             seq, motor_id, turns, target);
                    } else if (motor_id == 0) {
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        for (int m = 0; m < NUM_MOTORS; m++) {
                          g_target_deg[m] = target;
                          g_motor_enabled[m] = true;
                        }
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,TURNS_ALL_OK,%.2f_TURNS,%.2f_DEG*00\r\n",
                             seq, turns, target);
                    } else {
                      err_out_of_range_count++;
                      printf("$NACK,%d,ERR_INVALID_MOTOR*00\r\n", seq);
                    }

                    // 3. Jugada en Casilla del Gato (Pick & Place)
                  } else if (strcmp(cmd, "PLAY_CELL") == 0) {
                    int cell = (int)p1 - 1;
                    if (cell >= 0 && cell < NUM_CELLS) {
                      xTaskCreate(play_cell_sequence_task, "play_seq", 3072,
                                  (void *)(intptr_t)cell, 4, NULL);
                      printf("$ACK,%d,PLAY_CELL_OK,%d*00\r\n", seq, cell + 1);
                    } else {
                      err_out_of_range_count++;
                      printf("$NACK,%d,ERR_CELL_OUT_OF_RANGE*00\r\n", seq);
                    }

                    // 4. Control de la Pinza Servo SG90 (GRIPPER: 0=Abrir, 1=Cerrar, >1=Ángulo; GRIPPER_ANG: ángulo exacto 0..180°)
                  } else if (strcmp(cmd, "GRIPPER_ANG") == 0) {
                    g_gripper_active = (fabsf(p1 - SERVO_ANGLE_CLOSE_DEG) < fabsf(p1 - SERVO_ANGLE_OPEN_DEG));
                    gripper_set_angle(p1);
                    printf("$ACK,%d,GRIPPER_OK,%.1f*00\r\n", seq, p1);

                  } else if (strcmp(cmd, "GRIPPER") == 0) {
                    if (p1 > 1.5f) {
                      g_gripper_active = true;
                      gripper_set_angle(p1);
                      printf("$ACK,%d,GRIPPER_OK,%.1f*00\r\n", seq, p1);
                    } else {
                      bool state = (p1 != 0.0f);
                      gripper_set_state(state);
                      printf("$ACK,%d,GRIPPER_OK,%d*00\r\n", seq, state ? 1 : 0);
                    }

                    // 5. Paro de Emergencia Jerárquico (Individual o Global)
                  } else if (strcmp(cmd, "STOP") == 0 ||
                             strcmp(cmd, "ESTOP") == 0 ||
                             strcmp(cmd, "BRAKE") == 0) {
                    g_homing_abort = true;
                    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                        pdTRUE) {
                      if (motor_id == 0) {
                        for (int m = 0; m < NUM_MOTORS; m++) {
                          g_motor_enabled[m] = false;
                          stepper_set_hw_speed(m, 0, 0);
                          stepper_set_enable(m, false);
                        }
                      } else if (motor_id >= 1 && motor_id <= NUM_MOTORS) {
                        g_motor_enabled[motor_id - 1] = false;
                        stepper_set_hw_speed(motor_id - 1, 0, 0);
                        stepper_set_enable(motor_id - 1, false);
                      }
                      xSemaphoreGive(g_data_mutex);
                    }
                    printf("$ACK,%d,STOP_OK,M%d*00\r\n", seq, motor_id);

                    // 6. Calibración de Posición Cero (Guardar Cero actual en
                    // Flash NVS)
                  } else if (strcmp(cmd, "ZERO") == 0 ||
                             strcmp(cmd, "SET_ZERO") == 0 ||
                             strcmp(cmd, "SAVE_GAME") == 0) {
                    if (motor_id >= 1 && motor_id <= NUM_MOTORS) {
                      int ax = motor_id - 1;
                      float raw = 0.0f;
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) ==
                          pdTRUE) {
                        raw = g_last_reading[ax].valid
                                  ? g_last_reading[ax].raw_deg
                                  : s_last_valid[ax].raw_deg;
                        as5600_reset_zero_calibration(ax);
                        ol_set_zero(ax);
                        g_last_reading[ax].calibrated_deg = 0.0f;
                        g_last_reading[ax].joint_angle_deg = 0.0f;
                        g_last_reading[ax].multiturn_total_deg = raw;
                        g_target_deg[ax] = 0.0f;
                        g_motor_enabled[ax] = true;
                        xSemaphoreGive(g_data_mutex);
                      }
                      nvs_save_zero_offset(ax, raw);
                      printf("$ACK,%d,SAVE_GAME_OK,M%d,0.00*00\r\n", seq,
                             motor_id);
                    } else if (motor_id == 0) {
                      float new_raws[NUM_MOTORS] = {0.0f};
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) ==
                          pdTRUE) {
                        for (int ax = 0; ax < NUM_MOTORS; ax++) {
                          float raw = g_last_reading[ax].valid
                                          ? g_last_reading[ax].raw_deg
                                          : s_last_valid[ax].raw_deg;
                          new_raws[ax] = raw;
                          as5600_reset_zero_calibration(ax);
                          ol_set_zero(ax);
                          g_last_reading[ax].calibrated_deg = 0.0f;
                          g_last_reading[ax].joint_angle_deg = 0.0f;
                          g_last_reading[ax].multiturn_total_deg = raw;
                          g_target_deg[ax] = 0.0f;
                          g_motor_enabled[ax] = true;
                        }
                        xSemaphoreGive(g_data_mutex);
                      }
                      nvs_save_all_zero_offsets(new_raws);
                      printf("$ACK,%d,SAVE_GAME_ALL_OK*00\r\n", seq);
                    }

                    // 6b. Cargar Partida Guardada (Recuperar Cero de Flash NVS
                    // y regresar suavemente a la postura cero calibrada 0.0°)
                  } else if (strcmp(cmd, "LOAD_GAME") == 0 ||
                             strcmp(cmd, "LOAD_ZERO") == 0) {
                    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                        pdTRUE) {
                      nvs_load_settings();
                      for (int ax = 0; ax < NUM_MOTORS; ax++) {
                        s_first_read[ax] = true;
                        g_target_deg[ax] =
                            0.0f; // Regresa a la postura cero calibrada (0.0°)
                        g_motor_enabled[ax] = true;
                      }
                      xSemaphoreGive(g_data_mutex);
                    }
                    printf("$ACK,%d,LOAD_GAME_OK,%.2f,%.2f,%.2f*00\r\n", seq,
                           g_zero_offset_deg[0], g_zero_offset_deg[1],
                           g_zero_offset_deg[2]);

                    // 6c. Motores Libres (Desactivar fuerza para mover y
                    // acomodar a mano)
                  } else if (strcmp(cmd, "FREE") == 0 ||
                             strcmp(cmd, "MOTORS_FREE") == 0 ||
                             strcmp(cmd, "TORQUE_OFF") == 0) {
                    g_homing_abort = true;
                    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                        pdTRUE) {
                      for (int ax = 0; ax < NUM_MOTORS; ax++) {
                        g_motor_enabled[ax] = false;
                        stepper_set_hw_speed(ax, 0, 0);
                        stepper_set_enable(ax, false);
                      }
                      xSemaphoreGive(g_data_mutex);
                    }
                    printf("$ACK,%d,MOTORS_FREE_OK*00\r\n", seq);

                    // 6d. Bloquear Motores (Activar torque de retención suave
                    // en postura actual)
                  } else if (strcmp(cmd, "LOCK") == 0 ||
                             strcmp(cmd, "MOTORS_LOCK") == 0 ||
                             strcmp(cmd, "TORQUE_ON") == 0 ||
                             strcmp(cmd, "ENABLE") == 0) {
                    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                        pdTRUE) {
                      for (int ax = 0; ax < NUM_MOTORS; ax++) {
                        g_target_deg[ax] = ol_pos_deg(ax);
                        g_motor_enabled[ax] = true;
                        stepper_set_enable(ax, true);
                      }
                      xSemaphoreGive(g_data_mutex);
                    }
                    printf("$ACK,%d,MOTORS_LOCK_OK*00\r\n", seq);

                    // 6e. Borrar Offset de Cero (Ángulo Absoluto)
                  } else if (strcmp(cmd, "RESET_ZERO") == 0) {
                    if (motor_id >= 1 && motor_id <= NUM_MOTORS) {
                      int ax = motor_id - 1;
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        nvs_save_zero_offset(ax, 0.0f);
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,RESET_ZERO_OK,M%d*00\r\n", seq, motor_id);
                    } else if (motor_id == 0) {
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        for (int ax = 0; ax < NUM_MOTORS; ax++) {
                          nvs_save_zero_offset(ax, 0.0f);
                        }
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,RESET_ZERO_OK,M0*00\r\n", seq);
                    }

                    // 7. Retorno a Origen (HOME)
                  } else if (strcmp(cmd, "HOME") == 0) {
                    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                        pdTRUE) {
                      g_target_deg[0] = g_home_pose.j1;
                      g_target_deg[1] = g_home_pose.j2;
                      g_target_deg[2] = g_home_pose.j3;
                      g_motor_enabled[0] = true;
                      g_motor_enabled[1] = true;
                      g_motor_enabled[2] = true;
                      xSemaphoreGive(g_data_mutex);
                    }
                    printf("$ACK,%d,HOME_OK*00\r\n", seq);

                    // 7a. Homing Automático con 3 Switches de Límite
                  } else if (strcmp(cmd, "HOMING") == 0 ||
                             strcmp(cmd, "HOME_SW") == 0) {
                    if (!g_homing_active) {
                      xTaskCreatePinnedToCore(homing_sequence_task, "homing_sw",
                                              4096, NULL, 6, NULL, 1);
                    }
                    printf("$ACK,%d,HOMING_STARTED*00\r\n", seq);

                    // 7b. Ir Directo a Casilla del Gato (1 a 9)
                  } else if (strcmp(cmd, "CELL") == 0 ||
                             strcmp(cmd, "GOTO_CELL") == 0) {
                    int c_num = (int)p1;
                    if (c_num >= 1 && c_num <= NUM_CELLS) {
                      int c_idx = c_num - 1;
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        g_target_deg[0] = g_cell_poses[c_idx].j1;
                        g_target_deg[1] = g_cell_poses[c_idx].j2;
                        g_target_deg[2] = g_cell_poses[c_idx].j3;
                        g_motor_enabled[0] = true;
                        g_motor_enabled[1] = true;
                        g_motor_enabled[2] = true;
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,CELL_OK,%d,%.2f,%.2f,%.2f*00\r\n", seq,
                             c_num, g_cell_poses[c_idx].j1,
                             g_cell_poses[c_idx].j2, g_cell_poses[c_idx].j3);
                    } else {
                      err_out_of_range_count++;
                      printf("$NACK,%d,ERR_CELL_OUT_OF_RANGE*00\r\n", seq);
                    }

                    // 7c. Ir a Altura de Aproximación Hover sobre Casilla (1 a
                    // 9)
                  } else if (strcmp(cmd, "HOVER_CELL") == 0) {
                    int c_num = (int)p1;
                    if (c_num >= 1 && c_num <= NUM_CELLS) {
                      int c_idx = c_num - 1;
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        g_target_deg[0] = g_cell_hover_poses[c_idx].j1;
                        g_target_deg[1] = g_cell_hover_poses[c_idx].j2;
                        g_target_deg[2] = g_cell_hover_poses[c_idx].j3;
                        g_motor_enabled[0] = true;
                        g_motor_enabled[1] = true;
                        g_motor_enabled[2] = true;
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,HOVER_CELL_OK,%d,%.2f,%.2f,%.2f*00\r\n",
                             seq, c_num, g_cell_hover_poses[c_idx].j1,
                             g_cell_hover_poses[c_idx].j2,
                             g_cell_hover_poses[c_idx].j3);
                    } else {
                      err_out_of_range_count++;
                      printf("$NACK,%d,ERR_CELL_OUT_OF_RANGE*00\r\n", seq);
                    }

                    // 7d. Configuración de Límites Angulares de Seguridad
                  } else if (strcmp(cmd, "LIMITS") == 0 ||
                             strcmp(cmd, "SET_LIMITS") == 0) {
                    float lmin = p1;
                    float lmax = p2;
                    if (lmin > lmax) {
                      float tmp = lmin;
                      lmin = lmax;
                      lmax = tmp;
                    }
                    if (motor_id >= 1 && motor_id <= NUM_MOTORS) {
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        nvs_save_limits(motor_id - 1, lmin, lmax);
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,LIMITS_OK,M%d,%.1f,%.1f*00\r\n", seq,
                             motor_id, lmin, lmax);
                    } else if (motor_id == 0) {
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        for (int m = 0; m < NUM_MOTORS; m++) {
                          nvs_save_limits(m, lmin, lmax);
                        }
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,LIMITS_ALL_OK,%.1f,%.1f*00\r\n", seq,
                             lmin, lmax);
                    } else {
                      err_out_of_range_count++;
                      printf("$NACK,%d,ERR_INVALID_MOTOR*00\r\n", seq);
                    }

                    // 7e. Consulta de Límites Actuales
                  } else if (strcmp(cmd, "GET_LIMITS") == 0) {
                    printf("$ACK,%d,LIMITS,1:%.1f:%.1f,2:%.1f:%.1f,3:%.1f:%.1f*"
                           "00\r\n",
                           seq, g_limit_min_deg[0], g_limit_max_deg[0],
                           g_limit_min_deg[1], g_limit_max_deg[1],
                           g_limit_min_deg[2], g_limit_max_deg[2]);

                    // 8. Guardar Slot de Memoria en NVS
                  } else if (strcmp(cmd, "SAVE_SLOT") == 0) {
                    int slot = (int)p1;
                    float angle = p2;
                    if (motor_id >= 1 && motor_id <= NUM_MOTORS) {
                      nvs_save_slot_position(motor_id - 1, slot, angle);
                      printf("$ACK,%d,SAVE_SLOT_OK,M%d,%d,%.2f*00\r\n", seq,
                             motor_id, slot, angle);
                    }

                    // 11. Cargar Slot de Memoria
                  } else if (strcmp(cmd, "GOTO_SLOT") == 0) {
                    int slot = (int)p1;
                    if (slot >= 1 && slot <= MAX_PRESET_SLOTS &&
                        motor_id >= 1 && motor_id <= NUM_MOTORS) {
                      float target = g_saved_slots[motor_id - 1][slot - 1];
                      if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                          pdTRUE) {
                        g_target_deg[motor_id - 1] = target;
                        g_motor_enabled[motor_id - 1] = true;
                        xSemaphoreGive(g_data_mutex);
                      }
                      printf("$ACK,%d,GOTO_SLOT_OK,M%d,%d,%.2f*00\r\n", seq,
                             motor_id, slot, target);
                    }

                    // 12. Diagnóstico de Conexión de Encoders AS5600
                  } else if (strcmp(cmd, "CHECK_ENC") == 0 ||
                             strcmp(cmd, "TEST_ENC") == 0) {
                    as5600_reading_t r_copy[NUM_MOTORS];
                    if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                        pdTRUE) {
                      for (int m = 0; m < NUM_MOTORS; m++) {
                        r_copy[m] = g_last_reading[m];
                      }
                      xSemaphoreGive(g_data_mutex);
                    }
                    printf("$ACK,%d,ENC_STATUS,1:%d:%d:%d,2:%d:%d:%d,3:%d:%d:%"
                           "d*00\r\n",
                           seq, r_copy[0].valid ? 1 : 0,
                           r_copy[0].magnet_detected ? 1 : 0,
                           r_copy[0].raw_angle, r_copy[1].valid ? 1 : 0,
                           r_copy[1].magnet_detected ? 1 : 0,
                           r_copy[1].raw_angle, r_copy[2].valid ? 1 : 0,
                           r_copy[2].magnet_detected ? 1 : 0,
                           r_copy[2].raw_angle);

                    printf("\n========================================\n");
                    printf(" DIAGNOSTICO DE CONEXION ENCODERS AS5600\n");
                    printf("========================================\n");
                    for (int m = 0; m < NUM_MOTORS; m++) {
                      const char *st_name = "DESCONECTADO (ERROR I2C)";
                      if (g_last_reading[m].valid) {
                        if (g_last_reading[m].magnet_detected) {
                          st_name = "CONECTADO (IMAN OPTIMO)";
                        } else if (g_last_reading[m].magnet_too_weak) {
                          st_name = "I2C OK (IMAN MUY DEBIL)";
                        } else {
                          st_name = "I2C OK (SIN IMAN DETECTADO)";
                        }
                      }
                      printf("M%d (SDA: %2d, SCL: %2d): %s | Raw: %4d | Ang: "
                             "%6.2f deg\n",
                             m + 1, g_encoder_buses[m].sda_io,
                             g_encoder_buses[m].scl_io, st_name,
                             g_last_reading[m].raw_angle,
                             g_last_reading[m].calibrated_deg);
                    }
                    printf("========================================\n\n");

                  } else {
                    printf("$NACK,%d,ERR_UNKNOWN_CMD*00\r\n", seq);
                  }
                  fflush(stdout);
                }
              }
            }
          }
        } else if (rx_idx < (int)sizeof(rx_buf) - 1) {
          rx_buf[rx_idx++] = (char)ch;
        } else {
          err_overflow_count++;
          in_frame = false;
          rx_idx = 0;
        }
      } else {
        // Compatibilidad con comandos ASCII simples de consola o software
        // heredado
        if (ch == '\r' || ch == '\n') {
          if (rx_idx > 0) {
            rx_buf[rx_idx] = '\0';
            if (strncmp(rx_buf, "CELL:", 5) == 0) {
              int c_num = atoi(rx_buf + 5);
              if (c_num >= 1 && c_num <= NUM_CELLS) {
                int c_idx = c_num - 1;
                if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                  g_target_deg[0] = g_cell_poses[c_idx].j1;
                  g_target_deg[1] = g_cell_poses[c_idx].j2;
                  g_target_deg[2] = g_cell_poses[c_idx].j3;
                  g_motor_enabled[0] = true;
                  g_motor_enabled[1] = true;
                  g_motor_enabled[2] = true;
                  xSemaphoreGive(g_data_mutex);
                }
                printf("ACK:CELL=%d (%.2f, %.2f, %.2f)\n", c_num,
                       g_cell_poses[c_idx].j1, g_cell_poses[c_idx].j2,
                       g_cell_poses[c_idx].j3);
              }
            } else if (strncmp(rx_buf, "HOVER:", 6) == 0) {
              int c_num = atoi(rx_buf + 6);
              if (c_num >= 1 && c_num <= NUM_CELLS) {
                int c_idx = c_num - 1;
                if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                  g_target_deg[0] = g_cell_hover_poses[c_idx].j1;
                  g_target_deg[1] = g_cell_hover_poses[c_idx].j2;
                  g_target_deg[2] = g_cell_hover_poses[c_idx].j3;
                  g_motor_enabled[0] = true;
                  g_motor_enabled[1] = true;
                  g_motor_enabled[2] = true;
                  xSemaphoreGive(g_data_mutex);
                }
                printf("ACK:HOVER=%d (%.2f, %.2f, %.2f)\n", c_num,
                       g_cell_hover_poses[c_idx].j1,
                       g_cell_hover_poses[c_idx].j2,
                       g_cell_hover_poses[c_idx].j3);
              }
            } else if (strncmp(rx_buf, "LIMITS:", 7) == 0) {
              int mid = 0;
              float lmin = 0, lmax = 0;
              if (sscanf(rx_buf + 7, "%d,%f,%f", &mid, &lmin, &lmax) >= 3) {
                if (mid >= 1 && mid <= NUM_MOTORS && lmin < lmax) {
                  if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) ==
                      pdTRUE) {
                    nvs_save_limits(mid - 1, lmin, lmax);
                    xSemaphoreGive(g_data_mutex);
                  }
                  printf("ACK:LIMITS=M%d,[%.1f,%.1f]\n", mid, lmin, lmax);
                }
              }
            } else if (strcmp(rx_buf, "GET_LIMITS") == 0) {
              printf(
                  "ACK:LIMITS=M1:[%.1f,%.1f],M2:[%.1f,%.1f],M3:[%.1f,%.1f]\n",
                  g_limit_min_deg[0], g_limit_max_deg[0], g_limit_min_deg[1],
                  g_limit_max_deg[1], g_limit_min_deg[2], g_limit_max_deg[2]);
            } else if (strncmp(rx_buf, "PLAY_CELL:", 10) == 0) {
              int cell = atoi(rx_buf + 10) - 1;
              if (cell >= 0 && cell < NUM_CELLS) {
                xTaskCreate(play_cell_sequence_task, "play_seq", 3072,
                            (void *)(intptr_t)cell, 4, NULL);
                printf("ACK:PLAY_CELL=%d\n", cell + 1);
              }
            } else if (strncmp(rx_buf, "SET_ANGLES:", 11) == 0) {
              float a = 0, b = 0, c = 0;
              if (sscanf(rx_buf + 11, "%f,%f,%f", &a, &b, &c) >= 3) {
                if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                  g_target_deg[0] = a;
                  g_motor_enabled[0] = true;
                  g_target_deg[1] = b;
                  g_motor_enabled[1] = true;
                  g_target_deg[2] = c;
                  g_motor_enabled[2] = true;
                  xSemaphoreGive(g_data_mutex);
                }
                printf("ACK:SET_ANGLES=%.2f,%.2f,%.2f (REDUCTOR)\n", a, b, c);
              }
            } else if (strncmp(rx_buf, "TURNS:", 6) == 0) {
              float turns = atof(rx_buf + 6);
              float target = (turns / GEAR_RATIO_CYCLOIDAL) * 360.0f;
              if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                for (int m = 0; m < NUM_MOTORS; m++) {
                  g_target_deg[m] = target;
                  g_motor_enabled[m] = true;
                }
                xSemaphoreGive(g_data_mutex);
              }
              printf("ACK:TURNS=%.2f (%.2f DEG REDUCTOR)\n", turns, target);
            } else if (strcmp(rx_buf, "ZERO") == 0 ||
                       strcmp(rx_buf, "SET_ZERO") == 0 ||
                       strcmp(rx_buf, "SAVE_GAME") == 0) {
              float new_raws[NUM_MOTORS] = {0.0f};
              if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                for (int ax = 0; ax < NUM_MOTORS; ax++) {
                  float raw = g_last_reading[ax].valid
                                  ? g_last_reading[ax].raw_deg
                                  : s_last_valid[ax].raw_deg;
                  new_raws[ax] = raw;
                  as5600_reset_zero_calibration(ax);
                  g_last_reading[ax].calibrated_deg = 0.0f;
                  g_last_reading[ax].joint_angle_deg = 0.0f;
                  g_last_reading[ax].multiturn_total_deg = raw;
                  g_target_deg[ax] = 0.0f;
                  g_motor_enabled[ax] = true;
                }
                xSemaphoreGive(g_data_mutex);
              }
              nvs_save_all_zero_offsets(new_raws);
              printf("ACK:SAVE_GAME_ALL\n");
            } else if (strcmp(rx_buf, "LOAD_GAME") == 0 ||
                       strcmp(rx_buf, "LOAD_ZERO") == 0) {
              if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                nvs_load_settings();
                for (int ax = 0; ax < NUM_MOTORS; ax++) {
                  s_first_read[ax] = true;
                  g_target_deg[ax] =
                      0.0f; // Regresa a la postura cero calibrada (0.0°)
                  g_motor_enabled[ax] = true;
                }
                xSemaphoreGive(g_data_mutex);
              }
              printf("ACK:LOAD_GAME_ALL\n");
            } else if (strcmp(rx_buf, "FREE") == 0 ||
                       strcmp(rx_buf, "MOTORS_FREE") == 0) {
              g_homing_abort = true;
              if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                for (int m = 0; m < NUM_MOTORS; m++) {
                  g_motor_enabled[m] = false;
                  stepper_set_hw_speed(m, 0, 0);
                  stepper_set_enable(m, false);
                }
                xSemaphoreGive(g_data_mutex);
              }
              printf("ACK:MOTORS_FREE\n");
            } else if (strcmp(rx_buf, "LOCK") == 0 ||
                       strcmp(rx_buf, "MOTORS_LOCK") == 0 ||
                       strcmp(rx_buf, "ENABLE") == 0) {
              if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                for (int m = 0; m < NUM_MOTORS; m++) {
                  g_target_deg[m] = ol_pos_deg(m);
                  g_motor_enabled[m] = true;
                  stepper_set_enable(m, true);
                }
                xSemaphoreGive(g_data_mutex);
              }
              printf("ACK:MOTORS_LOCK\n");
            } else if (strcmp(rx_buf, "HOMING") == 0 ||
                       strcmp(rx_buf, "HOME_SW") == 0) {
              if (!g_homing_active) {
                xTaskCreatePinnedToCore(homing_sequence_task, "homing_sw", 4096,
                                        NULL, 6, NULL, 1);
              }
              printf("ACK:HOMING_STARTED\n");
            } else if (strcmp(rx_buf, "HOME") == 0) {
              if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                g_target_deg[0] = 0.0f;
                g_target_deg[1] = 0.0f;
                g_target_deg[2] = 0.0f;
                g_motor_enabled[0] = true;
                g_motor_enabled[1] = true;
                g_motor_enabled[2] = true;
                xSemaphoreGive(g_data_mutex);
              }
              printf("Homing completado\r\nMovement completed\r\nACK:HOME\n");
            } else if (strncmp(rx_buf, "GRIPPER:", 8) == 0) {
              float val = (float)atof(rx_buf + 8);
              if (val > 1.5f) {
                g_gripper_active = true;
                gripper_set_angle(val);
                printf("ACK:GRIPPER_ANGLE=%.1f\n", val);
              } else {
                int st = (val != 0.0f) ? 1 : 0;
                gripper_set_state(st != 0);
                printf("ACK:GRIPPER=%d\n", st);
              }
            } else if (strcmp(rx_buf, "STOP") == 0 ||
                       strcmp(rx_buf, "ESTOP") == 0) {
              if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                for (int m = 0; m < NUM_MOTORS; m++) {
                  g_motor_enabled[m] = false;
                  stepper_set_hw_speed(m, 0, 0);
                  stepper_set_enable(m, false);
                }
                xSemaphoreGive(g_data_mutex);
              }
              printf("ACK:STOP\n");
            } else if (strcmp(rx_buf, "CHECK_ENC") == 0 ||
                       strcmp(rx_buf, "TEST_ENC") == 0) {
              as5600_reading_t r_copy[NUM_MOTORS];
              if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                for (int m = 0; m < NUM_MOTORS; m++) {
                  r_copy[m] = g_last_reading[m];
                }
                xSemaphoreGive(g_data_mutex);
              }
              printf(
                  "$ACK,0,ENC_STATUS,1:%d:%d:%d,2:%d:%d:%d,3:%d:%d:%d*00\r\n",
                  r_copy[0].valid ? 1 : 0, r_copy[0].magnet_detected ? 1 : 0,
                  r_copy[0].raw_angle, r_copy[1].valid ? 1 : 0,
                  r_copy[1].magnet_detected ? 1 : 0, r_copy[1].raw_angle,
                  r_copy[2].valid ? 1 : 0, r_copy[2].magnet_detected ? 1 : 0,
                  r_copy[2].raw_angle);
            }
            fflush(stdout);
            rx_idx = 0;
          }
        } else if (rx_idx < (int)sizeof(rx_buf) - 1) {
          rx_buf[rx_idx++] = (char)ch;
        }
      }
      len = uart_read_bytes(UART_NUM_0, &ch, 1, 0);
      if (len <= 0) {
        len = (int)usb_serial_jtag_ll_read_rxfifo(&ch, 1);
      }
    }

    // --- B. Telemetría Periódica a 10 Hz (100 ms con bucle de 10 ms / 1 tick) ---
    telemetry_timer++;
    if (telemetry_timer >= 10) {
      telemetry_timer = 0;

      // 1. Trama Enmarcada $TEL3 para GUI (posición controlada por micropasos
      // en lazo abierto) Formato:
      // $TEL3,1,<ANG1>,<SPD1>,2,<ANG2>,<SPD2>,3,<ANG3>,<SPD3>,<GRIPPER>*<CS>\r\n
      char tel_payload[96];
      snprintf(tel_payload, sizeof(tel_payload),
               "TEL3,1,%.2f,%ld,2,%.2f,%ld,3,%.2f,%ld,%d", ol_pos_deg(0),
               (long)g_current_speed_hz[0], ol_pos_deg(1),
               (long)g_current_speed_hz[1], ol_pos_deg(2),
               (long)g_current_speed_hz[2], g_gripper_active ? 1 : 0);

      uint8_t tel_cs = 0;
      for (size_t k = 0; k < strlen(tel_payload); k++) {
        tel_cs ^= (uint8_t)tel_payload[k];
      }
      printf("$%s*%02X\r\n", tel_payload, tel_cs);

      // 2. Trama Enmarcada $ENC con Estado de Conexión de los 3 Encoders AS5600
      // (Solo Información)
      char enc_payload[96];
      snprintf(enc_payload, sizeof(enc_payload),
               "ENC,1,%d,%d,%d,2,%d,%d,%d,3,%d,%d,%d",
               g_last_reading[0].valid ? 1 : 0,
               g_last_reading[0].magnet_detected ? 1 : 0,
               g_last_reading[0].raw_angle, g_last_reading[1].valid ? 1 : 0,
               g_last_reading[1].magnet_detected ? 1 : 0,
               g_last_reading[1].raw_angle, g_last_reading[2].valid ? 1 : 0,
               g_last_reading[2].magnet_detected ? 1 : 0,
               g_last_reading[2].raw_angle);
      uint8_t enc_cs = 0;
      for (size_t k = 0; k < strlen(enc_payload); k++)
        enc_cs ^= (uint8_t)enc_payload[k];
      printf("$%s*%02X\r\n", enc_payload, enc_cs);

      // 2b. Trama $ENC_INFO con ángulos calibrados de los AS5600 (Solo
      // Información) y $SW con estado de los 3 switches de Home (1 =
      // presionado, 0 = libre)
      char einfo_payload[64];
      snprintf(einfo_payload, sizeof(einfo_payload), "ENC_INFO,%.2f,%.2f,%.2f",
               g_last_reading[0].calibrated_deg,
               g_last_reading[1].calibrated_deg,
               g_last_reading[2].calibrated_deg);
      uint8_t einfo_cs = 0;
      for (size_t k = 0; k < strlen(einfo_payload); k++)
        einfo_cs ^= (uint8_t)einfo_payload[k];
      printf("$%s*%02X\r\n", einfo_payload, einfo_cs);

      char sw_payload[32];
      snprintf(sw_payload, sizeof(sw_payload), "SW,%d,%d,%d",
               limit_switch_is_pressed(0) ? 1 : 0,
               limit_switch_is_pressed(1) ? 1 : 0,
               limit_switch_is_pressed(2) ? 1 : 0);
      uint8_t sw_cs = 0;
      for (size_t k = 0; k < strlen(sw_payload); k++)
        sw_cs ^= (uint8_t)sw_payload[k];
      printf("$%s*%02X\r\n", sw_payload, sw_cs);

      // 3. Tramas Individuales $TEL por motor (reporta posición de micropasos)
      for (int m = 0; m < NUM_MOTORS; m++) {
        char tel_ind[96];
        snprintf(tel_ind, sizeof(tel_ind), "TEL,%d,%.2f,%u,%ld,%.2f,%d,%u,%d",
                 m + 1, ol_pos_deg(m), g_last_reading[m].raw_angle,
                 (long)g_current_speed_hz[m], g_current_error[m],
                 (int)g_motor_state[m], g_last_reading[m].agc,
                 g_last_reading[m].magnet_detected ? 1 : 0);
        uint8_t ind_cs = 0;
        for (size_t k = 0; k < strlen(tel_ind); k++)
          ind_cs ^= (uint8_t)tel_ind[k];
        printf("$%s*%02X\r\n", tel_ind, ind_cs);
      }

      // 4. Impresión Periódica en Consola (Monitoreo cada 1 segundo para no
      // saturar el bus serial)
      static int s_debug_txt_timer = 0;
      if (++s_debug_txt_timer >= 10) {
        s_debug_txt_timer = 0;
        printf("---------------------------------------------------------------"
               "-------\n");
        printf("M1(Base):   %6.2f° (Vueltas NEMA: %5.2f/31) | Tgt: %6.2f° | "
               "Vel: %4ld Hz | Raw: %4d | MD:%d\n",
               g_last_reading[0].calibrated_deg,
               g_last_reading[0].motor_turns_count, g_target_deg[0],
               (long)g_current_speed_hz[0], g_last_reading[0].raw_angle,
               g_last_reading[0].magnet_detected);
        printf("M2(Hombro): %6.2f° (Vueltas NEMA: %5.2f/31) | Tgt: %6.2f° | "
               "Vel: %4ld Hz | Raw: %4d | MD:%d\n",
               g_last_reading[1].calibrated_deg,
               g_last_reading[1].motor_turns_count, g_target_deg[1],
               (long)g_current_speed_hz[1], g_last_reading[1].raw_angle,
               g_last_reading[1].magnet_detected);
        printf("M3(Codo):   %6.2f° (Vueltas NEMA: %5.2f/31) | Tgt: %6.2f° | "
               "Vel: %4ld Hz | Raw: %4d | MD:%d\n",
               g_last_reading[2].calibrated_deg,
               g_last_reading[2].motor_turns_count, g_target_deg[2],
               (long)g_current_speed_hz[2], g_last_reading[2].raw_angle,
               g_last_reading[2].magnet_detected);
        printf("Gripper: %s | Errs: [CS:%lu, OVF:%lu, RNG:%lu]\n",
               g_gripper_active ? "ON" : "OFF",
               (unsigned long)err_checksum_count,
               (unsigned long)err_overflow_count,
               (unsigned long)err_out_of_range_count);
        printf("---------------------------------------------------------------"
               "-------\n\n");
      }
      fflush(stdout);
    }

    vTaskDelay(1); // 10 ms reales (1 tick con CONFIG_FREERTOS_HZ=100)
  }
}
