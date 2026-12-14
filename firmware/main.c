/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  *
  * Cambios (2026-12-09), a partir de los logs de ros2_logs/ (ver analysis/):
  *
  *  1. PI con signo. Antes la realimentación era la MAGNITUD de la velocidad
  *     (siempre >= 0) y la salida sólo podía empujar en el sentido del setpoint
  *     (0..100 %). Una rueda arrastrada al revés por el chasis más rápido que su
  *     setpoint parecía "suficientemente rápida": el PI cortaba el PWM y la
  *     rueda seguía girando al revés sin corrección (FR en el ensayo en suelo,
  *     -4 rad/s pedidos, +4 medidos durante 8 s). Ahora la realimentación lleva
  *     el signo del encoder y el PI puede frenar empujando en sentido contrario,
  *     limitado a MAX_BRAKE_DUTY_PCT para no hacer frenadas bruscas (plugging).
  *
  *  2. Anti-windup al límite real. El integrador se limitaba al 100 % pero la
  *     salida se recortaba después al 80 % (MAX_DUTY_PCT): entre 80 y 100 % el
  *     integrador seguía cargándose. Ahora se satura con los mismos límites
  *     que se aplican al PWM.
  *
  *  3. Integral a cero al invertir el sentido. Antes sólo se limpiaba con
  *     setpoint 0, así que un cambio directo +5 -> -5 arrastraba la integral
  *     cargada al nuevo sentido (RR en el soporte: -16.7 rad/s, unas 160 RPM,
  *     tras quedarse parado).
  *
  *  4. Lectura atómica de velocidad y sentido desde el lazo principal.
  *
  *  El protocolo UART3 no cambia: el PC no necesita ninguna modificación.
  *  Probar primero con el robot en el soporte.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>

// Variables globales para cada motor
typedef struct {
    float kp; // Ganancia proporcional
    float ki; // Ganancia integral
    float prev_error; // Error anterior
    float integral; // Acumulador integral
    int8_t last_dir; // Sentido del último setpoint (-1, 0, 1), para limpiar la integral al invertir
} PIcontroller;


void controlarMotor(TIM_HandleTypeDef *htim, uint32_t channel1, uint32_t channel2,
                    PIcontroller *pid, float setpoint, float feedback);


void controlarMotoresDesdeSetpoints(float setpointM1, float setpointM2, float setpointM3, float setpointM4,
                                      float feedbackM1, float feedbackM2, float feedbackM3, float feedbackM4);

void procesarTramaUART3(char *frame);
void uart3EnviarVelocidades(void);
// ===== Límite de seguridad y helpers PWM =====
#define MAX_DUTY_PCT        80.0f   // tope de PWM en %, ajusta a tu gusto
#define MAX_BRAKE_DUTY_PCT  30.0f   // tope de PWM en sentido CONTRARIO al setpoint (frenado), en %

static inline uint32_t pwm_get_arr(TIM_HandleTypeDef *htim) {
    return __HAL_TIM_GET_AUTORELOAD(htim);  // = Period (ARR) del timer
}

static inline uint32_t pwm_pct_to_ccr(TIM_HandleTypeDef *htim, float pct) {
    if (pct < 0.0f)   pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    float arr = (float)pwm_get_arr(htim);
    return (uint32_t)((pct * arr) / 100.0f + 0.5f);
}


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart5;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_UART5_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// =========================================================
// Protocolo UART3 desde PC
// PC  -> STM32: #sp1,sp2,sp3,sp4%
// STM32 -> PC: #v1,v2,v3,v4%
//
// spX: setpoint de cada motor en RPM. Puede ser positivo,
//      negativo o cero. Ejemplo: #60,-60,60,0%
// vX : velocidad medida de cada motor en RPM x 10 (décimas de RPM), con signo,
//      en la misma convención de signo que spX. Se envía a 30 Hz continuo.
// UART3: 115200, 8N1
// =========================================================

volatile uint8_t control_tick = 0;   // flag para ejecutar control cada 10 ms
uint8_t rx3;                         // byte RX USART3

#define ENCODER_PPR          4000
#define TIMER_INTERVAL       10      // ms
#define UART3_RX_FRAME_LEN   64
#define MAX_SETPOINT_RPM     81.0f  // ajusta este límite según tu robot

volatile uint8_t uart3_rx_idx = 0;
volatile uint8_t uart3_frame_ready = 0;
volatile uint8_t uart3_send_response = 0;
volatile uint8_t uart3_rx_frame[UART3_RX_FRAME_LEN];

volatile float setpoint_m1 = 0.0f;
volatile float setpoint_m2 = 0.0f;
volatile float setpoint_m3 = 0.0f;
volatile float setpoint_m4 = 0.0f;

volatile int32_t encoder_count_m1 = 0, encoder_count_m2 = 0, encoder_count_m3 = 0, encoder_count_m4 = 0;
volatile int8_t motor_direction_m1 = 0, motor_direction_m2 = 0, motor_direction_m3 = 0, motor_direction_m4 = 0;
volatile int32_t pulses_in_interval_m1 = 0, pulses_in_interval_m2 = 0, pulses_in_interval_m3 = 0, pulses_in_interval_m4 = 0;

volatile float motor_speed_rpm_m1 = 0.0f;
volatile float motor_speed_rpm_m2 = 0.0f;
volatile float motor_speed_rpm_m3 = 0.0f;
volatile float motor_speed_rpm_m4 = 0.0f;

volatile int32_t time_prev_msg_ = 0.0f;

// ===== Odometría periódica @ 30 Hz por UART3 =====
#define ODOM_REPLY_ON_COMMAND  0   // 1 = además responder una vez por cada trama recibida (comportamiento anterior)
#define UART3_DEBUG_TIMING     0   // 1 = reactivar el print "Timing: ..." (ensucia el stream que lee el PC)

// 30 Hz = 33.333 ms -> patrón 33,33,34 ms = 100 ms cada 3 tramas (30 Hz exactos en promedio)
static uint32_t odom_next_tick = 0;
static uint8_t  odom_phase     = 0;

// Buffer de TX no bloqueante (HAL_UART_Transmit_IT). Debe permanecer válido hasta TxCplt.
#define UART3_TX_BUF_LEN 96
static uint8_t uart3_tx_buf[UART3_TX_BUF_LEN];

// Envía por UART3 sin bloquear. Si hay una transmisión en curso, descarta y devuelve HAL_BUSY.
// Llamar SOLO desde el lazo principal (no desde ISRs).
static HAL_StatusTypeDef uart3EnviarAsync(const char *data, uint16_t len)
{
    if (len == 0 || len > UART3_TX_BUF_LEN) return HAL_ERROR;
    if (huart3.gState != HAL_UART_STATE_READY) return HAL_BUSY;
    memcpy(uart3_tx_buf, data, len);
    return HAL_UART_Transmit_IT(&huart3, uart3_tx_buf, len);
}


float a_m1 = 22.697, a_m2 = 23.993, a_m3 = 22.697, a_m4 = 23.119;
float b_m1 = 1200.62, b_m2 = 1200.31, b_m3 = 927.31, b_m4 = 874;

static inline float absf_local(float x)
{
    return (x < 0.0f) ? -x : x;
}

static inline float limitarSetpoint(float sp)
{
    if (sp >  MAX_SETPOINT_RPM) return  MAX_SETPOINT_RPM;
    if (sp < -MAX_SETPOINT_RPM) return -MAX_SETPOINT_RPM;
    return sp;
}

// Controlador PI con signo. Devuelve %PWM en [u_min, u_max]: positivo = canal A,
// negativo = canal B. setpoint y feedback en RPM, ambos con signo y en la misma
// convención (la del motor, después del espejo de M2/M4).
// Anti-windup por integración condicional: si la salida satura, la integral no
// crece en la dirección que la saturaría más.
float calcularPID(PIcontroller *pid, float setpoint_rpm, float feedback_rpm, float u_min, float u_max)
{
    const float Ts = 0.01f; // 10 ms
    float error = setpoint_rpm - feedback_rpm;

    float integral_nueva = pid->integral + error * Ts;
    float u_pct = pid->kp * error + pid->ki * integral_nueva;

    if (u_pct > u_max) {
        u_pct = u_max;
        if (error > 0.0f) integral_nueva = pid->integral;   // no seguir cargando hacia arriba
    } else if (u_pct < u_min) {
        u_pct = u_min;
        if (error < 0.0f) integral_nueva = pid->integral;   // no seguir cargando hacia abajo
    }

    pid->integral = integral_nueva;
    pid->prev_error = error;
    return u_pct;
}

PIcontroller controladorM1 = { .kp = 0.128945918270809f, .ki = 1.051473493173661f};
PIcontroller controladorM2 = { .kp = 0.149547642624270f, .ki = 1.172268884423284f};
PIcontroller controladorM3 = { .kp = 0.222191752414783f, .ki = 1.071228759963182f};
PIcontroller controladorM4 = { .kp = 0.200520366470992f, .ki = 1.063884770111944f};

// ===== Decodificación de encoder en cuadratura (flancos de subida de A y B) =====
// Avance:  A sube con B=0  y  B sube con A=1   -> +1
// Retroceso: A sube con B=1  y  B sube con A=0 -> -1
// (La versión anterior usaba "A==B" para ambos flancos: daba +1 en uno y -1 en el
//  otro, así que el signo quedaba en el último flanco y no seguía el giro real.)
//
// Polaridad por motor: si con un setpoint positivo un motor reporta velocidad
// negativa, cambia su ENC_DIR_Mx a -1 (canales A/B invertidos en el cableado).
// Con el PI con signo esto es CRÍTICO: una polaridad invertida hace que el lazo
// se desboque (realimentación positiva). En el ensayo en soporte del 2026-12-09
// los cuatro motores reportaron el signo correcto con estos valores.
#define ENC_DIR_M1   1
#define ENC_DIR_M2   1
#define ENC_DIR_M3   1
#define ENC_DIR_M4   1

// Pulsos netos con signo en la ventana de 10 ms (para el signo de la velocidad)
volatile int32_t net_in_interval_m1 = 0, net_in_interval_m2 = 0, net_in_interval_m3 = 0, net_in_interval_m4 = 0;

static inline void encoderEdge(uint8_t edge_on_a, GPIO_PinState a, GPIO_PinState b, int8_t polarity,
                               volatile int32_t *count, volatile int32_t *net, volatile int32_t *pulses)
{
    int8_t step;
    if (edge_on_a) step = (b == GPIO_PIN_RESET) ? 1 : -1;   // flanco en A: mirar B
    else           step = (a == GPIO_PIN_SET)   ? 1 : -1;   // flanco en B: mirar A
    step = (int8_t)(step * polarity);

    *count += step;
    *net   += step;
    (*pulses)++;            // magnitud (la usa el PI)
}

// Velocidades con signo en la convención del motor (la de los setpoints que
// recibe el PI, ya con el espejo de M2/M4). Velocidad y sentido se leen juntos
// para no mezclar valores de dos ticks distintos de TIM3.
static void leerVelocidadesConSigno(float v[4])
{
    __disable_irq();
    v[0] = motor_speed_rpm_m1 * (float)motor_direction_m1;
    v[1] = motor_speed_rpm_m2 * (float)motor_direction_m2;
    v[2] = motor_speed_rpm_m3 * (float)motor_direction_m3;
    v[3] = motor_speed_rpm_m4 * (float)motor_direction_m4;
    __enable_irq();
}

/* ISR para las señales del encoder */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    // Motor 1: A = PB12, B = PB13
    if (GPIO_Pin == GPIO_PIN_12 || GPIO_Pin == GPIO_PIN_13) {
        encoderEdge(GPIO_Pin == GPIO_PIN_12,
                    HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12), HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13),
                    ENC_DIR_M1, &encoder_count_m1, &net_in_interval_m1, &pulses_in_interval_m1);
    }
    // Motor 2: A = PB14, B = PB15
    else if (GPIO_Pin == GPIO_PIN_14 || GPIO_Pin == GPIO_PIN_15) {
        encoderEdge(GPIO_Pin == GPIO_PIN_14,
                    HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14), HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15),
                    ENC_DIR_M2, &encoder_count_m2, &net_in_interval_m2, &pulses_in_interval_m2);
    }
    // Motor 3: A = PD10, B = PD11
    else if (GPIO_Pin == GPIO_PIN_10 || GPIO_Pin == GPIO_PIN_11) {
        encoderEdge(GPIO_Pin == GPIO_PIN_10,
                    HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_10), HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_11),
                    ENC_DIR_M3, &encoder_count_m3, &net_in_interval_m3, &pulses_in_interval_m3);
    }
    // Motor 4: A = PC1, B = PC2
    else if (GPIO_Pin == GPIO_PIN_1 || GPIO_Pin == GPIO_PIN_2) {
        encoderEdge(GPIO_Pin == GPIO_PIN_1,
                    HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_1), HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2),
                    ENC_DIR_M4, &encoder_count_m4, &net_in_interval_m4, &pulses_in_interval_m4);
    }
}

/* Recepción por interrupción en UART3.
   Se acepta trama con inicio # y fin %, o también fin por \n. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        char c = (char)rx3;

        if (c == '#') {
            uart3_rx_idx = 0;
        }
        else if (c == '%' || c == '\n' || c == '\r') {
            if (uart3_rx_idx > 0) {
                uart3_rx_frame[uart3_rx_idx] = '\0';
                uart3_frame_ready = 1;
            }
            uart3_rx_idx = 0;
        }
        else {
            if (uart3_rx_idx < (UART3_RX_FRAME_LEN - 1)) {
                uart3_rx_frame[uart3_rx_idx++] = (uint8_t)c;
            } else {
                // Overflow: descartar trama incompleta
                uart3_rx_idx = 0;
            }
        }

        HAL_UART_Receive_IT(&huart3, &rx3, 1);
    }
}

/* Error en UART3 (p. ej. overrun ORE): en STM32F4 la HAL aborta la recepción por IT.
   Se descarta la trama parcial; el lazo principal vuelve a armar RX. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        uart3_rx_idx = 0;
    }
}

/* Temporizador para calcular velocidad */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) {
        static float f1 = 0.0f, f2 = 0.0f, f3 = 0.0f, f4 = 0.0f;

        // Snapshot atómico de los contadores de la ventana y reinicio
        int32_t p1, p2, p3, p4, n1, n2, n3, n4;
        __disable_irq();
        p1 = pulses_in_interval_m1; n1 = net_in_interval_m1;
        p2 = pulses_in_interval_m2; n2 = net_in_interval_m2;
        p3 = pulses_in_interval_m3; n3 = net_in_interval_m3;
        p4 = pulses_in_interval_m4; n4 = net_in_interval_m4;
        pulses_in_interval_m1 = 0; net_in_interval_m1 = 0;
        pulses_in_interval_m2 = 0; net_in_interval_m2 = 0;
        pulses_in_interval_m3 = 0; net_in_interval_m3 = 0;
        pulses_in_interval_m4 = 0; net_in_interval_m4 = 0;
        __enable_irq();

        float rpm1 = ((float)p1 * 60.0f * 1000.0f) / ((float)ENCODER_PPR * (float)TIMER_INTERVAL);
        float rpm2 = ((float)p2 * 60.0f * 1000.0f) / ((float)ENCODER_PPR * (float)TIMER_INTERVAL);
        float rpm3 = ((float)p3 * 60.0f * 1000.0f) / ((float)ENCODER_PPR * (float)TIMER_INTERVAL);
        float rpm4 = ((float)p4 * 60.0f * 1000.0f) / ((float)ENCODER_PPR * (float)TIMER_INTERVAL);

        // Filtro exponencial: 70% pasado, 30% nuevo
        f1 = 0.7f * f1 + 0.3f * rpm1;
        f2 = 0.7f * f2 + 0.3f * rpm2;
        f3 = 0.7f * f3 + 0.3f * rpm3;
        f4 = 0.7f * f4 + 0.3f * rpm4;

        motor_speed_rpm_m1 = f1;
        motor_speed_rpm_m2 = f2;
        motor_speed_rpm_m3 = f3;
        motor_speed_rpm_m4 = f4;

        // Signo de la velocidad = signo de los pulsos netos en la ventana.
        // Si net == 0 con pulsos (vibración / justo en la inversión) se conserva el signo anterior.
        if (n1 > 0) motor_direction_m1 = 1; else if (n1 < 0) motor_direction_m1 = -1;
        if (n2 > 0) motor_direction_m2 = 1; else if (n2 < 0) motor_direction_m2 = -1;
        if (n3 > 0) motor_direction_m3 = 1; else if (n3 < 0) motor_direction_m3 = -1;
        if (n4 > 0) motor_direction_m4 = 1; else if (n4 < 0) motor_direction_m4 = -1;

        if (p1 == 0) { motor_speed_rpm_m1 = 0.0f; motor_direction_m1 = 0; f1 = 0.0f; }
        if (p2 == 0) { motor_speed_rpm_m2 = 0.0f; motor_direction_m2 = 0; f2 = 0.0f; }
        if (p3 == 0) { motor_speed_rpm_m3 = 0.0f; motor_direction_m3 = 0; f3 = 0.0f; }
        if (p4 == 0) { motor_speed_rpm_m4 = 0.0f; motor_direction_m4 = 0; f4 = 0.0f; }

        control_tick = 1;
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_UART5_Init();
  MX_USART3_UART_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  // Arranca RX por interrupción en UART3.
  // Protocolo: #sp1,sp2,sp3,sp4%
  HAL_UART_Receive_IT(&huart3, &rx3, 1);

  // Timer de 10 ms para velocidades y tick de control
  HAL_TIM_Base_Start_IT(&htim3);

  // PWM
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

  // Inicializa duty en 0
  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, 0);
  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, 0);
  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3, 0);
  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, 0);
  __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_1, 0);
  __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_2, 0);
  __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_3, 0);
  __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_4, 0);

  time_prev_msg_ = 0;
  uint32_t time_current_ = 0;

  // Primera trama de odometría ~33 ms después del arranque
  odom_next_tick = HAL_GetTick() + 33;
  odom_phase = 0;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  time_current_ = HAL_GetTick();

      // 0) Watchdog de RX: si la recepción por IT quedó detenida (error ORE/FE, o
      //    HAL_UART_Receive_IT devolvió BUSY dentro del callback), volver a armarla.
      if (huart3.RxState == HAL_UART_STATE_READY) {
          HAL_UART_Receive_IT(&huart3, &rx3, 1);
      }

      // 1) Si llegó una trama completa por UART3, se copia y se procesa fuera de la ISR


	  if (uart3_frame_ready) {


    	  char local_frame[UART3_RX_FRAME_LEN];

          __disable_irq();
          for (uint8_t i = 0; i < UART3_RX_FRAME_LEN; i++) {
              local_frame[i] = (char)uart3_rx_frame[i];
          }
          local_frame[UART3_RX_FRAME_LEN - 1] = '\0';
          uart3_frame_ready = 0;
          __enable_irq();


          time_prev_msg_ = time_current_;

          procesarTramaUART3(local_frame);
      }

      // 2) Ejecutar control cada 10 ms
      if (control_tick) {
          control_tick = 0;

          // Realimentación con signo, en la convención del motor (igual que
          // los setpoints de abajo, con M2/M4 ya en espejo)
          float fb[4];
          leerVelocidadesConSigno(fb);

          if(time_current_ - time_prev_msg_ < 100){

              controlarMotoresDesdeSetpoints(
                  setpoint_m1, -setpoint_m2, setpoint_m3, -setpoint_m4,
                  fb[0], fb[1], fb[2], fb[3]
              );

#if UART3_DEBUG_TIMING
              char tx[32];
              int len = snprintf(tx, sizeof(tx), "Timing: %ld\n", (long)time_current_);
              if (len > 0) uart3EnviarAsync(tx, (uint16_t)len);
#endif

          }else{

              controlarMotoresDesdeSetpoints(
            		  0.0, 0.0, 0.0, 0.0,
                  fb[0], fb[1], fb[2], fb[3]
              );
          }


#if ODOM_REPLY_ON_COMMAND
          // (Opcional) Responder una vez por cada trama recibida
          if (uart3_send_response) {
              uart3_send_response = 0;
              uart3EnviarVelocidades();
          }
#else
          uart3_send_response = 0;
#endif
      }

      // 3) Odometría periódica @ 30 Hz, independiente de la llegada de comandos
      //    Comparación con signo: robusta al desborde de HAL_GetTick() (~49 días).
      if ((int32_t)(time_current_ - odom_next_tick) >= 0) {
          uart3EnviarVelocidades();

          odom_phase = (uint8_t)((odom_phase + 1u) % 3u);
          odom_next_tick += (odom_phase == 0u) ? 34u : 33u;

          // Si el lazo se atrasó más de un periodo, resincronizar (no enviar ráfagas)
          if ((int32_t)(time_current_ - odom_next_tick) >= 0) {
              odom_next_tick = time_current_ + 33u;
              odom_phase = 0;
          }
      }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 8399;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4199;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 839;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief UART5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART5_Init(void)
{

  /* USER CODE BEGIN UART5_Init 0 */

  /* USER CODE END UART5_Init 0 */

  /* USER CODE BEGIN UART5_Init 1 */

  /* USER CODE END UART5_Init 1 */
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 9600;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART5_Init 2 */

  /* USER CODE END UART5_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pins : PC1 PC2 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PD10 PD11 */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void procesarTramaUART3(char *frame)
{
    long s1 = 0, s2 = 0, s3 = 0, s4 = 0;

    // Formato esperado: "sp1,sp2,sp3,sp4"
    // Ejemplo recibido completo desde PC: #60,-60,60,0%
    if (sscanf(frame, "%ld,%ld,%ld,%ld", &s1, &s2, &s3, &s4) == 4) {
        setpoint_m1 = limitarSetpoint((float)s1);
        setpoint_m2 = limitarSetpoint((float)s2);
        setpoint_m3 = limitarSetpoint((float)s3);
        setpoint_m4 = limitarSetpoint((float)s4);

        // La integral se limpia en controlarMotor() al cambiar el sentido o
        // con setpoint 0; no se toca aquí para no perderla en cada trama.

        uart3_send_response = 1;
    } else {
        setpoint_m1 = limitarSetpoint((float)0);
        setpoint_m2 = limitarSetpoint((float)0);
        setpoint_m3 = limitarSetpoint((float)0);
        setpoint_m4 = limitarSetpoint((float)0);

        const char msg[] = "ERR\r\n";
        uart3EnviarAsync(msg, sizeof(msg) - 1);
    }
}

void uart3EnviarVelocidades(void)
{
    char tx[80];
    float s1, s2, s3, s4;
    int8_t d1, d2, d3, d4;

    // Snapshot coherente: las 4 velocidades del mismo tick de TIM3
    __disable_irq();
    s1 = motor_speed_rpm_m1; d1 = motor_direction_m1;
    s2 = motor_speed_rpm_m2; d2 = motor_direction_m2;
    s3 = motor_speed_rpm_m3; d3 = motor_direction_m3;
    s4 = motor_speed_rpm_m4; d4 = motor_direction_m4;
    __enable_irq();

    // Velocidad en décimas de RPM (RPM x 10), redondeada. s >= 0 (magnitud), el signo viene de d.
    int32_t m1 = (int32_t)(s1 * 10.0f + 0.5f);
    int32_t m2 = (int32_t)(s2 * 10.0f + 0.5f);
    int32_t m3 = (int32_t)(s3 * 10.0f + 0.5f);
    int32_t m4 = (int32_t)(s4 * 10.0f + 0.5f);

    int32_t v1 = (d1 < 0) ? -m1 : m1;
    int32_t v2 = (d2 < 0) ? -m2 : m2;
    int32_t v3 = (d3 < 0) ? -m3 : m3;
    int32_t v4 = (d4 < 0) ? -m4 : m4;

    // M2 y M4 están montados en espejo: el control les aplica -setpoint (ver lazo principal).
    // Se invierte su velocidad medida para reportarla en la misma convención de signo
    // que los setpoints recibidos del PC (#sp1,sp2,sp3,sp4%).
    v2 = -v2;
    v4 = -v4;

    // Trama: #v1,v2,v3,v4%\r\n  con vX en RPM x 10 (ej. #605,-600,598,0% = 60.5,-60.0,59.8,0 RPM)
    int len = snprintf(tx, sizeof(tx), "#%ld,%ld,%ld,%ld%%\r\n",
                       (long)v1, (long)v2, (long)v3, (long)v4);

    if (len > 0 && len < (int)sizeof(tx)) {
        // No bloqueante: si la trama anterior aún sale, se descarta esta (llega otra en 33 ms)
        uart3EnviarAsync(tx, (uint16_t)len);
    }
}



// Un motor: PI con signo sobre la velocidad con signo.
// setpoint_rpm y feedback_rpm en la convención del motor (con espejo aplicado).
// Salida positiva -> canal A, negativa -> canal B (misma asignación que antes:
// setpoint positivo movía el canal A).
void controlarMotor(TIM_HandleTypeDef *htim, uint32_t channela, uint32_t channelb,
                    PIcontroller *pid, float setpoint_rpm, float feedback_rpm)
{
    int8_t dir = (setpoint_rpm > 0.0f) ? 1 : ((setpoint_rpm < 0.0f) ? -1 : 0);

    // Setpoint cero: parar (rueda libre, como antes) y limpiar integral
    if (dir == 0) {
        pid->integral = 0.0f;
        pid->last_dir = 0;
        __HAL_TIM_SetCompare(htim, channela, 0);
        __HAL_TIM_SetCompare(htim, channelb, 0);
        return;
    }

    // Cambio de sentido: la integral acumulada era para el sentido anterior
    if (dir != pid->last_dir) {
        pid->integral = 0.0f;
        pid->last_dir = dir;
    }

    // Límites: hasta MAX_DUTY_PCT en el sentido del setpoint, y sólo
    // MAX_BRAKE_DUTY_PCT en contra (frenar una rueda arrastrada o pasada de
    // velocidad sin invertirla de golpe)
    float u_max = (dir > 0) ?  MAX_DUTY_PCT       :  MAX_BRAKE_DUTY_PCT;
    float u_min = (dir > 0) ? -MAX_BRAKE_DUTY_PCT : -MAX_DUTY_PCT;

    float u_pct = calcularPID(pid, setpoint_rpm, feedback_rpm, u_min, u_max);

    uint32_t ccr = pwm_pct_to_ccr(htim, absf_local(u_pct));

    if (u_pct > 0.0f) {
        __HAL_TIM_SetCompare(htim, channela, ccr);
        __HAL_TIM_SetCompare(htim, channelb, 0);
    } else if (u_pct < 0.0f) {
        __HAL_TIM_SetCompare(htim, channela, 0);
        __HAL_TIM_SetCompare(htim, channelb, ccr);
    } else {
        __HAL_TIM_SetCompare(htim, channela, 0);
        __HAL_TIM_SetCompare(htim, channelb, 0);
    }
}

void controlarMotoresDesdeSetpoints(float setpointM1, float setpointM2, float setpointM3, float setpointM4,
                                    float feedbackM1, float feedbackM2, float feedbackM3, float feedbackM4)
{
    controlarMotor(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, &controladorM1, setpointM1, feedbackM1);
    controlarMotor(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4, &controladorM2, setpointM2, feedbackM2);
    controlarMotor(&htim2, TIM_CHANNEL_1, TIM_CHANNEL_2, &controladorM3, setpointM3, feedbackM3);
    controlarMotor(&htim2, TIM_CHANNEL_3, TIM_CHANNEL_4, &controladorM4, setpointM4, feedbackM4);
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
