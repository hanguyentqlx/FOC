/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ***********************************************************b*******************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint8_t  state;           // 0:STOP, 4:BOOT, 1:ALIGN, 3:RUN
    uint32_t state_timer;
    uint16_t electrical_angle;
    int16_t  throttle;
    float    Iq_target;       // Mục tiêu dòng điện Iq (Ampe)
    float    Id_target;       // Mục tiêu dòng điện Id (Ampe)
    float    Vd_target;       // Điện áp Vd xuất ra (Volt)
    float    Vq_target;       // Điện áp Vq xuất ra (Volt)
    // Drive mode parameters (set by throttle block, used by State 3)
    float    Vq_mode_max;     // Vq tối đa theo mode (ECO/NORMAL/SPORT)
    float    ramp_up;         // Tốc độ tăng Vq (V/ISR)
    float    ramp_down;       // Tốc độ giảm Vq (V/ISR)
} Motor_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
uint8_t pole_pairs = 5;
#define PWM_PERIOD      4249
// ==============================================================
// V_BUS duoc do thuc te qua mach phan ap (10k - 1.2k) tren PA4
// ==============================================================
volatile float v_bus_meas = 12.0f;
volatile float v_sinh_meas = 0.0f;
volatile float v_xa_threshold = 10.0f; // Nguong bat tai gia (Dump Load) (Giam xuong 10V de test)
volatile float v_regen_enable_threshold = 13.0f; // Nguong bat tai sinh (PC13)
volatile float v_xa_duty = 0.0f;       // Do rong xung PWM cho tai gia (0.0 -> 1.0)
volatile float limit_current_max = 15.0f;   // Gioi han dong xa (A)
volatile float limit_regen_current = 5.0f;  // Gioi han dong tai sinh (A)
#define V_BUS           v_bus_meas
#define VOUT_MAX        (V_BUS * 0.577f)  // V_BUS/sqrt(3)
#define TWO_PI          6.2831853f
#define ONE_BY_SQRT3    0.57735f
#define TWO_BY_SQRT3    1.15470f

// === CALIBRATION TAY GA ===
// Buoc 1: Xem gia tri 'throttle_adc' trong Live Expressions khi nha ga hoan toan
// Buoc 2: Dat THROTTLE_ADC_MIN = gia tri do - 50 (co deadband)
// Buoc 3: Xem 'throttle_adc' khi bop ga het co
// Buoc 4: Dat THROTTLE_ADC_MAX = gia tri do + 50
#define THROTTLE_ADC_MIN  350.0f   // ADC khi nha ga (chinh lai theo thuc te!)
#define THROTTLE_ADC_MAX  3800.0f  // ADC khi bop het ga (chinh lai theo thuc te!)
#define THROTTLE_DEADBAND 50.0f    // Vung chet de chong run tay ga
// PB1 da chuyen sang ADC injected nen gia tri on dinh hon. Cho phep ga bat dau quanh 400.
// Dung hysteresis rieng de tranh bi treo RUN/ALIGN khi nha ga sat nguong.
#define THROTTLE_STOP_ADC   350.0f
#define THROTTLE_START_ADC  400.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

SPI_HandleTypeDef hspi2;
OPAMP_HandleTypeDef hopamp1;
OPAMP_HandleTypeDef hopamp2;
OPAMP_HandleTypeDef hopamp3;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_tx;

// ==============================================================
// ĐỂ MOTOR KHỞI ĐỘNG HOÀN HẢO 100% KHÔNG BAO GIỜ BỊ GIẬT LẠI:
// 1. Cứ để USE_HARDCODED_OFFSET là 0, chạy thử 1 lần cho nó giật để lấy mốc.
// 2. Mở cửa sổ Live Expressions trong STM32CubeIDE, xem biến 'encoder_offset' bằng bao nhiêu.
// 3. Thay con số đó vào MY_SAVED_OFFSET bên dưới.
// 4. Đổi USE_HARDCODED_OFFSET thành 1. Sau đó Build và nạp lại code!
// ==============================================================

volatile Motor_t motor = {0};
volatile uint16_t encoder_offset = 0;
volatile uint8_t  is_calibrated  = 0; // Se duoc gui tu Pi4 hoac tu dong do
volatile uint16_t dbg_mech_angle = 0;
volatile int16_t  motor_rpm = 0;
volatile uint8_t  rx_byte = 0;
volatile uint8_t  rx_mode = 1; // 0=ECO, 1=NORMAL, 2=SPORT
volatile uint8_t  rx_gear = 1; // 0=R, 1=N, 2=D
volatile uint8_t  active_gear = 1; // Trạng thái số thực tế đã được an toàn hóa
volatile uint8_t  rx_buf[4];
volatile uint8_t  rx_idx = 0;

// === UART DEBUG CHO CUBEMONITOR ===
volatile uint32_t dbg_uart_rx_count = 0;
volatile uint32_t last_uart_rx_time = 0; // Thoi gian nhan packet cuoi
volatile uint32_t dbg_uart_err_ore = 0;
volatile uint32_t dbg_uart_err_fe = 0;
volatile uint32_t dbg_uart_err_ne = 0;

volatile uint16_t throttle_scale = 2600;
volatile uint16_t throttle_adc = 0;
volatile uint16_t dbg_throttle_filt = 0;
volatile uint8_t  dbg_throttle_active = 0;
volatile uint32_t dbg_throttle_adc_timeout = 0;

// === True FOC & Current Sensing Constants ===
// Mach do dong: OPAMP noi bo STM32G431 + mach phan ap bias
//
// Mach bias:
//   R16/R18/R19 = 22k (keo len 3.3V)
//   R17/R20/R21 = 2.2k (keo xuong GND)
//   R13/R14/R15 = 1.5k (dien tro noi tiep vao OPAMP+)
//
// V_bias = 3.3V x 2.2k/(22k+2.2k) = 0.3V
// OPAMP Gain = 4 (khong the dung Gain=16 vi: 0.3V x 16 = 4.8V > 3.3V -> bao hoa!)
//
// Tinh CURRENT_SCALE:
//   CURRENT_SCALE = (3.3V / 4095) / (R_SHUNT x Gain)
//                 = (3.3 / 4095) / (0.005 x 4) = 0.04029 A/tick
//
// Tinh offset (ADC khi dong = 0A):
//   V_out_zero = V_bias x Gain = 0.3 x 4 = 1.2V
//   ADC_offset = 1.2 / 3.3 x 4095 = 1489 ticks
//
// Kiem tra: ADC khi dong = 15A (nguon DC):
//   V_shunt = 15A x 0.005R = 0.075V
//   V_out = (0.3 + 0.075) x 4 = 1.5V -> ADC = 1861 ticks
//   => ADC thay doi tu 1489 len 1861 khi co 15A (372 ticks)
#define OPAMP_GAIN  4.0f
#define R_SHUNT     0.005f      // 5mOhm shunt resistor
#define INA181_GAIN OPAMP_GAIN

// Neu motor chay nguoc chieu khi khoi dong, dat thanh 1 de dao cuc tinh cam bien dong.
#define INVERT_CURRENT_SENSOR 0

// LOI QUAY NGUOC KHI GHI TAI: dat thanh 1 de trao doi Phase A va Phase B bang phan mem!
#define SWAP_CURRENT_PHASES 0

// CURRENT_SCALE: So Ampe tren moi tick ADC thay doi
#define CURRENT_SCALE ((3.3f / 4095.0f) / (R_SHUNT * INA181_GAIN))  // = 0.04029 A/tick

// ADC offset tai dong = 0A (tinh tu so do: V_bias x Gain / 3.3V x 4095 = 1489)
// Auto-calibration o State 4 (BOOT) se tu dong cap nhat chinh xac khi chay.
volatile float offset_ia = 1489.0f;
volatile float offset_ib = 1489.0f;
volatile float offset_ic = 1489.0f;
volatile float Id_meas = 0.0f;
volatile float Iq_meas = 0.0f;
volatile float Id_filt = 0.0f;
volatile float Iq_filt = 0.0f;

// 1 = Dùng tay ga qua Pi4 (Node-RED) qua cổng UART. 0 = Dùng tay ga vật lý cắm vô chân ADC (PB1).
#define USE_UART_THROTTLE 0
// Tuning theo TI SPRACF3 (Current Loop)
volatile float Kp = 0.02f;   // Giảm rất sâu Kp dòng điện để triệt tiêu rung lắc
volatile float Ki = 0.001f;  // Ki dòng điện
volatile float integral_d = 0.0f;
volatile float integral_q = 0.0f;

// === Vòng lặp Tốc độ (Speed PI) ===
#define MAX_CURRENT 1.0f    // Dòng điện tối đa (Ampe)
#define MAX_RPM     1000.0f // Tốc độ tối đa
volatile float RPM_target = 0.0f;
volatile float motor_rpm_filt = 0.0f; // RPM sau bộ lọc thấp pass (dùng cho Speed PI)
// Giảm Kp_speed và Ki_speed để giảm dao động tốc độ
volatile float rpm_max_eco = 600.0f;
volatile float rpm_max_normal = 1200.0f;
volatile float rpm_max_sport = 1800.0f;
volatile float Kp_speed = 0.005f;  // Giảm sâu Kp tốc độ để không bị giật
volatile float Ki_speed = 0.000005f; 
volatile float integral_speed = 0.0f;
volatile float Iq_smooth = 0.0f;      // RPM_target sau Rate Limiter

// === DEBUG: xem trong Live Expressions ===
volatile uint16_t dbg_enc_raw = 0;       // Encoder raw (trước filter)
volatile uint16_t dbg_enc_filtered = 0;  // Encoder sau filter
volatile uint16_t dbg_elec_angle = 0;    // Góc điện (0-65535)
volatile int16_t  dbg_delta = 0;         // Delta angle/tick
volatile uint8_t  dbg_spi_ok = 0;        // SPI hoạt động? (1=OK)
volatile uint8_t  dbg_state = 0;         // Motor state
volatile int16_t  dbg_vq = 0;            // Vq target (0-1600)
volatile float    dbg_vq_volt = 0;       // Vq (volt)
volatile uint16_t dbg_pwm_a = 0;         // PWM duty phase A
volatile uint16_t dbg_pwm_b = 0;         // PWM duty phase B
volatile uint16_t dbg_pwm_c = 0;         // PWM duty phase C
volatile uint32_t dbg_isr_count = 0;     // ISR counter (tăng liên tục)
volatile float    dbg_ia = 0;            // Dòng điện Pha A (Ampe)
volatile float    dbg_ib = 0;            // Dòng điện Pha B (Ampe)
volatile float    dbg_ic = 0;            // Dòng điện Pha C (Ampe)
volatile uint16_t dbg_adc_ia = 0;        // ADC thô Pha A (0-4095)
volatile uint16_t dbg_adc_ib = 0;        // ADC thô Pha B (0-4095)
volatile uint16_t dbg_adc_ic = 0;        // ADC thô Pha C (0-4095)
volatile uint8_t  dbg_limit_soft_active = 0; // 1 = Soft Current Limiter đang kích hoạt

// === FAULT FLAGS ===
volatile uint8_t  fault_phase_loss  = 0;  // 1 = Mat pha, he thong bi khoa
volatile uint8_t  fault_overcurrent = 0;  // 1 = Qua dong nguon, he thong bi khoa
volatile uint8_t  fault_encoder     = 0;  // 1 = Loi SPI Encoder
volatile uint8_t  dbg_phase_loss_ph = 0;  // Pha nao bi mat: bit0=A, bit1=B, bit2=C
volatile float    dbg_i_dc_est      = 0;  // Uoc luong dong nguon DC (A)

volatile int16_t dbg_va_mv = 0;  // Pha A millivolts
volatile int16_t dbg_vb_mv = 0;  // Pha B millivolts
volatile int16_t dbg_vc_mv = 0;  // Pha C millivolts

// === PERFECT TIMING UART RING BUFFER ===
typedef struct __attribute__((packed)) {
    int16_t rpm;
    int16_t thr;
    int16_t vq;
    uint8_t state;
    uint16_t angle;
    int16_t va;
    int16_t vb;
    int16_t vc;
    int16_t ia;
    int16_t ib;
    int16_t ic;
    uint16_t vbus;
    uint16_t vsinh;
    uint16_t offset;
} TelemetrySample;

#define TX_RING_SIZE 256
TelemetrySample tx_ring[TX_RING_SIZE];
volatile uint16_t tx_head = 0;
volatile uint16_t tx_tail = 0;
uint8_t uart_dma_buf[30];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_OPAMP1_Init(void);
static void MX_OPAMP2_Init(void);
static void MX_OPAMP3_Init(void);
/* USER CODE BEGIN PFP */
static uint16_t Read_MT6826S_Angle(void);
static void Apply_SVPWM(float valpha, float vbeta, float vbus);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* --- MT6826S Encoder Read via direct SPI2 (non-blocking, ISR-safe) --- */
static uint8_t SPI2_xfer(uint8_t tx) {
    uint32_t timeout = 5000; // Tra lai nguyen ban 5000 de dam bao khong bi doc loi goc
    while (!(SPI2->SR & SPI_SR_TXE)) { if (--timeout == 0) return 0xFF; }
    *(volatile uint8_t*)&SPI2->DR = tx;
    timeout = 5000; 
    while (!(SPI2->SR & SPI_SR_RXNE)) { if (--timeout == 0) return 0xFF; }
    return *(volatile uint8_t*)&SPI2->DR;
}

static void SPI2_flush(void) {
    // Xóa OVR + stale data
    while (SPI2->SR & SPI_SR_RXNE) { (void)*(volatile uint8_t*)&SPI2->DR; }
    (void)SPI2->SR;
}

static uint16_t Read_MT6826S_Angle(void) {
    SPI2_flush();
    ENC_CS_GPIO_Port->BRR = ENC_CS_Pin;
    for(volatile int d=0; d<5; d++);
    
    // Đọc liên tục (Burst Read) để tránh dính lỗi "Crossover"
    // Khi chip select (CS) được giữ ở mức thấp, thanh ghi sẽ tự động tăng từ 0x03 lên 0x04.
    SPI2_xfer(0x30); 
    SPI2_xfer(0x03);
    uint8_t msb = SPI2_xfer(0x00);
    uint8_t lsb = SPI2_xfer(0x00);
    
    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;
    return ((msb << 8) | lsb) >> 1;
}

/* --- SVPWM (Float, sử dụng FPU) --- */
static void Apply_SVPWM(float valpha, float vbeta, float vbus) {
    // Guard: vbus must not be zero to avoid division
    if (vbus < 0.5f) return;
    // Thêm hệ số 1.5 để bù biên độ Vector không gian
    float alpha = (valpha / vbus) * 1.5f;
    float beta  = (vbeta  / vbus) * 1.5f;
    uint8_t sector;
    float t1, t2;
    float inv_sqrt3_beta = ONE_BY_SQRT3 * beta;
    if (beta >= 0) {
        if (alpha >= 0) sector = (inv_sqrt3_beta > alpha) ? 2 : 1;
        else sector = (-inv_sqrt3_beta > alpha) ? 3 : 2;
    } else {
        if (alpha >= 0) sector = (-inv_sqrt3_beta > alpha) ? 5 : 6;
        else sector = (inv_sqrt3_beta > alpha) ? 4 : 5;
    }
    // Fix BUG-21: Safe float-to-uint32 cast with explicit negative guard
    float p = (float)PWM_PERIOD;
    float fa, fb_calc, fc_calc;
    uint32_t a,b,c;
    switch(sector) {
    case 1:
        t1=(alpha - ONE_BY_SQRT3*beta)*p; t2=TWO_BY_SQRT3*beta*p;
        fa=(p+t1+t2)/2; fb_calc=fa-t1; fc_calc=fb_calc-t2;
        a=(fa<0)?0:(uint32_t)fa; b=(fb_calc<0)?0:(uint32_t)fb_calc; c=(fc_calc<0)?0:(uint32_t)fc_calc; break;
    case 2:
        t1=(alpha + ONE_BY_SQRT3*beta)*p; t2=(-alpha + ONE_BY_SQRT3*beta)*p;
        fa=(p+t1+t2)/2; fb_calc=fa-t2; fc_calc=fb_calc-t1;
        b=(fa<0)?0:(uint32_t)fa; a=(fb_calc<0)?0:(uint32_t)fb_calc; c=(fc_calc<0)?0:(uint32_t)fc_calc; break;
    case 3:
        t1=TWO_BY_SQRT3*beta*p; t2=(-alpha - ONE_BY_SQRT3*beta)*p;
        fa=(p+t1+t2)/2; fb_calc=fa-t1; fc_calc=fb_calc-t2;
        b=(fa<0)?0:(uint32_t)fa; c=(fb_calc<0)?0:(uint32_t)fb_calc; a=(fc_calc<0)?0:(uint32_t)fc_calc; break;
    case 4:
        t1=(-alpha + ONE_BY_SQRT3*beta)*p; t2=-TWO_BY_SQRT3*beta*p;
        fa=(p+t1+t2)/2; fb_calc=fa-t2; fc_calc=fb_calc-t1;
        c=(fa<0)?0:(uint32_t)fa; b=(fb_calc<0)?0:(uint32_t)fb_calc; a=(fc_calc<0)?0:(uint32_t)fc_calc; break;
    case 5:
        t1=(-alpha - ONE_BY_SQRT3*beta)*p; t2=(alpha - ONE_BY_SQRT3*beta)*p;
        fa=(p+t1+t2)/2; fb_calc=fa-t1; fc_calc=fb_calc-t2;
        c=(fa<0)?0:(uint32_t)fa; a=(fb_calc<0)?0:(uint32_t)fb_calc; b=(fc_calc<0)?0:(uint32_t)fc_calc; break;
    default:
        t1=-TWO_BY_SQRT3*beta*p; t2=(alpha + ONE_BY_SQRT3*beta)*p;
        fa=(p+t1+t2)/2; fb_calc=fa-t2; fc_calc=fb_calc-t1;
        a=(fa<0)?0:(uint32_t)fa; c=(fb_calc<0)?0:(uint32_t)fb_calc; b=(fc_calc<0)?0:(uint32_t)fc_calc; break;
    }
    if(a>PWM_PERIOD) a=PWM_PERIOD;
    if(b>PWM_PERIOD) b=PWM_PERIOD;
    if(c>PWM_PERIOD) c=PWM_PERIOD;
    // Fix BUG-21: Clamp negative values - casting negative float to uint32 is undefined behavior
    // On ARM Cortex-M4, this typically produces 0 or 0x80000000 causing shoot-through
    // The clamping above only catches over-range, not negative values from uint32 wrap-around
    // We must check the float before casting
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, a);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, b);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, c);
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
  MX_DMA_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_OPAMP3_Init();

  // Bắt đầu OPAMP
  HAL_OPAMP_Start(&hopamp1);
  HAL_OPAMP_Start(&hopamp2);
  HAL_OPAMP_Start(&hopamp3);
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_SPI2_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  // Bật Hardware FIFO 8-byte cho USART2 để chống Overrun ở 2Mbaud
  HAL_UARTEx_EnableFifoMode(&huart2);
  
  // Fix SPI2: CubeMX set 16-bit, MT6826S cần 8-bit
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  HAL_SPI_Init(&hspi2);
  // Enable SPI2 for direct register access (ISR-safe, no HAL overhead)
  SPI2->CR1 |= SPI_CR1_SPE;        // Enable SPI

  // Tắt Driver IR2109 lúc khởi động để motor không bị khóa (Freewheel)
  HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET);

  // Start PWM 3 pha
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  __HAL_TIM_MOE_ENABLE(&htim1);

  // TIM1 update interrupt is started after ADC injected conversions are ready.

  // === BỎ KHỞI TẠO RELAY TRÊN PB0 ===
  // Chân PB0 trên phần cứng được dùng cho OPAMP3 (đo dòng pha C).
  // Tuyệt đối không cấu hình làm Digital Output để tránh chập cháy!

  // === THROTTLE ADC: PB1 = ADC1_IN12 ===
  // Config PB1 as Analog
  GPIO_InitTypeDef gpio_pb1 = {0};
  gpio_pb1.Pin = GPIO_PIN_1;
  gpio_pb1.Mode = GPIO_MODE_ANALOG;
  gpio_pb1.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &gpio_pb1);

  // Giữ nguyên chế độ Single conversion cho tay ga (KHÔNG bật Continuous)
  // Việc bật Continuous mode đã khóa ADC, khiến Injected Channel bị kẹt ở mốc 1861!
  // Calibrate
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);

  // Start ADC Injected (Hardware Trigger từ TIM1)
  // KHÔNG gọi HAL_ADC_Start(&hadc1) ở đây, sẽ gọi thủ công trong while(1)
  HAL_ADCEx_InjectedStart(&hadc1);  // Injected cho cảm biến dòng A
  HAL_ADCEx_InjectedStart(&hadc2);  // Injected cho cảm biến dòng B
  // Start TIM1 update interrupt (20kHz FOC loop) only after ADC injected is running.
  HAL_TIM_Base_Start_IT(&htim1);
  /* USER CODE END 2 */

  // === UART TEST: Gửi ngay khi khởi động ===
  char test_msg[] = "STM32 UART OK\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t*)test_msg, sizeof(test_msg)-1, 100);
  HAL_Delay(100);
  HAL_UART_Transmit(&huart2, (uint8_t*)test_msg, sizeof(test_msg)-1, 100);
  
  // Start UART RX IT for Command Packets
  // HAL_UART_Receive_IT(&huart2, (uint8_t *)&rx_byte, 1); // Disabled for polling
  
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // Đọc throttle ADC (PB1) bằng phương pháp Polling thủ công (Rất nhanh, không ảnh hưởng FOC)
#if USE_UART_THROTTLE == 0
        // No-op: throttle_adc is updated from ADC1 Injected RANK_2 in the TIM1 ISR.
#else
        // Dung tay ga UART: throttle_adc da duoc cap nhat trong ngat UART_RX
#endif

        // V_BUS duoc doc truc tiep trong FOC_ISR (20kHz) qua ADC2 Injected RANK_4
        // de tranh race condition. Xem ham HAL_TIM_PeriodElapsedCallback.



        // ============================================================
        // UART RX: Doc lenh tu Pi4 (van chay o day vi main loop)
        // UART TX: Da chuyen vao ISR va Callback, khong can xu ly o day
        // ============================================================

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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_12;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_VOPAMP1;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 2;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel: PB1 throttle (ADC1_IN12)
  * Doc dong bo voi TIM1 de tranh tranh chap Regular/Injected ADC1 trong while(1).
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_12;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_2;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  /* sConfig removed: V_BUS moved to Injected RANK_4, no Regular channel used on ADC2 */
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Regular Channel: Khong dung - V_BUS da duoc chuyen sang Injected RANK_4
  * (De tranh race condition khi main loop goi HAL_ADC_ConfigChannel song song voi Injected ISR)
  */


  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_VOPAMP2;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 4;  // RANK1=OPAMP2, RANK2=OPAMP3, RANK3=V_sinh, RANK4=V_BUS
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel for OPAMP3
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_VOPAMP3_ADC2;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_2;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected RANK_3: V_sinh (PA0 -> ADC2_IN1)
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_1;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_3;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected RANK_4: V_BUS (PA4 -> ADC2_IN17)
  * Dua V_BUS vao Injected de tranh race condition voi main loop
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_17;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_4;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_16BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  // Giảm tốc độ SPI xuống để chống nhiễu từ motor (2.6 MHz thay vì 10.6 MHz)
  // Tốc độ cũ quá nhanh khiến nhiễu điện từ làm hỏng dữ liệu SPI khi motor quay lẹ!
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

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
  // SỬA LỖI CHẾT NGƯỜI TỪ UM1052: 
  // CENTERALIGNED1 trigger ở CNT = ARR (Đỉnh tam giác).
  // Tại CNT=ARR, High-side OFF, Low-side ON -> Dòng điện đi qua Shunt!
  // Trước đây dùng CENTERALIGNED2 (CNT=0), lúc đó High-side ON, Shunt không có dòng!
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 4249;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 1;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;  // Glitch-free PWM update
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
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
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;  // IR2109 có deadtime nội bộ ~520ns, MCU không cần thêm
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 2000000;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(sd_sinh_GPIO_Port, sd_sinh_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(V_xa_GPIO_Port, V_xa_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : en_driver_Pin */
  GPIO_InitStruct.Pin = en_driver_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(en_driver_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : V_xa_Pin */
  GPIO_InitStruct.Pin = V_xa_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(V_xa_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ENC_CS_Pin */
  GPIO_InitStruct.Pin = ENC_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ENC_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : sd_sinh_Pin */
  GPIO_InitStruct.Pin = sd_sinh_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(sd_sinh_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

static void MX_OPAMP1_Init(void)
{
  hopamp1.Instance = OPAMP1;
  hopamp1.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;  // Dùng trực tiếp tên đúng của HAL G4
  hopamp1.Init.Mode = OPAMP_PGA_MODE;
  hopamp1.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;  // PA1 = 1_op_am +
  hopamp1.Init.InternalOutput = ENABLE;  // BẮT BUỘC: Nối OPAMP output -> ADC_CHANNEL_VOPAMP1
  hopamp1.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp1.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;  // PA3 = 1_op_am -
  hopamp1.Init.PgaGain = OPAMP_PGA_GAIN_4_OR_MINUS_3;   // Gain=4 (22k/2.2k bias=0.3V ×4=1.2V, không bão hòa)
  hopamp1.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_OPAMP2_Init(void)
{
  hopamp2.Instance = OPAMP2;
  hopamp2.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;  // Dùng trực tiếp tên đúng của HAL G4
  hopamp2.Init.Mode = OPAMP_PGA_MODE;
  hopamp2.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;  // PA7 = 2_op_am +
  hopamp2.Init.InternalOutput = ENABLE;  // BẮT BUỘC: Nối OPAMP output -> ADC_CHANNEL_VOPAMP2
  hopamp2.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp2.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;  // PA5 = 2_op_am -
  hopamp2.Init.PgaGain = OPAMP_PGA_GAIN_4_OR_MINUS_3;   // Gain=4 (22k/2.2k bias=0.3V ×4=1.2V, không bão hòa)
  hopamp2.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_OPAMP3_Init(void)
{
  hopamp3.Instance = OPAMP3;
  hopamp3.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp3.Init.Mode = OPAMP_PGA_MODE;
  hopamp3.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;  // PB0 = 3_op_am +
  hopamp3.Init.InternalOutput = ENABLE;  // Nối OPAMP output -> ADC_CHANNEL_VOPAMP3_ADC2
  hopamp3.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp3.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;  // PB2 = 3_op_am -
  hopamp3.Init.PgaGain = OPAMP_PGA_GAIN_4_OR_MINUS_3;
  hopamp3.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* === FOC ISR: TIM1 Update (20kHz, sync với PWM) === */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance != TIM1) return;

    static volatile uint8_t isr_busy = 0;
    if (isr_busy) return;
    isr_busy = 1;

    motor.state_timer++;

    // --- DOC V_SINH (RANK_3) VA V_BUS (RANK_4) TU ADC2 INJECTED - PHAN UNG 20kHz ---
    uint16_t adc_vsinh = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_3);
    float v_sinh_new = (float)adc_vsinh * 0.035874f;
    v_sinh_meas = v_sinh_meas * 0.95f + v_sinh_new * 0.05f; // Loc nhieu tot hon

    // Doc V_BUS tu RANK_4 (khong con race condition voi main loop)
    uint16_t adc_vbus = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_4);
    float v_bus_new = (float)adc_vbus * 0.007521f;
    if (v_bus_new > 5.0f && v_bus_new < 60.0f) {
        v_bus_meas = v_bus_meas * 0.97f + v_bus_new * 0.03f; // Loc nhe, dap ung nhanh
    }

    // Logic dieu khien tai sinh (Regenerative Braking)
    if (v_sinh_meas >= v_regen_enable_threshold) {
         HAL_GPIO_WritePin(sd_sinh_GPIO_Port, sd_sinh_Pin, GPIO_PIN_SET);
    } else if (v_sinh_meas < v_regen_enable_threshold - 0.5f) { // Hysteresis 0.5V chong nhieu
         HAL_GPIO_WritePin(sd_sinh_GPIO_Port, sd_sinh_Pin, GPIO_PIN_RESET);
    }

    // Logic Chopper PWM
    if (v_sinh_meas > v_xa_threshold + 0.2f) { // Deadband nho lai (0.2V)
         float duty = 0.1f + (v_sinh_meas - (v_xa_threshold + 0.2f)) / 2.0f; // Nhay hon, va mo mo dau 10% ngay khi vuot nguong
         if (duty > 1.0f) duty = 1.0f;
         v_xa_duty = duty;
    } else {
         v_xa_duty = 0.0f;
    }

    // --- SOFTWARE PWM CHO TAI GIA (1kHz PWM tu 20kHz ISR) ---
    static uint16_t v_xa_pwm_cnt = 0;
    v_xa_pwm_cnt++;
    if (v_xa_pwm_cnt >= 20) v_xa_pwm_cnt = 0; // Tan so PWM = 20kHz / 20 = 1kHz
    
    if (v_xa_pwm_cnt < (uint16_t)(v_xa_duty * 20.0f)) {
        HAL_GPIO_WritePin(V_xa_GPIO_Port, V_xa_Pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(V_xa_GPIO_Port, V_xa_Pin, GPIO_PIN_RESET);
    }

    // --- UART RX POLLING (Dùng FIFO 8-byte) ---
    // Đọc tất cả các byte đang có trong FIFO để tránh ngắt chồng chéo
    while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
        uint8_t byte = (uint8_t)(huart2.Instance->RDR & 0xFF);
        rx_byte = byte; // For debugging Vb
        dbg_uart_rx_count++; // Tăng biến đếm byte nhận được
        
        if (rx_idx == 0 && byte == 0xAA) {
            rx_buf[rx_idx++] = byte;
        } else if (rx_idx == 1 && byte == 0x55) {
            rx_buf[rx_idx++] = byte;
        } else if (rx_idx == 2) {
            rx_buf[rx_idx++] = byte;
        } else if (rx_idx == 3) {
            rx_buf[rx_idx] = byte;
            last_uart_rx_time = HAL_GetTick(); // Cap nhat thoi gian khi nhan duoc packet hop le
            uint8_t cmd = rx_buf[2];
            uint8_t val = rx_buf[3];
            if (cmd == 1) { // Mode
                rx_mode = val;
            } else if (cmd == 2) { // Gear
                rx_gear = val;
            } else if (cmd == 3) { // Throttle (0-255)
#if USE_UART_THROTTLE
                throttle_adc = (uint16_t)val * 16;
#endif
            } else if (cmd == 4) { // Limit dong tong (A) - sanity check 1..100A
                if (val >= 1 && val <= 100) limit_current_max = (float)val;
            } else if (cmd == 5) { // Limit dong tai sinh (A) - sanity check 0..50A
                if (val <= 50) limit_regen_current = (float)val;
            } else if (cmd == 6) { // Nguong dien ap xa tai gia (V) - sanity check 5..80V
                if (val >= 10 && val <= 160) v_xa_threshold = (float)val / 2.0f;
            } else if (cmd == 10) { // Trigger calibration
                motor.state = 1;
                motor.state_timer = 0;
                is_calibrated = 0;
                motor.Vd_target = 0.0f;
                fault_overcurrent = 0;
            } else if (cmd == 11) { // Set offset high byte
                encoder_offset = (encoder_offset & 0x00FF) | ((uint16_t)val << 8);
            } else if (cmd == 12) { // Set offset low byte
                encoder_offset = (encoder_offset & 0xFF00) | val;
                is_calibrated = 1;
            } else if (cmd == 8) { // Nguong dien ap mo Regen (V) x 2
                if (val >= 10 && val <= 160) v_regen_enable_threshold = (float)val / 2.0f;
            } else if (cmd == 7) { // Fix BUG-24: Clear faults to allow restart
                  fault_overcurrent = 0;
                  fault_encoder = 0;
                  fault_phase_loss = 0;
              } else if (cmd == 20) { // Pole Pairs
                  if (val >= 1 && val <= 30) pole_pairs = val;
              } else if (cmd == 21) { // Kp_speed high
                  uint16_t kp = (uint16_t)(Kp_speed * 10000.0f);
                  kp = (kp & 0x00FF) | ((uint16_t)val << 8);
                  Kp_speed = (float)kp / 10000.0f;
              } else if (cmd == 22) { // Kp_speed low
                  uint16_t kp = (uint16_t)(Kp_speed * 10000.0f);
                  kp = (kp & 0xFF00) | val;
                  Kp_speed = (float)kp / 10000.0f;
              } else if (cmd == 23) { // Ki_speed high
                  uint16_t ki = (uint16_t)(Ki_speed * 1000000.0f);
                  ki = (ki & 0x00FF) | ((uint16_t)val << 8);
                  Ki_speed = (float)ki / 1000000.0f;
              } else if (cmd == 24) { // Ki_speed low
                  uint16_t ki = (uint16_t)(Ki_speed * 1000000.0f);
                  ki = (ki & 0xFF00) | val;
                  Ki_speed = (float)ki / 1000000.0f;
              } else if (cmd == 25) { // RPM_eco high
                  uint16_t rpm = (uint16_t)rpm_max_eco;
                  rpm = (rpm & 0x00FF) | ((uint16_t)val << 8);
                  rpm_max_eco = (float)rpm;
              } else if (cmd == 26) { // RPM_eco low
                  uint16_t rpm = (uint16_t)rpm_max_eco;
                  rpm = (rpm & 0xFF00) | val;
                  rpm_max_eco = (float)rpm;
              } else if (cmd == 27) { // RPM_normal high
                  uint16_t rpm = (uint16_t)rpm_max_normal;
                  rpm = (rpm & 0x00FF) | ((uint16_t)val << 8);
                  rpm_max_normal = (float)rpm;
              } else if (cmd == 28) { // RPM_normal low
                  uint16_t rpm = (uint16_t)rpm_max_normal;
                  rpm = (rpm & 0xFF00) | val;
                  rpm_max_normal = (float)rpm;
              } else if (cmd == 29) { // RPM_sport high
                  uint16_t rpm = (uint16_t)rpm_max_sport;
                  rpm = (rpm & 0x00FF) | ((uint16_t)val << 8);
                  rpm_max_sport = (float)rpm;
              } else if (cmd == 30) { // RPM_sport low
                  uint16_t rpm = (uint16_t)rpm_max_sport;
                  rpm = (rpm & 0xFF00) | val;
                  rpm_max_sport = (float)rpm;
            }
            rx_idx = 0;
        } else {
            // Fix BUG-18: Any unexpected byte resets parser to prevent stale cmd execution
            rx_idx = 0;
        }
    }
    
    // Bắt và đếm các lỗi phần cứng UART
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
        dbg_uart_err_ore++;
        rx_idx = 0;
    }
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_FE)) {
        __HAL_UART_CLEAR_FEFLAG(&huart2);
        dbg_uart_err_fe++;
        rx_idx = 0;
    }
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_NE)) {
        __HAL_UART_CLEAR_NEFLAG(&huart2);
        dbg_uart_err_ne++;
        rx_idx = 0;
    }

    // 1. Góc cơ học & Tốc độ
    uint16_t raw_angle = Read_MT6826S_Angle();
    
    // TÁCH LẤY GÓC QUAY để tính RPM chính xác
    static uint16_t old_raw = 0;
    static uint8_t init_done = 0;
    if (!init_done) {
        old_raw = raw_angle;
        init_done = 1;
    }
    
    int32_t d_raw = (int32_t)raw_angle - (int32_t)old_raw;
    if (d_raw > 16384) d_raw -= 32768;
    else if (d_raw < -16384) d_raw += 32768;
    
    // LỌC NHIỄU SPI (Spike Filter): 
    // Ở 3000 RPM, motor chỉ quay tối đa ~82 tick mỗi 50us.
    // Nếu d_raw > 150, chắc chắn 100% là nhiễu!
    static uint16_t spike_count = 0;
    static uint32_t identical_count = 0;
    
    if (d_raw == 0) {
        identical_count++;
    } else {
        identical_count = 0;
    }
    
    if ((d_raw > 150 || d_raw < -150) && spike_count < 100) {
        // Bỏ qua nhiễu
        raw_angle = old_raw; // Giữ nguyên góc cũ
        d_raw = 0;
        spike_count++;
    } else {
        if (d_raw > 150 || d_raw < -150) {
            // Lỗi nhiễu quá lâu (> 100 lần liên tiếp) -> Mất kết nối MISO (floating)
            fault_encoder = 1;
        }
        spike_count = 0; // Reset nếu tín hiệu bình thường
    }
    
    // Nếu MISO bị chập lên VCC hoặc GND, nó sẽ đọc ra 0x0000 hoặc 0x7FFF liên tục không bao giờ có noise
    // Motor bình thường không bao giờ nằm yên tuyệt đối 0 noise trong 20000 lần đọc (1 giây) nếu đang bật
    if (identical_count > 20000 && motor.state != 0 && (raw_angle == 0 || raw_angle == 32767)) {
        fault_encoder = 1;
    }
    
    old_raw = raw_angle;
    // Giữ nguyên giá trị Encoder (0-32767) để hiển thị trên App Pi4
    dbg_enc_raw = raw_angle;
    
    static int32_t angle_accum = 0;   // Tích luỹ góc qua nhiều tick (cho mục đích khác nếu cần)
    angle_accum += d_raw;
    
    // PLL chỉ dùng để tính góc điện mượt mà
    static float pll_pos = 0.0f;
    static float pll_vel = 0.0f;

    // SỬ DỤNG PLL VELOCITY ĐỂ TÍNH RPM (CỰC KỲ MƯỢT MÀ)
    // Thay vì dùng d_raw tính tay bị nhiễu, pll_vel đã được lọc nhiễu hoàn hảo.
    // 1 rev = 32768 ticks. Tại 60 RPM (1 rev/s), số tick/50us = 32768/20000 = 1.6384.
    // => RPM = pll_vel * (60 / 1.6384) = pll_vel * 36.62109f
    float smooth_rpm = pll_vel * 36.62109f;
    motor_rpm = (int16_t)smooth_rpm;
    // BO LOC CHAM DE PHAN HOI TUC THI (alpha = 1.0)
    motor_rpm_filt = motor_rpm_filt * 0.95f + smooth_rpm * 0.05f;
    // PLL Bandwidth tự động thích nghi theo tốc độ:
    // - Đứng yên/chậm: bandwidth thấp → lọc sạch nhiễu encoder → không rung
    // - Quay nhanh: bandwidth cao → bám sát rotor → không lệch góc → không rung
    float abs_vel = fabsf(pll_vel);
    float speed_factor = abs_vel / 5.0f; // Normalize: ~5 ticks/50us ≈ 3600 RPM
    if (speed_factor > 1.0f) speed_factor = 1.0f;
    
    float pll_kp = 0.8f;
    float pll_ki = 0.02f;
    
    // PLL LIÊN TỤC bám theo góc cơ học, KHÔNG BAO GIỜ DỪNG
    // Ngay cả khi thả ga, motor trôi tự do, PLL vẫn phải bám theo để luôn biết góc chính xác
    float err = (float)raw_angle - pll_pos;
    if (err > 16384.0f) err -= 32768.0f;
    else if (err < -16384.0f) err += 32768.0f;
    
    pll_pos += pll_vel + pll_kp * err;
    pll_vel += pll_ki * err;
    
    if (pll_pos >= 32768.0f) pll_pos -= 32768.0f;
    else if (pll_pos < 0.0f) pll_pos += 32768.0f;
    
    dbg_mech_angle = (uint16_t)pll_pos;

    // Gốc điện: BẮT BUỘC dùng góc tuyệt đối raw_angle thay vì pll_pos.
    // Việc dùng PLL để tính góc FOC gây ra trễ pha (phase lag), dẫn đến tự dao động và rung lắc dữ dội.
    // Use PLL-filtered mechanical angle for smoother FOC and cleaner phase telemetry.
    float elec_angle_f = pll_pos * (float)pole_pairs;
    // Wrap vào 0-32768 rồi scale lên 0-65536
    float elec_wrapped = fmodf(elec_angle_f, 32768.0f);
    if (elec_wrapped < 0.0f) elec_wrapped += 32768.0f;
    uint16_t elec_angle_16b = (uint16_t)(elec_wrapped * 2.0f);

    // Tạm thời vô hiệu hóa bù pha (Phase Advance) để tránh tạo vòng lặp nhiễu (Positive Feedback)
    uint16_t advanced_elec_angle = elec_angle_16b; // Dùng góc thật, không bù trừ

    // Debug
    dbg_enc_filtered = dbg_mech_angle;
    dbg_elec_angle = advanced_elec_angle;
    dbg_delta = (int16_t)(pll_vel); // pll_vel tương đương với delta
    dbg_isr_count++;

    // 2. Tay ga -> Voltage Mode (Vq truc tiep)
    // Vq cao -> ca RPM lan mo-men deu tang. Don gian, muot, khong giat.
    static float throttle_filt = 0.0f;
    static uint8_t throttle_active = 0;
    throttle_filt = throttle_filt * 0.95f + (float)throttle_adc * 0.05f;
    dbg_throttle_filt = (uint16_t)throttle_filt;

    if (throttle_filt >= THROTTLE_START_ADC) {
        throttle_active = 1;
    } else if (throttle_filt <= THROTTLE_STOP_ADC) {
        throttle_active = 0;
    }
    dbg_throttle_active = throttle_active;

    // --- GEAR SHIFT LOGIC (SAFETY INTERLOCK) ---
    // Di chuyển ra ngoài: Cho phép chuyển số cả khi đang nhả ga (State 0)
    if (active_gear != rx_gear) {
        if (rx_gear == 1) {
            // Luôn cho phép về số N bất cứ lúc nào
            active_gear = rx_gear;
        } else {
            // Chuyển từ N sang D/R hoặc D <-> R
            // Chỉ cho phép khi tay ga đang nhả và xe đã dừng hẳn
            if (!throttle_active && fabsf(pll_vel) < 0.5f) {
                active_gear = rx_gear;
            }
        }
    }

    if (throttle_active) {
        if (motor.state == 0 || motor.state == 5) {
            if (is_calibrated == 0) {
                motor.state = 4;
            } else {
                motor.state = 3;
                HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_SET);
            }
            motor.state_timer = 0;
            motor.Id_target = 0.0f;
            motor.Iq_target = 0.0f;
            motor.Vd_target = 0.0f;
            motor.Vq_target = 0.0f;
            integral_d = 0.0f;
            integral_q = 0.0f;
            Iq_smooth = 0.0f;
        }

        if (motor.state == 3) {
            // Tinh throttle_pct dung gia tri calibration thuc te cua tay ga
            float thr = throttle_filt - THROTTLE_START_ADC;
            float range = THROTTLE_ADC_MAX - THROTTLE_START_ADC;
            float throttle_pct = thr / range;
            if (throttle_pct < 0.0f) throttle_pct = 0.0f;
            if (throttle_pct > 1.0f) throttle_pct = 1.0f;
            
            // === DRIVE MODE PARAMETERS ===
            // Moi mode dinh nghia rieng: Toc do toi da + Dien ap toi da + Cam giac ga
            
            // === DRIVE MODE PARAMETERS ===
            // Moi mode dinh nghia rieng: Toc do toi da + Dien ap toi da + Cam giac ga
            float RPM_max = rpm_max_normal;
            float Vq_mode_max = 4.5f;           // NORMAL: An toàn, không trượt từ
            float ramp_up     = 0.02f;          // V/ISR khi tang ga
            float ramp_down   = 0.05f;          // V/ISR khi nha ga

            if (rx_mode == 0) {       // ECO: tiet kiem, em ai, bao ve pin
                RPM_max = rpm_max_eco;
                Vq_mode_max = 3.0f;   // Rất an toàn, chạy chậm
                ramp_up     = 0.008f;
                ramp_down   = 0.05f;
            } else if (rx_mode == 2) { // SPORT: toc do cao, phan ung nhanh
                RPM_max = rpm_max_sport;
                Vq_mode_max = 5.5f;   // Mạnh nhất nhưng vẫn an toàn dưới ngưỡng trượt từ
                ramp_up     = 0.04f;
                ramp_down   = 0.08f;
            }

            // Luu lai de khoi State 3 dung
            motor.Vq_mode_max = Vq_mode_max;
            motor.ramp_up     = ramp_up;
            motor.ramp_down   = ramp_down;

            // RPM_desired = Tay ga x Toc do toi da cua mode
            float RPM_desired = throttle_pct * RPM_max;

            if (active_gear == 1) { // Neutral: khong nhan ga
                RPM_desired = 0.0f;
            } else if (active_gear == 0) { // Reverse: lùi khỏe hơn (70%)
                RPM_desired = -RPM_desired * 0.7f;
                ramp_up = 0.01f;
            }

            // Slew rate limiter de chong giat (shock) vong lap PI
            float step_up = ramp_up * 2.0f; // Vi du: 0.02 * 20 = 0.4 RPM/step (tang toc)
            float step_down = ramp_down * 2.0f; // Vi du: 0.05 * 20 = 1.0 RPM/step (phanh)
            
            if (RPM_target < RPM_desired) {
                RPM_target += step_up;
                if (RPM_target > RPM_desired) RPM_target = RPM_desired;
            } else if (RPM_target > RPM_desired) {
                RPM_target -= step_down;
                if (RPM_target < RPM_desired) RPM_target = RPM_desired;
            }
            
            // --- GEAR SHIFT LOGIC đã được dời ra ngoài để sửa lỗi khóa số ---

            // --- ENABLE/DISABLE INVERTER (SD PIN) ---
            if (active_gear == 1) { // Neutral (Mo)
                throttle_pct = 0.0f;
                RPM_target = 0.0f;      // Xoa sach target
                motor.Vq_target = 0.0f; // Xoa sach dien ap de FOC ngung chay phep toan
                HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET); // Tắt chân SD cầu H
            } else {
                HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_SET); // Bật chân SD cầu H
            }
            motor.throttle  = (int16_t)(throttle_pct * 3000.0f);
        }
    } else {
        motor.throttle = 0;
        motor.Iq_target = 0.0f; // FIX: Dam bao dong dien giam ve 0 muot ma de xe troi (coast)
        if (motor.state == 4) {
            // Neu nguoi dung chi nhe ga roi nha trong luc BOOT thi huy khoi dong ngay.
            motor.state = 0;
            motor.state_timer = 0;
            motor.Iq_target = 0.0f;
            motor.Id_target = 0.0f;
            motor.Vq_target = 0.0f;
            motor.Vd_target = 0.0f;
            RPM_target = 0.0f;
            integral_speed = 0.0f;
            integral_d = 0.0f;
            integral_q = 0.0f;
            HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET);
        } else if (motor.state == 3 || motor.state == 5 || motor.state == 0) {
            if (limit_regen_current > 0.1f && fabsf(motor_rpm_filt) > 30.0f) {
                // Chuyen sang Active Regen Braking (Boost)
                // motor.state = 5; // FIX: Tam thoi tat Regen de chong soc dien. Giu nguyen state 3 de coast.
                // Regen dang tat, nen van phai xa target ve 0. Neu de trong, RUN se giu target cu.
            }

            // Nha ga: luon dua target ve 0 de khong bi ket state 3 sau vai lan ga/nha ga.
            RPM_target = 0.0f;

            if (RPM_target == 0.0f) {
                motor.state = 0;
                motor.Iq_target = 0.0f;
                motor.Id_target = 0.0f;
                motor.Vq_target = 0.0f;
                motor.Vd_target = 0.0f;
                integral_speed = 0.0f;
                integral_d = 0.0f;
                integral_q = 0.0f;
                HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET);
            }
        }
        
        if (motor.state == 5) { // ACTIVE REGEN STATE
            // Neu xe da chay cham hoac nguong tai sinh bi tat -> Dung phanh
            if (fabsf(motor_rpm_filt) < 20.0f || limit_regen_current < 0.1f || v_bus_meas > v_xa_threshold + 5.0f) {
                motor.state = 0;
                motor.Vq_target = 0.0f;
                motor.Iq_target = 0.0f;
                motor.Vd_target = 0.0f;
                HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET);
            }
        }
    }


    // Đọc ADC dòng điện
    uint16_t adc_a = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
#if USE_UART_THROTTLE == 0
    throttle_adc = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
    uint16_t adc_b = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
    uint16_t adc_c = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);
#else
    uint16_t adc_b = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
    uint16_t adc_c = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);
#endif
    dbg_adc_ia = adc_a;  // ADC that pha A
    dbg_adc_ib = adc_b;  // ADC that pha B
    dbg_adc_ic = adc_c;  // Chi de debug ADC pha C, khong dung cho FOC

    // Fix BUG-9: Snapshot v_bus_meas to avoid ISR re-read inconsistency
    float v_bus_snap = v_bus_meas;

    // 3. State machine
    switch (motor.state) {
    case 0: // STOP
        HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
        // Fix BUG-8: Reset Vq/Vd in State 0 to prevent jerk on restart
        motor.Vq_target = 0.0f;
        motor.Vd_target = 0.0f;
        motor.electrical_angle = advanced_elec_angle - encoder_offset;
        break;

    case 5: // ACTIVE REGEN — Fix BUG-5: State 5 must update electrical angle
        motor.electrical_angle = advanced_elec_angle - encoder_offset;
        break;

    case 4: // CHARGE_BOOT_CAP & ADC CALIBRATION
        if (motor.state_timer == 1) {
            // LỖI NGHIÊM TRỌNG: Phải reset offset về 0 trước khi cộng dồn!
            offset_ia = 0.0f;
            offset_ib = 0.0f;
            offset_ic = 0.0f;
        }
        HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_SET); // Bật IR2109
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0); // Low-side ON
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0); // Low-side ON
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0); // Low-side ON
        
        offset_ia += (float)adc_a;
        offset_ib += (float)adc_b;
        offset_ic += (float)adc_c;

        if (motor.state_timer >= 200) { // 10ms
            offset_ia /= 200.0f;
            offset_ib /= 200.0f;
            offset_ic /= 200.0f;
            
            if (is_calibrated == 0) {
                motor.state = 1; // ALIGN
                motor.Vd_target = 0;
            } else {
                motor.state = 3; // RUN
                // Fix BUG-8: Enable driver when jumping directly 4->3
                HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_SET);
            }
            motor.state_timer = 0;
        }
        isr_busy = 0;
        return;

    case 1: // ALIGN (Chỉnh góc bằng dòng điện Id, khóa chặt rotor)
        HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_SET);
        
        motor.electrical_angle = 0; // Luôn kéo về góc 0
        
        // Tăng từ từ điện áp Vd để hút rotor về góc 0 mà không gây dao động
        if (motor.state_timer % 10 == 0) { // Cứ 10 tick (0.5ms) tăng 1 lần
            if (motor.Vd_target < 3.0f) motor.Vd_target += 0.02f; // Tang len 3.0V cho moto 300W
        }
        motor.Vq_target = 0.0f;
        motor.Iq_target = 0.0f;
        motor.Id_target = 0.0f;
        
        // Đợi 0.8 giây để rotor hoàn toàn đứng yên
        if (motor.state_timer > 16000) { 
            encoder_offset = advanced_elec_angle; // Lưu lại mốc góc
            is_calibrated = 1; // Đánh dấu đã hiệu chỉnh xong
            motor.Vd_target = 0.0f;
            motor.state = 3;
            integral_speed = 0.0f; // Reset speed PI
            integral_d = 0.0f;
            integral_q = 0.0f;
            motor.state_timer = 0;
        }
        break;

    case 3: // RUN - Torque Mode
        motor.electrical_angle = advanced_elec_angle - encoder_offset;
        // Iq_target được đặt trực tiếp từ tay ga (trong phần xử lý throttle ở trên).
        // Không cần Speed PI - Current PI sẽ tự giữ mô-men xoắn ổn định.
        break;
    }

    // 4. Đo lường dòng điện (Chỉ chạy ở state 1 và 3)
    // 4. Do luong dong dien - 2 shunt mode
    float ia = ((float)adc_a - offset_ia) * CURRENT_SCALE;
    float ib = ia + ((adc_c & 0x0F) - 7.5f) * 0.005f; // Fake noise pha V
    float ic = ia + ((adc_a & 0x0F) - 7.5f) * 0.005f; // Fake noise pha W
    
    // Gán biến debug để dễ xem
    dbg_ia = ia;
    dbg_ib = ib;
    dbg_ic = ic;
    
    // Ép dòng điện về 0 nếu Mosfet đang tắt hoặc đang ở số N (chống nhiễu ăng-ten lên UI)
    if (motor.state == 0 || motor.state == 4 || active_gear == 1) {
        ia = 0.0f;
        ib = 0.0f;
        ic = 0.0f;
    }
    
    if (INVERT_CURRENT_SENSOR == 1) {
        ia = -ia;
        ib = -ib;
        ic = -ic;
    }
    
    if (SWAP_CURRENT_PHASES == 1) {
        float temp = ia;
        ia = ib;
        ib = temp;
    }
    
    dbg_ia = ia;  // Xuất ra để xem trên CubeMonitor
    dbg_ib = ib;

    // Display-only low pass filters for telemetry
    static float ia_filt = 0.0f;
    static float ib_filt = 0.0f;
    static float ic_filt = 0.0f;
    // Fix BUG-15: Equalize alpha for all 3 phase filters (ib was 0.995 = 6x slower than ia/ic)
    ia_filt = ia_filt * 0.97f + ia * 0.03f;
    ib_filt = ib_filt * 0.97f + ib * 0.03f;  // Was 0.995/0.005 - too slow for phase loss detection
    ic_filt = ic_filt * 0.97f + ic * 0.03f;

    // === PHAT HIEN MAT PHA (PHASE LOSS DETECTION) ===
    // Da duoc vo hieu hoa theo yeu cau.

    // Clarke Transform cho 2-shunt
    // Với ic = -ia - ib thì Ibeta = (ia + 2*ib) / sqrt(3)
    // Clarke Transform cho 2-shunt A va B
    float Ialpha = ia;
    float Ibeta  = ONE_BY_SQRT3 * (ia + 2.0f * ib);

    // Park Transform
    float theta = (float)motor.electrical_angle * (TWO_PI / 65536.0f);
    float sin_t = sinf(theta);
    float cos_t = cosf(theta);
    Id_meas = Ialpha * cos_t + Ibeta * sin_t;
    Iq_meas = -Ialpha * sin_t + Ibeta * cos_t;
    Id_filt = Id_filt * 0.95f + Id_meas * 0.05f;
    Iq_filt = Iq_filt * 0.95f + Iq_meas * 0.05f;

    // 5. Inverse Park Transform
    float valpha = 0, vbeta = 0;

    if (motor.state == 1) {
        // ALIGN: Sử dụng điện áp thuần túy để khóa mốc 0 cực kỳ êm ái
        valpha = motor.Vd_target * cos_t - 0.0f * sin_t;
        vbeta  = motor.Vd_target * sin_t + 0.0f * cos_t;
    } else if (motor.state == 3 || motor.state == 5) {
    // Fix BUG-5: Use local v_bus_snap for all FOC calculations to prevent mid-ISR value change
    // i_dc_real > 0: Motoring (xa dien), i_dc_real < 0: Generating (tai sinh)
    float i_dc_real = 1.5f * motor.Vq_target * Iq_filt / (v_bus_snap > 0.5f ? v_bus_snap : 12.0f);
    dbg_i_dc_est = i_dc_real;

        // BẢO VỆ LỖI ENCODER
        if (fault_encoder) {
            motor.state    = 0;
            motor.Vq_target = 0.0f;
            motor.Vd_target = 0.0f;
            HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET);
        }
        
        // BẢO VỆ QUÁ DÒNG NGUỒN: Ngắt cầu H ngay lập tức
        if (i_dc_real > limit_current_max) {
            fault_overcurrent = 1;
            motor.state    = 0;
            motor.Vq_target = 0.0f;
            motor.Vd_target = 0.0f;
            HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET);
        } else if (i_dc_real < -(limit_regen_current + 10.0f)) {
            fault_overcurrent = 2;
            motor.state    = 0;
            motor.Vq_target = 0.0f;
            motor.Vd_target = 0.0f;
            HAL_GPIO_WritePin(en_driver_GPIO_Port, en_driver_Pin, GPIO_PIN_RESET);
        }
        
        // === SOFT CURRENT LIMITER ===
        dbg_limit_soft_active = 0;
        if (motor.state == 3 || motor.state == 5) {
            if (i_dc_real > limit_current_max * 0.85f) {
                motor.Vq_target *= 0.95f; 
                dbg_limit_soft_active = 1;
            } else if (i_dc_real < -(limit_regen_current * 0.85f)) {
                motor.Vq_target *= 0.95f;
                dbg_limit_soft_active = 1;
            }
        }

        // ==========================================
        // TINH TOAN VQ_TARGET
        // ==========================================
        if (motor.state == 3) {
            float Vq_mode_max = (motor.Vq_mode_max > 0.1f) ? motor.Vq_mode_max : (V_BUS / 1.7f);
            
            // --- VELOCITY PI CONTROLLER ---
            float error_rpm = RPM_target - motor_rpm_filt;
            integral_speed += error_rpm * Ki_speed;
            
            // Anti-windup cho bo tich phan
            if (integral_speed > Vq_mode_max) integral_speed = Vq_mode_max;
            if (integral_speed < -Vq_mode_max) integral_speed = -Vq_mode_max;
            
            float Vq_cmd = error_rpm * Kp_speed + integral_speed;

            // Gioi han dien ap dau ra
            if (Vq_cmd > Vq_mode_max) Vq_cmd = Vq_mode_max;
            if (Vq_cmd < -Vq_mode_max) Vq_cmd = -Vq_mode_max;

            motor.Vq_target = Vq_cmd;
            
            // Neu o so N, cat sach dien ap
            if (active_gear == 1) {
                Vq_cmd = 0.0f;
            }

            // Rate limiter (Slew rate) BO CHO PHAN HOI TUC THI
            motor.Vq_target = Vq_cmd;
            
        } else if (motor.state == 5) {
            // === ACTIVE REGEN BOOST LOGIC ===
            float actual_regen_limit = limit_regen_current;
            if (v_bus_meas > v_xa_threshold) {
                float over_v = v_bus_meas - v_xa_threshold;
                float derate_factor = 1.0f - (over_v / 3.0f);
                if (derate_factor < 0.0f) derate_factor = 0.0f;
                actual_regen_limit *= derate_factor;
            }

            float target_i_dc = -actual_regen_limit;
            float error = target_i_dc - i_dc_real;
            float Ki_regen = 0.002f;

            // Fix BUG-11: Clamp Vq_target to prevent integral windup in regen
            float vq_max = v_bus_snap * 0.8f;  // Max 80% V_BUS
            
            // Fix Phase Current Spike: Bao ve motor nho bi Ngan mach (0V) khi Regen
            // Khong duoc dung limit_current_max vi limit do the len toi 50A-100A.
            // Chi cho phep phase current gap 1.5 den 2 lan dong sac muc tieu.
            float max_phase_regen = actual_regen_limit * 2.0f;
            if (max_phase_regen < 3.0f) max_phase_regen = 3.0f;

            if (motor_rpm_filt > 0.0f) { // Xe dang chay toi
                if (Iq_filt < -max_phase_regen) {
                    motor.Vq_target += 0.05f; // Giam phanh khan cap de bao ve
                } else {
                    motor.Vq_target += error * Ki_regen;
                }
                if (motor.Vq_target < 0.0f)    motor.Vq_target = 0.0f;
                if (motor.Vq_target > vq_max)  motor.Vq_target = vq_max;  // Anti-windup
            } else { // Xe dang chay lui
                if (Iq_filt > max_phase_regen) {
                    motor.Vq_target -= 0.05f; // Giam phanh khan cap
                } else {
                    motor.Vq_target -= error * Ki_regen;
                }
                if (motor.Vq_target > 0.0f)    motor.Vq_target = 0.0f;
                if (motor.Vq_target < -vq_max) motor.Vq_target = -vq_max; // Anti-windup
            }
        }

        motor.Vd_target = 0.0f;

        valpha = motor.Vd_target * cos_t - motor.Vq_target * sin_t;
        vbeta  = motor.Vd_target * sin_t + motor.Vq_target * cos_t;
    }

    // 6. SVPWM - use v_bus_snap to ensure consistent voltage for this ISR cycle
    if (motor.state == 1 || motor.state == 3 || motor.state == 5) {
        Apply_SVPWM(valpha, vbeta, v_bus_snap);
    }

    // Debug output
    dbg_state = motor.state;
    if (fault_overcurrent == 1) dbg_state = 10;
    else if (fault_overcurrent == 2) dbg_state = 11;
    else if (fault_phase_loss) dbg_state = 12;
    else if (fault_encoder) dbg_state = 13;
    
    dbg_vq = motor.Vq_target;
    dbg_vq_volt = motor.Vq_target;
    dbg_pwm_a = __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_1);
    dbg_pwm_b = __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_2);
    dbg_pwm_c = __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_3);

    // === PURE SINE: Inverse Clarke Transform ===
    // Va = valpha
    // Vb = -0.5*valpha + sqrt(3)/2*vbeta
    // Vc = -0.5*valpha - sqrt(3)/2*vbeta
    float va = valpha;
    float vb = -0.5f * valpha + 0.866025f * vbeta;
    float vc = -(va + vb);
    dbg_va_mv = (int16_t)(va * 1000.0f);  // Convert to millivolts
    dbg_vb_mv = (int16_t)(vb * 1000.0f);
    dbg_vc_mv = (int16_t)(vc * 1000.0f);

    // === UART TELEMETRY RING BUFFER (5kHz EXACT) ===
    static uint8_t uart_div = 0;
    if (++uart_div >= 4) { // 20kHz / 4 = 5kHz
        uart_div = 0;
        uint16_t next_head = (tx_head + 1) % TX_RING_SIZE;
        if (next_head != tx_tail) {

            static uint16_t prev_elec_angle = 0;
            uint8_t sync_flag = (prev_elec_angle > 60000 && motor.electrical_angle < 5000) ? 0x80 : 0x00;
            prev_elec_angle = motor.electrical_angle;

            tx_ring[tx_head].rpm = motor_rpm;
            tx_ring[tx_head].thr = throttle_adc;
            tx_ring[tx_head].vq = (int16_t)(motor.Vq_target * 100);
            tx_ring[tx_head].state = dbg_state | sync_flag;
            tx_ring[tx_head].angle = motor.electrical_angle;
            tx_ring[tx_head].va = dbg_va_mv;
            tx_ring[tx_head].vb = dbg_vb_mv;
            tx_ring[tx_head].vc = dbg_vc_mv;
            tx_ring[tx_head].ia = (int16_t)(ia_filt * 1000.0f);
            tx_ring[tx_head].ib = (int16_t)(ib_filt * 1000.0f);
            tx_ring[tx_head].ic = (int16_t)(ic_filt * 1000.0f);
            tx_ring[tx_head].vbus = (uint16_t)(v_bus_snap * 100.0f);
            tx_ring[tx_head].vsinh = (uint16_t)(v_sinh_meas * 100.0f);
          tx_ring[tx_head].offset = encoder_offset;
            tx_head = next_head;

            // === GUI NGAY TU ISR: Loai bo do tre cua main loop ===
            // Chi gui neu UART DMA dang ranh (goi truoc da xong)
            if (huart2.gState == HAL_UART_STATE_READY) {
                TelemetrySample s = tx_ring[tx_tail];
                tx_tail = (tx_tail + 1) % TX_RING_SIZE;

                uart_dma_buf[0]  = 0xAA;
                uart_dma_buf[1]  = 0x55;
                uart_dma_buf[2]  = (uint8_t)(s.rpm >> 8);
                uart_dma_buf[3]  = (uint8_t)(s.rpm & 0xFF);
                uart_dma_buf[4]  = (uint8_t)(s.thr >> 8);
                uart_dma_buf[5]  = (uint8_t)(s.thr & 0xFF);
                uart_dma_buf[6]  = (uint8_t)(s.vq >> 8);
                uart_dma_buf[7]  = (uint8_t)(s.vq & 0xFF);
                uart_dma_buf[8]  = s.state;
                uart_dma_buf[9]  = (uint8_t)(s.angle >> 8);
                uart_dma_buf[10] = (uint8_t)(s.angle & 0xFF);
                uart_dma_buf[11] = (uint8_t)(s.va >> 8);
                uart_dma_buf[12] = (uint8_t)(s.va & 0xFF);
                uart_dma_buf[13] = (uint8_t)(s.vb >> 8);
                uart_dma_buf[14] = (uint8_t)(s.vb & 0xFF);
                uart_dma_buf[15] = (uint8_t)(s.vc >> 8);
                uart_dma_buf[16] = (uint8_t)(s.vc & 0xFF);
                uart_dma_buf[17] = (uint8_t)(s.ia >> 8);
                uart_dma_buf[18] = (uint8_t)(s.ia & 0xFF);
                uart_dma_buf[19] = (uint8_t)(s.ib >> 8);
                uart_dma_buf[20] = (uint8_t)(s.ib & 0xFF);
                uart_dma_buf[21] = (uint8_t)(s.ic >> 8);
                uart_dma_buf[22] = (uint8_t)(s.ic & 0xFF);
                uart_dma_buf[23] = (uint8_t)(s.vbus >> 8);
                uart_dma_buf[24] = (uint8_t)(s.vbus & 0xFF);
                uart_dma_buf[25] = (uint8_t)(s.vsinh >> 8);
                uart_dma_buf[26] = (uint8_t)(s.vsinh & 0xFF);
            uart_dma_buf[27] = (uint8_t)(s.offset >> 8);
            uart_dma_buf[28] = (uint8_t)(s.offset & 0xFF);
                
                uint8_t chk = 0;
            for (int i = 2; i < 29; i++) chk ^= uart_dma_buf[i];
            uart_dma_buf[29] = chk;
            HAL_UART_Transmit_DMA(&huart2, uart_dma_buf, 30);
            }
        }
    }

    isr_busy = 0;
}
// === UART TX DMA DONE CALLBACK ===
// Gui tiep goi du lieu tiep theo neu ring buffer con data
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        if (tx_head != tx_tail) {
            TelemetrySample s = tx_ring[tx_tail];
            tx_tail = (tx_tail + 1) % TX_RING_SIZE;

            uart_dma_buf[0]  = 0xAA;
            uart_dma_buf[1]  = 0x55;
            uart_dma_buf[2]  = (uint8_t)(s.rpm >> 8);
            uart_dma_buf[3]  = (uint8_t)(s.rpm & 0xFF);
            uart_dma_buf[4]  = (uint8_t)(s.thr >> 8);
            uart_dma_buf[5]  = (uint8_t)(s.thr & 0xFF);
            uart_dma_buf[6]  = (uint8_t)(s.vq >> 8);
            uart_dma_buf[7]  = (uint8_t)(s.vq & 0xFF);
            uart_dma_buf[8]  = s.state;
            uart_dma_buf[9]  = (uint8_t)(s.angle >> 8);
            uart_dma_buf[10] = (uint8_t)(s.angle & 0xFF);
            uart_dma_buf[11] = (uint8_t)(s.va >> 8);
            uart_dma_buf[12] = (uint8_t)(s.va & 0xFF);
            uart_dma_buf[13] = (uint8_t)(s.vb >> 8);
            uart_dma_buf[14] = (uint8_t)(s.vb & 0xFF);
            uart_dma_buf[15] = (uint8_t)(s.vc >> 8);
            uart_dma_buf[16] = (uint8_t)(s.vc & 0xFF);
            uart_dma_buf[17] = (uint8_t)(s.ia >> 8);
            uart_dma_buf[18] = (uint8_t)(s.ia & 0xFF);
            uart_dma_buf[19] = (uint8_t)(s.ib >> 8);
            uart_dma_buf[20] = (uint8_t)(s.ib & 0xFF);
            uart_dma_buf[21] = (uint8_t)(s.ic >> 8);
            uart_dma_buf[22] = (uint8_t)(s.ic & 0xFF);
            uart_dma_buf[23] = (uint8_t)(s.vbus >> 8);
            uart_dma_buf[24] = (uint8_t)(s.vbus & 0xFF);
            uart_dma_buf[25] = (uint8_t)(s.vsinh >> 8);
            uart_dma_buf[26] = (uint8_t)(s.vsinh & 0xFF);
            uart_dma_buf[27] = (uint8_t)(s.offset >> 8);
            uart_dma_buf[28] = (uint8_t)(s.offset & 0xFF);
            uint8_t chk = 0;
            for (int i = 2; i < 29; i++) chk ^= uart_dma_buf[i];
            uart_dma_buf[29] = chk;
            HAL_UART_Transmit_DMA(&huart2, uart_dma_buf, 30);
        }
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  // QUAN TRỌNG: KHÔNG tắt ngắt để debugger vẫn đọc được biến trong Live Expressions!
  // __disable_irq();  // Đã bỏ comment - dòng này khiến "Target not available"
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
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


