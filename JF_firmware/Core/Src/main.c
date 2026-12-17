#include "main.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

/* --------------------------------------------------------------------------- */
/* Options de debug / rôle                                                     */
/* --------------------------------------------------------------------------- */
#define ROLE_BOTH       0   /* envoie des POLL ET répond (comportement d'origine) */
#define ROLE_INITIATOR  1   /* envoie des POLL uniquement                          */
#define ROLE_RESPONDER  2   /* répond uniquement                                   */
#define ROLE            ROLE_BOTH     /* <-- Mettre 1 sur une carte et 2 sur l'autre */

#define USE_POLLING_IRQ 1   /* 1 = on scrute la broche IRQ dans le main (EXTI NVIC désactivé)
                               0 = on utilise l'EXTI (EXTI9_5_IRQHandler doit exister)     */
#define DW_INIT_MODE    DWT_DW_INIT   /* essayer DWT_DW_IDLE si ça échoue */

/* --------------------------------------------------------------------------- */
/* Brochage exact du BU04-Kit                                                  */
/* --------------------------------------------------------------------------- */
#define LED_RUN_Pin        GPIO_PIN_1
#define LED_RUN_GPIO_Port  GPIOA
#define DW_RSTN_Pin        GPIO_PIN_0
#define DW_RSTN_GPIO_Port  GPIOA
#define DW_CS_Pin          GPIO_PIN_4
#define DW_CS_GPIO_Port    GPIOA
#define DW_WAKEUP_Pin      GPIO_PIN_0
#define DW_WAKEUP_GPIO_Port GPIOB
#define DW_IRQ_Pin         GPIO_PIN_5
#define DW_IRQ_GPIO_Port   GPIOB

/* --------------------------------------------------------------------------- */
/* Paramètres SS-TWR + PDoA                                                    */
/* --------------------------------------------------------------------------- */
#define TX_ANT_DLY                  16385
#define RX_ANT_DLY                  16385
#define POLL_RX_TO_RESP_TX_DLY_UUS  1500
#define POLL_KNOWN_PERIOD_MS        100
#define DISCOVER_PERIOD_MS          5000
#define RESP_WAIT_MS                10
#define LED_HALF_PERIOD_MS          500     /* 1 Hz */
#define HEARTBEAT_PERIOD_MS         1000

#define TARGET_ALL      0xFFFF
#define FUNC_POLL       0xE0
#define FUNC_RESP       0xE1
#define FUNC_DATA       0xE2 

#define UUS_TO_DWT_TIME 65536
#define SPEED_OF_LIGHT  299702547.0

#define CH5_WAVELENGTH_M    (299702547.0f / 6489600000.0f)
#define BU04_ANT_SPACING_M  0.0208f
#define PDOA_OFFSET_RAD     0.0f

static dwt_config_t config = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9, 1, DWT_BR_6M8,
    DWT_PHRMODE_STD, DWT_PHRRATE_STD, (129 + 8 - 8),
    (DWT_STS_MODE_1 | DWT_STS_MODE_SDC), DWT_STS_LEN_256, DWT_PDOA_M3
};

static dwt_sts_cp_key_t cp_key = { 0x14EB220F, 0xF86050A8, 0xD1D336AA, 0x14148674 };
static dwt_sts_cp_iv_t  cp_iv  = { 0x1F9A3DE4, 0xD37EC3CA, 0xC44FA8FB, 0x362EEB34 };

/* --------------------------------------------------------------------------- */
/* Trames                                                                      */
/* --------------------------------------------------------------------------- */
static const uint8_t rx_hdr[5] = {0x41, 0x88, 0, 0x07, 0x29};

static uint8_t tx_poll_msg[]   = {0x41, 0x88, 0, 0x07, 0x29, 0, 0, 0, 0, FUNC_POLL, 0, 0};

static uint8_t tx_resp_msg[]   = {0x41, 0x88, 0, 0x07, 0x29, 0, 0, 0, 0, FUNC_RESP, 0,0,0,0, 0,0,0,0, 0, 0};

static uint8_t tx_data_msg[] = {0x41, 0x88, 0, 0x07, 0x29, 0, 0, 0, 0, FUNC_DATA,
                                0, 0, 0, 0,    /* distance (cm)   idx 10..13 */
                                0, 0, 0, 0,    /* angle (degres)  idx 14..17 */
                                0, 0, 0, 0,    /* yaw (degres)    idx 18..21 */
                                0, 0};         /* FCS             idx 22..23 */

#define ALL_MSG_SN_IDX          2
#define RESP_MSG_POLL_RX_TS_IDX 10
#define RESP_MSG_RESP_TX_TS_IDX 14
#define RESP_MSG_TS_LEN         4
#define DATA_MSG_DIST_IDX       10
#define DATA_MSG_ANGLE_IDX      14
#define DATA_MSG_YAW_IDX        18
#define RX_BUF_LEN              32

_Static_assert(sizeof(tx_data_msg) == DATA_MSG_YAW_IDX + 4 + 2,
               "tx_data_msg: distance + angle + yaw + FCS attendus");
_Static_assert(sizeof(tx_data_msg) <= RX_BUF_LEN, "RX_BUF_LEN trop petit");

static uint8_t  rx_buffer[RX_BUF_LEN];
static uint16_t my_id;
#define MY_ID_OVERRIDE  0x0001   /* mettre 0x0002 sur l'autre carte, 0 = ID automatique */
static uint8_t  frame_seq_nb = 0;

static volatile uint8_t  last_tx_func     = 0;
static volatile uint32_t poll_tx_ts_saved = 0;
static volatile bool     awaiting_resp    = false;
static volatile uint16_t poll_dest        = TARGET_ALL;

/* Compteurs de diagnostic (incrémentés dans les callbacks) */
static volatile uint32_t cnt_irq = 0, cnt_tx_ok = 0, cnt_rx_ok = 0, cnt_rx_to = 0, cnt_rx_err = 0;
static volatile uint32_t cnt_rx_bad_hdr = 0, cnt_poll_rx = 0, cnt_resp_rx = 0, cnt_sts_bad = 0;
static volatile uint32_t cnt_tx_fail = 0;
static volatile uint32_t last_err_status = 0;
static volatile int16_t  last_sts_qual = 0;
static uint32_t cnt_poll_tx = 0;

#define EVT_POLL_RX     1
#define EVT_RESP_RX     2
#define EVT_DATA_RX 3
#define EVT_N           16

typedef struct {
  uint8_t  type;
  uint16_t src;
  uint16_t dest;
  uint32_t poll_tx_ts, resp_rx_ts;
  uint32_t poll_rx_ts, resp_tx_ts;
  int32_t  clock_offset;
  int16_t  pdoa_raw;
  int32_t  distance_cm;
  int32_t  angle_deg;
  int32_t  yaw_deg;
} evt_t;

static evt_t evt_q[EVT_N];
static volatile uint8_t evt_w = 0;
static volatile uint8_t evt_r = 0;

#define MAX_TAGS 20
static uint16_t tag_ids[MAX_TAGS];
static uint8_t  tag_count = 0;

SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);

/* --------------------------------------------------------------------------- */
/* UART / logs (à n'utiliser que depuis la boucle principale, jamais en IRQ)   */
/* --------------------------------------------------------------------------- */
static char logbuf[220];

static void uart_send_str(const char *str)
{
  uint16_t len = (uint16_t)strlen(str);
  HAL_UART_Transmit(&huart1, (uint8_t*)str, len, 100);
  HAL_UART_Transmit(&huart2, (uint8_t*)str, len, 100);
}

#define LOG(...) do { snprintf(logbuf, sizeof(logbuf), __VA_ARGS__); uart_send_str(logbuf); } while (0)

/* --------------------------------------------------------------------------- */
/* Utilitaires STS / horodatages                                               */
/* --------------------------------------------------------------------------- */
static void sts_reload_iv(void)
{
  dwt_configurestsiv(&cp_iv);
  dwt_configurestsloadiv();
}

static uint64_t get_rx_timestamp_u64(void)
{
  uint8_t ts_tab[5];
  uint64_t ts = 0;
  dwt_readrxtimestamp(ts_tab);
  for (int i = 4; i >= 0; i--) ts = (ts << 8) | ts_tab[i];
  return ts;
}

static void resp_msg_set_ts(uint8_t *ts_field, const uint64_t ts)
{
  for (int i = 0; i < RESP_MSG_TS_LEN; i++) ts_field[i] = (ts >> (i * 8)) & 0xFF;
}

static void resp_msg_get_ts(const uint8_t *ts_field, uint32_t *ts)
{
  *ts = 0;
  for (int i = 0; i < RESP_MSG_TS_LEN; i++) *ts += (uint32_t)ts_field[i] << (i * 8);
}

static evt_t *evt_slot(void)
{
  uint8_t nxt = (uint8_t)((evt_w + 1) % EVT_N);
  return (nxt == evt_r) ? NULL : &evt_q[evt_w];
}

static void evt_commit(void)
{
  __DMB();
  evt_w = (uint8_t)((evt_w + 1) % EVT_N);
}

static inline int32_t round_i32(double x)      /* arrondi au plus proche, négatifs inclus */
{
  return (int32_t)(x + (x >= 0.0 ? 0.5 : -0.5));
}

static void put_i32_le(uint8_t *p, int32_t v)
{
  uint32_t u = (uint32_t)v;
  p[0] = (uint8_t)(u);       p[1] = (uint8_t)(u >> 8);
  p[2] = (uint8_t)(u >> 16); p[3] = (uint8_t)(u >> 24);
}

static int32_t get_i32_le(const uint8_t *p)
{
  return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                   ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

/* Yaw non disponible pour le moment : à remplacer plus tard par la vraie mesure (degrés) */
static float read_yaw_deg(void)
{
  return 0.0f;
}

/* --------------------------------------------------------------------------- */
/* Callbacks DW3220                                                            */
/* --------------------------------------------------------------------------- */
static bool send_RESP(uint16_t dest)
{
  uint64_t poll_rx_ts = get_rx_timestamp_u64();
  uint32_t resp_tx_time = (poll_rx_ts + (POLL_RX_TO_RESP_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8;
  dwt_setdelayedtrxtime(resp_tx_time);
  uint64_t resp_tx_ts = (((uint64_t)(resp_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

  tx_resp_msg[5] = dest & 0xFF;     tx_resp_msg[6] = dest >> 8;
  tx_resp_msg[7] = my_id & 0xFF;    tx_resp_msg[8] = my_id >> 8;
  resp_msg_set_ts(&tx_resp_msg[RESP_MSG_POLL_RX_TS_IDX], poll_rx_ts);
  resp_msg_set_ts(&tx_resp_msg[RESP_MSG_RESP_TX_TS_IDX], resp_tx_ts);
  tx_resp_msg[ALL_MSG_SN_IDX] = frame_seq_nb++;

  last_tx_func = FUNC_RESP;
  sts_reload_iv();
  dwt_writetxdata(sizeof(tx_resp_msg), tx_resp_msg, 0);
  dwt_writetxfctrl(sizeof(tx_resp_msg), 0, 1);

  if (dwt_starttx(DWT_START_TX_DELAYED) != DWT_SUCCESS) {
    cnt_tx_fail++;   /* délai trop court : TX delayed manqué */
    return false;
  }
  return true;
}

static void tx_ok_cb(const dwt_cb_data_t *cb_data)
{
  (void)cb_data;
  cnt_tx_ok++;
  if (last_tx_func == FUNC_POLL) {
    poll_tx_ts_saved = dwt_readtxtimestamplo32();
  } else {
    sts_reload_iv();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
  }
}

static void rx_ok_cb(const dwt_cb_data_t *cb_data)
{
  bool tx_started = false;
  uint32_t len = cb_data->datalength;
  cnt_rx_ok++;

  if (len <= RX_BUF_LEN) {
    dwt_readrxdata(rx_buffer, len, 0);
    rx_buffer[ALL_MSG_SN_IDX] = 0;

    if (memcmp(rx_buffer, rx_hdr, 5) == 0) {
      uint16_t rx_dest = rx_buffer[5] | (rx_buffer[6] << 8);
      uint16_t rx_src  = rx_buffer[7] | (rx_buffer[8] << 8);
      uint8_t  rx_func = rx_buffer[9];

#if (ROLE != ROLE_INITIATOR)
      if (rx_func == FUNC_POLL && (rx_dest == TARGET_ALL || rx_dest == my_id) && rx_src != my_id) {
        cnt_poll_rx++;
        tx_started = send_RESP(rx_src);
        evt_t *e = evt_slot();
        if (e) {
          e->type = EVT_POLL_RX;
          e->src  = rx_src;
          e->dest = rx_dest;
          evt_commit();
        }
      }
      else
#endif
      if (rx_func == FUNC_RESP && rx_dest == my_id && awaiting_resp &&
               (poll_dest == TARGET_ALL || poll_dest == rx_src)) {
        evt_t *e = evt_slot();
        if (e) {
          int16_t cpqual = 0;
          cnt_resp_rx++;
          e->type         = EVT_RESP_RX;
          e->src          = rx_src;
          e->dest         = rx_dest;
          e->poll_tx_ts   = poll_tx_ts_saved;
          e->resp_rx_ts   = dwt_readrxtimestamplo32();
          e->clock_offset = dwt_readclockoffset();
          if (dwt_readstsquality(&cpqual) >= 0) {
            e->pdoa_raw = dwt_readpdoa();
          } else {
            e->pdoa_raw = 0;
            cnt_sts_bad++;
          }
          last_sts_qual = cpqual;
          resp_msg_get_ts(&rx_buffer[RESP_MSG_POLL_RX_TS_IDX], &e->poll_rx_ts);
          resp_msg_get_ts(&rx_buffer[RESP_MSG_RESP_TX_TS_IDX], &e->resp_tx_ts);
          evt_commit();
          awaiting_resp = false;
        }
      }
      else if (rx_func == FUNC_DATA && rx_dest == my_id && len >= sizeof(tx_data_msg)) {
        evt_t *e = evt_slot();
        if (e) {
          e->type        = EVT_DATA_RX;
          e->src         = rx_src;
          e->dest        = rx_dest;
          e->distance_cm = get_i32_le(&rx_buffer[DATA_MSG_DIST_IDX]);
          e->angle_deg   = get_i32_le(&rx_buffer[DATA_MSG_ANGLE_IDX]);
          e->yaw_deg     = get_i32_le(&rx_buffer[DATA_MSG_YAW_IDX]);
          evt_commit();
        }
      }
    } else {
      cnt_rx_bad_hdr++;
    }
  }

  if (!tx_started) {
    sts_reload_iv();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
  }
}

static void rx_to_cb(const dwt_cb_data_t *cb_data)
{
  (void)cb_data;
  cnt_rx_to++;
  sts_reload_iv();
  dwt_rxenable(DWT_START_RX_IMMEDIATE);
}

static void rx_err_cb(const dwt_cb_data_t *cb_data)
{
  cnt_rx_err++;
  last_err_status = cb_data->status;
  sts_reload_iv();
  dwt_rxenable(DWT_START_RX_IMMEDIATE);
}

/* --------------------------------------------------------------------------- */
/* Calculs                                                                     */
/* --------------------------------------------------------------------------- */
static double compute_distance_dw3000(const evt_t *e)
{
  double clockOffsetRatio = (double)e->clock_offset / (double)(1 << 26);
  int32_t rtd_init = (int32_t)(e->resp_rx_ts - e->poll_tx_ts);
  int32_t rtd_resp = (int32_t)(e->resp_tx_ts - e->poll_rx_ts);
  double tof = ((rtd_init - rtd_resp * (1.0 - clockOffsetRatio)) / 2.0) * DWT_TIME_UNITS;
  double dist = tof * SPEED_OF_LIGHT;
  return (dist < 0.0) ? 0.0 : dist;
}

static float compute_aoa_deg(int16_t pdoa_raw)
{
  float phase_rad = ((float)pdoa_raw / 2048.0f) - PDOA_OFFSET_RAD;
  while (phase_rad > 3.14159265f)  phase_rad -= 6.28318530f;
  while (phase_rad < -3.14159265f) phase_rad += 6.28318530f;
  float sin_theta = (phase_rad * CH5_WAVELENGTH_M) / (6.28318530f * BU04_ANT_SPACING_M);
  if (sin_theta > 1.0f)  sin_theta = 1.0f;
  if (sin_theta < -1.0f) sin_theta = -1.0f;
  return asinf(sin_theta) * (180.0f / 3.14159265f);
}

static void add_tag(uint16_t id)
{
  if (id == my_id || id == TARGET_ALL) return;
  for (int i = 0; i < tag_count; i++) {
    if (tag_ids[i] == id) return;
  }
  if (tag_count < MAX_TAGS) tag_ids[tag_count++] = id;
}

/* --------------------------------------------------------------------------- */
/* Émission                                                                    */
/* --------------------------------------------------------------------------- */
static void send_DATA(uint16_t dest, int32_t distance, int32_t angle, int32_t yaw)
{
  dwt_forcetrxoff();
  tx_data_msg[5] = dest & 0xFF;     tx_data_msg[6] = dest >> 8;
  tx_data_msg[7] = my_id & 0xFF;    tx_data_msg[8] = my_id >> 8;
  tx_data_msg[ALL_MSG_SN_IDX] = frame_seq_nb++;

  put_i32_le(&tx_data_msg[DATA_MSG_DIST_IDX],  distance);
  put_i32_le(&tx_data_msg[DATA_MSG_ANGLE_IDX], angle);
  put_i32_le(&tx_data_msg[DATA_MSG_YAW_IDX],   yaw);

  last_tx_func = FUNC_DATA;
  sts_reload_iv();
  dwt_writetxdata(sizeof(tx_data_msg), tx_data_msg, 0);
  dwt_writetxfctrl(sizeof(tx_data_msg), 0, 0);
  if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS) {
    cnt_tx_fail++;
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
  }
}

static void send_POLL(uint16_t dest)
{
  dwt_forcetrxoff();
  tx_poll_msg[5] = dest & 0xFF;     tx_poll_msg[6] = dest >> 8;
  tx_poll_msg[7] = my_id & 0xFF;    tx_poll_msg[8] = my_id >> 8;
  tx_poll_msg[ALL_MSG_SN_IDX] = frame_seq_nb++;

  last_tx_func  = FUNC_POLL;
  poll_dest     = dest;
  awaiting_resp = true;

  sts_reload_iv();
  dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
  dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);

  cnt_poll_tx++;
  if (dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED) != DWT_SUCCESS) {
    cnt_tx_fail++;
    awaiting_resp = false;
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
  }
}

/* --------------------------------------------------------------------------- */
/* Service IRQ + événements (boucle principale uniquement)                     */
/* --------------------------------------------------------------------------- */
static void service_irq(void)
{
#if USE_POLLING_IRQ
  uint8_t guard = 0;
  while (HAL_GPIO_ReadPin(DW_IRQ_GPIO_Port, DW_IRQ_Pin) == GPIO_PIN_SET && guard++ < 4) {
    cnt_irq++;
    dwt_isr();
  }
#endif
}

#if !USE_POLLING_IRQ
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == DW_IRQ_Pin) {
    cnt_irq++;
    dwt_isr();
  }
}
#endif

static void uart_print(uint16_t src, uint16_t dest,
                        int32_t distance_cm, int32_t angle_int, int32_t yaw_int)
{
  long dm = labs((long)distance_cm);
  LOG("%04X,%04X,%s%ld.%02ld,%+ld,%+ld\r\n", src, dest,
      distance_cm < 0 ? "-" : "", dm / 100, dm % 100,
      (long)angle_int, (long)yaw_int);
}

static void handle_events(void)
{
  while (evt_r != evt_w) {
    evt_t e = evt_q[evt_r];
    evt_r = (uint8_t)((evt_r + 1) % EVT_N);

    if (e.type == EVT_POLL_RX) {
      add_tag(e.src);
    }
    else if (e.type == EVT_RESP_RX) {
      double d = compute_distance_dw3000(&e);
      float angle_deg = compute_aoa_deg(e.pdoa_raw);
      float yaw_deg   = read_yaw_deg();

      int32_t distance_cm = round_i32(d * 100.0);
      int32_t angle_int   = round_i32(angle_deg);
      int32_t yaw_int     = round_i32(yaw_deg);

      add_tag(e.src);
      uart_print(my_id, e.src, distance_cm, angle_int, yaw_int);      
      send_DATA(e.src, distance_cm, angle_int, yaw_int);
    }
    else if (e.type == EVT_DATA_RX) {
      add_tag(e.src);
      add_tag(e.dest);
      uart_print(e.src, e.dest, e.distance_cm, e.angle_deg, e.yaw_deg);    }
  }
}

/* Attend ms millisecondes tout en servant les IRQ DW et les événements */
static void wait_service(uint32_t ms)
{
  uint32_t t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < ms) {
    service_irq();
    handle_events();
  }
}

/* --------------------------------------------------------------------------- */
/* Diagnostic bas niveau                                                       */
/* --------------------------------------------------------------------------- */

/* Lecture brute du DEV_ID par SPI, sans passer par le driver Qorvo.
   Attendu : octets 02 03 CA DE (DW3000/DW3220) => 0xDECA0302 */
static uint32_t raw_read_devid(uint8_t out_bytes[4])
{
  uint8_t tx[5] = {0x00, 0, 0, 0, 0};   /* en-tête 1 octet : lecture, registre 0x00, offset 0 */
  uint8_t rx[5] = {0};
  HAL_GPIO_WritePin(DW_CS_GPIO_Port, DW_CS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 5, 100);
  HAL_GPIO_WritePin(DW_CS_GPIO_Port, DW_CS_Pin, GPIO_PIN_SET);
  if (st != HAL_OK) {
  }
  for (int i = 0; i < 4; i++) out_bytes[i] = rx[i + 1];
  return (uint32_t)rx[1] | ((uint32_t)rx[2] << 8) | ((uint32_t)rx[3] << 16) | ((uint32_t)rx[4] << 24);
}

static void dw_hw_reset(void)
{
  HAL_GPIO_WritePin(DW_WAKEUP_GPIO_Port, DW_WAKEUP_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DW_RSTN_GPIO_Port, DW_RSTN_Pin, GPIO_PIN_RESET);
  HAL_Delay(5);
  HAL_GPIO_WritePin(DW_RSTN_GPIO_Port, DW_RSTN_Pin, GPIO_PIN_SET);  /* open-drain : relâche la ligne */
  HAL_Delay(20);
}

static void fatal_blink(const char *why)
{
  while (1) {
    HAL_GPIO_TogglePin(LED_RUN_GPIO_Port, LED_RUN_Pin);
    HAL_Delay(100);
  }
}

/* --------------------------------------------------------------------------- */
/* main                                                                        */
/* --------------------------------------------------------------------------- */
int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();

  // 96 bytes unique de la carte
  uint32_t w0 = HAL_GetUIDw0(); // X et Y silicium
  uint32_t w1 = HAL_GetUIDw1(); // numéro du bout de silicium
  uint32_t w2 = HAL_GetUIDw2(); // numéro du lot
  // Mixage pour avoir un identifiant unique 
  uint32_t mix = w0 ^ w1 ^ w2;
  my_id = (uint16_t)((mix >> 16) ^ (mix & 0xFFFF));
  // if (MY_ID_OVERRIDE) my_id = MY_ID_OVERRIDE;

  LOG("\r\n=== BU04 PDoA + Distance (build %s %s) ===\r\n", __DATE__, __TIME__);
  LOG("ID=%04X  SYSCLK=%lu Hz  ROLE=%d  IRQ=%s\r\n", my_id,
      (unsigned long)HAL_RCC_GetSysClockFreq(), ROLE, USE_POLLING_IRQ ? "polling" : "EXTI");
  
  dw_hw_reset();

  bool spi_ok = false;
  for (int k = 0; k < 3; k++) {
    uint8_t b[4];
    uint32_t id = raw_read_devid(b);
    if ((id & 0xFFFFFF00UL) == 0xDECA0300UL) { spi_ok = true; break; }
    HAL_Delay(10);
  }
  if (spi_ok==false) {
    while (1) {
      HAL_GPIO_TogglePin(LED_RUN_GPIO_Port, LED_RUN_Pin);
      HAL_Delay(500);
    }
  }

  uint32_t t_start = HAL_GetTick();
  while ((HAL_GetTick() - t_start) < 1000) {
    if (dwt_checkidlerc()) { break; }
  }

  if (dwt_initialise(DW_INIT_MODE) == DWT_ERROR) {
    fatal_blink("dwt_initialise a echoue (essayer l'autre DW_INIT_MODE)");
  }

  /* SPI plus rapide une fois le DW en IDLE */
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  HAL_SPI_Init(&hspi1);

  if (dwt_configure(&config) == DWT_ERROR) {
    fatal_blink("dwt_configure a echoue (PLL / config STS-PDoA)");
  }

  dwt_configurestskey(&cp_key);
  sts_reload_iv();

  dwt_setrxantennadelay(RX_ANT_DLY);
  dwt_settxantennadelay(TX_ANT_DLY);
  dwt_setrxaftertxdelay(200);
  dwt_setrxtimeout(0);

  dwt_setcallbacks(tx_ok_cb, rx_ok_cb, rx_to_cb, rx_err_cb, NULL, NULL);
  dwt_setinterrupt(DWT_INT_TFRS | DWT_INT_RFCG | DWT_INT_RFTO |
                   DWT_INT_RPHE | DWT_INT_RFCE | DWT_INT_RFSL | DWT_INT_SFDT, 0, DWT_ENABLE_INT);
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RCINIT_BIT_MASK | SYS_STATUS_SPIRDY_BIT_MASK);

  dwt_rxenable(DWT_START_RX_IMMEDIATE);

  uint32_t disc_period = DISCOVER_PERIOD_MS + (uint32_t)(my_id % 1000);  /* jitter anti-collision */
  uint32_t last_disc = HAL_GetTick();
  uint32_t last_poll = HAL_GetTick();
  uint32_t last_led  = HAL_GetTick();

  while (1)
  {
    uint32_t now = HAL_GetTick();

    service_irq();
    handle_events();

    /* LED verte : 1 Hz (500 ms allumee / 500 ms eteinte) */
    if ((now - last_led) >= LED_HALF_PERIOD_MS) {
      HAL_GPIO_TogglePin(LED_RUN_GPIO_Port, LED_RUN_Pin);
      last_led = now;
    }


#if (ROLE != ROLE_RESPONDER)
    if ((now - last_disc) >= disc_period) {
      // LOG("[POLL] decouverte (broadcast)\r\n");
      send_POLL(TARGET_ALL);
      wait_service(RESP_WAIT_MS);
      awaiting_resp = false;
      last_disc = now;
      last_poll = now;
    }
    else if ((now - last_poll) >= POLL_KNOWN_PERIOD_MS) {
      for (uint8_t i = 0; i < tag_count; i++) {
        send_POLL(tag_ids[i]);
        wait_service(RESP_WAIT_MS);
        awaiting_resp = false;
      }
      last_poll = now;
    }
#endif
  }
}

/* --------------------------------------------------------------------------- */
/* Initialisation des périphériques STM32                                      */
/* --------------------------------------------------------------------------- */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

static void MX_SPI1_Init(void)
{
  /* IMPORTANT : horloge SPI1 + broches SCK/MISO/MOSI.
     Le code d'origine ne les configurait pas (sauf si HAL_SPI_MspInit existe ailleurs). */
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_SPI1_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_5 | GPIO_PIN_7;           /* SCK = PA5, MOSI = PA7 */
  g.Mode = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &g);

  g.Pin = GPIO_PIN_6;                         /* MISO = PA6 */
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &g);

  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;   /* 2 MHz pour le démarrage */
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

static void MX_USART1_UART_Init(void)
{
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

static void MX_USART2_UART_Init(void)
{
  __HAL_RCC_USART2_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOA, DW_RSTN_Pin | DW_CS_Pin | LED_RUN_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, DW_WAKEUP_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = DW_RSTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = LED_RUN_Pin | DW_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = DW_WAKEUP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

#if USE_POLLING_IRQ
  GPIO_InitStruct.Pin = DW_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
#else
  GPIO_InitStruct.Pin = DW_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
#endif
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}