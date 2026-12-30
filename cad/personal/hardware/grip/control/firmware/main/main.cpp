// Board layer. Decisions are in controller.cpp. The default build is DRY-RUN: the code that could raise
// a pin is not compiled in. No radio, no stored settings, nothing runs from flash at boot.
#include "controller.h"

#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if HAND_BENCH
#include "driver/ledc.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
static_assert(table_ok(LIMITS), "calibration.h needs at least one checked row, and no half-filled rows");
static Controller hand(LIMITS, NTC_TRIP_MV, false);
#else
#include "rehearsal.h"
static constexpr uint16_t NO_NTC[2] = {0, 0};
static Controller hand(REHEARSAL, NO_NTC, true);
#endif

static uint32_t now_ms() { return uint32_t(esp_timer_get_time() / 1000); }

static bool pins_low() {
  bool ok = true;
  const auto low = [&](int pin) {
    const gpio_num_t g = gpio_num_t(pin);
    ok &= gpio_set_level(g, 0) == ESP_OK;  // level first, so the pin never drives high
    ok &= gpio_set_direction(g, GPIO_MODE_OUTPUT) == ESP_OK;
  };
  low(PIN_RUN_PERMIT);
  for (const Channel& c : CH) low(c.gpio);
  return ok;
}

#if HAND_BENCH
// ---- live outputs and inputs
constexpr int CHANNELS_PER_MODE = 8;
static ledc_mode_t mode(int i) { return i < CHANNELS_PER_MODE ? LEDC_HIGH_SPEED_MODE : LEDC_LOW_SPEED_MODE; }
static ledc_channel_t slot(int i) { return ledc_channel_t(i % CHANNELS_PER_MODE); }

static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t cali;
constexpr int ADC_PINS[4] = {PIN_RAIL_A, PIN_RAIL_B, PIN_NTC_1, PIN_NTC_2};
static adc_channel_t adc_ch[4];

static bool io_init() {
  for (ledc_mode_t m : {LEDC_HIGH_SPEED_MODE, LEDC_LOW_SPEED_MODE}) {
    ledc_timer_config_t t = {};
    t.speed_mode = m;
    t.duty_resolution = LEDC_TIMER_14_BIT;
    t.timer_num = LEDC_TIMER_0;
    t.freq_hz = 50;
    t.clk_cfg = LEDC_USE_APB_CLK;
    if (ledc_timer_config(&t) != ESP_OK) return false;
  }
  for (int i = 0; i < N; i++) {
    if (!usable(LIMITS[i]) || (CH[i].role == Role::Spread && !LIMITS[i].lock_removed)) continue;  // stays a plain low pin
    ledc_channel_config_t c = {};
    c.gpio_num = CH[i].gpio;
    c.speed_mode = mode(i);
    c.channel = slot(i);
    c.timer_sel = LEDC_TIMER_0;
    c.duty = 0;
    if (ledc_channel_config(&c) != ESP_OK) return false;
  }
  adc_oneshot_unit_init_cfg_t u = {};
  u.unit_id = ADC_UNIT_1;
  if (adc_oneshot_new_unit(&u, &adc) != ESP_OK) return false;
  adc_oneshot_chan_cfg_t cc = {};
  cc.atten = ADC_ATTEN_DB_12;
  cc.bitwidth = ADC_BITWIDTH_12;
  for (int k = 0; k < 4; k++) {
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(ADC_PINS[k], &unit, &adc_ch[k]) != ESP_OK || unit != ADC_UNIT_1) return false;
    if (adc_oneshot_config_channel(adc, adc_ch[k], &cc) != ESP_OK) return false;
  }
  adc_cali_line_fitting_efuse_val_t fuse;
  if (adc_cali_scheme_line_fitting_check_efuse(&fuse) != ESP_OK) return false;
  if (fuse == ADC_CALI_LINE_FITTING_EFUSE_VAL_DEFAULT_VREF) return false;  // uncalibrated chip
  adc_cali_line_fitting_config_t cal = {};
  cal.unit_id = ADC_UNIT_1;
  cal.atten = ADC_ATTEN_DB_12;
  cal.bitwidth = ADC_BITWIDTH_12;
  return adc_cali_create_scheme_line_fitting(&cal, &cali) == ESP_OK;
}

static bool read_mv(int k, int& mv) {
  int sum = 0;
  for (int n = 0; n < 4; n++) {
    int raw;
    if (adc_oneshot_read(adc, adc_ch[k], &raw) != ESP_OK) return false;
    sum += raw;
  }
  return adc_cali_raw_to_voltage(cali, sum / 4, &mv) == ESP_OK;
}

static bool read(Inputs& in) {
  for (int k = 0; k < 4; k++) {
    if (k >= 2 && !NTC_TRIP_MV[k - 2]) continue;
    int mv;
    if (!read_mv(k, mv)) return false;
    if (k < 2) in.rail_mv[k] = mv * 43 / 10;  // 33k over 10k
    else in.ntc_mv[k - 2] = uint16_t(mv);
  }
  return true;
}

static bool write_outputs() {
  static uint16_t sent[N] = {};
  // Off: permit first. On: it is already up long before the first pulse.
  bool ok = gpio_set_level(gpio_num_t(PIN_RUN_PERMIT), hand.permit()) == ESP_OK;
  for (int i = 0; i < N; i++) {
    const uint16_t us = hand.pulse_us(i);
    if (us == sent[i]) continue;
    // Zero duty lets the current pulse finish. ledc_stop could cut it short, and a short pulse is a command.
    ok &= ledc_set_duty(mode(i), slot(i), uint32_t(us) * 16384 / 20000) == ESP_OK;
    ok &= ledc_update_duty(mode(i), slot(i)) == ESP_OK;
    sent[i] = us;
  }
  return ok;
}
#else
static bool io_init() { return true; }
static bool read(Inputs&) { return true; }       // rails come from the `sim` command
static bool write_outputs() { return true; }     // pins stay low from pins_low()
#endif

static void say(const char* s) {
  size_t room = 0;
  uart_get_tx_buffer_free_size(UART_NUM_0, &room);
  char line[256];
  const int n = snprintf(line, sizeof line, "%s*%02X\n", s, crc8(s, unsigned(strlen(s))));
  // Drop text rather than wait for it. The control loop must not block on the port.
  if (n > 0 && size_t(n) < sizeof line && room > size_t(n) + 64) uart_write_bytes(UART_NUM_0, line, size_t(n));
}

extern "C" void app_main() {
  bool ok = pins_low();

  // Pressing EN and power-up both read as POWERON on this chip. Anything else was a crash, stall or brownout.
  const bool clean = esp_reset_reason() == ESP_RST_POWERON;

  uart_config_t uc = {};
  uc.baud_rate = 115200;
  uc.data_bits = UART_DATA_8_BITS;
  uc.parity = UART_PARITY_DISABLE;
  uc.stop_bits = UART_STOP_BITS_1;
  uc.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  uc.source_clk = UART_SCLK_DEFAULT;
  ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 1024, 4096, 0, nullptr, 0));
  ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &uc));
  uart_flush_input(UART_NUM_0);

  const esp_task_wdt_config_t wd = {.timeout_ms = 500, .idle_core_mask = 0, .trigger_panic = true};
  ESP_ERROR_CHECK(esp_task_wdt_reconfigure(&wd));
  ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));

  ok &= io_init();
  hand.begin(now_ms(), clean, uint16_t(esp_random()));
  if (!ok) hand.fault(Fault::Hardware);

  uint32_t told = now_ms();
  for (;;) {
    Inputs in = {};
    const bool sensed = ok && read(in);  // after a failed setup, touch nothing. The fault returns every loop
    in.ms = now_ms();
    hand.tick(in);
    if (!sensed) hand.fault(Fault::Hardware);

    char buf[64];
    const int n = uart_read_bytes(UART_NUM_0, buf, sizeof buf, 0);
    for (int i = 0; i < n; i++)
      if (const char* reply = hand.feed(buf[i])) say(reply);

    if (ok && !write_outputs()) {
      hand.fault(Fault::Hardware);
      gpio_set_level(gpio_num_t(PIN_RUN_PERMIT), 0);
    }
    if (in.ms - told >= 100) {
      told = in.ms;
      char s[240];
      hand.status(s, sizeof s);
      say(s);
    }
    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
