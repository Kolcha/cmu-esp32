// SPDX-FileCopyrightText: 2025 Nick Korotysh <nick.korotysh@gmail.com>
// SPDX-License-Identifier: MIT

#include <algorithm>
#include <atomic>
#include <deque>
#include <vector>

#include <cstring>

#include <BLE.h>

extern "C" {
#include "device_options.h"
#include "fft_hann_1024.h"
#include "fft_twiddles_512.h"
#include "filter.h"
#include "spectrum.h"
}
#include "a2dp_sink.hpp"
#include "device_options_ble.hpp"
#include "led_strip_encoder.h"
#include "rgb_channel_switcher.hpp"

#include "driver/rmt_tx.h"

#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"

#define INDICATOR_LED_PIN                 2

#define SAMPLES_COUNT       1024
#define FFT_SIZE        (SAMPLES_COUNT/2)

#define RGB_PWM_FREQ        75000
#define RGB_PWM_BITS        10

#define RMT_LED_STRIP_RESOLUTION_HZ 20000000 // 20MHz resolution, 1 tick = 0.05us
#define RMT_LED_STRIP_GPIO_NUM      GPIO_NUM_15

#define DEVICE_SERVICE_UUID     "8af2e1aa-6cfa-4cd8-a9f9-54243e04d9c7"
#define FILTER_SERVICE_UUID     "fc8bd000-4814-4031-bff0-fbca1b99ee44"
#define PWMCFG_SERVICE_UUID     "340a7e51-aaaa-4c8d-9963-396736adde9b"
#define RMTCFG_SERVICE_UUID     "a45cde56-5c15-4fae-82cb-a3e1aece4f8b"

#define BT_AV_TAG           "BT_AV"

#define count_of(X)     (sizeof(X)/sizeof(X[0]))

// Keep stream metadata and queued PCM associated across Bluetooth tasks.
struct AudioStream {
  uint32_t generation = 0;
  A2DPSink::AudioFormat format{};
  bool connected = false;
  bool suspended = false;
};

static portMUX_TYPE audio_mux = portMUX_INITIALIZER_UNLOCKED;
static AudioStream audio_stream;

// ----------------------------------------------------------
//                    device configuration
// ----------------------------------------------------------
struct device_opt d_options = {
  .swap_r_b_channels = false,
  .enable_rmt_history = false,
  .gamma_value = 2.8,
};
String device_name = "ESP_Speaker_K";

struct pwm_cfg pwm_options = {
  .freq = RGB_PWM_FREQ,
  .bits = RGB_PWM_BITS,
};

struct rmt_cfg rmt_options = {
  .leds_count = 300,
  .Treset = 300,
  .T0H = 0.30,
  .T0L = 0.90,
  .T1H = 0.90,
  .T1L = 0.35,
};

// ----------------------------------------------------------
//           FFT & spectrum analysis configuration
// ----------------------------------------------------------
static const simple_fft_cfg fft_cfg = {
  .n = FFT_SIZE,
  .tw = fft_twiddles_512,
  .tw_mul_re = FFT_TWIDDLE_MUL_512_RE,
  .tw_mul_im = FFT_TWIDDLE_MUL_512_IM,
};

static float fft_io_buffer[SAMPLES_COUNT];      // 4k
// reuse fft_io_buffer for spectrum: freq - amp pairs
static float spectrum_frs[FFT_SIZE];            // 2k
static float log_log_f_ks[FFT_SIZE];            // 2k

static struct analysis_cfg const acfg = {
  .fft_cfg = &fft_cfg,
  .kwnd = fft_window_ks_1024,
  .freq = spectrum_frs,
  .kwnd_sum = FFT_WINDOW_KS_1024_SUM,
};

struct filter_opt f_options = {
  .level_low = 0.8,
  .level_mid = 1.25,
  .level_high = 1.85,
  .thr_low = 2,
  .thr_ml = 3,
  .thr_mh = 18,
  .thr_high = 19,
};

// calculate by-frequency amplification coefficients
// amp_k - amplification coefficients output buffer, size is n
// freq - frequencies buffer, size is n
// n - spectrum elements count
static void amplification_coefficients(float* amp_k, const float* freq, size_t n)
{
  for (size_t i = 0; i < n; i++) {
    amp_k[i] = log(log(freq[i]));
  }
}

static void frequencies_data_init(size_t sample_rate)
{
  frequencies_data(spectrum_frs, sample_rate, FFT_SIZE);
  amplification_coefficients(log_log_f_ks, spectrum_frs, FFT_SIZE);
}
// ----------------------------------------------------------

static RingbufHandle_t raw_audio_buffer;
static A2DPSink audio_sink;
static std::atomic<bool> ble_advertising_restart_requested{false};
static TaskHandle_t led_blink_task;

ChannelSwitcher rmt_rgb_ch_swither;

std::deque<rgb_data_t> rmt_history;
std::vector<rgb_data_t> rmt_pixels;

static rmt_channel_handle_t led_chan = nullptr;
static rmt_encoder_handle_t led_encoder = nullptr;

// ----------------------------------------------------------
//                   indicator LED blinking
// ----------------------------------------------------------
static void update_led_proc(void* data)
{
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(3000));
    digitalWrite(INDICATOR_LED_PIN, HIGH);
    vTaskDelay(pdMS_TO_TICKS(60));
    digitalWrite(INDICATOR_LED_PIN, LOW);
  }
}

static void start_led_blinking()
{
  digitalWrite(INDICATOR_LED_PIN, LOW);
  xTaskCreatePinnedToCore(
    update_led_proc,    // Function that should be called
    "blink",            // Name of the task (for debugging)
    1024,               // Stack size (bytes)
    NULL,               // Parameter to pass
    0,                  // Task priority
    &led_blink_task,    // Task handle
    1                   // Core you want to run the task on (0 or 1)
  );
}

static void stop_led_blinking()
{
  if (led_blink_task) {
    vTaskDelete(led_blink_task);
    led_blink_task = nullptr;
  }
  digitalWrite(INDICATOR_LED_PIN, HIGH);
}

// ----------------------------------------------------------
//                        PWM RGB out
// ----------------------------------------------------------
static void pwm_rgb_init()
{
  ledcAttachChannel(12, pwm_options.freq, pwm_options.bits, 0);
  ledcAttachChannel(13, pwm_options.freq, pwm_options.bits, 1);
  ledcAttachChannel(14, pwm_options.freq, pwm_options.bits, 2);

  ledcAttachChannel(25, pwm_options.freq, pwm_options.bits, 0);
  ledcAttachChannel(26, pwm_options.freq, pwm_options.bits, 1);
  ledcAttachChannel(27, pwm_options.freq, pwm_options.bits, 2);

  ledcAttachChannel( 4, pwm_options.freq, pwm_options.bits, 0);
  ledcAttachChannel(16, pwm_options.freq, pwm_options.bits, 1);
  ledcAttachChannel(17, pwm_options.freq, pwm_options.bits, 2);
}

static void pwm_rgb_set(float r, float g, float b)
{
  const uint32_t full_on = 1U << pwm_options.bits;
  const auto duty = [full_on](float level) {
    // Core 4.0 expects 2^resolution for full duty. Keep the existing rounding.
    const auto value = static_cast<uint32_t>(std::lround(level * (full_on - 1)));
    return value == full_on - 1 ? full_on : value;
  };
  ledcWriteChannel(0, duty(r));
  ledcWriteChannel(1, duty(g));
  ledcWriteChannel(2, duty(b));
}

// ----------------------------------------------------------
//                        RMT RGB out
// ----------------------------------------------------------
static void rmt_rgb_init()
{
  rmt_history.resize(rmt_options.leds_count);
  rmt_pixels.resize(rmt_options.leds_count);

  rmt_tx_channel_config_t tx_chan_config = {
    .gpio_num = RMT_LED_STRIP_GPIO_NUM,
    .clk_src = RMT_CLK_SRC_DEFAULT,
    .resolution_hz = RMT_LED_STRIP_RESOLUTION_HZ,
    .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
    .trans_queue_depth = 2,
  };
  ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, &led_chan));

  led_strip_encoder_config_t encoder_config = {
    .resolution = RMT_LED_STRIP_RESOLUTION_HZ,
    .T0H = rmt_options.T0H,
    .T0L = rmt_options.T0L,
    .T1H = rmt_options.T1H,
    .T1L = rmt_options.T1L,
    .Treset = rmt_options.Treset,
  };
  ESP_ERROR_CHECK(rmt_new_led_strip_encoder(&encoder_config, &led_encoder));

  ESP_ERROR_CHECK(rmt_enable(led_chan));
}

static void rmt_rgb_write_pixels()
{
  const rmt_transmit_config_t tx_config = {
    .loop_count = 0, // no transfer loop
  };
  const auto data = rmt_pixels.data();
  const auto size = rmt_pixels.size() * sizeof(rgb_data_t);
  ESP_ERROR_CHECK(rmt_transmit(led_chan, led_encoder, data, size, &tx_config));
}

static void rmt_rgb_set(float r, float g, float b)
{
  rgb_data_t rgb;
  rmt_rgb_ch_swither.fillR(rgb, static_cast<uint8_t>(std::lround(r*255)));
  rmt_rgb_ch_swither.fillG(rgb, static_cast<uint8_t>(std::lround(g*255)));
  rmt_rgb_ch_swither.fillB(rgb, static_cast<uint8_t>(std::lround(b*255)));

  rmt_history.pop_back();
  rmt_history.push_front(rgb);

  if (d_options.enable_rmt_history) {
    std::copy(rmt_history.begin(), rmt_history.end(), rmt_pixels.begin());
  } else {
    std::fill(rmt_pixels.begin(), rmt_pixels.end(), rgb);
  }

  rmt_rgb_write_pixels();
}

static void rmt_rgb_clear()
{
  constexpr const rgb_data_t rgb{0, 0, 0};
  std::fill(rmt_history.begin(), rmt_history.end(), rgb);
  std::fill(rmt_pixels.begin(), rmt_pixels.end(), rgb);
  rmt_rgb_write_pixels();
}
// ----------------------------------------------------------
static void spectrum_rgb_out(const float* spectrum)
{
  float bars[3];
  spectrum_lmh_out(spectrum, FFT_SIZE, bars, &f_options);

  for (int i = 0; i < count_of(bars); i++)
    bars[i] = std::clamp(bars[i], 0.f, 1.f);

  for (int i = 0; i < count_of(bars); i++)
    bars[i] = std::pow(bars[i], d_options.gamma_value);

  if (d_options.swap_r_b_channels)
    std::swap(bars[0], bars[2]);

  pwm_rgb_set(bars[0], bars[1], bars[2]);
  rmt_rgb_set(bars[0], bars[1], bars[2]);
}
// ----------------------------------------------------------

static AudioStream audio_snapshot()
{
  portENTER_CRITICAL(&audio_mux);
  const auto stream = audio_stream;
  portEXIT_CRITICAL(&audio_mux);
  return stream;
}

static void update_audio_stream(auto update)
{
  portENTER_CRITICAL(&audio_mux);
  update(audio_stream);
  ++audio_stream.generation;
  portEXIT_CRITICAL(&audio_mux);
}

static void queue_pcm(const uint8_t* data, uint32_t length)
{
  const auto stream = audio_snapshot();
  if (!stream.connected || stream.suspended || !stream.format.channels) return;

  const size_t frame_size = stream.format.channels * sizeof(int16_t);
  size_t remaining = length - length % frame_size;
  while (remaining) {
    // No-split ring items have a size limit smaller than the ring itself.
    const size_t chunk = std::min(remaining, size_t{2048});
    void* item = nullptr;
    if (xRingbufferSendAcquire(raw_audio_buffer, &item, sizeof(stream.generation) + chunk, 0) != pdTRUE)
      return;
    auto* bytes = static_cast<uint8_t*>(item);
    memcpy(bytes, &stream.generation, sizeof(stream.generation));
    memcpy(bytes + sizeof(stream.generation), data, chunk);
    xRingbufferSendComplete(raw_audio_buffer, item);
    data += chunk;
    remaining -= chunk;
  }
}

static void start_audio()
{
  audio_sink.onConnect([](const A2DPSink::PeerAddress&) {
    update_audio_stream([](AudioStream& stream) { stream.connected = true; });
  });
  audio_sink.onDisconnect([](const A2DPSink::PeerAddress&) {
    update_audio_stream([](AudioStream& stream) {
      stream.connected = false;
      stream.suspended = false;
      stream.format = {};
    });
  });
  audio_sink.onAudioReady([](const A2DPSink::AudioFormat& format) {
    update_audio_stream([&](AudioStream& stream) { stream.format = format; });
  });
  audio_sink.onAudioState([](A2DPSink::AudioState state) {
    update_audio_stream([state](AudioStream& stream) {
      stream.suspended = state == A2DPSink::AudioState::Suspended;
    });
  });
  audio_sink.onData(queue_pcm);
  const auto status = audio_sink.begin(device_name.c_str(), {.autoConnectLastPeer = true});
  if (status != ESP_OK)
    ESP_LOGE(BT_AV_TAG, "Classic audio startup failed: %s", esp_err_to_name(status));
}

static bool check_ble_status(const char* step, BTStatus status)
{
  if (status) return true;
  log_e("%s failed: %s", step, status.toString());
  return false;
}

static void ble_server_init(const String& dev_name)
{
  if (!check_ble_status("BLE.begin", BLE.begin(dev_name))) return;

  auto server = BLE.createServer();
  if (!server) {
    log_e("BLE.createServer failed");
    return;
  }

  const auto add_service = [&server](const char* uuid, uint32_t handles, bool (*add_characteristics)(BLEService&)) {
    auto service = server.createService(BLEUUID(uuid), handles);
    if (!service) {
      log_e("BLE createService failed for %s", uuid);
      return false;
    }
    return add_characteristics(service);
  };

  if (!add_service(DEVICE_SERVICE_UUID, 32, ble_add_device_characteristics) ||
      !add_service(FILTER_SERVICE_UUID, 64, ble_add_filter_characteristics) ||
      !add_service(PWMCFG_SERVICE_UUID, 16, ble_add_pwmcfg_characteristics) ||
      !add_service(RMTCFG_SERVICE_UUID, 64, ble_add_rmtcfg_characteristics))
    return;

  auto advertising = server.getAdvertising();
  if (!advertising) {
    log_e("BLE getAdvertising failed");
    return;
  }

  BLEAdvertisementData primary;
  primary.setFlags(BLEAdvFlag::GeneralDisc);
  primary.setPartialServices(BLEUUID(DEVICE_SERVICE_UUID));
  primary.setPreferredParams(0x06, 0x12);

  BLEAdvertisementData scan_response;
  scan_response.setName(dev_name);

  advertising.setType(BLEAdvType::ConnectableScannable);
  advertising.setAdvertisementData(primary);
  advertising.setScanResponse(true);
  if (scan_response.length() > 0)
    advertising.setScanResponseData(scan_response);

  server.advertiseOnDisconnect(true);
  server.onConnect([](BLEServer&, const BLEConnInfo&) {
    // Bluedroid advertising start waits for stack events.
    ble_advertising_restart_requested.store(true);
  });

  if (check_ble_status("BLE server.start", server.start()))
    check_ble_status("BLE advertising start", advertising.start());
}
// ----------------------------------------------------------

// ----------------------------------------------------------
//                       Arduino hooks
// ----------------------------------------------------------
void setup()
{
  // use double buffering: 2 buffers x 2 16bit channels
  raw_audio_buffer = xRingbufferCreate(2*2*SAMPLES_COUNT*sizeof(int16_t), RINGBUF_TYPE_NOSPLIT);

  load_values_from_config();

  pwm_rgb_init();
  rmt_rgb_init();

  pinMode(INDICATOR_LED_PIN, OUTPUT);
  digitalWrite(INDICATOR_LED_PIN, HIGH);

  if (raw_audio_buffer)
    start_audio();
  else
    ESP_LOGE(BT_AV_TAG, "Cannot allocate PCM buffer");
  ble_server_init(device_name);
}

static int16_t input_buffer[2*SAMPLES_COUNT];   // 2 channels

void loop()
{
  static AudioStream applied;
  static size_t frames = 0;

  if (ble_advertising_restart_requested.exchange(false))
    check_ble_status("BLE advertising restart", BLE.startAdvertising());

  const auto stream = audio_snapshot();
  if (applied.generation != stream.generation) {
    frames = 0;
    if (stream.connected != applied.connected) {
      if (stream.connected)
        start_led_blinking();
      else
        stop_led_blinking();
    }
    pwm_rgb_set(0, 0, 0);
    rmt_rgb_clear();
    if (stream.format.sampleRate && stream.format.sampleRate != applied.format.sampleRate)
      frequencies_data_init(stream.format.sampleRate);
    applied = stream;
  }

  if (!raw_audio_buffer) {
    delay(10);
    return;
  }

  size_t size = 0;
  auto* item = static_cast<uint8_t*>(xRingbufferReceive(raw_audio_buffer, &size, pdMS_TO_TICKS(10)));
  if (!item) return;

  uint32_t generation;
  memcpy(&generation, item, sizeof(generation));
  if (generation == stream.generation && stream.connected && !stream.suspended && stream.format.channels) {
    const size_t frame_size = stream.format.channels * sizeof(int16_t);
    for (size_t offset = sizeof(generation); offset + frame_size <= size; offset += frame_size) {
      memcpy(input_buffer + 2 * frames, item + offset, frame_size);
      if (stream.format.channels == 1)
        input_buffer[2 * frames + 1] = input_buffer[2 * frames];

      if (++frames != SAMPLES_COUNT) continue;
      frames = 0;
      if (audio_snapshot().generation != generation) break;

      analyze_input(&acfg, input_buffer, fft_io_buffer);
      for (int i = 0; i < FFT_SIZE; i++)
        fft_io_buffer[2*i + 1] *= 2 * log_log_f_ks[i];

      if (audio_snapshot().generation != generation) break;
      spectrum_rgb_out(fft_io_buffer);
    }
  }
  vRingbufferReturnItem(raw_audio_buffer, item);
}
