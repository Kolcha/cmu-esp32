// SPDX-FileCopyrightText: 2025 Nick Korotysh <nick.korotysh@gmail.com>
// SPDX-License-Identifier: MIT

#include "device_options_ble.hpp"

extern "C" {
#include "device_options.h"
#include "filter.h"
#include "spectrum.h"
}
#include "rgb_channel_switcher.hpp"

#include <type_traits>

extern String device_name;

extern struct device_opt d_options;
extern struct filter_opt f_options;

extern struct pwm_cfg pwm_options;
extern ChannelSwitcher rmt_rgb_ch_swither;
extern struct rmt_cfg rmt_options;

// GATT Characteristic Presentation Format codes.
template<typename T>
struct ble_format_for_type;

template<typename T>
constexpr uint8_t ble_format_for_type_v = ble_format_for_type<T>::value;

template<>
struct ble_format_for_type<bool> : std::integral_constant<uint8_t, 0x01> {};
template<>
struct ble_format_for_type<uint8_t> : std::integral_constant<uint8_t, 0x04> {};
template<>
struct ble_format_for_type<uint16_t> : std::integral_constant<uint8_t, 0x06> {};
template<>
struct ble_format_for_type<uint32_t> : std::integral_constant<uint8_t, 0x08> {};
template<>
struct ble_format_for_type<uint64_t> : std::integral_constant<uint8_t, 0x0A> {};
template<>
struct ble_format_for_type<int8_t> : std::integral_constant<uint8_t, 0x0C> {};
template<>
struct ble_format_for_type<int16_t> : std::integral_constant<uint8_t, 0x0E> {};
template<>
struct ble_format_for_type<int32_t> : std::integral_constant<uint8_t, 0x10> {};
template<>
struct ble_format_for_type<int64_t> : std::integral_constant<uint8_t, 0x12> {};
template<>
struct ble_format_for_type<float> : std::integral_constant<uint8_t, 0x14> {};
template<>
struct ble_format_for_type<double> : std::integral_constant<uint8_t, 0x15> {};


template<typename Float>
constexpr Float pow10_int(int8_t n) noexcept
{
  Float res = 1;

  if (n < 0) {
    while (n++ < 0)
      res /= 10;
    return res;
  }

  if (n > 0) {
    while (n-- > 0)
      res *= 10;
    return res;
  }

  return res;
}

template<typename Float, typename Int>
constexpr Int float_to_int(Float x, int8_t e) noexcept
{
  return static_cast<Int>(std::round(x * pow10_int<Float>(-e)));
}

template<typename Float, typename Int>
constexpr Float float_from_int(Int x, int8_t e) noexcept
{
  return x * pow10_int<Float>(e);
}

constexpr uint8_t float_to_u8(float x) noexcept
{
  return float_to_int<float, uint8_t>(x, -2);
}

constexpr float float_from_u8(uint8_t x) noexcept
{
  return float_from_int<float, uint8_t>(x, -2);
}

constexpr uint16_t float_to_u16(float x) noexcept
{
  return float_to_int<float, uint16_t>(x, -4);
}

constexpr float float_from_u16(uint16_t x) noexcept
{
  return float_from_int<float, uint16_t>(x, -4);
}

template<>
void default_config_encode<uint8_t>(Preferences& prefs, const char* key, const uint8_t& val)
{
  prefs.putUChar(key, val);
}

template<>
uint8_t default_config_decode<uint8_t>(Preferences& prefs, const char* key, const uint8_t& def)
{
  return prefs.getUChar(key, def);
}

template<>
void default_config_encode<uint16_t>(Preferences& prefs, const char* key, const uint16_t& val)
{
  prefs.putUShort(key, val);
}

template<>
uint16_t default_config_decode<uint16_t>(Preferences& prefs, const char* key, const uint16_t& def)
{
  return prefs.getUShort(key, def);
}

template<>
void default_config_encode<uint32_t>(Preferences& prefs, const char* key, const uint32_t& val)
{
  prefs.putULong(key, val);
}

template<>
uint32_t default_config_decode<uint32_t>(Preferences& prefs, const char* key, const uint32_t& def)
{
  return prefs.getULong(key, def);
}

template<>
void default_config_encode<String>(Preferences& prefs, const char* key, const String& val)
{
  prefs.putString(key, val);
}

template<>
String default_config_decode<String>(Preferences& prefs, const char* key, const String& def)
{
  return prefs.getString(key, def);
}

template<>
void default_config_encode<bool>(Preferences& prefs, const char* key, const bool& val)
{
  prefs.putBool(key, val);
}

template<>
bool default_config_decode<bool>(Preferences& prefs, const char* key, const bool& def)
{
  return prefs.getBool(key, def);
}


void config_encode_float_u8(Preferences& prefs, const char* key, const float& val)
{
  prefs.putUChar(key, float_to_u8(val));
}

float config_decode_float_u8(Preferences& prefs, const char* key, const float& def)
{
  return float_from_u8(prefs.getUChar(key, float_to_u8(def)));
}

void config_encode_float_u16(Preferences& prefs, const char* key, const float& val)
{
  prefs.putUShort(key, float_to_u16(val));
}

float config_decode_float_u16(Preferences& prefs, const char* key, const float& def)
{
  return float_from_u16(prefs.getUShort(key, float_to_u16(def)));
}


template<typename T>
void fmt_raw_to_ble(const T& val, BLECharacteristic& c)
{
  // ESP32 integer storage is little-endian, matching the GATT wire format.
  c.setValue(reinterpret_cast<const uint8_t*>(&val), sizeof(val));
}

template<typename T, size_t Width = sizeof(T)>
bool fmt_raw_from_ble(BLECharacteristic& c, T& val)
{
  static_assert(Width <= sizeof(T));
  size_t length = 0;
  const auto* data = c.getValue(&length);
  if (length != Width || !data) return false;
  memcpy(&val, data, Width);
  return true;
}

template<>
bool fmt_raw_from_ble<bool>(BLECharacteristic& c, bool& val)
{
  uint8_t byte = 0;
  if (!fmt_raw_from_ble(c, byte) || byte > 1) return false;
  val = byte != 0;
  return true;
}


template<typename T>
struct RawValueFormat : ValueFormat<T> {
  constexpr RawValueFormat() noexcept : ValueFormat<T>
  {
    .format = ble_format_for_type_v<T>,
    .exponent = 0,
    .to_ble = &fmt_raw_to_ble<T>,
    .from_ble = &fmt_raw_from_ble<T>
  } {}
};


template<typename Float, typename Int, int8_t e>
void fmt_float_to_ble_int(const Float& val, BLECharacteristic& c)
{
  fmt_raw_to_ble(float_to_int<Float, Int>(val, e), c);
}

template<typename Float, typename Int, int8_t e>
bool fmt_float_from_ble_int(BLECharacteristic& c, Float& val)
{
  Int encoded{};
  if (!fmt_raw_from_ble(c, encoded)) return false;
  val = float_from_int<Float, Int>(encoded, e);
  return true;
}


template<typename Float, typename Int, int8_t e>
struct FloatValueFormat : ValueFormat<Float> {
  constexpr FloatValueFormat() noexcept : ValueFormat<Float>
  {
    .format = ble_format_for_type_v<Int>,
    .exponent = e,
    .to_ble = &fmt_float_to_ble_int<Float, Int, e>,
    .from_ble = &fmt_float_from_ble_int<Float, Int, e>
  } {}
};


void fmt_string_to_ble(const String& val, BLECharacteristic& c)
{
  c.setValue(val);
}

bool fmt_string_from_ble(BLECharacteristic& c, String& val)
{
  val = c.getStringValue();
  return true;
}

void fmt_rgb_layout_to_ble(const uint8_t& val, BLECharacteristic& c)
{
  char str[4]{};
  rgb_layout_to_str(str, sizeof(str), static_cast<rgb_layout_t>(val));
  c.setValue(reinterpret_cast<const uint8_t*>(str), sizeof(str));
}

bool fmt_rgb_layout_from_ble(BLECharacteristic& c, uint8_t& val)
{
  auto str = c.getStringValue();
  rgb_layout_t l;
  if (!str_to_rgb_layout(str.c_str(), str.length(), l)) return false;
  val = static_cast<uint8_t>(l);
  return true;
}

template<typename T, size_t N>
void fmt_n_bits_to_ble(const T& val, BLECharacteristic& c)
{
  static_assert(N <= sizeof(T) * 8);
  const T mask = (1 << N) - 1;
  const T bits = val & mask;
  c.setValue(reinterpret_cast<const uint8_t*>(&bits), (N + 7) / 8);
}

template<typename T, size_t N>
bool fmt_n_bits_from_ble(BLECharacteristic& c, T& val)
{
  static_assert(N <= sizeof(T) * 8);
  val = 0;
  if (!fmt_raw_from_ble<T, (N + 7) / 8>(c, val)) return false;
  val &= (1 << N) - 1;
  return true;
}


constexpr ConfigEncoder<float> enc_float_u8 = {
  .write = &config_encode_float_u8,
  .read  = &config_decode_float_u8,
};

constexpr ConfigEncoder<float> enc_float_u16 = {
  .write = &config_encode_float_u16,
  .read  = &config_decode_float_u16,
};

static const RawValueFormat<uint8_t> fmt_u8_raw;
static const RawValueFormat<uint16_t> fmt_u16_raw;
static const RawValueFormat<uint32_t> fmt_u32_raw;
static const RawValueFormat<bool> fmt_bool;

static const FloatValueFormat<float, uint8_t, -2> fmt_float_u8;
static const FloatValueFormat<float, uint16_t, -4> fmt_float_u16;

static const ValueFormat<String> fmt_string = {
  .format = 0x19,
  .exponent = 0,
  .to_ble = &fmt_string_to_ble,
  .from_ble = &fmt_string_from_ble,
};

static const ValueFormat<uint8_t> fmt_rgb_layout = {
  .format = 0x19,
  .exponent = 0,
  .to_ble = &fmt_rgb_layout_to_ble,
  .from_ble = &fmt_rgb_layout_from_ble,
};

static const ValueFormat<uint32_t> fmt_u32_u4 = {
  .format = 0x03,
  .exponent = 0,
  .to_ble = &fmt_n_bits_to_ble<uint32_t, 4>,
  .from_ble = &fmt_n_bits_from_ble<uint32_t, 4>,
};

static const ValueFormat<uint32_t> fmt_u32_u24 = {
  .format = 0x07,
  .exponent = 0,
  .to_ble = &fmt_n_bits_to_ble<uint32_t, 24>,
  .from_ble = &fmt_n_bits_from_ble<uint32_t, 24>,
};


bool ble_characteristic_add_format(BLECharacteristic& c, uint8_t fmt, int8_t exp)
{
  auto descriptor = c.createDescriptor(BLEUUID(static_cast<uint16_t>(0x2904)));
  if (!descriptor) return false;
  // Format, exponent, unit (0), Bluetooth SIG namespace, description (0).
  const uint8_t data[] = {fmt, static_cast<uint8_t>(exp), 0x00, 0x00, 0x01, 0x00, 0x00};
  descriptor.setValue(data, sizeof(data));
  return true;
}

bool ble_characteristic_add_description(BLECharacteristic& c, const char* desc)
{
  auto descriptor = c.createDescriptor(BLEUUID(static_cast<uint16_t>(0x2901)));
  if (!descriptor) return false;
  descriptor.setValue(reinterpret_cast<const uint8_t*>(desc), strlen(desc));
  return true;
}


class PWMFrequencyValue final : public Value<uint32_t>
{
public:
  explicit PWMFrequencyValue(pwm_cfg& cfg) noexcept
    : _cfg(cfg)
  {}

  uint32_t get() const override { return _cfg.freq; }
  void set(uint32_t v) override { _cfg.freq = v; }

private:
  pwm_cfg& _cfg;
};

class PWMResolutionValue final : public Value<uint32_t>
{
public:
  explicit PWMResolutionValue(pwm_cfg& cfg) noexcept
    : _cfg(cfg)
  {}

  uint32_t get() const override { return _cfg.bits; }
  void set(uint32_t v) override { _cfg.bits = v; }

private:
  pwm_cfg& _cfg;
};

class ChannelsLayoutValue final : public Value<uint8_t>
{
public:
  explicit ChannelsLayoutValue(ChannelSwitcher& sw) noexcept
    : _sw(sw)
  {}

  uint8_t get() const override { return static_cast<uint8_t>(_sw.layout()); }
  void set(uint8_t v) override { _sw.setLayout(static_cast<rgb_layout_t>(v)); }

private:
  ChannelSwitcher& _sw;
};


static auto val_device_name = SimpleValue(device_name);
static auto val_swap_channels = SimpleValue(d_options.swap_r_b_channels);
static auto val_enable_history = SimpleValue(d_options.enable_rmt_history);
static auto val_gamma_value = SimpleValue(d_options.gamma_value);

static auto val_level_low = SimpleValue(f_options.level_low);
static auto val_level_mid = SimpleValue(f_options.level_mid);
static auto val_level_high = SimpleValue(f_options.level_high);

static auto val_thr_low = SimpleValue(f_options.thr_low);
static auto val_thr_ml = SimpleValue(f_options.thr_ml);
static auto val_thr_mh = SimpleValue(f_options.thr_mh);
static auto val_thr_high = SimpleValue(f_options.thr_high);

static auto val_pwm_freq = PWMFrequencyValue(pwm_options);
static auto val_pwm_bits = PWMResolutionValue(pwm_options);

static auto val_rmt_ch_layout = ChannelsLayoutValue(rmt_rgb_ch_swither);
static auto val_rmt_leds_count = SimpleValue(rmt_options.leds_count);
static auto val_rmt_treset = SimpleValue(rmt_options.Treset);
static auto val_rmt_t0h = SimpleValue(rmt_options.T0H);
static auto val_rmt_t0l = SimpleValue(rmt_options.T0L);
static auto val_rmt_t1h = SimpleValue(rmt_options.T1H);
static auto val_rmt_t1l = SimpleValue(rmt_options.T1L);

static auto opt_device_name = ConfigValue(val_device_name, "device", "dev_name");
static auto opt_swap_channels = ConfigValue(val_swap_channels, "device", "swap_r_b");
static auto opt_enable_history = ConfigValue(val_enable_history, "device", "rmt_history_en");
static auto opt_gamma_value = ConfigValue(val_gamma_value, "device", "gamma_value", enc_float_u16);

static auto opt_level_low = ConfigValue(val_level_low, "filter", "level_low", enc_float_u16);
static auto opt_level_mid = ConfigValue(val_level_mid, "filter", "level_mid", enc_float_u16);
static auto opt_level_high = ConfigValue(val_level_high, "filter", "level_high", enc_float_u16);

static auto opt_thr_low = ConfigValue(val_thr_low, "filter", "thr_low");
static auto opt_thr_ml = ConfigValue(val_thr_ml, "filter", "thr_ml");
static auto opt_thr_mh = ConfigValue(val_thr_mh, "filter", "thr_mh");
static auto opt_thr_high = ConfigValue(val_thr_high, "filter", "thr_high");

static auto opt_pwm_freq = ConfigValue(val_pwm_freq, "pwm", "freq");
static auto opt_pwm_bits = ConfigValue(val_pwm_bits, "pwm", "bits");

static auto opt_rmt_ch_layout = ConfigValue(val_rmt_ch_layout, "rmt", "ch_layout");
static auto opt_rmt_leds_count = ConfigValue(val_rmt_leds_count, "rmt", "leds_count");
static auto opt_rmt_treset = ConfigValue(val_rmt_treset, "rmt", "Treset");
static auto opt_rmt_t0h = ConfigValue(val_rmt_t0h, "rmt", "T0H", enc_float_u8);
static auto opt_rmt_t0l = ConfigValue(val_rmt_t0l, "rmt", "T0L", enc_float_u8);
static auto opt_rmt_t1h = ConfigValue(val_rmt_t1h, "rmt", "T1H", enc_float_u8);
static auto opt_rmt_t1l = ConfigValue(val_rmt_t1l, "rmt", "T1L", enc_float_u8);

void load_values_from_config()
{
  opt_device_name.load();
  opt_swap_channels.load();
  opt_enable_history.load();
  opt_gamma_value.load();

  opt_level_low.load();
  opt_level_mid.load();
  opt_level_high.load();

  opt_thr_low.load();
  opt_thr_ml.load();
  opt_thr_mh.load();
  opt_thr_high.load();

  opt_pwm_freq.load();
  opt_pwm_bits.load();

  opt_rmt_ch_layout.load();
  opt_rmt_leds_count.load();
  opt_rmt_treset.load();
  opt_rmt_t0h.load();
  opt_rmt_t0l.load();
  opt_rmt_t1h.load();
  opt_rmt_t1l.load();
}

bool ble_add_device_characteristics(BLEService& service)
{
  if (!ble_add_rw_value(service, opt_device_name,
                        "101588e6-7fb1-4992-963b-b2ef597fa49d",
                        fmt_string,
                        "(*) Device name")) return false;
  if (!ble_add_rw_value(service, opt_swap_channels,
                        "5a8b2bba-6319-46a6-b37e-520744f35bfe",
                        fmt_bool,
                        "Swap red and blue channels")) return false;
  if (!ble_add_rw_value(service, opt_enable_history,
                        "b3da21ab-cdcf-47eb-b216-357b374d0a27",
                        fmt_bool,
                        "Enable color history")) return false;

  if (!ble_add_rw_value(service, opt_gamma_value,
                        "47f5321d-27af-4ec4-b44f-49b082cf0505",
                        fmt_float_u16,
                        "Gamma value")) return false;
  return true;
}

bool ble_add_filter_characteristics(BLEService& service)
{
  if (!ble_add_rw_value(service, opt_level_low,
                        "26ebeecb-c65e-4769-8bce-932e6814580e",
                        fmt_float_u16,
                        "Low frequencies amplification level")) return false;
  if (!ble_add_rw_value(service, opt_level_mid,
                        "b4d3b959-a0f3-4b6a-b0d9-9ca6991563a0",
                        fmt_float_u16,
                        "Mid frequencies amplification level")) return false;
  if (!ble_add_rw_value(service, opt_level_high,
                        "1d1750a8-9235-4f1b-890c-512f87135d31",
                        fmt_float_u16,
                        "High frequencies amplification level")) return false;

  if (!ble_add_rw_value(service, opt_thr_low,
                        "f333456c-b5f0-4201-9ede-8c846b38556d",
                        fmt_u8_raw,
                        "Low frequency filter threshold")) return false;
  if (!ble_add_rw_value(service, opt_thr_ml,
                        "a0532c1f-09b7-49aa-9131-13153d0fad75",
                        fmt_u8_raw,
                        "Mid frequency filter lower bound")) return false;
  if (!ble_add_rw_value(service, opt_thr_mh,
                        "5c04fb0e-a31e-41a3-9635-1e1597729ea0",
                        fmt_u8_raw,
                        "Mid frequency filter upper bound")) return false;
  if (!ble_add_rw_value(service, opt_thr_high,
                        "84dbac92-e7b4-4f70-97bb-a9ffdaa9393e",
                        fmt_u8_raw,
                        "High frequency filter threshold")) return false;
  return true;
}

bool ble_add_pwmcfg_characteristics(BLEService& service)
{
  if (!ble_add_rw_value(service, opt_pwm_freq,
                        "e533fc01-f374-4b71-b33e-cc7b4898613b",
                        fmt_u32_u24,
                        "(*) PWM frequency")) return false;
  if (!ble_add_rw_value(service, opt_pwm_bits,
                        "c157f701-7329-49ae-a3e7-091dd2f57a7d",
                        fmt_u32_u4,
                        "(*) PWM resolution")) return false;
  return true;
}

bool ble_add_rmtcfg_characteristics(BLEService& service)
{
  if (!ble_add_rw_value(service, opt_rmt_ch_layout,
                        "ccb17409-4414-4b42-9257-59631ad6c30a",
                        fmt_rgb_layout,
                        "Channels layout")) return false;
  if (!ble_add_rw_value(service, opt_rmt_leds_count,
                        "81ddbfb5-53c2-47d4-9f65-4fc6ec0ea870",
                        fmt_u16_raw,
                        "(*) LEDs count")) return false;
  if (!ble_add_rw_value(service, opt_rmt_treset,
                        "ed3dcafd-fb4f-4e1f-bd49-0f52ab1debf0",
                        fmt_u16_raw,
                        "(*) Treset, us")) return false;
  if (!ble_add_rw_value(service, opt_rmt_t0h,
                        "0a1b14b4-2128-4662-bf98-77d59b2a6c05",
                        fmt_float_u8,
                        "(*) T0H, us")) return false;
  if (!ble_add_rw_value(service, opt_rmt_t0l,
                        "952c5e4a-f828-49d6-9b5d-741cced228d0",
                        fmt_float_u8,
                        "(*) T0L, us")) return false;
  if (!ble_add_rw_value(service, opt_rmt_t1h,
                        "18647cf2-a109-4368-9284-00fd6188ee01",
                        fmt_float_u8,
                        "(*) T1H, us")) return false;
  if (!ble_add_rw_value(service, opt_rmt_t1l,
                        "3c1753db-8ded-4827-9f20-32c7b1f016f1",
                        fmt_float_u8,
                        "(*) T1L, us")) return false;
  return true;
}
