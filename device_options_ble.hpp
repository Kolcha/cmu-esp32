// SPDX-FileCopyrightText: 2025 Nick Korotysh <nick.korotysh@gmail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <BLE.h>

#include <Preferences.h>

void load_values_from_config();

bool ble_add_device_characteristics(BLEService& service);
bool ble_add_filter_characteristics(BLEService& service);
bool ble_add_pwmcfg_characteristics(BLEService& service);
bool ble_add_rmtcfg_characteristics(BLEService& service);


template<typename T>
class Value
{
public:
  using value_type = T;

  virtual ~Value() = default;

  virtual T get() const = 0;
  virtual void set(T v) = 0;
};


template<typename T>
class SimpleValue final : public Value<T>
{
public:
  explicit SimpleValue(T& v) noexcept : _v(v) {}

  T get() const noexcept override { return _v; }
  void set(T v) noexcept override { _v = std::move(v); }

private:
  T& _v;
};


template<typename T>
class ValueDecorator : public Value<T>
{
public:
  explicit ValueDecorator(Value<T>& val) noexcept
    : _val(val)
  {}

  T get() const override { return _val.get(); }
  void set(T v) override { _val.set(std::move(v)); }

private:
  Value<T>& _val;
};


template<typename T>
struct ConfigEncoder {
  void(*write)(Preferences& prefs, const char* key, const T& val);
  T(*read)(Preferences& prefs, const char* key, const T& def);
};

template<typename T>
void default_config_encode(Preferences& prefs, const char* key, const T& val);

template<typename T>
T default_config_decode(Preferences& prefs, const char* key, const T& def);

template<typename T>
constexpr ConfigEncoder<T> default_encoder = {
  .write = &default_config_encode<T>,
  .read  = &default_config_decode<T>,
};

template<typename T>
class ConfigValue : public ValueDecorator<T>
{
  using Parent = ValueDecorator<T>;

public:
  ConfigValue(Value<T>& val, const char* sec, const char* key,
              ConfigEncoder<T> enc = default_encoder<T>) noexcept
    : ValueDecorator<T>(val)
    , _sec(sec), _key(key)
    , _cenc(std::move(enc))
  {}

  void set(T v) override
  {
    Parent::set(std::move(v));
    save();
  }

  void save()
  {
    Preferences prefs;
    prefs.begin(_sec, false);
    _cenc.write(prefs, _key, Parent::get());
    prefs.end();
  }

  void load()
  {
    Preferences prefs;
    prefs.begin(_sec, true);
    Parent::set(_cenc.read(prefs, _key, Parent::get()));
    prefs.end();
  }

private:
  const char* const _sec;
  const char* const _key;
  ConfigEncoder<T> _cenc;
};


template<typename T>
struct ValueFormat {
  uint8_t format;
  int8_t exponent;
  void(*to_ble)(const T& val, BLECharacteristic& c);
  bool(*from_ble)(BLECharacteristic& c, T& val);
};

bool ble_characteristic_add_format(BLECharacteristic& c, uint8_t fmt, int8_t exp);
bool ble_characteristic_add_description(BLECharacteristic& c, const char* desc);

template<typename T>
BLECharacteristic ble_add_value_impl(
  BLEService& service,
  BLEProperty props,
  BLEPermission perms,
  const char* uuid,
  const ValueFormat<T>& format,
  const char* description
)
{
  auto c = service.createCharacteristic(BLEUUID(uuid), props, perms);
  if (!c) {
    log_e("BLE createCharacteristic failed for %s", uuid);
    return {};
  }
  if (!ble_characteristic_add_format(c, format.format, format.exponent)) {
    log_e("BLE createDescriptor (0x2904) failed for %s", uuid);
    return {};
  }
  if (!ble_characteristic_add_description(c, description)) {
    log_e("BLE createDescriptor (0x2901) failed for %s", uuid);
    return {};
  }
  return c;
}

template<typename T>
bool ble_add_ro_value(
  BLEService& service,
  std::function<T()> getter,
  const char* uuid,
  const ValueFormat<T>& format,
  const char* description
)
{
  auto c = ble_add_value_impl(service, BLEProperty::Read, BLEPermission::ReadOpen,
                              uuid, format, description);
  if (!c) return false;
  c.onRead([getter = std::move(getter), format](BLECharacteristic& chr, const BLEConnInfo&) {
    format.to_ble(getter(), chr);
  });
  return true;
}

template<typename T>
bool ble_add_ro_value(
  BLEService& service,
  Value<T>& value,
  const char* uuid,
  const ValueFormat<T>& format,
  const char* description
)
{
  return ble_add_ro_value<T>(service, [&value] { return value.get(); }, uuid, format, description);
}

template<typename T>
bool ble_add_rw_value(
  BLEService& service,
  Value<T>& value,
  const char* uuid,
  const ValueFormat<T>& format,
  const char* description
)
{
  auto c = ble_add_value_impl(service, BLEProperty::Read | BLEProperty::Write,
                              BLEPermission::ReadWriteOpen, uuid, format, description);
  if (!c) return false;
  c.onRead([&value, format](BLECharacteristic& chr, const BLEConnInfo&) {
    format.to_ble(value.get(), chr);
  });
  c.onWrite([&value, format](BLECharacteristic& chr, const BLEConnInfo&) {
    T decoded{};
    if (format.from_ble(chr, decoded))
      value.set(std::move(decoded));
  });
  return true;
}
