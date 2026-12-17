// SPDX-FileCopyrightText: 2026 Nick Korotysh <nick.korotysh@gmail.com>
// SPDX-License-Identifier: MIT

#include "a2dp_sink.hpp"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <optional>

#include "sdkconfig.h"
#include "soc/soc_caps.h"

#if !CONFIG_SOC_BT_CLASSIC_SUPPORTED || !CONFIG_BT_BLUEDROID_ENABLED || \
    !CONFIG_BT_CLASSIC_ENABLED || !CONFIG_BT_A2DP_ENABLE || !CONFIG_BT_BLE_ENABLED || \
    !CONFIG_BTDM_CTRL_MODE_BTDM
#error A2DPSink requires an Arduino SDK with a dual-mode controller and Bluedroid Classic A2DP and BLE
#else

#include "esp32-hal-alloc-ble-mem.h"
#include "esp32-hal-alloc-bt-classic-mem.h"
#include "esp32-hal-bt.h"
#include "esp_a2dp_api.h"
#include "esp_a2dp_legacy_api.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"

#ifdef CONFIG_BT_A2DP_USE_EXTERNAL_CODEC
#error A2DPSink requires the ESP-IDF internal SBC decoder
#endif

namespace {
constexpr char tag[] = "A2DPSink";
constexpr TickType_t waitTicks = pdMS_TO_TICKS(5000);
// Reuse the sketch's persisted peer across firmware upgrades.
constexpr char peerNamespace[] = "device";
constexpr char peerKey[] = "last_dev";
constexpr uint16_t applicationDelay = 50; // 5 ms in 0.1 ms units

esp_err_t waitFor(auto&& ready)
{
    const TickType_t start = xTaskGetTickCount();
    while (!ready()) {
        if (xTaskGetTickCount() - start >= waitTicks) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }
    return ESP_OK;
}

std::optional<A2DPSink::AudioFormat> decodeFormat(const esp_a2d_mcc_t& codec)
{
    if (codec.type != ESP_A2D_MCT_SBC) {
        return std::nullopt;
    }
    const auto& sbc = codec.cie.sbc_info;
    uint32_t rate;
    switch (sbc.samp_freq) {
    case ESP_A2D_SBC_CIE_SF_16K: rate = 16000; break;
    case ESP_A2D_SBC_CIE_SF_32K: rate = 32000; break;
    case ESP_A2D_SBC_CIE_SF_44K: rate = 44100; break;
    case ESP_A2D_SBC_CIE_SF_48K: rate = 48000; break;
    default: return std::nullopt;
    }
    switch (sbc.ch_mode) {
    case ESP_A2D_SBC_CIE_CH_MODE_MONO:
        return A2DPSink::AudioFormat{rate, 1, 16};
    case ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL:
    case ESP_A2D_SBC_CIE_CH_MODE_STEREO:
    case ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO:
        return A2DPSink::AudioFormat{rate, 2, 16};
    default:
        return std::nullopt;
    }
}
} // namespace

struct A2DPSink::Backend {
    enum class Stage { Idle, HostAcquired, ProfileRequested, ProfileStopping };

    static Backend instance;
    std::atomic<A2DPSink*> owner{nullptr};
    Stage stage = Stage::Idle;
    std::optional<bool> scanMode;
    bool gapFencePending = false;
    std::atomic<bool> gapFenceDone{false};
    std::atomic<bool> profileReady{false};
    std::atomic<bool> profileStopped{false};

    // The gate, admission, and shutdown bits change together.
    static constexpr unsigned pcmOpen = 1;
    static constexpr unsigned pcmBusy = 2;
    static constexpr unsigned pcmStopping = 4;
    // static_assert(std::atomic<unsigned>::is_always_lock_free);
    std::atomic<unsigned> pcm{0};

    // The GAP and A2DP event callbacks share the Bluedroid event task.
    std::optional<AudioFormat> format;
    std::mutex peerMutex;
    std::optional<PeerAddress> peer;
    // The outgoing request can be queued before the CONNECTING event sets peer.
    std::optional<PeerAddress> pendingConnect;
    bool established = false;
    bool disconnectRequested = false;

    struct PeerWrite {
        PeerAddress address;
        bool stop;
    };
    QueueHandle_t peerWrites = nullptr;
    std::optional<PeerAddress> savedPeer;
    nvs_handle_t peerStore{};
    bool peerWriterStopping = false;
    std::atomic<bool> peerWriterDone{false};

    esp_err_t start(const char* name, Options options);
    esp_err_t stop();
    void startPeerPersistence();
    esp_err_t stopPeerPersistence();
    static void peerWriter(void* context);
    esp_err_t setScanMode(bool open);
    esp_err_t waitForGapQueue();
    bool isStopping() const { return (pcm.load() & pcmStopping) != 0; }
    void connection(A2DPSink& sink, const esp_a2d_cb_param_t& param);
    void configure(A2DPSink& sink, const esp_a2d_mcc_t& codec);

    static void gapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    static void eventCallback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    static void dataCallback(const uint8_t* data, uint32_t length);
};

A2DPSink::Backend A2DPSink::Backend::instance;
std::mutex A2DPSink::lifecycleMutex_;

bool A2DPSink::ownsProfile() const
{
    return Backend::instance.owner.load() == this;
}

A2DPSink::~A2DPSink()
{
    if (ownsProfile()) {
        ESP_LOGE(tag, "Call end() before destroying the active sink");
        std::abort();
    }
}

esp_err_t A2DPSink::begin(const char* deviceName)
{
    return begin(deviceName, {});
}

esp_err_t A2DPSink::begin(const char* deviceName, Options options)
{
    if (!deviceName || !*deviceName || std::strlen(deviceName) > ESP_BT_GAP_MAX_BDNAME_LEN) {
        return ESP_ERR_INVALID_ARG;
    }

    const std::lock_guard lock(lifecycleMutex_);
    auto& bt = Backend::instance;
    if (bt.owner.load()) {
        return ESP_ERR_INVALID_STATE;
    }

    bt.owner.store(this);
    const auto err = bt.start(deviceName, options);
    if (err != ESP_OK) {
        const auto cleanup = bt.stop();
        if (cleanup != ESP_OK) {
            ESP_LOGE(tag, "Startup cleanup failed: %s", esp_err_to_name(cleanup));
        }
    }
    return err;
}

esp_err_t A2DPSink::end()
{
    const std::lock_guard lock(lifecycleMutex_);
    return ownsProfile() ? Backend::instance.stop() : ESP_OK;
}

esp_err_t A2DPSink::Backend::start(const char* name, Options options)
{
    if (!btBluedroidHostAcquire()) {
        return ESP_FAIL;
    }
    stage = Stage::HostAcquired;
    if (btGetMode() != BT_MODE_BTDM) {
        return ESP_ERR_INVALID_STATE;
    }
    if (options.autoConnectLastPeer) startPeerPersistence();

    auto err = esp_bt_gap_register_callback(gapCallback);
    if (err != ESP_OK) return err;
    err = esp_bt_gap_set_device_name(name);
    if (err != ESP_OK) return err;
    esp_bt_io_cap_t capability = ESP_BT_IO_CAP_NONE;
    err = esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &capability, sizeof(capability));
    if (err != ESP_OK) return err;

    err = esp_a2d_register_callback(eventCallback);
    if (err != ESP_OK) return err;
    err = esp_a2d_sink_register_data_callback(dataCallback);
    if (err != ESP_OK) return err;
    err = esp_a2d_sink_init();
    if (err != ESP_OK) return err;
    stage = Stage::ProfileRequested;

    err = waitFor([this] { return profileReady.load(); });
    if (err != ESP_OK) return err;

    err = esp_a2d_sink_get_delay_value();
    if (err != ESP_OK) {
        ESP_LOGW(tag, "Cannot query A2DP delay: %s", esp_err_to_name(err));
    }

    err = setScanMode(true);
    if (err != ESP_OK) return err;

    if (savedPeer) {
        auto address = *savedPeer;
        const std::lock_guard lock(peerMutex);
        if (!peer) {
            err = esp_a2d_sink_connect(address.data());
            if (err == ESP_OK) {
                pendingConnect = address;
            } else {
                ESP_LOGW(tag, "Startup connection request failed: %s", esp_err_to_name(err));
            }
        }
    }
    return ESP_OK;
}

void A2DPSink::Backend::startPeerPersistence()
{
    auto err = nvs_open(peerNamespace, NVS_READWRITE, &peerStore);
    if (err != ESP_OK) {
        ESP_LOGW(tag, "Cannot open last-peer storage: %s", esp_err_to_name(err));
        return;
    }

    PeerAddress address{};
    size_t size = address.size();
    err = nvs_get_blob(peerStore, peerKey, address.data(), &size);
    if (err == ESP_OK && size == address.size() && address != PeerAddress{} &&
        !std::ranges::all_of(address, [](uint8_t byte) { return byte == 0xff; })) {
        savedPeer = address;
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(tag, "Cannot load last peer (status %s, length %zu)", esp_err_to_name(err), size);
    }

    peerWrites = xQueueCreate(1, sizeof(PeerWrite));
    if (!peerWrites || xTaskCreate(peerWriter, "a2dp_peer", 4096, this, tskIDLE_PRIORITY + 1,
                                   nullptr) != pdPASS) {
        ESP_LOGW(tag, "Cannot start last-peer persistence worker");
        if (peerWrites) vQueueDelete(peerWrites);
        peerWrites = nullptr;
        nvs_close(peerStore);
    }
}

void A2DPSink::Backend::peerWriter(void* context)
{
    auto& bt = *static_cast<Backend*>(context);
    auto committedPeer = bt.savedPeer;
    PeerWrite write{};
    while (xQueueReceive(bt.peerWrites, &write, portMAX_DELAY) == pdTRUE && !write.stop) {
        if (committedPeer == write.address) continue;
        auto err = nvs_set_blob(bt.peerStore, peerKey, write.address.data(), write.address.size());
        if (err == ESP_OK) err = nvs_commit(bt.peerStore);
        if (err == ESP_OK) {
            committedPeer = write.address;
        } else {
            committedPeer.reset();
            ESP_LOGW(tag, "Cannot save last peer: %s", esp_err_to_name(err));
        }
    }
    nvs_close(bt.peerStore);
    bt.peerWriterDone.store(true);
    vTaskDelete(nullptr);
}

esp_err_t A2DPSink::Backend::stopPeerPersistence()
{
    if (!peerWrites) return ESP_OK;

    if (!peerWriterStopping) {
        // Bluetooth is stopped. Queue the stop marker behind the final address.
        const PeerWrite stop{{}, true};
        if (xQueueSend(peerWrites, &stop, waitTicks) != pdTRUE) return ESP_ERR_TIMEOUT;
        peerWriterStopping = true;
    }
    const auto err = waitFor([this] { return peerWriterDone.load(); });
    if (err != ESP_OK) return err;
    vQueueDelete(peerWrites);
    peerWrites = nullptr;
    peerWriterStopping = false;
    peerWriterDone.store(false);
    return ESP_OK;
}

esp_err_t A2DPSink::Backend::waitForGapQueue()
{
    if (!gapFencePending) {
        gapFenceDone.store(false);
        const auto err = esp_bt_gap_get_device_name();
        if (err != ESP_OK) return err;
        gapFencePending = true;
    }
    const auto err = waitFor([this] { return gapFenceDone.load(); });
    if (err == ESP_OK) gapFencePending = false;
    return err;
}

esp_err_t A2DPSink::Backend::setScanMode(bool open)
{
    if (gapFencePending) {
        const auto err = waitForGapQueue();
        if (err != ESP_OK || scanMode == open) return err;
    }
    const auto err = esp_bt_gap_set_scan_mode(open ? ESP_BT_CONNECTABLE : ESP_BT_NON_CONNECTABLE,
                                            open ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE);
    if (err != ESP_OK) return err;
    scanMode = open;

    // Scan mode has no completion event. The local-name request crosses the
    // same BTC and BTA queues and acknowledges processing of the visibility request.
    return waitForGapQueue();
}

esp_err_t A2DPSink::Backend::stop()
{
    pcm.fetch_or(pcmStopping);
    auto err = waitFor([this] { return (pcm.load() & pcmBusy) == 0; });
    if (err != ESP_OK) return err;

    if (stage == Stage::ProfileRequested && !profileReady.load()) {
        // IDF reports only successful profile initialization. Once BTC has
        // processed the request, an absent event means there is no profile to stop.
        err = waitForGapQueue();
        if (err != ESP_OK) return err;
        if (!profileReady.load()) stage = Stage::HostAcquired;
    }

    if (stage == Stage::ProfileRequested) {
        if (scanMode.has_value()) {
            err = setScanMode(false);
            if (err != ESP_OK) return err;
            scanMode.reset();
        }

        // Copy the address before calling IDF. The connection callback may update it.
        std::optional<PeerAddress> address;
        {
            const std::lock_guard lock(peerMutex);
            if (!disconnectRequested) {
                address = peer ? peer : pendingConnect;
            }
        }
        if (address) {
            err = esp_a2d_sink_disconnect(address->data());
            disconnectRequested = err == ESP_OK;
            if (err != ESP_OK) {
                ESP_LOGW(tag, "Peer disconnect request failed: %s", esp_err_to_name(err));
            }
        }
        if (disconnectRequested) {
            err = waitFor([this] {
                const std::lock_guard lock(peerMutex);
                return !peer && !pendingConnect;
            });
            if (err != ESP_OK) {
                ESP_LOGW(tag, "Peer disconnect timed out; handing off to profile deinit");
            }
        }

        err = esp_a2d_sink_deinit();
        if (err != ESP_OK) return err;
        stage = Stage::ProfileStopping;
    }
    if (stage == Stage::ProfileStopping) {
        err = waitFor([this] { return profileStopped.load(); });
        if (err != ESP_OK) return err;
        // Drain queued profile events before releasing this instance's callback state.
        err = waitForGapQueue();
        if (err != ESP_OK) return err;
        stage = Stage::HostAcquired;
    }
    if (stage == Stage::HostAcquired) {
        btBluedroidHostRelease();
        btBluedroidHostFinalize();
        stage = Stage::Idle;
    }

    // Profile callbacks have drained even if BLE keeps the host running.
    err = stopPeerPersistence();
    if (err != ESP_OK) return err;
    savedPeer.reset();
    format.reset();
    peer.reset();
    pendingConnect.reset();
    established = false;
    disconnectRequested = false;
    profileReady.store(false);
    profileStopped.store(false);
    owner.store(nullptr);
    pcm.store(0);
    return ESP_OK;
}

void A2DPSink::Backend::gapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param)
{
    auto& bt = instance;
    if (!bt.owner.load()) return;

    if (event == ESP_BT_GAP_GET_DEV_NAME_CMPL_EVT) {
        bt.gapFenceDone.store(true);
    } else if (event == ESP_BT_GAP_CFM_REQ_EVT) {
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, !bt.isStopping());
    } else if (event == ESP_BT_GAP_KEY_REQ_EVT) {
        esp_bt_gap_ssp_passkey_reply(param->key_req.bda, false, 0);
    }
}

void A2DPSink::Backend::eventCallback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param)
{
    auto& bt = instance;
    auto* sink = bt.owner.load();
    if (!sink) return;

    switch (event) {
    case ESP_A2D_PROF_STATE_EVT:
        if (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
            bt.profileReady.store(true);
        } else if (param->a2d_prof_stat.init_state == ESP_A2D_DEINIT_SUCCESS) {
            bt.profileStopped.store(true);
        }
        break;
    case ESP_A2D_CONNECTION_STATE_EVT:
        bt.connection(*sink, *param);
        break;
    case ESP_A2D_AUDIO_CFG_EVT:
        if (!bt.isStopping()) {
            bt.configure(*sink, param->audio_cfg.mcc);
        }
        break;
    case ESP_A2D_SNK_GET_DELAY_VALUE_EVT:
        if (!bt.isStopping()) {
            const auto delay = param->a2d_get_delay_value_stat.delay_value;
            if (delay > UINT16_MAX - applicationDelay) {
                ESP_LOGW(tag, "A2DP delay out of range: %u", delay);
                break;
            }
            const auto err = esp_a2d_sink_set_delay_value(delay + applicationDelay);
            if (err != ESP_OK) {
                ESP_LOGW(tag, "Cannot set A2DP delay: %s", esp_err_to_name(err));
            }
        }
        break;
    case ESP_A2D_SNK_SET_DELAY_VALUE_EVT:
        if (param->a2d_set_delay_value_stat.set_state == ESP_A2D_SET_INVALID_PARAMS) {
            ESP_LOGW(tag, "A2DP delay update rejected");
        } else {
            ESP_LOGI(tag, "A2DP delay set to %u (0.1 ms units)",
                     param->a2d_set_delay_value_stat.delay_value);
        }
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
        if (!bt.isStopping() && sink->audioState_) {
            switch (param->audio_stat.state) {
            case ESP_A2D_AUDIO_STATE_STARTED: sink->audioState_(AudioState::Started); break;
            case ESP_A2D_AUDIO_STATE_SUSPEND: sink->audioState_(AudioState::Suspended); break;
            }
        }
        break;
    default:
        break;
    }
}

void A2DPSink::Backend::connection(A2DPSink& sink, const esp_a2d_cb_param_t& param)
{
    PeerAddress address;
    std::copy_n(param.conn_stat.remote_bda, address.size(), address.begin());

    const auto setDiscoverable = [this](bool open) {
        if (isStopping()) return;
        // The confirmation fence waits for this same event task.
        const auto err = esp_bt_gap_set_scan_mode(open ? ESP_BT_CONNECTABLE : ESP_BT_NON_CONNECTABLE,
                                                open ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE);
        if (err != ESP_OK) {
            ESP_LOGW(tag, "Cannot update Classic discoverability: %s", esp_err_to_name(err));
        }
    };

    switch (param.conn_stat.state) {
    case ESP_A2D_CONNECTION_STATE_CONNECTING: {
        const std::lock_guard lock(peerMutex);
        if (pendingConnect == address) pendingConnect.reset();
        peer = address;
        break;
    }
    case ESP_A2D_CONNECTION_STATE_CONNECTED: {
        {
            const std::lock_guard lock(peerMutex);
            if (pendingConnect == address) pendingConnect.reset();
            peer = address;
        }
        if (!established) {
            established = true;
            setDiscoverable(false);
            if (peerWrites) {
                const PeerWrite write{address, false};
                xQueueOverwrite(peerWrites, &write);
            }
            if (sink.connect_) sink.connect_(address);
        }
        break;
    }
    case ESP_A2D_CONNECTION_STATE_DISCONNECTING:
    case ESP_A2D_CONNECTION_STATE_DISCONNECTED: {
        {
            const std::lock_guard lock(peerMutex);
            if (pendingConnect == address &&
                param.conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
                pendingConnect.reset();
            }
            // Bluedroid can report a rejected second peer while the first is active.
            if (peer && *peer != address) return;
        }
        pcm.fetch_and(~pcmOpen);
        if (param.conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            format.reset();
            setDiscoverable(true);
            if (std::exchange(established, false) && sink.disconnect_) {
                sink.disconnect_(address);
            }
            const std::lock_guard lock(peerMutex);
            peer.reset();
        }
        break;
    }
    }
}

void A2DPSink::Backend::configure(A2DPSink& sink, const esp_a2d_mcc_t& codec)
{
    const auto next = decodeFormat(codec);
    if (next == format) return;

    pcm.fetch_and(~pcmOpen);
    if (waitFor([this] { return (pcm.load() & pcmBusy) == 0; }) != ESP_OK) {
        format.reset();
        ESP_LOGE(tag, "PCM callback did not finish during format change");
        return;
    }
    format = next;
    if (format && sink.audioReady_) {
        sink.audioReady_(*format);
    }
    if (format) {
        unsigned expected = 0;
        pcm.compare_exchange_strong(expected, pcmOpen);
    }
}

void A2DPSink::Backend::dataCallback(const uint8_t* data, uint32_t length)
{
    auto& bt = instance;
    unsigned expected = pcmOpen;
    if (!bt.pcm.compare_exchange_strong(expected, pcmOpen | pcmBusy)) return;
    auto* sink = bt.owner.load();
    if (sink && !bt.isStopping() && sink->data_) {
        sink->data_(data, length);
    }
    bt.pcm.fetch_and(~pcmBusy);
}

#endif
