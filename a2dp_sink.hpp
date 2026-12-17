// SPDX-FileCopyrightText: 2026 Nick Korotysh <nick.korotysh@gmail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <utility>

#include "esp_err.h"

// Receives Classic Bluetooth A2DP audio and delivers decoded 16-bit SBC PCM
// to application callbacks. The application handles playback or any other use
// of the samples. The sink uses headless SSP pairing and leaves AVRCP inactive.
//
// One instance can own the A2DP profile at a time, with one active peer.
// Register callbacks while stopped. Call begin() and end() from an application
// task outside the callbacks, and complete end() successfully before destroying
// or restarting an active instance.
//
// Callbacks run on Bluetooth tasks and must return promptly. PCM delivery starts
// after the negotiated format has been reported. Keep callback captures alive
// while registered, and copy any PCM bytes you need after the data callback returns.
class A2DPSink {
public:
    using PeerAddress = std::array<uint8_t, 6>;

    struct Options {
        bool autoConnectLastPeer = false;
    };

    struct AudioFormat {
        uint32_t sampleRate;
        uint8_t channels;
        uint8_t bitsPerSample;

        bool operator==(const AudioFormat&) const = default;
    };

    // IDF 6.1.1 reports stream stops and pauses through its suspend event.
    enum class AudioState { Started, Suspended };

    A2DPSink() = default;
    ~A2DPSink();
    A2DPSink(const A2DPSink&) = delete;
    A2DPSink& operator=(const A2DPSink&) = delete;
    A2DPSink(A2DPSink&&) = delete;
    A2DPSink& operator=(A2DPSink&&) = delete;

    // Call lifecycle and registration methods from application tasks outside callbacks.
    // Call end() successfully before destroying an active sink.
    esp_err_t begin(const char* deviceName);
    // When enabled, remember successful connections and try the saved peer once per begin().
    esp_err_t begin(const char* deviceName, Options options);
    esp_err_t end();

    // Register or pass nullptr to clear. Registrations are editable while stopped.
    // Callbacks run on Bluetooth tasks and must return promptly.
    template<class F> requires std::constructible_from<std::function<void(const PeerAddress&)>, F>
    esp_err_t onConnect(F&& callback) { return set(connect_, std::forward<F>(callback)); }

    template<class F> requires std::constructible_from<std::function<void(const PeerAddress&)>, F>
    esp_err_t onDisconnect(F&& callback) { return set(disconnect_, std::forward<F>(callback)); }

    template<class F> requires std::constructible_from<std::function<void(const AudioFormat&)>, F>
    esp_err_t onAudioReady(F&& callback) { return set(audioReady_, std::forward<F>(callback)); }

    template<class F> requires std::constructible_from<std::function<void(AudioState)>, F>
    esp_err_t onAudioState(F&& callback) { return set(audioState_, std::forward<F>(callback)); }

    // The PCM buffer is borrowed. Copy any bytes you need after the callback returns.
    template<class F> requires std::constructible_from<std::function<void(const uint8_t*, uint32_t)>, F>
    esp_err_t onData(F&& callback) { return set(data_, std::forward<F>(callback)); }

private:
    struct Backend;
    static std::mutex lifecycleMutex_;

    bool ownsProfile() const;

    template<class Handler, class F>
    esp_err_t set(Handler& handler, F&& callback)
    {
        const std::lock_guard lock(lifecycleMutex_);
        if (ownsProfile()) {
            return ESP_ERR_INVALID_STATE;
        }
        handler = std::forward<F>(callback);
        return ESP_OK;
    }

    std::function<void(const PeerAddress&)> connect_;
    std::function<void(const PeerAddress&)> disconnect_;
    std::function<void(const AudioFormat&)> audioReady_;
    std::function<void(AudioState)> audioState_;
    std::function<void(const uint8_t*, uint32_t)> data_;
};
