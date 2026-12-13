#pragma once
#include "application.h"
#include "storage.h"
#include "websocket_output.h"
#include <freertos/queue.h>
#include <esp_http_server.h>
#include <atomic>

class WebService {
public:
    WebService(Application& app, SettingsStore& store) : app_(app), store_(store) {}
    bool begin();
    void poll();

private:
    struct Session {
        WebService* server;
        uint32_t token;
        int socket;
        WebSocketOutput output{};
        TelemetrySendRate rate{};
        bool closing = false, sendingTelemetry = false;
        // A CLOSE reply is queued behind other output; shut down after it is sent.
        bool closeAfterFlush = false;
        bool needsConfig = true;
        unsigned schemaRevision = 0;
        uint32_t telemetrySequence = 0;
        bool compact = false;
        bool paced = false;
        bool awaitingTelemetry = false, firstTelemetryLogged = false;
        uint64_t telemetrySentUs = 0;
    };
    struct Pending { uint32_t id = 0, client = 0; bool save = false; };

    static esp_err_t serve(httpd_req_t*);
    static void sendAssets(void*);
    static esp_err_t websocket(httpd_req_t*);
    static void freeSession(void*);
    static void work(void*);
    esp_err_t receive(Session&, const char*, size_t);
    void broadcast();
    bool flush(Session&);
    bool send(Session&, const char* data, size_t size, uint8_t opcode = HTTPD_WS_TYPE_TEXT);
    bool ack(Session&, uint32_t id, bool ok, const char* message);

    Application& app_;
    SettingsStore& store_;
    httpd_handle_t server_ = nullptr;
    bool dashboardReady_ = false;
    QueueHandle_t assets_ = nullptr;
    TaskHandle_t assetTask_ = nullptr;
    UBaseType_t assetPriority_ = tskIDLE_PRIORITY + 5;
    std::atomic<uint32_t> assetJobs_{0};
    uint64_t nextReportUs_ = 0;
    uint32_t maxWorkUs_ = 0, clientCount_ = 0, peakClients_ = 0;
    enum class SaveState { Idle, Requested, Saved, Failed };
    std::atomic<SaveState> saveState_{SaveState::Idle};
    Settings toSave_{};
    uint32_t clientSequence_ = 0, sequence_ = 0, dropped_ = 0;
    uint32_t bootId_ = 0;
    uint32_t sendFailures_ = 0;
    WebSocketSkips skips_;
    const char* resetReason_ = "Unknown";
    uint64_t lastSlot_ = 0;
    uint64_t nextWifiSampleUs_ = 0;
    std::atomic<int> weakestStationRssi_{0};
    std::atomic<bool> workQueued_{false};
    Pending pending_;
};
