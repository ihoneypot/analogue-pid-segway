#pragma once
#include "application.h"
#include "storage.h"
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
        unsigned schemaRevision = 0;
        uint32_t telemetrySequence = 0;
        bool compact = false;
        bool paced = false;
        bool awaitingTelemetry = false;
        uint64_t telemetrySentUs = 0;
    };
    struct Pending { uint32_t id = 0, client = 0; bool save = false; };

    static esp_err_t serve(httpd_req_t*);
    static esp_err_t websocket(httpd_req_t*);
    static void freeSession(void*);
    static void work(void*);
    esp_err_t receive(httpd_req_t*, Session&, const char*, size_t);
    void broadcast();
    bool send(int socket, const char* data, size_t size, int64_t timeoutUs = 500000,
              bool skipIfBusy = false);
    bool ack(int socket, uint32_t id, bool ok, const char* message);

    Application& app_;
    SettingsStore& store_;
    httpd_handle_t server_ = nullptr;
    bool dashboardReady_ = false;
    uint32_t clientSequence_ = 0, sequence_ = 0, dropped_ = 0;
    uint32_t bootId_ = 0;
    uint32_t sendFailures_ = 0, busySkips_ = 0;
    const char* resetReason_ = "Unknown";
    uint64_t lastSlot_ = 0, lastBroadcast_ = 0;
    uint64_t nextWifiSampleUs_ = 0;
    float telemetryHz_ = 0;
    std::atomic<int> weakestStationRssi_{0};
    std::atomic<bool> workQueued_{false};
    Pending pending_;
};
