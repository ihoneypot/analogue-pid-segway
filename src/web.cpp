#include "web.h"
#include "board.h"
#include <Arduino.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <cJSON.h>
#include <esp_netif.h>
#include <esp_random.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <cerrno>
#include <cstring>
#include <memory>
#include <new>
#include <string_view>
#include <type_traits>

#ifndef SEGWAY_TEST_LRU
#define SEGWAY_TEST_LRU 1
#endif

namespace {
using Json = std::unique_ptr<cJSON, decltype(&cJSON_Delete)>;
using JsonText = std::unique_ptr<char, decltype(&cJSON_free)>;
// Keep the event count and reason together across the Wi-Fi and HTTP tasks.
std::atomic<uint32_t> wifiDisconnectEvent{0};

const cJSON* field(const cJSON* o, const char* name) { return cJSON_GetObjectItemCaseSensitive(o, name); }

cJSON* number(float value) {
    return std::isfinite(value) ? cJSON_CreateNumber(value) : cJSON_CreateNull();
}

cJSON* encodeSettings(const Settings& s) {
    auto* root = cJSON_CreateObject();
    if (!root) return nullptr;
    const auto add = [](cJSON* o) {
        return [o](const char* name, auto value, double, double) {
            if constexpr (std::is_same_v<decltype(value), bool>) cJSON_AddBoolToObject(o, name, value);
            else cJSON_AddNumberToObject(o, name, static_cast<double>(value));
        };
    };
    settingFields(s, add(root));
    pidFields(s.digital, add(cJSON_AddObjectToObject(root, "digital")));
    pidFields(s.analog, add(cJSON_AddObjectToObject(root, "analog")));
    pidFields(s.simulated, add(cJSON_AddObjectToObject(root, "simulation")));
    return root;
}

bool readPatch(const cJSON* json, Settings& settings, Action action) {
    if (!cJSON_IsObject(json)) return false;
    unsigned known = 0;
    bool ok = true;
    const auto decode = [&](const char* name, auto& target, double minimum, double maximum) {
        const auto* item = field(json, name);
        if (!item) return;
        ++known;
        using T = std::decay_t<decltype(target)>;
        if constexpr (std::is_same_v<T, bool>) {
            if (!cJSON_IsBool(item)) ok = false;
            else target = cJSON_IsTrue(item);
        } else {
            const double v = cJSON_GetNumberValue(item);
            if (!cJSON_IsNumber(item) || !std::isfinite(v) || v < minimum || v > maximum ||
                (!std::is_floating_point_v<T> && v != std::floor(v))) {
                ok = false;
            } else target = static_cast<T>(v);
        }
    };
    if (action == Action::Tune) {
        pidFields(settings.pid(), decode);
        decode("trim", settings.motion.trim, -8, 8);
        decode("driveAngle", settings.motion.driveAngle, 0, 10);
        decode("steering", settings.motion.steering, 0, .5);
        decode("setpointSlew", settings.motion.setpointSlew, 1, 120);
        decode("returnSlew", settings.motion.returnSlew, 1, 120);
    } else if (action == Action::TelemetryRate) {
        decode("telemetryHz", settings.telemetryHz, 5, 50);
    } else if (action == Action::AutoBalance) {
        if (!field(json, "autoBalance")) return false;
        decode("autoBalance", settings.safety.autoBalance, 0, 1);
    } else {
        settingFields(settings, decode);
    }
    return ok && known == static_cast<unsigned>(cJSON_GetArraySize(json)) && validSettings(settings);
}

const char* sourceName(Source source) {
    switch (source) {
        case Source::Calculated: return "Calculated";
        case Source::Measured: return "Measured";
        case Source::Estimated: return "Estimated";
        case Source::Simulated: return "Simulated";
        default: return "Unavailable";
    }
}
const char* controllerName(ControllerKind kind) {
    switch (kind) {
        case ControllerKind::Analog: return "Analogue PID";
        case ControllerKind::Simulation: return "Simulation";
        default: return "Digital PID";
    }
}
const char* faultName(Fault fault) {
    switch (fault) {
        case Fault::EmergencyStop: return "Emergency stop";
        case Fault::Imu: return "IMU unavailable or invalid";
        case Fault::Fall: return "Tilt limit exceeded";
        case Fault::SideFall: return "Sideways tilt limit exceeded";
        case Fault::Recovery: return "Maximum balancing correction without pitch recovery";
        case Fault::PID: return "PID fault";
        case Fault::Motor: return "Motor driver fault";
        case Fault::Timing: return "Control-loop watchdog";
        case Fault::Battery: return "Battery low or unreadable";
        default: return "";
    }
}

const char* stateName(OperatingState state) {
    switch (state) {
        case OperatingState::Initialising: return "INITIALISING";
        case OperatingState::Calibrating: return "CALIBRATING";
        case OperatingState::WaitingUpright: return "WAITING_UPRIGHT";
        case OperatingState::Balancing: return "BALANCING";
        case OperatingState::Driving: return "DRIVING";
        case OperatingState::Fallen: return "FALLEN";
        case OperatingState::Fault: return "FAULT";
        case OperatingState::EmergencyStop: return "EMERGENCY_STOP";
    }
    return "";
}

Json jsonObject() { return Json(cJSON_CreateObject(), cJSON_Delete); }
JsonText print(const cJSON* doc) { return JsonText(cJSON_PrintUnformatted(doc), cJSON_free); }

const char* resetReasonName(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON: return "Power on";
        case ESP_RST_EXT: return "External reset";
        case ESP_RST_SW: return "Software reset";
        case ESP_RST_PANIC: return "Firmware panic";
        case ESP_RST_INT_WDT: return "Interrupt watchdog";
        case ESP_RST_TASK_WDT: return "Task watchdog";
        case ESP_RST_WDT: return "Watchdog";
        case ESP_RST_BROWNOUT: return "Brownout";
        case ESP_RST_USB: return "USB reset";
        case ESP_RST_JTAG: return "JTAG reset";
        case ESP_RST_PWR_GLITCH: return "Power glitch";
        default: return "Unknown";
    }
}

// A paced client that loses or ignores one acknowledgement must not stop its telemetry.
constexpr uint64_t telemetryAckTimeoutUs = 500000;

constexpr size_t maxSockets = 6;
// httpd LRU purge can close only a session that it still polls. If every session
// were an async asset transfer, a new connection would make the httpd task spin.
// Keep two sessions free of asset transfers, one of them for the WebSocket.
constexpr uint32_t maxAssetJobs = maxSockets - 2;
// Bound a whole asset transfer, because each chunk can wait send_wait_timeout.
constexpr uint64_t assetDeadlineUs = 15000000;
struct AssetRequest {
    httpd_req_t* request;
    const char* path;
    bool gzip;
};

int writable(int socket) {
    fd_set ready;
    FD_ZERO(&ready);
    FD_SET(socket, &ready);
    timeval immediate{};
    return select(socket + 1, nullptr, &ready, nullptr, &immediate);
}

bool acceptsGzip(httpd_req_t* req) {
    char header[128];
    if (httpd_req_get_hdr_value_str(req, "Accept-Encoding", header, sizeof header) != ESP_OK) return false;
    std::string_view encodings(header);
    while (!encodings.empty()) {
        const auto comma = encodings.find(',');
        const auto token = encodings.substr(0, comma);
        const auto first = token.find_first_not_of(" \t");
        if (first != std::string_view::npos &&
            token.substr(first, token.find_last_not_of(" \t") + 1 - first) == "gzip") return true;
        if (comma == std::string_view::npos) break;
        encodings.remove_prefix(comma + 1);
    }
    return false;
}

int stringIndex(cJSON* table, const char* value) {
    int index = 0;
    cJSON* item;
    cJSON_ArrayForEach(item, table) {
        if (std::strcmp(cJSON_GetStringValue(item), value) == 0) return index;
        ++index;
    }
    cJSON_AddItemToArray(table, cJSON_CreateString(value));
    return index;
}

JsonText schema(const Status& status, uint32_t bootId, const char* resetReason, bool compact) {
    const auto msg = jsonObject();
    cJSON_AddStringToObject(msg.get(), "type", "config");
    cJSON_AddStringToObject(msg.get(), "version", board::version);
    cJSON_AddNumberToObject(msg.get(), "bootId", bootId);
    cJSON_AddStringToObject(msg.get(), "resetReason", resetReason);
    cJSON_AddNumberToObject(msg.get(), "revision", status.sample.revision);
    cJSON_AddStringToObject(msg.get(), "controller", controllerName(status.settings.controller));
    cJSON_AddStringToObject(msg.get(), "motor", status.motorName);
    cJSON_AddNumberToObject(msg.get(), "pidCaps", status.pidCaps);
    cJSON_AddNumberToObject(msg.get(), "motorCaps", status.motorCaps);
    cJSON_AddBoolToObject(msg.get(), "analogAvailable", status.analogueInstalled);
    cJSON_AddBoolToObject(msg.get(), "batteryAvailable", status.batterySensing);
    cJSON_AddItemToObject(msg.get(), "settings", encodeSettings(status.settings));
    const auto& encoders = status.settings.encoders;
    const bool readingWheels = encoders.enabled && status.settings.controller != ControllerKind::Simulation;
    const bool leftScaled = readingWheels && encoders.leftCountsPerRev && encoders.wheelDiameterMm > 0;
    const bool rightScaled = readingWheels && encoders.rightCountsPerRev && encoders.wheelDiameterMm > 0;
    auto* specs = cJSON_AddArrayToObject(msg.get(), "signals");
    auto* groups = compact ? cJSON_AddArrayToObject(msg.get(), "groups") : nullptr;
    auto* sources = compact ? cJSON_AddArrayToObject(msg.get(), "sources") : nullptr;
    for (size_t i = 0; i < SignalCount; ++i) {
        const auto& signal = signals[i];
        auto source = signal.source;
        if (status.settings.controller == ControllerKind::Simulation &&
            (i == Angle || i == Rate || i == MeasuredAngle || i == Left || i == Right)) {
            source = Source::Simulated;
        }
        if (status.settings.controller == ControllerKind::Simulation && (i == AccelNorm || i == AccelWeight)) {
            source = Source::Unavailable;
        }
        if (i == P || i == I || i == D || i == Integral || i == Derivative) {
            if (status.settings.controller == ControllerKind::Analog) source = status.sample.pidTerms;
        }
        if ((i == FallBoost && status.settings.controller != ControllerKind::Digital) ||
            ((i == LeftEncoderCount || i == RightEncoderCount ||
              i == LeftEncoderRejected || i == RightEncoderRejected) && !readingWheels) ||
            (i == HoldError && !(leftScaled && rightScaled && status.settings.hold.enabled)) ||
            ((i == TargetSpeed || i == FilteredSpeed || i == SpeedLean) &&
             !(leftScaled && rightScaled && status.settings.speed.enabled)) ||
            (i == LeftWheelSpeed && !leftScaled) || (i == RightWheelSpeed && !rightScaled) ||
            ((i == WheelSpeed || i == WheelPosition || i == WheelAcceleration) && !(leftScaled && rightScaled))) {
            source = Source::Unavailable;
        }
        auto* entry = compact ? cJSON_CreateArray() : cJSON_CreateObject();
        if (compact) {
            cJSON_AddItemToArray(entry, cJSON_CreateString(signal.key));
            cJSON_AddItemToArray(entry, cJSON_CreateString(signal.label));
            cJSON_AddItemToArray(entry, cJSON_CreateString(signal.unit));
            cJSON_AddItemToArray(entry, cJSON_CreateNumber(stringIndex(groups, signal.group)));
            cJSON_AddItemToArray(entry, cJSON_CreateNumber(stringIndex(sources, sourceName(source))));
        } else {
            cJSON_AddStringToObject(entry, "id", signal.key);
            cJSON_AddStringToObject(entry, "label", signal.label);
            cJSON_AddStringToObject(entry, "unit", signal.unit);
            cJSON_AddStringToObject(entry, "group", signal.group);
            cJSON_AddStringToObject(entry, "source", sourceName(source));
        }
        cJSON_AddItemToArray(specs, entry);
    }
    return print(msg.get());
}

JsonText telemetry(const Status& status, uint32_t sequence, uint32_t dropped, float hz,
                   uint32_t sendFailures, const WebSocketSkips& skips, int weakestRssi) {
    const auto& t = status.sample;
    const auto msg = jsonObject();
    cJSON_AddStringToObject(msg.get(), "type", "telemetry");
    cJSON_AddNumberToObject(msg.get(), "t", t.timestampUs);
    cJSON_AddNumberToObject(msg.get(), "seq", sequence);
    cJSON_AddNumberToObject(msg.get(), "rev", t.revision);
    cJSON_AddNumberToObject(msg.get(), "owner", t.owner);
    cJSON_AddBoolToObject(msg.get(), "armed", t.armed);
    cJSON_AddStringToObject(msg.get(), "state", stateName(t.state));
    cJSON_AddBoolToObject(msg.get(), "autoPending", t.autoPending);
    cJSON_AddBoolToObject(msg.get(), "canArm", t.canArm);
    cJSON_AddStringToObject(msg.get(), "armHint", t.armHint);
    cJSON_AddBoolToObject(msg.get(), "canRearm", t.canRearm);
    cJSON_AddBoolToObject(msg.get(), "canDrive", t.canDrive);
    cJSON_AddBoolToObject(msg.get(), "neutral", t.neutral);
    cJSON_AddBoolToObject(msg.get(), "calibrating", t.calibrating);
    cJSON_AddBoolToObject(msg.get(), "valid", t.valid);
    cJSON_AddStringToObject(msg.get(), "fault", faultName(t.fault));
    cJSON_AddStringToObject(msg.get(), "calibrationMessage", t.calibrationMessage);
    auto* values = cJSON_AddArrayToObject(msg.get(), "v");
    const uint32_t wifiEvent = wifiDisconnectEvent.load();
    const uint32_t disconnects = wifiEvent >> 16;
    for (size_t i = 0; i < SignalCount; ++i) {
        cJSON* value;
        switch (i) {
            case Dropped: value = cJSON_CreateNumber(dropped); break;
            case TelemetryHz: value = number(hz); break;
            case WifiDisconnects: value = cJSON_CreateNumber(disconnects); break;
            case WifiDisconnectReason:
                value = disconnects ? cJSON_CreateNumber(wifiEvent & 0xffffu) : cJSON_CreateNull();
                break;
            case WebSocketSendFailures: value = cJSON_CreateNumber(sendFailures); break;
            case WebSocketBusySkips: value = cJSON_CreateNumber(skips.total()); break;
            case WebSocketPendingSkips: value = cJSON_CreateNumber(skips.pending); break;
            case WebSocketAckSkips: value = cJSON_CreateNumber(skips.ack); break;
            case WebSocketBlockedSkips: value = cJSON_CreateNumber(skips.blocked); break;
            case WifiClientRssi:
                value = weakestRssi < 0 ? cJSON_CreateNumber(weakestRssi) : cJSON_CreateNull();
                break;
            default: value = number(t.values[i]); break;
        }
        cJSON_AddItemToArray(values, value);
    }
    return print(msg.get());
}

bool allowedOrigin(httpd_req_t* req) {
    if (httpd_req_get_hdr_value_len(req, "Origin") == 0) return true;
    char origin[64];
    return httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof origin) == ESP_OK &&
        std::strcmp(origin, "http://192.168.4.1") == 0;
}

void reportAccessPointEvent(arduino_event_id_t event, arduino_event_info_t info) {
    switch (event) {
        case ARDUINO_EVENT_WIFI_AP_STACONNECTED:
            Serial.println("Wi-Fi: client associated");
            break;
        case ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED: {
            const IPAddress address(info.wifi_ap_staipassigned.ip.addr);
            Serial.printf("Wi-Fi: DHCP assigned %s\n", address.toString().c_str());
            break;
        }
        case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED: {
            const uint32_t reason = info.wifi_ap_stadisconnected.reason;
            const uint32_t count = std::min<uint32_t>((wifiDisconnectEvent.load() >> 16) + 1, 0xffffu);
            wifiDisconnectEvent.store((count << 16) | reason);
            Serial.printf("Wi-Fi: client disconnected (reason %u)\n", static_cast<unsigned>(reason));
            break;
        }
        default:
            break;
    }
}

bool dhcpStarted() {
    auto* netif = WiFi.AP.netif();
    esp_netif_dhcp_status_t status;
    return netif && esp_netif_dhcps_get_status(netif, &status) == ESP_OK &&
        status == ESP_NETIF_DHCP_STARTED;
}

bool accessPointMatchesBuild() {
    wifi_config_t active{};
    if (esp_wifi_get_config(WIFI_IF_AP, &active) != ESP_OK) return false;
    const auto& ap = active.ap;
    const auto* name = reinterpret_cast<const char*>(ap.ssid);
    const size_t length = ap.ssid_len ? ap.ssid_len : strnlen(name, sizeof ap.ssid);
    return length == sizeof(board::ssid) - 1 &&
        std::memcmp(name, board::ssid, length) == 0 && ap.authmode == WIFI_AUTH_WPA2_PSK &&
        std::strncmp(reinterpret_cast<const char*>(ap.password), board::password, sizeof ap.password) == 0;
}
}

bool WebService::begin() {
    resetReason_ = resetReasonName(esp_reset_reason());
    Serial.printf("ESP32 reset reason: %s\n", resetReason_);
    if (LittleFS.begin(false)) {
        auto marker = LittleFS.open("/dashboard-version.txt");
        char version[sizeof(board::dashboardVersion) - 1];
        dashboardReady_ = marker && marker.size() == sizeof version &&
            marker.readBytes(version, sizeof version) == sizeof version &&
            std::memcmp(version, board::dashboardVersion, sizeof version) == 0;
    }
    Serial.printf("Firmware %s. %s\n", board::version, dashboardReady_ ?
        "Dashboard version verified." : "Dashboard missing or outdated. Run pio run -t uploadfs.");

    const IPAddress ip(192, 168, 4, 1), mask(255, 255, 255, 0);
    WiFi.persistent(false);
    WiFi.onEvent(reportAccessPointEvent, ARDUINO_EVENT_WIFI_AP_STACONNECTED);
    WiFi.onEvent(reportAccessPointEvent, ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED);
    WiFi.onEvent(reportAccessPointEvent, ARDUINO_EVENT_WIFI_AP_STADISCONNECTED);
    if (!WiFi.softAP(board::ssid, board::password, 1, false, 4, false,
                     WIFI_AUTH_WPA2_PSK, WIFI_CIPHER_TYPE_CCMP)) {
        Serial.println("Wi-Fi: access point startup failed");
        return false;
    }
    bootId_ = esp_random();
    if (!accessPointMatchesBuild()) {
        Serial.println("Wi-Fi: active access point credentials differ from the build");
        WiFi.softAPdisconnect(true);
        return false;
    }
#if defined(ARDUINO_LOLIN_C3_MINI)
    // WEMOS specifies 8.5 dBm for reliable Wi-Fi on the C3 Mini v1.0.
    if (WiFi.setTxPower(WIFI_POWER_8_5dBm)) Serial.println("Wi-Fi: C3 Mini transmit power set to 8.5 dBm");
    else Serial.println("Wi-Fi: could not set C3 Mini transmit power");
#endif
    // The ESP-IDF AP already provides 192.168.4.1 and DHCP by default.
    // Reconfiguring it unconditionally interrupts the running DHCP server.
    if ((WiFi.softAPIP() != ip || !dhcpStarted()) &&
        (!WiFi.softAPConfig(ip, ip, mask) || WiFi.softAPIP() != ip || !dhcpStarted())) {
        Serial.println("Wi-Fi: AP IPv4 or DHCP setup failed");
        return false;
    }
    Serial.printf("Wi-Fi: %s at %s (WPA2, DHCP running)\n",
                  board::ssid, WiFi.softAPIP().toString().c_str());
    Serial.printf("Wi-Fi: BSSID %s, configured passphrase verified\n", WiFi.softAPmacAddress().c_str());

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.core_id = board::networkCore;
    config.uri_match_fn = httpd_uri_match_wildcard;
    config.open_fn = [](httpd_handle_t, int fd) -> esp_err_t {
        Serial.printf("TCP: open fd=%d\n", fd);
        return ESP_OK;
    };
    config.stack_size = 8192;
    config.max_open_sockets = maxSockets;
    config.keep_alive_enable = true;
    config.keep_alive_idle = 5;
    config.keep_alive_interval = 2;
    config.keep_alive_count = 3;
    // The review's slot-pressure experiment. Refresh active WebSockets on
    // outbound progress, including clients which do not send telemetry ACKs.
    config.lru_purge_enable = SEGWAY_TEST_LRU;
    Serial.printf("HTTP: sockets=%u LRU=%d TCP keepalive=5/2/3\n",
                  unsigned(maxSockets), int(config.lru_purge_enable));
    // The asset task shares core 0 with httpd and must not be starved by it.
    assetPriority_ = config.task_priority;
    config.recv_wait_timeout = 1;
    config.send_wait_timeout = 3;
    const esp_err_t error = httpd_start(&server_, &config);
    if (error != ESP_OK) {
        Serial.printf("HTTP: startup failed (%s)\n", esp_err_to_name(error));
        return false;
    }

    httpd_uri_t ws{};
    ws.uri = "/ws";
    ws.method = HTTP_GET;
    ws.handler = websocket;
    ws.user_ctx = this;
    ws.is_websocket = true;
    // Automatic PONG writes could split a partially sent text frame.
    ws.handle_ws_control_frames = true;
    httpd_uri_t assets{};
    assets.uri = "/*";
    assets.method = HTTP_GET;
    assets.handler = serve;
    assets.user_ctx = this;
    if (httpd_register_uri_handler(server_, &ws) == ESP_OK &&
        httpd_register_uri_handler(server_, &assets) == ESP_OK) return true;
    httpd_stop(server_);
    server_ = nullptr;
    return false;
}

esp_err_t WebService::serve(httpd_req_t* req) {
    struct Asset { const char* path; const char* type; };
    constexpr Asset assets[]{
        {"/index.html", "text/html; charset=utf-8"},
        {"/style.css", "text/css; charset=utf-8"},
        {"/dashboard.js", "text/javascript; charset=utf-8"},
        {"/app.js", "text/javascript; charset=utf-8"},
        {"/scope.js", "text/javascript; charset=utf-8"}
    };
    const std::string_view uri = req->uri;
    auto path = uri.substr(0, uri.find('?'));
    if (path == "/") path = "/index.html";
    auto& web = *static_cast<WebService*>(req->user_ctx);
    for (const auto& asset : assets) {
        if (path != asset.path) continue;
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        if (!web.dashboardReady_) {
            httpd_resp_set_status(req, "503 Service Unavailable");
            return httpd_resp_sendstr(req, "Dashboard missing or outdated. Upload the matching LittleFS image, then reload this page.");
        }
        if (!web.assets_) {
            web.assets_ = xQueueCreate(maxSockets, sizeof(AssetRequest));
            if (!web.assets_) return ESP_FAIL;
            if (xTaskCreatePinnedToCore(sendAssets, "segway-assets", 6144, &web, web.assetPriority_,
                                        &web.assetTask_, board::networkCore) != pdPASS) {
                vQueueDelete(web.assets_);
                web.assets_ = nullptr;
                return ESP_FAIL;
            }
        }
        httpd_resp_set_type(req, asset.type);
        httpd_resp_set_hdr(req, "Vary", "Accept-Encoding");
        httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
        httpd_resp_set_hdr(req, "Content-Security-Policy", "default-src 'self'; connect-src 'self' ws://192.168.4.1; style-src 'self' 'unsafe-inline'");
        if (web.assetJobs_.load() >= maxAssetJobs) {
            Serial.printf("HTTP: %s deferred, %u transfers in progress\n", asset.path, unsigned(maxAssetJobs));
            httpd_resp_set_status(req, "503 Service Unavailable");
            httpd_resp_set_type(req, "text/plain; charset=utf-8");
            httpd_resp_set_hdr(req, "Retry-After", "1");
            return httpd_resp_sendstr(req, "Busy. Reload the page.");
        }
        AssetRequest job{nullptr, asset.path, acceptsGzip(req)};
        if (httpd_req_async_handler_begin(req, &job.request) != ESP_OK) return ESP_FAIL;
        ++web.assetJobs_;
        if (xQueueSend(web.assets_, &job, 0) == pdTRUE) return ESP_OK;
        --web.assetJobs_;
        httpd_req_async_handler_complete(job.request);
        return ESP_FAIL;
    }
    return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Not found");
}

// The async request owns the socket until completion. A slow file transfer
// cannot block the HTTP task from upgrading a socket or receiving commands.
void WebService::sendAssets(void* self) {
    auto& web = *static_cast<WebService*>(self);
    AssetRequest job{};
    char chunk[1024];
    while (xQueueReceive(web.assets_, &job, portMAX_DELAY) == pdTRUE) {
        auto* req = job.request;
        fs::File file;
        if (job.gzip) {
            char path[32];
            snprintf(path, sizeof path, "%s.gz", job.path);
            file = LittleFS.open(path);
            if (file) httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
        }
        if (!file) file = LittleFS.open(job.path);
        esp_err_t result = ESP_OK;
        if (!file) {
            httpd_resp_set_status(req, "503 Service Unavailable");
            httpd_resp_set_type(req, "text/plain; charset=utf-8");
            result = httpd_resp_sendstr(req, "Web files missing. Run pio run -t uploadfs.");
        } else {
            size_t remaining = file.size();
            const uint64_t deadline = esp_timer_get_time() + assetDeadlineUs;
            while (remaining && result == ESP_OK) {
                if (esp_timer_get_time() >= deadline) {
                    result = ESP_ERR_TIMEOUT;
                    break;
                }
                const size_t n = file.read(reinterpret_cast<uint8_t*>(chunk), std::min(sizeof chunk, remaining));
                if (!n || n > remaining) {
                    result = ESP_FAIL;
                    break;
                }
                result = httpd_resp_send_chunk(req, chunk, n);
                remaining -= n;
            }
            if (result == ESP_OK) result = httpd_resp_send_chunk(req, nullptr, 0);
        }
        if (result != ESP_OK) {
            Serial.printf("HTTP: %s transfer failed (0x%x)\n", job.path, unsigned(result));
            // Abort the incomplete response before returning the socket to httpd.
            shutdown(httpd_req_to_sockfd(req), SHUT_RDWR);
        }
        httpd_req_async_handler_complete(req);
        --web.assetJobs_;
    }
    vTaskDelete(nullptr);
}

void WebService::freeSession(void* data) {
    auto* session = static_cast<Session*>(data);
    session->server->app_.disconnect(session->token);
    delete session;
}

esp_err_t WebService::websocket(httpd_req_t* req) {
    auto& web = *static_cast<WebService*>(req->user_ctx);
    const int socket = httpd_req_to_sockfd(req);
    if (req->method == HTTP_GET) {
        // httpd sends "101 Switching Protocols" before it calls this handler.
        Serial.printf("WebSocket: fd=%d upgraded\n", socket);
        if (!allowedOrigin(req)) {
            Serial.printf("WebSocket: fd=%d rejected (origin)\n", socket);
            return ESP_FAIL;
        }
        const int noDelay = 1;
        if (setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof noDelay) != 0) {
            Serial.printf("WebSocket: could not enable TCP_NODELAY (errno %d)\n", errno);
        }
        uint32_t token = ++web.clientSequence_;
        if (!token) token = ++web.clientSequence_;
        auto* session = new (std::nothrow) Session{&web, token, socket};
        if (!session || !web.app_.connect(token)) {
            Serial.printf("WebSocket: fd=%d rejected (%s)\n", socket,
                          session ? "all client slots in use" : "out of memory");
            delete session;
            return ESP_FAIL;
        }
        char query[64], value[2];
        if (httpd_req_get_url_query_str(req, query, sizeof query) == ESP_OK) {
            session->compact = httpd_query_key_value(query, "compact", value, sizeof value) == ESP_OK &&
                std::strcmp(value, "1") == 0;
            session->paced = httpd_query_key_value(query, "paced", value, sizeof value) == ESP_OK &&
                std::strcmp(value, "1") == 0;
        }
        req->sess_ctx = session;
        req->free_ctx = freeSession;
        char hello[80];
        const int bytes = snprintf(hello, sizeof hello, "{\"type\":\"hello\",\"client\":%lu}", (unsigned long)token);
        if (web.send(*session, hello, bytes)) return ESP_OK;
        Serial.printf("WebSocket: fd=%d rejected (hello failed)\n", socket);
        // The handler return value is the sole close path for a failed hello.
        return ESP_FAIL;
    }
    auto* session = static_cast<Session*>(req->sess_ctx);
    if (!session || session->closing || session->closeAfterFlush) return ESP_FAIL;
    char buffer[2049];
    httpd_ws_frame_t frame{};
    frame.payload = reinterpret_cast<uint8_t*>(buffer);
    if (httpd_ws_recv_frame(req, &frame, sizeof buffer - 1) != ESP_OK || !frame.final) return ESP_FAIL;
    if (frame.type != HTTPD_WS_TYPE_TEXT) {
        if (frame.len > 125) return ESP_FAIL;
        if (frame.type == HTTPD_WS_TYPE_PONG) return ESP_OK;
        if (frame.type == HTTPD_WS_TYPE_PING) {
            return web.send(*session, buffer, frame.len, HTTPD_WS_TYPE_PONG) ? ESP_OK : ESP_FAIL;
        }
        if (frame.type == HTTPD_WS_TYPE_CLOSE) {
            // RFC 6455 section 5.5.1: answer CLOSE with CLOSE. Behind queued output,
            // broadcast() sends the reply and then shuts the socket down.
            const bool idle = session->output.empty();
            if (web.send(*session, nullptr, 0, HTTPD_WS_TYPE_CLOSE) && !idle) {
                session->closeAfterFlush = true;
                return ESP_OK;
            }
        }
        return ESP_FAIL;
    }
    if (!frame.len) return ESP_FAIL;
    buffer[frame.len] = '\0';
    return web.receive(*session, buffer, frame.len);
}

bool WebService::flush(Session& session) {
    auto& out = session.output;
    if (out.empty()) return true;
    const int fd = session.socket;
    if (out.stalled(esp_timer_get_time())) {
        Serial.printf("WebSocket: fd=%d stalled, %u bytes left\n", fd, unsigned(out.remaining()));
        ++sendFailures_;
        return false;
    }
    const int ready = writable(fd);
    if (!ready) return true;
    const auto sent = ready > 0 ? ::send(fd, out.data(), out.remaining(), MSG_DONTWAIT) : -1;
    if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return true;
    if (sent <= 0) {
        Serial.printf("WebSocket: fd=%d write failed (errno %d)\n", fd, sent ? errno : 0);
        ++sendFailures_;
        return false;
    }
    const uint64_t now = esp_timer_get_time();
    httpd_sess_update_lru_counter(server_, fd);
    if (out.advance(sent, now) && session.sendingTelemetry) {
        session.sendingTelemetry = false;
        session.awaitingTelemetry = session.paced;
        session.telemetrySentUs = now;
        session.rate.completed(now);
        if (!session.firstTelemetryLogged) {
            Serial.printf("WebSocket: fd=%d first telemetry sent, paced=%d\n", fd, int(session.paced));
            session.firstTelemetryLogged = true;
        }
    }
    return true;
}

bool WebService::send(Session& session, const char* data, size_t size, uint8_t opcode) {
    const bool idle = session.output.empty();
    if (!session.output.push(opcode, data, size, esp_timer_get_time())) {
        Serial.printf("WebSocket: fd=%d cannot queue %u bytes\n", session.socket, unsigned(size));
        ++sendFailures_;
        return false;
    }
    return !idle || flush(session);
}

bool WebService::ack(Session& session, uint32_t id, bool ok, const char* message) {
    const auto msg = jsonObject();
    cJSON_AddStringToObject(msg.get(), "type", "ack");
    cJSON_AddNumberToObject(msg.get(), "id", id);
    cJSON_AddBoolToObject(msg.get(), "ok", ok);
    cJSON_AddStringToObject(msg.get(), "message", message);
    const auto payload = print(msg.get());
    return payload && send(session, payload.get(), std::strlen(payload.get()));
}

esp_err_t WebService::receive(Session& session, const char* data, size_t len) {
    const Json msg(cJSON_ParseWithLengthOpts(data, len + 1, nullptr, true), cJSON_Delete);
    const auto* command = cJSON_GetStringValue(field(msg.get(), "type"));
    if (!command) return ESP_FAIL;
    const auto is = [&](const char* value) { return std::strcmp(command, value) == 0; };
    if (is("configRequest")) {
        session.needsConfig = true;
        return ESP_OK;
    }
    if (is("telemetryAck")) {
        const auto* seq = field(msg.get(), "seq");
        if (session.awaitingTelemetry && cJSON_IsNumber(seq) &&
            cJSON_GetNumberValue(seq) == session.telemetrySequence) {
            session.awaitingTelemetry = false;
        }
        return ESP_OK;
    }
    const uint32_t client = session.token;
    const double rawId = cJSON_GetNumberValue(field(msg.get(), "id"));
    const uint32_t id = rawId >= 1 && rawId <= UINT32_MAX && rawId == std::floor(rawId) ?
        static_cast<uint32_t>(rawId) : 0;

    if (is("drive")) {
        const double x = cJSON_GetNumberValue(field(msg.get(), "turn"));
        const double y = cJSON_GetNumberValue(field(msg.get(), "forward"));
        if (std::isfinite(x) && std::isfinite(y) && std::abs(x) <= 1 && std::abs(y) <= 1) {
            app_.drive(client, y, x);
        }
        return ESP_OK;
    }
    if (is("stop") || is("estop")) {
        app_.stop(is("estop"));
        return ack(session, id, true, "Stop requested") ? ESP_OK : ESP_FAIL;
    }
    const auto reject = [&](const char* reason) {
        return ack(session, id, false, reason) ? ESP_OK : ESP_FAIL;
    };
    if (!id) return reject("Missing request ID");
    if (pending_.id) return reject("Another command is in progress");

    constexpr struct { const char* name; Action action; } actions[]{
        {"arm", Action::Arm}, {"tune", Action::Tune}, {"configure", Action::Configure},
        {"reset", Action::Reset}, {"resetIntegral", Action::ResetIntegral},
        {"calibrate", Action::Calibrate}, {"zero", Action::Zero},
        {"save", Action::Save}, {"load", Action::Load}, {"defaults", Action::Defaults},
        {"disturb", Action::Disturb}, {"restartWave", Action::RestartWave},
        {"telemetryRate", Action::TelemetryRate}, {"autoBalance", Action::AutoBalance},
        {"rearm", Action::Rearm}, {"enableDrive", Action::EnableDrive},
        {"disableDrive", Action::DisableDrive}, {"captureNeutral", Action::CaptureNeutral}
    };
    for (const auto& entry : actions) {
        if (!is(entry.name)) continue;
        const auto status = app_.status();
        auto next = status.settings;
        if ((entry.action == Action::Tune || entry.action == Action::Configure ||
             entry.action == Action::TelemetryRate || entry.action == Action::AutoBalance) &&
            !readPatch(field(msg.get(), "values"), next, entry.action)) {
            return reject("Settings out of range or inconsistent");
        }
        if (entry.action == Action::Load && !store_.load(next)) return reject("No valid saved configuration");
        if (entry.action == Action::Defaults) next = {};
        if (!app_.submit({entry.action, id, client, status.sample.revision, next})) return reject("Control task busy");
        pending_ = {id, client, entry.action == Action::Save};
        return ESP_OK;
    }
    return reject("Unknown command");
}

void WebService::poll() {
    if (!server_) return;
    // Keep flash writes out of the httpd work callback. Only one settings
    // request can be pending. The atomic state hands the snapshot to poll().
    if (saveState_.load() == SaveState::Requested) {
        const bool ok = store_.save(toSave_);
        app_.finishSave();
        saveState_.store(ok ? SaveState::Saved : SaveState::Failed);
    }
    const uint64_t now = esp_timer_get_time();
    if (now >= nextWifiSampleUs_) {
        nextWifiSampleUs_ = now + 1000000;
        wifi_sta_list_t stations{};
        int weakest = 0;
        if (esp_wifi_ap_get_sta_list(&stations) == ESP_OK) {
            for (int i = 0; i < stations.num; ++i) {
                weakest = std::min<int>(weakest, stations.sta[i].rssi);
            }
        }
        weakestStationRssi_.store(weakest);
    }
    if (workQueued_.exchange(true)) return;
    if (httpd_queue_work(server_, work, this) != ESP_OK) workQueued_ = false;
}

void WebService::work(void* self) {
    auto& web = *static_cast<WebService*>(self);
    const uint64_t start = esp_timer_get_time();
    web.broadcast();
    const uint64_t now = esp_timer_get_time();
    web.maxWorkUs_ = std::max(web.maxWorkUs_, uint32_t(now - start));
    if (now >= web.nextReportUs_) {
        web.nextReportUs_ = now + 1000000;
        Serial.printf("HTTP: clients=%u/%u peak=%u max_work_us=%u balance_stack_free=%u "
                      "asset_stack_free=%u heap_min=%u\n",
                      unsigned(web.clientCount_), unsigned(maxSockets),
                      unsigned(web.peakClients_), unsigned(web.maxWorkUs_),
                      unsigned(web.app_.stackHeadroom()),
                      unsigned(web.assetTask_ ? uxTaskGetStackHighWaterMark(web.assetTask_) : 0),
                      unsigned(esp_get_minimum_free_heap_size()));
        web.maxWorkUs_ = web.peakClients_ = 0;
    }
    web.workQueued_ = false;
}

void WebService::broadcast() {
    const auto state = app_.status();
    const auto& t = state.sample;
    Receipt receipt{};
    uint32_t recipient = 0;
    if (pending_.id && state.receipt.id == pending_.id) {
        receipt = state.receipt;
        if (pending_.save && receipt.ok) {
            const auto save = saveState_.load();
            if (save == SaveState::Idle) {
                toSave_ = state.settings;
                saveState_.store(SaveState::Requested);
                receipt.id = 0;
            } else if (save == SaveState::Requested) {
                receipt.id = 0;
            } else {
                const bool saved = save == SaveState::Saved;
                receipt = {receipt.id, saved ? "Saved to ESP32" : "Flash write failed", saved};
                saveState_.store(SaveState::Idle);
            }
        }
        if (receipt.id) {
            recipient = pending_.client;
            pending_ = {};
        }
    }

    size_t count = maxSockets;
    int sockets[maxSockets];
    if (httpd_get_client_list(server_, &count, sockets) != ESP_OK) return;
    clientCount_ = count;
    peakClients_ = std::max(peakClients_, clientCount_);
    const uint64_t now = esp_timer_get_time();
    const uint64_t period = 1000000u / state.settings.telemetryHz;
    const uint64_t slots = lastSlot_ ? (now - lastSlot_) / period : 1;
    if (slots) {
        lastSlot_ = lastSlot_ ? lastSlot_ + slots * period : now;
        sequence_ += slots;
        dropped_ += slots - 1;
    }
    JsonText config(nullptr, cJSON_free);
    JsonText compactConfig(nullptr, cJSON_free);
    // Build the telemetry JSON once per slot for every session that reports the
    // same connection rate. The rate is rounded to 0.1 Hz so that sessions match.
    JsonText sample(nullptr, cJSON_free);
    float sampleHz = NAN;
    for (size_t i = 0; i < count; ++i) {
        const int socket = sockets[i];
        if (httpd_ws_get_fd_info(server_, socket) != HTTPD_WS_CLIENT_WEBSOCKET) continue;
        auto* session = static_cast<Session*>(httpd_sess_get_ctx(server_, socket));
        if (!session || session->closing) continue;
        // Outside a request handler only shut down the failed socket. httpd
        // then owns cleanup on EOF, with no deferred close against a reused fd.
        const auto abortSession = [&] {
            session->closing = true;
            shutdown(socket, SHUT_RDWR);
        };
        if (!flush(*session)) {
            abortSession();
            continue;
        }
        if (session->closeAfterFlush) {
            if (session->output.empty()) abortSession();
            continue;
        }
        if (session->output.empty() && (session->needsConfig || session->schemaRevision != t.revision)) {
            auto& payload = session->compact ? compactConfig : config;
            if (!payload) payload = schema(state, bootId_, resetReason_, session->compact);
            if (!payload || !send(*session, payload.get(), std::strlen(payload.get()))) {
                abortSession();
                continue;
            }
            session->schemaRevision = t.revision;
            session->needsConfig = false;
        }
        if (recipient == session->token && !ack(*session, receipt.id, receipt.ok, receipt.message)) {
            abortSession();
            continue;
        }
        if (!slots) continue;
        if (session->awaitingTelemetry && now >= session->telemetrySentUs + telemetryAckTimeoutUs) {
            session->awaitingTelemetry = false;
        }
        // Attribute each skipped slot to exactly one reason. Only legacy
        // clients explicitly requesting paced=1 wait for an acknowledgement.
        if (!session->output.empty()) {
            ++skips_.pending;
            continue;
        }
        if (session->awaitingTelemetry) {
            ++skips_.ack;
            continue;
        }
        if (writable(socket) == 0) {
            ++skips_.blocked;
            continue;
        }
        const float hz = std::round(session->rate.hz * 10.f) / 10.f;
        if (!sample || !(hz == sampleHz || (std::isnan(hz) && std::isnan(sampleHz)))) {
            sample = telemetry(state, sequence_, dropped_, hz, sendFailures_, skips_,
                               weakestStationRssi_.load());
            sampleHz = hz;
        }
        if (sample) {
            session->sendingTelemetry = true;
            session->telemetrySequence = sequence_;
            if (!send(*session, sample.get(), std::strlen(sample.get()))) abortSession();
        }
    }
}
