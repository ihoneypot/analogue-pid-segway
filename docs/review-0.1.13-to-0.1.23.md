# Firmware review: analogue-pid-segway 0.1.13 to 0.1.23

| | |
|---|---|
| Repository | `ihoneypot/analogue-pid-segway` |
| Branch reviewed | `fix/segway-balance-connectivity` (HEAD `a9bf614`, firmware 0.1.23) |
| Baseline | `9bbab22` (firmware 0.1.13, last version reported to work) |
| Date | 2026-12-12 |
| Related pull request | [#1 (draft)](https://github.com/ihoneypot/analogue-pid-segway/pull/1), branch `review/websocket-connectivity` |
| Hardware tested | No. All results come from code reading, ESP-IDF source reading and compile checks. |

## 1. Summary

Since 0.1.14 the dashboard shows no data and the web pages time out. The browser reports "Connection closed before receiving a handshake response" for `ws://192.168.4.1/ws`.

- The code alone does not prove one root cause. In 0.1.14, `src/web.cpp` changed by one line (`config.core_id = 0`). The other changes are the port to the dual-core ESP32 DevKit V1.
- Four defects are confirmed. One of them (F1, added in 0.1.17) stops the telemetry for a connection after a single missing acknowledgement. Another one (F7) makes every dashboard file return 503 when the LittleFS image is built from a Windows clone.
- Two candidate causes for the original failure remain: the HTTP server task is blocked by `broadcast()` (F2), and all httpd session slots are in use (F3). A hardware test can separate them (Section 7).
- The port itself (pins, gptimer, cross-core data) has no blocking defect (F9).
- Draft PR #1 contains four small fixes: F1, F4 (logging), F5 and F7. It was compiled for both environments without warnings. It was not run on hardware.

## 2. Scope and method

- Reviewed: every commit from `9bbab22` (0.1.13) to `a9bf614` (0.1.23) in `src/`, `include/`, `data/`, `platformio.ini` and `scripts/`.
- The ESP-IDF HTTP server source (`esp_http_server`, IDF 5.3.1 copy on the review machine) was read to check the WebSocket handshake order.
- Both PlatformIO environments were built (`esp32doit-devkit-v1`, `lolin_c3_mini`), and the LittleFS image was built (`buildfs`).
- Two independent AI review agents examined the network side and the hardware/control side. A panel of five external language models (GitHub Copilot, DeepSeek, NVIDIA Nemotron, Azure OpenAI, Gemini) then challenged the combined findings. Their agreement is in Section 9. Claims from the panel that conflict with the ESP-IDF source were not used.

## 3. Evidence from the serial log and the browser

- The log matches the 0.1.17 dashboard image: `index.html` is 11159 bytes and `app.js` is 23813 bytes, and the browser loads `app.js?v=10`. The lines that start with `TCP: open` and `HTTP:` are local trace prints. They are not in Git.
- The four asset requests on fds 51 to 54 succeed. After that, `TCP: open fd=55` repeats every 3 to 25 s, and no request line follows it. The WebSocket handler has no print in 0.1.17, so the log cannot show whether the handler ran.
- The two `app.js:540` errors ("WebSocket is closed before the connection is established") come from the client watchdog. It calls `ws.close()` when no telemetry has arrived for 4 s, also on a socket that is still connecting.
- The `app.js:377` errors ("Connection closed before receiving a handshake response") mean that the browser received no "101 Switching Protocols" reply before the connection closed.
- At 109 s a client associates again and receives a new address (192.168.4.3). Sessions of a client that left without FIN or RST stay open in httpd (see F3).

### Where the handshake can fail

ESP-IDF sends the 101 reply inside `httpd_uri()` before it calls the registered handler (`httpd_uri.c`, lines 311 to 329 in IDF 5.3.1). The checks in `websocket()` (origin, client slots, hello frame) run after the 101 reply. They therefore cannot cause the `app.js:377` message.

```mermaid
flowchart TD
    A["Browser opens TCP to port 80"] --> B["httpd accepts socket, open_fn runs"]
    B --> C{"httpd task free to read?"}
    C -- "no: blocked in broadcast() or asset send" --> X1["Request waits, client watchdog closes after 4 s"]
    C -- "yes" --> D["Parse GET /ws headers"]
    D --> E["httpd_uri() sends 101 Switching Protocols"]
    E -- "write fails or socket closed first" --> X2["Browser: closed before handshake response"]
    E --> F["websocket() handler: origin, client slot, hello frame"]
    F -- "returns ESP_FAIL" --> X3["Socket closed after 101"]
    F --> G["Config frame, then telemetry"]
```

The browser message points to the steps before `websocket()`: the socket was closed before httpd dispatched the request, or the 101 write failed. One panel member noted that the browser message alone does not prove a clean close with zero bytes on the wire. A packet capture settles this (Section 7, step 2).

## 4. Findings

| ID | Severity | Status | Finding | Location | Action |
|---|---|---|---|---|---|
| F1 | Major | Confirmed | Paced telemetry stops for good after one missing acknowledgement (added in 0.1.17). | `src/web.cpp` `broadcast()`, `receive()`; `data/app.js` | Fixed in PR #1 (server side) |
| F2 | Major | Mechanism confirmed, impact not measured | `broadcast()` blocks the single httpd task for up to 1.5 s. | `src/web.cpp` `work()`, `broadcast()`, `writeFrame()` | Recommendation |
| F3 | Major | Suspected | All six httpd session slots can be in use; no LRU purge and no TCP keep-alive. | `src/web.cpp` `begin()` | Hardware test |
| F4 | Major (diagnostics) | Confirmed | Handshake failures are invisible: httpd warnings are compiled out, and the handler fails silently. | `src/web.cpp` `websocket()` | Logging in PR #1 |
| F5 | Major (process) | Confirmed | The ESP32 build platform is not pinned. | `platformio.ini` | Fixed in PR #1 |
| F6 | Minor | Confirmed | 0.1.22 opens one TCP connection per asset and reads each file into one heap block. | `src/web.cpp` `serve()` | Recommendation |
| F7 | Major on Windows | Confirmed | A Windows checkout changes the dashboard version marker, and every asset then returns 503. | `data/dashboard-version.txt`, `begin()` | Fixed in PR #1 |
| F8 | Minor | Suspected | A failed hello frame closes the session twice; the queued close can reach a newer session. | `src/web.cpp` `send()`, `websocket()` | Recommendation |
| F9 | Info | Confirmed | Port to the ESP32 DevKit V1: no blocking defect. | `include/board.h`, `src/application.cpp`, `src/encoders.cpp` | Notes only |

### F1: paced telemetry deadlock (0.1.17)

After `broadcast()` sends a frame to a paced session, it sets `awaitingTelemetry` and sends nothing more to that session. Only a `telemetryAck` with the same `seq` clears the flag, and there is no timeout. The client sends the acknowledgement only when `connected` is true and `frame.rev === config.revision`, and only after `displayFrame()` returns. A revision mismatch or an exception in `displayFrame()` therefore stops the telemetry until the 4 s client watchdog reconnects. The result is "no data" on a connection that is still open.

- PR #1: the server clears `awaitingTelemetry` 500 ms after the last paced frame.
- Recommended client change (needs a dashboard version bump and a new LittleFS image): send the acknowledgement before `displayFrame()`, and request a new config frame when the revision does not match.

### F2: blocking work on the httpd task

`poll()` queues `work()` with `httpd_queue_work()`, so `broadcast()` runs on the httpd task itself. The waits inside it are 1.5 s for a config frame, 0.5 s for a hello or ack frame, 0.5 s in `sendWebSocketBytes()` and 25 ms per telemetry frame. Since 0.1.22, `send_wait_timeout` allows 3 s per asset send. During any of these waits httpd accepts no connection and reads no request. Page loads and WebSocket handshakes can then wait past the 4 s client watchdog.

- Recommended: no waits inside `work()`. Write only when the socket is writable, and keep the unsent rest of a started frame per session.

### F3: httpd session slots

`max_open_sockets` is 6, and `lru_purge_enable` and `keep_alive_enable` keep their IDF default (false). When six sessions are open, httpd stops selecting the listen socket, so a new connection waits in the TCP backlog. A client that leaves without FIN or RST (for example after the Wi-Fi re-association at 109 s) keeps its sessions open. The log shows four keep-alive sockets plus the WebSocket, so a full table was not reached in this log. F3 can add to the failure over time, and the same settings were already in 0.1.13.

- Test before a change: enable `lru_purge_enable` and `keep_alive_enable` (Section 7, step 4). With LRU purge, httpd closes the least recently used session when all slots are in use, and that can be a live WebSocket. TCP keep-alive finds a dead peer only after several seconds, which is longer than the 4 s client watchdog.

### F4: diagnostics

The prebuilt Arduino-ESP32 libraries set `CONFIG_LOG_MAXIMUM_LEVEL` to 1 (ERROR). The httpd warnings ("uri handler execution failed" and the parse errors) are therefore not in the binary, and `esp_log_level_set()` cannot enable them. `websocket()` returned `ESP_FAIL` on four paths without a message.

- PR #1: `websocket()` prints `WebSocket: fd=N upgraded` at entry and one line for each rejection. A failed connection without an "upgraded" line was closed before dispatch.

### F5: unpinned platform

`[env:esp32doit-devkit-v1]` uses `platform = espressif32`, which resolves to the newest platform installed on each machine. On the review machine it resolved to pioarduino 55.3.39 (Arduino-ESP32 3.3.9, ESP-IDF 5.5.4). The C3 environment is pinned to pioarduino 55.03.38-1 (Arduino-ESP32 3.3.8, ESP-IDF 5.5.4). The code needs Arduino-ESP32 3.x (`gptimer`, the 8-argument `softAP()`, `WiFi.AP.netif()`).

- PR #1: the ESP32 environment uses the same pinned release as the C3 environment.
- On the review machine both environments use ESP-IDF 5.5.4, so a framework difference is not a likely cause there. Other machines can resolve to other versions.

### F6: asset serving in 0.1.22

Each asset response sends `Connection: close` and calls `httpd_sess_trigger_close()`. Every asset then needs a new TCP connection, and the close goes through the httpd control-socket queue. `serve()` reads the whole file into `new char[size]`, which needs one contiguous heap block (about 24 KB for the uncompressed `app.js` fallback in 0.1.22).

- Recommended: send the file in fixed-size chunks and keep HTTP keep-alive, or measure the heap before and after a page load.

### F7: line endings of the dashboard marker

`data/dashboard-version.txt` is stored as `14\n` (3 bytes). Git for Windows with `core.autocrlf=true` checks it out as `14\r\n` (4 bytes). This was reproduced on the review machine. `WebService::begin()` accepts the dashboard only when the marker has exactly `sizeof(board::dashboardVersion) - 1` bytes (3), so a LittleFS image built from that clone makes every asset return 503 "Dashboard missing or outdated". The defect predates 0.1.14.

- PR #1: `.gitattributes` with `data/** text eol=lf`. Existing Windows clones need a fresh checkout of `data/`.

### F8: double close after a failed hello frame

When the hello frame fails, `WebService::send()` calls `shutdown()` and queues `httpd_sess_trigger_close()`, and the handler also returns `ESP_FAIL`, so httpd closes the session at once. The queued close can arrive after a new connection has taken the same session slot. ESP-IDF skips the close only for a session that has not processed a request yet.

- Recommended: on this path, return `ESP_FAIL` without the extra `shutdown()` and `httpd_sess_trigger_close()`.

### F9: port to the ESP32 DevKit V1

- Pins: no pin is used twice. The map avoids strapping pins (0, 2, 5, 12, 15), flash pins (6 to 11), input-only pins (34 to 39) and the DAC pins 25 and 26. ADC2 pins (4, 13, 14, 27) are used as digital pins only.
- Control timer: the gptimer setup order, `vTaskNotifyGiveFromISR()` and the period change are correct.
- Cross-core data: all `WebService` state stays on the httpd task, `workQueued_` and the RSSI value are atomic, and `Status` is copied under the spinlock. No race was found.
- Notes: the GPIO glitch filter is compiled out on the classic ESP32 and nothing replaces it; the balance task stack (6144 bytes) has no high-water check; GPIO 16 and 17 are not free on WROVER modules; the task watchdog config `{500, 0, true}` does not watch the idle tasks.

## 5. Assessment of the commits after 0.1.14

| Version | Commit | Change | Effect |
|---|---|---|---|
| 0.1.15 | `9c8c4a1` | Retry partial WebSocket writes, compact config frame | Correct for short writes when a frame is larger than the free TCP send buffer (5744 bytes by default). Raises the config wait to 1.5 s on the httpd task (F2). |
| 0.1.16 | `02707ad` | Move motor pins off the DAC pins 25 and 26 | Correct; needs rewiring. No network effect. |
| 0.1.17 | `b38123c` | Paced telemetry | Shorter telemetry wait (25 ms). Adds the deadlock F1. |
| 0.1.22 | `2190fbb` | gzip assets, `Connection: close`, 3 s send timeout | Frees session slots after each asset. Adds F6 and a longer wait on the httpd task (F2). |
| 0.1.23 | `a9bf614` | Split `app.js` into `dashboard.js` and `app.js` | One more connection per page load. No WebSocket change. |

None of these commits changes the step where the handshake fails (Section 3).

## 6. Changes in PR #1

| Commit | Change | Finding |
|---|---|---|
| Expire the paced telemetry wait after 500 ms | `broadcast()` clears `awaitingTelemetry` 500 ms after the last paced frame. | F1 |
| Log the WebSocket handshake result | `websocket()` prints one line at entry and one line for each rejection. | F4 |
| Pin the ESP32 DevKit platform to the C3 release | `[env:esp32doit-devkit-v1]` uses pioarduino 55.03.38-1. | F5 |
| Keep LF line endings in the dashboard files | New `.gitattributes` with `data/** text eol=lf`. | F7 |

The firmware version (0.1.23) and the dashboard version (14) are unchanged. The data files are unchanged, so the current LittleFS image stays valid.

## 7. Hardware test plan

1. Flash PR #1 and the matching LittleFS image. For each failed WebSocket attempt, look for `WebSocket: fd=N upgraded` on the serial port. No line means the socket closed before dispatch; continue with steps 2 to 4. A "rejected" line gives the reason.
2. Capture packets on the PC with the Wireshark filter `ip.addr == 192.168.4.1 && tcp.port == 80`. Check that `GET /ws` leaves the PC, and check whether a FIN or RST arrives before a 101 reply.
3. Print the `httpd_get_client_list()` count and the longest `work()` duration once per second. A count of 6 supports F3. A duration above 1 s supports F2.
4. Build a test version with `config.lru_purge_enable = true` and `config.keep_alive_enable = true` (idle 5 s, interval 2 s, count 3). Reload the page 10 times, then switch the phone Wi-Fi off and on, and reload again.
5. Build `fede026` (0.1.14) with `web.poll()` called from `loop()`, without `config.core_id` and without the `segway-net` task. If the WebSocket then works, the task layout of 0.1.14 is involved.
6. Send a handshake without a browser:

   ```
   curl -i -N -H "Connection: Upgrade" -H "Upgrade: websocket" -H "Sec-WebSocket-Version: 13" -H "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==" "http://192.168.4.1/ws?compact=1&paced=1"
   ```

   The expected first line is `HTTP/1.1 101 Switching Protocols`.

## 8. Verification

| Check | Result |
|---|---|
| `pio run -e esp32doit-devkit-v1` on `a9bf614` (unpinned, resolved to pioarduino 55.3.39) | Success |
| `pio run -e esp32doit-devkit-v1 -t buildfs` on `a9bf614` | Success |
| `pio run -e esp32doit-devkit-v1` on PR #1 (clean build, pioarduino 55.03.38-1) | Success, no compiler warnings |
| `pio run -e lolin_c3_mini` on PR #1 | Success, no compiler warnings |
| Host smoke test (`test/smoke.cpp`) | Not run: no host C++ compiler on the review machine. PR #1 does not change the files that it covers. |
| Hardware test | Not done |

## 9. Review agreement

The panel answered on the combined findings. "Agree" means agreement with the mechanism; "partly" means agreement with a correction or a reservation.

| Finding | Copilot | DeepSeek | Nemotron | Azure OpenAI | Gemini |
|---|---|---|---|---|---|
| F1 | Agree | Agree | Agree | Agree | Agree |
| F2 | Agree | Agree | Partly (impact) | Partly (impact not shown) | Agree |
| F3 | Agree | Agree | Agree | Partly (plausible, not proven) | Agree |
| F4 | Partly | Agree | Agree | Partly | Agree |
| F5 | Agree | Agree | Agree | Agree | Agree |
| F6 | Agree | Agree | Agree | Agree | Agree |
| F7 | Agree | Agree | Agree | Agree | Agree |
| F9 | Partly (stack, watchdog) | Agree | Agree | Partly | Agree |

Dissent: Azure OpenAI advised against enabling `lru_purge_enable` before the slot count is measured, because LRU purge can close a live WebSocket. For this reason F3 is a hardware test (Section 7, step 4) and not a change in PR #1. F8 was raised by the panel (Azure OpenAI, DeepSeek) and was not part of the reviewed list.

## 10. Status after firmware 0.1.26

The author merged PR #1 and then wrote 0.1.24 and 0.1.25. Firmware 0.1.26 fixes the remaining findings and the findings of a second review of 0.1.24 and 0.1.25.

| ID | Status | Fixed in |
|---|---|---|
| F1 | Fixed. The dashboard no longer requests pacing. It asks for a new config frame (`configRequest`) when the revision does not match. The 500 ms acknowledgement timeout stays for `paced=1` clients. | PR #1, 0.1.25 |
| F2 | Fixed. Each WebSocket session has a non-blocking output queue (`WebSocketOutput`), and a separate task sends the dashboard files. `work()` does not wait. | 0.1.24 |
| F3 | Under test. `lru_purge_enable` (`SEGWAY_TEST_LRU`, default 1) and TCP keep-alive (5/2/3 s) are on. Active WebSocket sessions refresh their LRU counter on each write. | 0.1.24 |
| F4 | Fixed. Handshake prints, `open_fn` print and a 1 s report line. | PR #1, 0.1.24 |
| F5 | Fixed. | PR #1 |
| F6 | Fixed. Files are sent in 1 KB chunks with HTTP keep-alive. | 0.1.24 |
| F7 | Fixed. | PR #1 |
| F8 | Fixed. A failed hello frame closes only through the handler return value. Outside a handler, a failed session is only shut down. | 0.1.24 |
| F9 | Pin map checked at compile time (`static_assert` in `include/board.h`). The 1 s report line shows the free stack of the control task and the asset task, and the minimum free heap. `docs/bringup.md` recommends an RC filter or a Schmitt-trigger buffer for the encoders on the DevKit. The task watchdog configuration is unchanged. | 0.1.26 |

### Findings of the review of 0.1.24 and 0.1.25

| ID | Severity | Finding | Fix in 0.1.26 |
|---|---|---|---|
| G1 | High | ESP-IDF 5.5 keeps an async request socket out of the LRU selection. If all six sessions are asset transfers and a seventh connection arrives, the listen socket stays readable, no session can be purged, and the httpd task loops on core 0. The asset task and `segway-net` (priority 2) then cannot run. | At most four asset transfers run at once (`maxAssetJobs`). A further asset request gets 503 with `Retry-After: 1`. The asset task runs at the httpd task priority. |
| G2 | Medium (not measured) | The telemetry JSON was built once per session in each slot. | One JSON per slot for all sessions with the same rate. `TelemetryHz` is rounded to 0.1 Hz. |
| G3 | Low | A CLOSE frame that arrived while output was queued got no CLOSE reply (RFC 6455, section 5.5.1). | The CLOSE reply is queued. `broadcast()` shuts the socket down after the reply is sent. |
| G4 | Low | One slow client could hold the single asset task for a long time, because each chunk can wait `send_wait_timeout` (3 s). | A whole file transfer stops after 15 s. |
| G5 | Low | `SEGWAY_TEST_LRU`, the `open_fn` print and the 1 s report are diagnostics. | Not changed. They are needed for the hardware test. Remove them after the test. |

### Verification of 0.1.26

- `pio run -e esp32doit-devkit-v1` and `pio run -e lolin_c3_mini`: success, no compiler warnings.
- Host smoke test (`g++ -std=c++17 -Wall -Wextra`, `test/smoke.cpp`): passes.
- The pin check fails the build when a test copy of `board.h` assigns GPIO 13 twice.
- No hardware test was done. Section 7, steps 3 and 4, still apply. The report line now also shows `balance_stack_free`, `asset_stack_free` and `heap_min`.
