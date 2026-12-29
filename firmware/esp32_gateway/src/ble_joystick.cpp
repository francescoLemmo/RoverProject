/**
 * @file    ble_joystick.cpp
 * @brief   NimBLE-Arduino v2.x BLE HID Client (HOGP) and 8BitDo Ultimate 2C
 *          Wireless parser on ESP32-S3-N16R8 (ICD v5.0 sections 2, 5 & 8.4).
 *
 *          Embedded / MISRA C++:2023 subset discipline (Mixed-Criticality):
 *          - Compiled with -fno-exceptions -fno-rtti (no exceptions, no RTTI).
 *          - Isolated on Core 0 behind the pure-C API in ble_joystick.h so the
 *            Core 1 CAN <-> UART2 real-time bridge remains free from interference.
 *          - FreeRTOS mutex, host task TCB/stack, and the single NimBLEClient
 *            instance are statically / boot-time allocated once and reused
 *            across reconnections (no createClient/deleteClient heap churn).
 *          - Steady-state HID notification callback performs only fixed-size
 *            static copies and integer arithmetic (zero dynamic allocation).
 *
 *          Verified 8BitDo Ultimate 2C Wireless HID Report ID 1 (10 bytes):
 *          - B0: Hat Switch (bits 0..3; 0x0F = neutral)
 *          - B1: Left Stick X  (0x00 = full left  -> -1000, 0xFF = full right -> +1000)
 *          - B2: Left Stick Y  (0x00 = full up    -> +1000, 0xFF = full down  -> -1000)
 *          - B3: Right Stick X (unused)
 *          - B4: Right Stick Y (unused)
 *          - B5: Right Trigger (unused)
 *          - B6: Left Trigger  (unused)
 *          - B7: Buttons 1..8  (0x02 = 'B'     -> BTN1 Emergency Stop)
 *          - B8: Buttons 9..16 (0x08 = 'Start' -> BTN2 Rearm)
 *          - B9: Battery Strength (reserved 0x00 in reports; read via 0x180F)
 *
 * @author  Team MiniRover (RTSA / EDC / AES)
 * @date    2026-12-20
 *
 * @note    Manually written module (not auto-generated).
 *
 * @copyright
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#include "ble_joystick.h"
#include "gateway_config.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include <NimBLEDevice.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

/* ========================================================================== */
/* Standard Bluetooth SIG HID-over-GATT (HOGP) & Battery Service UUIDs        */
/* ========================================================================== */
static const NimBLEUUID k_uuid_hid_service((uint16_t)0x1812U);
#if GW_BLE_RAW_DUMP
static const NimBLEUUID k_uuid_hid_report_map((uint16_t)0x2A4BU);
#endif
static const NimBLEUUID k_uuid_hid_report((uint16_t)0x2A4DU);
static const NimBLEUUID k_uuid_hid_proto_mode((uint16_t)0x2A4EU);
static const NimBLEUUID k_uuid_report_ref((uint16_t)0x2908U);
static const NimBLEUUID k_uuid_batt_service((uint16_t)0x180FU);
static const NimBLEUUID k_uuid_batt_level((uint16_t)0x2A19U);

/* ========================================================================== */
/* Static RTOS Objects & Internal Shared State                                */
/* ========================================================================== */
static StaticSemaphore_t     s_ble_mutex_buf;
static SemaphoreHandle_t     s_ble_mutex         = NULL;
static StaticTask_t          s_ble_task_tcb;
static StackType_t           s_ble_task_stack[GW_TASK_STACK_BLE_HOST];

static ble_joystick_raw_t    s_raw_state;
static ble_joystick_state_t  s_joy_state;
static volatile bool         s_link_dropped      = false;
static volatile uint16_t     s_gamepad_handle    = 0U;
static TaskHandle_t          s_estop_notify_task = NULL;

/* Instant-discovery handoff from NimBLEScanCallbacks to T_ESP_BLE_Host */
static volatile bool         s_target_found      = false;
static NimBLEAddress         s_target_addr;
static char                  s_target_name[48];
static int8_t                s_target_rssi       = 0;

#if GW_BLE_RAW_DUMP
static uint8_t               s_prev_dump[BLE_JOY_MAX_REPORT_LEN];
static uint8_t               s_prev_dump_len     = 0U;
static uint16_t              s_prev_dump_hdl     = 0U;
static uint32_t              s_last_dump_ms      = 0U;
#endif

static uint32_t ble_now_ms(void) noexcept
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/**
 * @brief Format a 6-byte BLE MAC address into a stack buffer without heap allocation.
 * @param addr NimBLEAddress (stored LSB-first in ble_addr_t::val).
 * @param buf  Destination buffer (at least 18 bytes).
 * @param size Capacity of buf in bytes.
 */
static void format_mac(const NimBLEAddress &addr, char *buf, size_t size) noexcept
{
    if ((buf == NULL) || (size < 18U)) {
        return;
    }
    const uint8_t *v = addr.getVal();
    (void)snprintf(buf, size, "%02x:%02x:%02x:%02x:%02x:%02x",
                   (unsigned)v[5], (unsigned)v[4], (unsigned)v[3],
                   (unsigned)v[2], (unsigned)v[1], (unsigned)v[0]);
}

/**
 * @brief Normalize an 8-bit unsigned HID axis [0..255] into [-1000..+1000]
 *        with symmetric +/-5% deadzone and smooth linear rescaling outside it.
 * @param raw    Raw HID axis byte (0..255, center ~127/128).
 * @param invert If true, 0 -> +1000 and 255 -> -1000 (used for stick Y).
 */
static int16_t normalize_axis(uint8_t raw, bool invert) noexcept
{
    /* Centered doubled integer [-255..+255]: 127 -> -1, 128 -> +1 (no bias) */
    int32_t centered = ((int32_t)raw * 2) - 255;
    if (invert) {
        centered = -centered;
    }

    const int32_t scaled = (centered * 1000) / 255;

    if ((scaled >= -GW_BT_JOY_DEADZONE) && (scaled <= GW_BT_JOY_DEADZONE)) {
        return 0;
    }

    /* Rescale outside deadzone so output starts smoothly from 0 without jump */
    int32_t rescaled;
    if (scaled > 0) {
        rescaled = ((scaled - GW_BT_JOY_DEADZONE) * 1000) / (1000 - GW_BT_JOY_DEADZONE);
    } else {
        rescaled = ((scaled + GW_BT_JOY_DEADZONE) * 1000) / (1000 - GW_BT_JOY_DEADZONE);
    }

    if (rescaled > 1000) {
        rescaled = 1000;
    } else if (rescaled < -1000) {
        rescaled = -1000;
    }
    return (int16_t)rescaled;
}

/**
 * @brief Reset normalized joystick state to fail-safe idle (disconnected).
 */
static void reset_joy_state_locked(void) noexcept
{
    s_raw_state.connected   = false;
    s_joy_state.joy_x       = 0;
    s_joy_state.joy_y       = 0;
    s_joy_state.btn_estop   = 0U;
    s_joy_state.btn_rearm   = 0U;
    s_joy_state.joy_valid   = 0U;
    s_joy_state.battery_pct = 0U;
}

/**
 * @brief Pure-C case-insensitive substring check (zero heap allocation).
 */
static bool contains_icase(const char *haystack, const char *needle) noexcept
{
    if ((haystack == NULL) || (needle == NULL)) {
        return false;
    }
    if (*needle == '\0') {
        return true;
    }

    const size_t hlen = strlen(haystack);
    const size_t nlen = strlen(needle);
    if (hlen < nlen) {
        return false;
    }

    for (size_t i = 0U; i <= (hlen - nlen); i++) {
        size_t j = 0U;
        while ((j < nlen) &&
               (tolower((unsigned char)haystack[i + j]) ==
                tolower((unsigned char)needle[j]))) {
            j++;
        }
        if (j == nlen) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Return true if an advertised BLE device matches our 8BitDo controller
 *        or exposes the standard BLE HID (0x1812) service.
 */
static bool is_target_gamepad(const NimBLEAdvertisedDevice *dev,
                              const char                   *name_cstr,
                              bool                          is_hid) noexcept
{
    if (dev == nullptr) {
        return false;
    }
    if (contains_icase(name_cstr, "8BitDo") || contains_icase(name_cstr, "Ultimate")) {
        return true;
    }
    return is_hid;
}

/* ========================================================================== */
/* NimBLE Scan & Client Callbacks (NimBLE-Arduino v2.x API)                   */
/* ========================================================================== */

class RoverBleScanCallbacks final : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice *dev) override
    {
        if (dev == nullptr) {
            return;
        }

        const std::string name      = dev->getName();
        const char       *name_cstr = name.c_str();
        const bool        is_hid    = dev->isAdvertisingService(k_uuid_hid_service);

        if ((name_cstr[0] != '\0') || is_hid) {
            char mac[18];
            format_mac(dev->getAddress(), mac, sizeof(mac));
            printf("[BLE_SCAN] [%s] type=%u adv=%u conn=%d RSSI=%4d | HID=%d | name='%s'\r\n",
                   mac,
                   (unsigned)dev->getAddressType(),
                   (unsigned)dev->getAdvType(),
                   dev->isConnectable() ? 1 : 0,
                   (int)dev->getRSSI(),
                   is_hid ? 1 : 0,
                   name_cstr);
        }

        if (!s_target_found && is_target_gamepad(dev, name_cstr, is_hid)) {
            if (!dev->isConnectable()) {
                printf("[BLE] Match seen but NOT connectable (hold Pair button 3s!)\r\n");
                return;
            }
            s_target_addr = dev->getAddress();
            s_target_rssi = dev->getRSSI();
            (void)snprintf(s_target_name, sizeof(s_target_name), "%s", name_cstr);
            s_target_found = true;

            /* Stop scan immediately so we connect while ADV_IND is fresh */
            NimBLEDevice::getScan()->stop();
        }
    }
};

class RoverBleClientCallbacks final : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient *pClient) override
    {
        char mac[18];
        format_mac(pClient->getPeerAddress(), mac, sizeof(mac));
        printf("[BLE] Connected to %s (handle=%u)\r\n",
               mac, (unsigned)pClient->getConnHandle());
    }

    void onConnectFail(NimBLEClient *pClient, int reason) override
    {
        char mac[18];
        format_mac(pClient->getPeerAddress(), mac, sizeof(mac));
        printf("[BLE] onConnectFail %s: rc=%d (%s)\r\n",
               mac, reason, NimBLEUtils::returnCodeToString(reason));
    }

    void onDisconnect(NimBLEClient *pClient, int reason) override
    {
        char mac[18];
        format_mac(pClient->getPeerAddress(), mac, sizeof(mac));
        printf("[BLE] Disconnected from %s (reason=%d: %s) -> joy_valid=0\r\n",
               mac, reason, NimBLEUtils::returnCodeToString(reason));

        if ((s_ble_mutex != NULL) &&
            (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(20)) == pdTRUE)) {
            reset_joy_state_locked();
            (void)xSemaphoreGive(s_ble_mutex);
        }
        s_gamepad_handle = 0U;
        s_link_dropped   = true;
    }

    bool onConnParamsUpdateRequest(NimBLEClient             *pClient,
                                   const ble_gap_upd_params *params) override
    {
        (void)pClient;
        /* Reject lazy peer parameters that would weaken BLE link-loss fail-safe (> 2.0 s) */
        const bool safe = (params->supervision_timeout <= 200U) && (params->latency <= 4U);
        printf("[BLE] %s peer conn params: itvl=%u..%u lat=%u tout=%u\r\n",
               safe ? "Accepting" : "Rejecting",
               (unsigned)params->itvl_min,
               (unsigned)params->itvl_max,
               (unsigned)params->latency,
               (unsigned)params->supervision_timeout);
        return safe;
    }

    void onAuthenticationComplete(NimBLEConnInfo &connInfo) override
    {
        printf("[BLE] Auth complete: encrypted=%d bonded=%d authenticated=%d\r\n",
               connInfo.isEncrypted() ? 1 : 0,
               connInfo.isBonded() ? 1 : 0,
               connInfo.isAuthenticated() ? 1 : 0);
    }

    void onConfirmPasskey(NimBLEConnInfo &connInfo, uint32_t passkey) override
    {
        printf("[BLE] Auto-confirming passkey: %06lu\r\n", (unsigned long)passkey);
        (void)NimBLEDevice::injectConfirmPasskey(connInfo, true);
    }
};

static RoverBleScanCallbacks   s_scan_cb;
static RoverBleClientCallbacks s_client_cb;

/**
 * @brief Called by NimBLE host task (Core 0) whenever an HID Input Report arrives.
 *        Zero dynamic allocation: fixed-size static buffer copies & integer math only.
 */
static void hid_notify_cb(NimBLERemoteCharacteristic *pChr,
                          uint8_t                    *pData,
                          size_t                      length,
                          bool                        isNotify)
{
    (void)isNotify;

    if ((pChr == nullptr) || (pData == nullptr) || (length == 0U)) {
        return;
    }

    const uint32_t now_ms = ble_now_ms();
    const uint16_t handle = pChr->getHandle();
    const uint8_t  copy_n = (length > BLE_JOY_MAX_REPORT_LEN)
                                ? (uint8_t)BLE_JOY_MAX_REPORT_LEN
                                : (uint8_t)length;

    /* Accept primary Gamepad Report ID 1 handle (fallback to len >= 9 if unknown) */
    const bool is_gamepad_report =
        ((s_gamepad_handle != 0U) && (handle == s_gamepad_handle) &&
         (length >= GW_BLE_HID_REPORT_MIN_LEN)) ||
        ((s_gamepad_handle == 0U) && (length >= GW_BLE_HID_REPORT_MIN_LEN));

    bool trigger_urgent_estop = false;

    if ((s_ble_mutex != NULL) &&
        (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(5)) == pdTRUE)) {
        s_raw_state.last_report_ms = now_ms;
        s_raw_state.report_count++;
        s_raw_state.char_handle    = handle;
        s_raw_state.report_len     = copy_n;
        memcpy(s_raw_state.report, pData, copy_n);

        if (is_gamepad_report) {
            const uint8_t prev_estop = s_joy_state.btn_estop;
            const uint8_t new_estop  = ((pData[GW_BLE_HID_OFF_BTN0] &
                                         GW_BLE_HID_MASK_BTN_ESTOP) != 0U) ? 1U : 0U;
            const uint8_t new_rearm  = ((pData[GW_BLE_HID_OFF_BTN1] &
                                         GW_BLE_HID_MASK_BTN_REARM) != 0U) ? 1U : 0U;

            s_joy_state.joy_x          = normalize_axis(pData[GW_BLE_HID_OFF_LX], false);
            s_joy_state.joy_y          = normalize_axis(pData[GW_BLE_HID_OFF_LY], true);
            s_joy_state.btn_estop      = new_estop;
            s_joy_state.btn_rearm      = new_rearm;
            s_joy_state.joy_valid      = s_raw_state.connected ? 1U : 0U;
            s_joy_state.last_report_ms = now_ms;
            s_joy_state.report_count++;
            if ((length > GW_BLE_HID_OFF_BATT) && (pData[GW_BLE_HID_OFF_BATT] > 0U)) {
                s_joy_state.battery_pct = pData[GW_BLE_HID_OFF_BATT];
            }

            if ((prev_estop == 0U) && (new_estop == 1U)) {
                trigger_urgent_estop = true;
            }
        }
        (void)xSemaphoreGive(s_ble_mutex);
    }

    /* ICD v5.0 section 5 rule 5: wake T_ESP_BT_Joy immediately on BTN1 rising edge */
    if (trigger_urgent_estop && (s_estop_notify_task != NULL)) {
        (void)xTaskNotifyGive(s_estop_notify_task);
    }

#if GW_BLE_RAW_DUMP
    const bool changed = (copy_n != s_prev_dump_len) ||
                         (handle != s_prev_dump_hdl) ||
                         (memcmp(pData, s_prev_dump, copy_n) != 0);

    if (changed && ((now_ms - s_last_dump_ms) >= GW_BLE_RAW_DUMP_MIN_MS)) {
        memcpy(s_prev_dump, pData, copy_n);
        s_prev_dump_len = copy_n;
        s_prev_dump_hdl = handle;
        s_last_dump_ms  = now_ms;

        char hex_buf[BLE_JOY_MAX_REPORT_LEN * 3U + 1U];
        size_t pos = 0U;
        for (uint8_t i = 0U; i < copy_n; i++) {
            pos += (size_t)snprintf(&hex_buf[pos], sizeof(hex_buf) - pos,
                                    (i + 1U < copy_n) ? "%02X " : "%02X",
                                    pData[i]);
        }
        printf("[BLE_HID] h=0x%04X len=%2u | %s\r\n",
               (unsigned)handle, (unsigned)copy_n, hex_buf);
    }
#endif
}

/**
 * @brief Connect to a discovered gamepad using the pre-allocated NimBLEClient,
 *        establish encryption/bonding, inspect HID 0x1812, and subscribe to
 *        Input Report ID 1 (Gamepad).
 */
static bool connect_and_subscribe(NimBLEClient        *pClient,
                                  const NimBLEAddress &addr,
                                  const char          *name,
                                  int8_t               rssi)
{
    char mac[18];
    format_mac(addr, mac, sizeof(mac));
    printf("[BLE] Connecting to '%s' [%s] (type=%u, RSSI=%d)...\r\n",
           name, mac, (unsigned)addr.getType(), (int)rssi);

    /* Generous initial parameters + 1M PHY to maximize handshake compatibility */
    pClient->setConnectionParams(12U, 24U, 0U, 400U, 45U, 45U);
    pClient->setConnectTimeout(8000U);
#if CONFIG_BT_NIMBLE_EXT_ADV
    pClient->setConnectPhy(BLE_GAP_LE_PHY_1M_MASK);
#endif

    /* deleteAttributes=true resets cached services cleanly when reusing pClient */
    if (!pClient->connect(addr, true, false, false)) {
        const int err = pClient->getLastError();
        printf("[BLE] Connection failed: rc=%d (%s)\r\n",
               err, NimBLEUtils::returnCodeToString(err));
        return false;
    }

    /* Short settle window before initiating SMP pairing/bonding */
    vTaskDelay(pdMS_TO_TICKS(150));

    printf("[BLE] Securing link (bonding/encryption)...\r\n");
    if (!pClient->secureConnection()) {
        const int err = pClient->getLastError();
        printf("[BLE] Warning: secureConnection() rc=%d (%s) — continuing discovery\r\n",
               err, NimBLEUtils::returnCodeToString(err));
    }

    if (!pClient->isConnected()) {
        printf("[BLE] Peer disconnected during security handshake\r\n");
        return false;
    }

    /* Negotiate larger ATT MTU now that encryption is active */
    (void)pClient->exchangeMTU();

    NimBLERemoteService *pHidSvc = pClient->getService(k_uuid_hid_service);
    if (pHidSvc == nullptr) {
        printf("[BLE] HID service (0x1812) not found on peer!\r\n");
        (void)pClient->disconnect();
        return false;
    }

    const std::vector<NimBLERemoteCharacteristic *> &chars =
        pHidSvc->getCharacteristics(true);

    s_gamepad_handle = 0U;
    uint8_t subscribed_cnt = 0U;

    for (NimBLERemoteCharacteristic *pChr : chars) {
        if (pChr == nullptr) {
            continue;
        }

        const NimBLEUUID uuid = pChr->getUUID();

        /* Ensure Report Protocol Mode (1) if characteristic 0x2A4E is exposed */
        if ((uuid == k_uuid_hid_proto_mode) && pChr->canWriteNoResponse()) {
            const uint8_t report_mode = 1U;
            (void)pChr->writeValue(&report_mode, 1U, false);
        }

#if GW_BLE_RAW_DUMP
        if ((uuid == k_uuid_hid_report_map) && pChr->canRead()) {
            NimBLEAttValue map_val = pChr->readValue();
            const uint8_t *mdata   = map_val.data();
            const size_t   mlen    = map_val.size();
            printf("[BLE] HID Report Map (0x2A4B): %u bytes\r\n", (unsigned)mlen);
            for (size_t off = 0U; off < mlen; off += 16U) {
                char line[64];
                size_t p = 0U;
                for (size_t k = 0U; (k < 16U) && ((off + k) < mlen); k++) {
                    p += (size_t)snprintf(&line[p], sizeof(line) - p, "%02X ", mdata[off + k]);
                }
                printf("[BLE_MAP] %03u: %s\r\n", (unsigned)off, line);
            }
        }
#endif

        /* Subscribe to notifiable HID Input Report (0x2A4D) characteristics */
        if ((uuid == k_uuid_hid_report) && pChr->canNotify()) {
            uint8_t rep_id   = 0U;
            uint8_t rep_type = 0U;

            NimBLERemoteDescriptor *pRefDesc = pChr->getDescriptor(k_uuid_report_ref);
            if (pRefDesc != nullptr) {
                NimBLEAttValue ref_val = pRefDesc->readValue();
                if (ref_val.size() >= 2U) {
                    rep_id   = ref_val.data()[0];
                    rep_type = ref_val.data()[1];
                }
            }

            if ((rep_id == GW_BLE_HID_GAMEPAD_REP_ID) && (rep_type == 1U)) {
                s_gamepad_handle = pChr->getHandle();
            }

            if (pChr->subscribe(true, hid_notify_cb, true)) {
                subscribed_cnt++;
                printf("[BLE] Subscribed HID Report h=0x%04X (id=%u type=%u)%s\r\n",
                       (unsigned)pChr->getHandle(),
                       (unsigned)rep_id,
                       (unsigned)rep_type,
                       (pChr->getHandle() == s_gamepad_handle) ? " [GAMEPAD]" : "");
            } else {
                printf("[BLE] Failed to subscribe h=0x%04X (rc=%d)\r\n",
                       (unsigned)pChr->getHandle(), pClient->getLastError());
            }
        }
    }

    if (subscribed_cnt == 0U) {
        printf("[BLE] No notifiable HID Report (0x2A4D) characteristics found!\r\n");
        (void)pClient->disconnect();
        return false;
    }

    /* Read standard BLE Battery Service (0x180F / 0x2A19) since 8BitDo leaves HID B9 = 0 */
    uint8_t init_batt_pct = 0U;
    NimBLERemoteService *pBattSvc = pClient->getService(k_uuid_batt_service);
    if (pBattSvc != nullptr) {
        NimBLERemoteCharacteristic *pBattChr = pBattSvc->getCharacteristic(k_uuid_batt_level);
        if ((pBattChr != nullptr) && pBattChr->canRead()) {
            NimBLEAttValue bval = pBattChr->readValue();
            if (bval.size() >= 1U) {
                init_batt_pct = bval.data()[0];
                printf("[BLE] Battery Service (0x180F): %u%%\r\n", (unsigned)init_batt_pct);
            }
        }
    }

    if ((s_ble_mutex != NULL) &&
        (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(20)) == pdTRUE)) {
        s_raw_state.connected      = true;
        s_raw_state.last_report_ms = ble_now_ms();
        /* Mark valid immediately at centered idle (0,0); first report updates live */
        s_joy_state.joy_x          = 0;
        s_joy_state.joy_y          = 0;
        s_joy_state.btn_estop      = 0U;
        s_joy_state.btn_rearm      = 0U;
        s_joy_state.joy_valid      = 1U;
        s_joy_state.battery_pct    = init_batt_pct;
        s_joy_state.last_report_ms = ble_now_ms();
        (void)xSemaphoreGive(s_ble_mutex);
    }

#if GW_BLE_RAW_DUMP
    s_prev_dump_len = 0U;
    s_prev_dump_hdl = 0U;
#endif

    /* Tighten BLE LL supervision timeout (100 * 10 ms = 1.0 s) for fast link-loss fail-safe
     * while keeping held-stick positions valid without periodic HID notifications. */
    (void)pClient->updateConnParams(12U, 16U, 0U, GW_BLE_SUPERVISION_TIMEOUT_10MS);

    printf("[BLE] Controller READY (gamepad h=0x%04X, %u channels subscribed)!\r\n",
           (unsigned)s_gamepad_handle, (unsigned)subscribed_cnt);
    return true;
}

/* ========================================================================== */
/* FreeRTOS Task: T_ESP_BLE_Host (Pinned to Core 0, Static Allocation)        */
/* ========================================================================== */

static void task_ble_host(void *arg)
{
    (void)arg;

    (void)NimBLEDevice::init("MiniRover-ESP32");
    (void)NimBLEDevice::setPower(9); /* +9 dBm TX power */
    (void)NimBLEDevice::setMTU(256U);

    /* Configure Just-Works bonding + Secure Connections with ENC + ID keys (HOGP) */
    NimBLEDevice::setSecurityAuth(true, false, true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
    NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);

    /* Pre-allocate ONE reusable NimBLEClient at boot (no runtime create/delete churn) */
    NimBLEClient * const pClient = NimBLEDevice::createClient();
    if (pClient == nullptr) {
        printf("[ERR] Failed to allocate reusable NimBLEClient\r\n");
        vTaskDelete(NULL);
        return;
    }
    pClient->setSelfDelete(false, false);
    pClient->setClientCallbacks(&s_client_cb, false);

    NimBLEScan *pScan = NimBLEDevice::getScan();
    pScan->setScanCallbacks(&s_scan_cb, false);
    pScan->setActiveScan(true);
    pScan->setInterval(45U);
    pScan->setWindow(30U);

    printf("[BLE] NimBLE Host started on Core %d (bonds=%d) — scanning for 8BitDo...\r\n",
           (int)xPortGetCoreID(), NimBLEDevice::getNumBonds());

    for (;;) {
        /* 1. Maintain active connection */
        if (pClient->isConnected() && !s_link_dropped) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* 2. Ensure clean disconnected state before reusing pClient */
        if (pClient->isConnected()) {
            (void)pClient->disconnect();
            for (uint8_t wait = 0U; (wait < 10U) && pClient->isConnected(); wait++) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
        }
        pClient->deleteServices();
        s_link_dropped   = false;
        s_gamepad_handle = 0U;

        if ((s_ble_mutex != NULL) &&
            (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(20)) == pdTRUE)) {
            reset_joy_state_locked();
            (void)xSemaphoreGive(s_ble_mutex);
        }

        /* 3. Active BLE scan — stops immediately inside onResult() upon target match */
        s_target_found = false;
        printf("[BLE] Scanning (%u ms)...\r\n", (unsigned)GW_BLE_SCAN_DURATION_MS);
        (void)pScan->start(GW_BLE_SCAN_DURATION_MS, false);

        while (pScan->isScanning()) {
            vTaskDelay(pdMS_TO_TICKS(25));
        }
        pScan->clearResults();

        /* 4. Connect immediately while target ADV_IND is active */
        if (s_target_found) {
            s_target_found = false;
            if (!connect_and_subscribe(pClient, s_target_addr, s_target_name, s_target_rssi)) {
                vTaskDelay(pdMS_TO_TICKS(500));
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
}

/* ========================================================================== */
/* Public C API                                                               */
/* ========================================================================== */

bool ble_joystick_start(void)
{
    s_ble_mutex = xSemaphoreCreateMutexStatic(&s_ble_mutex_buf);
    if (s_ble_mutex == NULL) {
        printf("[ERR] Failed to create static BLE state mutex\r\n");
        return false;
    }

    memset(&s_raw_state, 0, sizeof(s_raw_state));
    memset(&s_joy_state, 0, sizeof(s_joy_state));
    s_link_dropped   = false;
    s_target_found   = false;
    s_gamepad_handle = 0U;

    TaskHandle_t handle = xTaskCreateStaticPinnedToCore(
        task_ble_host,
        "T_ESP_BLE_Host",
        GW_TASK_STACK_BLE_HOST,
        NULL,
        GW_TASK_PRIO_BLE_HOST,
        s_ble_task_stack,
        &s_ble_task_tcb,
        0); /* Core 0: isolated from Core 1 CAN <-> UART2 real-time bridge */

    if (handle == NULL) {
        printf("[ERR] Failed to create static T_ESP_BLE_Host task\r\n");
        return false;
    }
    return true;
}

void ble_joystick_set_estop_notify_task(TaskHandle_t task_handle)
{
    s_estop_notify_task = task_handle;
}

bool ble_joystick_is_connected(void)
{
    bool conn = false;
    if ((s_ble_mutex != NULL) &&
        (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(5)) == pdTRUE)) {
        conn = s_raw_state.connected;
        (void)xSemaphoreGive(s_ble_mutex);
    }
    return conn;
}

void ble_joystick_get_state(ble_joystick_state_t *out_state)
{
    if (out_state == NULL) {
        return;
    }
    if ((s_ble_mutex != NULL) &&
        (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(5)) == pdTRUE)) {
        /*
         * BLE HID (HOGP) sends input reports on change only (a steady held stick
         * produces zero notifications). Keep the last state valid while the BLE
         * Link Layer connection is active; link loss is caught by NimBLE's
         * supervision timeout -> onDisconnect() -> reset_joy_state_locked().
         */
        if (s_raw_state.connected && !s_link_dropped) {
            *out_state = s_joy_state;
        } else {
            memset(out_state, 0, sizeof(*out_state));
        }
        (void)xSemaphoreGive(s_ble_mutex);
    } else {
        memset(out_state, 0, sizeof(*out_state));
    }
}

void ble_joystick_get_raw(ble_joystick_raw_t *out_raw)
{
    if (out_raw == NULL) {
        return;
    }
    if ((s_ble_mutex != NULL) &&
        (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(5)) == pdTRUE)) {
        *out_raw = s_raw_state;
        (void)xSemaphoreGive(s_ble_mutex);
    } else {
        memset(out_raw, 0, sizeof(*out_raw));
    }
}
