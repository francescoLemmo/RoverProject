/**
 * @file    ble_joystick.cpp
 * @brief   NimBLE-Arduino v2.x BLE HID Client (HOGP) and 8BitDo Ultimate 2C
 *          Wireless parser on ESP32-S3-N16R8 (ICD v5.0 sections 2, 5 & 8.4).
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
 *          - B9: Battery Strength (0..100 %)
 *
 * @author  Team MiniRover (RTSA / EDC / AES)
 * @date    2026-12-17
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
/* Standard Bluetooth SIG HID-over-GATT (HOGP) UUIDs                          */
/* ========================================================================== */
static const NimBLEUUID k_uuid_hid_service((uint16_t)0x1812);
static const NimBLEUUID k_uuid_hid_report_map((uint16_t)0x2A4B);
static const NimBLEUUID k_uuid_hid_report((uint16_t)0x2A4D);
static const NimBLEUUID k_uuid_hid_proto_mode((uint16_t)0x2A4E);
static const NimBLEUUID k_uuid_report_ref((uint16_t)0x2908);
static const NimBLEUUID k_uuid_batt_service((uint16_t)0x180F);
static const NimBLEUUID k_uuid_batt_level((uint16_t)0x2A19);

/* ========================================================================== */
/* Internal Shared State                                                      */
/* ========================================================================== */
static SemaphoreHandle_t     s_ble_mutex         = NULL;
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

static uint32_t ble_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/**
 * @brief Normalize an 8-bit unsigned HID axis [0..255] into [-1000..+1000]
 *        with symmetric +/-5% deadzone and smooth linear rescaling outside it.
 * @param raw    Raw HID axis byte (0..255, center ~127/128).
 * @param invert If true, 0 -> +1000 and 255 -> -1000 (used for stick Y).
 */
static int16_t normalize_axis(uint8_t raw, bool invert)
{
    /* Centered doubled integer [-255..+255]: 127 -> -1, 128 -> +1 (no bias) */
    int32_t centered = ((int32_t)raw * 2) - 255;
    if (invert) {
        centered = -centered;
    }

    int32_t scaled = (centered * 1000) / 255;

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
static void reset_joy_state_locked(void)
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
 * @brief Case-insensitive substring check (avoids POSIX strcasestr dependency).
 */
static bool contains_icase(const std::string &haystack, const char *needle)
{
    if ((needle == NULL) || (*needle == '\0')) {
        return true;
    }
    const size_t nlen = strlen(needle);
    if (haystack.size() < nlen) {
        return false;
    }
    for (size_t i = 0U; i <= (haystack.size() - nlen); i++) {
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
static bool is_target_gamepad(const NimBLEAdvertisedDevice *dev)
{
    if (dev == nullptr) {
        return false;
    }
    const std::string name = dev->getName();
    if (contains_icase(name, "8BitDo") || contains_icase(name, "Ultimate")) {
        return true;
    }
    if (dev->isAdvertisingService(k_uuid_hid_service)) {
        return true;
    }
    return false;
}

/* ========================================================================== */
/* NimBLE Scan & Client Callbacks (NimBLE-Arduino v2.x API)                   */
/* ========================================================================== */

class RoverBleScanCallbacks : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice *dev) override
    {
        if (dev == nullptr) {
            return;
        }

        const std::string name   = dev->getName();
        const bool        is_hid = dev->isAdvertisingService(k_uuid_hid_service);

        if (!name.empty() || is_hid) {
            printf("[BLE_SCAN] [%s] type=%u adv=%u conn=%d RSSI=%4d | HID=%d | name='%s'\r\n",
                   dev->getAddress().toString().c_str(),
                   (unsigned)dev->getAddressType(),
                   (unsigned)dev->getAdvType(),
                   dev->isConnectable() ? 1 : 0,
                   dev->getRSSI(),
                   is_hid ? 1 : 0,
                   name.c_str());
        }

        if (!s_target_found && is_target_gamepad(dev)) {
            if (!dev->isConnectable()) {
                printf("[BLE] Match seen but NOT connectable (hold Pair button 3s!)\r\n");
                return;
            }
            s_target_addr = dev->getAddress();
            s_target_rssi = dev->getRSSI();
            snprintf(s_target_name, sizeof(s_target_name), "%s", name.c_str());
            s_target_found = true;

            /* Stop scan immediately so we connect while ADV_IND is fresh */
            NimBLEDevice::getScan()->stop();
        }
    }
};

class RoverBleClientCallbacks : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient *pClient) override
    {
        printf("[BLE] Connected to %s (handle=%u)\r\n",
               pClient->getPeerAddress().toString().c_str(),
               (unsigned)pClient->getConnHandle());
    }

    void onConnectFail(NimBLEClient *pClient, int reason) override
    {
        printf("[BLE] onConnectFail %s: rc=%d (%s)\r\n",
               pClient->getPeerAddress().toString().c_str(),
               reason,
               NimBLEUtils::returnCodeToString(reason));
    }

    void onDisconnect(NimBLEClient *pClient, int reason) override
    {
        printf("[BLE] Disconnected from %s (reason=%d: %s) -> joy_valid=0\r\n",
               pClient->getPeerAddress().toString().c_str(),
               reason,
               NimBLEUtils::returnCodeToString(reason));

        if ((s_ble_mutex != NULL) &&
            (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(20)) == pdTRUE)) {
            reset_joy_state_locked();
            xSemaphoreGive(s_ble_mutex);
        }
        s_gamepad_handle = 0U;
        s_link_dropped   = true;
    }

    bool onConnParamsUpdateRequest(NimBLEClient *pClient,
                                   const ble_gap_upd_params *params) override
    {
        (void)pClient;
        printf("[BLE] Accepting peer conn params: itvl=%u..%u lat=%u tout=%u\r\n",
               (unsigned)params->itvl_min,
               (unsigned)params->itvl_max,
               (unsigned)params->latency,
               (unsigned)params->supervision_timeout);
        return true;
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
        NimBLEDevice::injectConfirmPasskey(connInfo, true);
    }
};

static RoverBleScanCallbacks   s_scan_cb;
static RoverBleClientCallbacks s_client_cb;

/**
 * @brief Called by NimBLE host task (Core 0) whenever an HID Input Report arrives.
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
        xSemaphoreGive(s_ble_mutex);
    }

    /* ICD v5.0 section 5 rule 5: wake T_ESP_BT_Joy immediately on BTN1 rising edge */
    if (trigger_urgent_estop && (s_estop_notify_task != NULL)) {
        xTaskNotifyGive(s_estop_notify_task);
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
 * @brief Connect to a discovered gamepad, establish encryption/bonding, inspect
 *        the HID 0x1812 service, and subscribe to Input Report ID 1 (Gamepad).
 */
static bool connect_and_subscribe(NimBLEClient        *pClient,
                                  const NimBLEAddress &addr,
                                  const char          *name,
                                  int8_t               rssi)
{
    printf("[BLE] Connecting to '%s' [%s] (type=%u, RSSI=%d)...\r\n",
           name,
           addr.toString().c_str(),
           (unsigned)addr.getType(),
           (int)rssi);

    /* Generous initial parameters + 1M PHY to maximize handshake compatibility */
    pClient->setConnectionParams(12, 24, 0, 400, 45, 45);
    pClient->setConnectTimeout(8000);
#if CONFIG_BT_NIMBLE_EXT_ADV
    pClient->setConnectPhy(BLE_GAP_LE_PHY_1M_MASK);
#endif

    /* Defer MTU exchange until after link security is established */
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
        pClient->disconnect();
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
        pClient->disconnect();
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
        xSemaphoreGive(s_ble_mutex);
    }

#if GW_BLE_RAW_DUMP
    s_prev_dump_len = 0U;
    s_prev_dump_hdl = 0U;
#endif

    printf("[BLE] Controller READY (gamepad h=0x%04X, %u channels subscribed)!\r\n",
           (unsigned)s_gamepad_handle, (unsigned)subscribed_cnt);
    return true;
}

/* ========================================================================== */
/* FreeRTOS Task: T_ESP_BLE_Host (Pinned to Core 0)                           */
/* ========================================================================== */

static void task_ble_host(void *arg)
{
    (void)arg;

    NimBLEDevice::init("MiniRover-ESP32");
    NimBLEDevice::setPower(9); /* +9 dBm TX power */
    NimBLEDevice::setMTU(256);

    /* Configure Just-Works bonding + Secure Connections with ENC + ID keys (HOGP) */
    NimBLEDevice::setSecurityAuth(true, false, true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
    NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);

    NimBLEScan *pScan = NimBLEDevice::getScan();
    pScan->setScanCallbacks(&s_scan_cb, false);
    pScan->setActiveScan(true);
    pScan->setInterval(45);
    pScan->setWindow(30);

    printf("[BLE] NimBLE Host started on Core %d (bonds=%d) — scanning for 8BitDo...\r\n",
           (int)xPortGetCoreID(), NimBLEDevice::getNumBonds());

    NimBLEClient *pClient = nullptr;

    for (;;) {
        /* 1. Maintain active connection */
        if ((pClient != nullptr) && pClient->isConnected() && !s_link_dropped) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* 2. Clean up previous disconnected client */
        if (pClient != nullptr) {
            if (pClient->isConnected()) {
                pClient->disconnect();
            }
            NimBLEDevice::deleteClient(pClient);
            pClient = nullptr;
        }
        s_link_dropped   = false;
        s_gamepad_handle = 0U;

        if ((s_ble_mutex != NULL) &&
            (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(20)) == pdTRUE)) {
            reset_joy_state_locked();
            xSemaphoreGive(s_ble_mutex);
        }

        /* 3. Active BLE scan — stops immediately inside onResult() upon target match */
        s_target_found = false;
        printf("[BLE] Scanning (%u ms)...\r\n", (unsigned)GW_BLE_SCAN_DURATION_MS);
        pScan->start(GW_BLE_SCAN_DURATION_MS, false);

        while (pScan->isScanning()) {
            vTaskDelay(pdMS_TO_TICKS(25));
        }
        pScan->clearResults();

        /* 4. Connect immediately while target ADV_IND is active */
        if (s_target_found) {
            s_target_found = false;
            pClient = NimBLEDevice::createClient();
            if (pClient != nullptr) {
                pClient->setClientCallbacks(&s_client_cb, false);

                if (!connect_and_subscribe(pClient, s_target_addr, s_target_name, s_target_rssi)) {
                    NimBLEDevice::deleteClient(pClient);
                    pClient = nullptr;
                    vTaskDelay(pdMS_TO_TICKS(500));
                }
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
    s_ble_mutex = xSemaphoreCreateMutex();
    if (s_ble_mutex == NULL) {
        printf("[ERR] Failed to create BLE state mutex\r\n");
        return false;
    }

    memset(&s_raw_state, 0, sizeof(s_raw_state));
    memset(&s_joy_state, 0, sizeof(s_joy_state));
    s_link_dropped   = false;
    s_target_found   = false;
    s_gamepad_handle = 0U;

    BaseType_t ok = xTaskCreatePinnedToCore(
        task_ble_host,
        "T_ESP_BLE_Host",
        GW_TASK_STACK_BLE_HOST,
        NULL,
        GW_TASK_PRIO_BLE_HOST,
        NULL,
        0); /* Core 0: isolated from Core 1 CAN <-> UART2 real-time bridge */

    if (ok != pdPASS) {
        printf("[ERR] Failed to create T_ESP_BLE_Host task\r\n");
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
        xSemaphoreGive(s_ble_mutex);
    }
    return conn;
}

void ble_joystick_get_state(ble_joystick_state_t *out_state)
{
    if (out_state == NULL) {
        return;
    }
    const uint32_t now_ms = ble_now_ms();
    if ((s_ble_mutex != NULL) &&
        (xSemaphoreTake(s_ble_mutex, pdMS_TO_TICKS(5)) == pdTRUE)) {
        *out_state = s_joy_state;
        xSemaphoreGive(s_ble_mutex);

        /* ICD v5.0 sections 2 & 4.2: fail-safe if BLE HID stream stalls > 200 ms */
        if ((out_state->joy_valid != 0U) &&
            ((now_ms - out_state->last_report_ms) > GW_BLE_FRESHNESS_MS)) {
            out_state->joy_valid = 0U;
            out_state->joy_x     = 0;
            out_state->joy_y     = 0;
            out_state->btn_estop = 0U;
            out_state->btn_rearm = 0U;
        }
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
        xSemaphoreGive(s_ble_mutex);
    } else {
        memset(out_raw, 0, sizeof(*out_raw));
    }
}
