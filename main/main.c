/*
 * ============================================================================
 * SMART ASSET MONITORING AND ANTI-THEFT SYSTEM (BLE - NimBLE Version)
 * ============================================================================
 *
 * Description:
 * This system monitors an asset (e.g., bag, laptop) using a tilt sensor.
 * When the asset is moved while armed, it triggers a buzzer alarm and
 * sends a notification to a connected mobile app via Bluetooth Low Energy (BLE).
 *
 * Hardware Components:
 * - ESP32 Microcontroller
 * - Tilt Sensor (connected to GPIO 14)
 * - Buzzer (connected to GPIO 27)
 *
 * Features:
 * - ARM/DISARM system via BLE commands
 * - Real-time tilt detection
 * - Local buzzer alarm
 * - BLE notifications to mobile app
 *
 * Mobile App Commands:
 * Write "ARM" to BLE Write Characteristic → activate monitoring
 * Write "DISARM" → deactivate monitoring
 *
 * Responses (sent via BLE notifications):
 * "CONNECTED"  - Connection established
 * "ARMED"      - System armed successfully
 * "DISARMED"   - System disarmed successfully
 * "ALERT:TILT" - Movement detected!
 *
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"

// NimBLE Headers
#include "esp_nimble_hci.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

// ============================================================================
// GPIO PIN DEFINITIONS
// ============================================================================
#define TILT_PIN    14    // Tilt sensor input pin
#define BUZZER_PIN  27    // Buzzer output pin

// ============================================================================
// BLE CONFIGURATION
// ============================================================================
#define DEVICE_NAME "ESP32_AssetMonitor"   // BLE device name (visible to phone)

// Custom UUIDs for our service and characteristics
// Service UUID: 0x00FF
// Characteristic UUIDs: 0xFF01 (Write/Command), 0xFF02 (Notify)
static const ble_uuid16_t gatt_svr_svc_uuid = 
    BLE_UUID16_INIT(0x00FF);

static const ble_uuid16_t gatt_svr_chr_cmd_uuid = 
    BLE_UUID16_INIT(0xFF01);  // Write characteristic (receives ARM/DISARM)

static const ble_uuid16_t gatt_svr_chr_notify_uuid = 
    BLE_UUID16_INIT(0xFF02);  // Notify characteristic (sends alerts)

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================
static const char *TAG = "ASSET_MONITOR";

static bool ble_connected = false;
static bool system_armed = false;
static uint16_t conn_handle = 0;
static uint16_t notify_handle = 0;

// ============================================================================
// FUNCTION: Send notification to connected BLE client
// ============================================================================
void send_ble_notification(const char *message) {
    if (ble_connected && notify_handle != 0) {
        struct os_mbuf *om;
        om = ble_hs_mbuf_from_flat(message, strlen(message));
        
        if (om == NULL) {
            ESP_LOGE(TAG, "Failed to allocate mbuf for notification");
            return;
        }
        
        int rc = ble_gattc_notify_custom(conn_handle, notify_handle, om);
        if (rc == 0) {
            ESP_LOGI(TAG, "✓ Sent to app: %s", message);
        } else {
            ESP_LOGW(TAG, "Failed to send notification: %d", rc);
        }
    } else {
        ESP_LOGW(TAG, "Cannot send message - not connected");
    }
}

// ============================================================================
// BLE GATT SERVER: Characteristic Access Callback
// ============================================================================
// This function is called when the mobile app writes to a characteristic
static int gatt_svr_chr_access(uint16_t conn_handle_param, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
    
    // Check if this is the command characteristic (0xFF01)
    if (ble_uuid_cmp(ctxt->chr->uuid, &gatt_svr_chr_cmd_uuid.u) == 0) {
        
        // Handle WRITE operation (receiving command from app)
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            char cmd[32] = {0};
            uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
            
            if (len >= sizeof(cmd)) {
                len = sizeof(cmd) - 1;
            }
            
            // Copy received data
            ble_hs_mbuf_to_flat(ctxt->om, cmd, len, NULL);
            cmd[len] = '\0';
            
            ESP_LOGI(TAG, "Received command: %s", cmd);
            
            // Process command
            if (strncmp(cmd, "ARM", 3) == 0) {
                system_armed = true;
                ESP_LOGI(TAG, "✓ System ARMED by user");
                send_ble_notification("ARMED");
            } 
            else if (strncmp(cmd, "DISARM", 6) == 0) {
                system_armed = false;
                gpio_set_level((gpio_num_t)BUZZER_PIN, 0);  // Turn off buzzer
                ESP_LOGI(TAG, "✓ System DISARMED by user");
                send_ble_notification("DISARMED");
            }
            else {
                ESP_LOGW(TAG, "Unknown command: %s", cmd);
            }
            
            return 0;
        }
    }
    
    // Check if this is the notify characteristic (0xFF02)
    if (ble_uuid_cmp(ctxt->chr->uuid, &gatt_svr_chr_notify_uuid.u) == 0) {
        // Handle READ operation (if app tries to read this characteristic)
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            const char *status = system_armed ? "ARMED" : "DISARMED";
            int rc = os_mbuf_append(ctxt->om, status, strlen(status));
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
    }
    
    return BLE_ATT_ERR_UNLIKELY;
}

// ============================================================================
// BLE GATT SERVER: Service Definition
// ============================================================================
static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    {
        // Service: Asset Monitor Service (0x00FF)
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &gatt_svr_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                // Characteristic: Command (Write) - 0xFF01
                .uuid = &gatt_svr_chr_cmd_uuid.u,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_WRITE,
            },
            {
                // Characteristic: Notify (Notifications) - 0xFF02
                .uuid = &gatt_svr_chr_notify_uuid.u,
                .access_cb = gatt_svr_chr_access,
                .val_handle = &notify_handle,
                .flags = BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_READ,
            },
            {
                0, // No more characteristics in this service
            }
        },
    },
    {
        0, // No more services
    },
};

// ============================================================================
// BLE GAP EVENT HANDLER
// ============================================================================
// Handles connection, disconnection, and advertising events
static int ble_gap_event(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
        
    case BLE_GAP_EVENT_CONNECT:
        // A mobile device connected
        ESP_LOGI(TAG, "");
        ESP_LOGI(TAG, "╔════════════════════════════════════╗");
        ESP_LOGI(TAG, "║   ✓ BLE Client Connected!         ║");
        ESP_LOGI(TAG, "╚════════════════════════════════════╝");
        ESP_LOGI(TAG, "");
        
        if (event->connect.status == 0) {
            ble_connected = true;
            conn_handle = event->connect.conn_handle;
            
            // Send connection confirmation after a short delay
            vTaskDelay(pdMS_TO_TICKS(500));
            send_ble_notification("CONNECTED");
        } else {
            ESP_LOGE(TAG, "Connection failed; status=%d", event->connect.status);
            // Resume advertising
            ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                            NULL, ble_gap_event, NULL);
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        // Mobile device disconnected
        ESP_LOGI(TAG, "");
        ESP_LOGI(TAG, "╔════════════════════════════════════╗");
        ESP_LOGI(TAG, "║   ✗ BLE Client Disconnected        ║");
        ESP_LOGI(TAG, "║   → Auto-disarming system          ║");
        ESP_LOGI(TAG, "╚════════════════════════════════════╝");
        ESP_LOGI(TAG, "");
        
        ble_connected = false;
        system_armed = false;  // Auto-disarm for safety
        gpio_set_level((gpio_num_t)BUZZER_PIN, 0);  // Turn off buzzer

        // Wait a bit before restarting advertising
        vTaskDelay(pdMS_TO_TICKS(1000));  // 1 second delay
        
        // Resume advertising so app can reconnect
        struct ble_gap_adv_params adv_params;
        memset(&adv_params, 0, sizeof(adv_params));
        adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
        adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
        
        int rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                                &adv_params, ble_gap_event, NULL);
        
        if (rc == 0) {
            ESP_LOGI(TAG, "✓ Advertising restarted successfully - ready for reconnection");
        } else {
            ESP_LOGE(TAG, "Failed to restart advertising; rc=%d", rc);
        }               
        break;


    case BLE_GAP_EVENT_ADV_COMPLETE:
        // Advertising completed, restart it
        ESP_LOGI(TAG, "Advertising completed; restarting");
        ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                        NULL, ble_gap_event, NULL);
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        // Client subscribed to notifications
        ESP_LOGI(TAG, "Client subscribed to notifications");
        break;

    default:
        break;
    }
    
    return 0;
}

// ============================================================================
// BLE ADVERTISING
// ============================================================================
// Start advertising so mobile app can discover this device
static void ble_app_advertise(void) {
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));

    // Advertise flags
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    // Advertise device name
    fields.name = (uint8_t *)DEVICE_NAME;
    fields.name_len = strlen(DEVICE_NAME);
    fields.name_is_complete = 1;

    // Set advertising data
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error setting advertisement data; rc=%d", rc);
        return;
    }

    // Begin advertising
    struct ble_gap_adv_params adv_params;
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;  // Undirected connectable
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;  // General discoverable

    rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                          &adv_params, ble_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error enabling advertisement; rc=%d", rc);
        return;
    }

    ESP_LOGI(TAG, "✓ BLE advertising started");
    ESP_LOGI(TAG, "Device name: %s", DEVICE_NAME);
    ESP_LOGI(TAG, "Waiting for mobile app to connect...");
}

// ============================================================================
// BLE STACK SYNC CALLBACK
// ============================================================================
// Called when BLE host and controller are synced and ready
static void ble_app_on_sync(void) {
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "✓ BLE stack initialized and ready!");
    ESP_LOGI(TAG, "");
    
    // Start advertising
    ble_app_advertise();
}

// ============================================================================
// BLE HOST TASK
// ============================================================================
// Main task for NimBLE host
static void ble_host_task(void *param) {
    ESP_LOGI(TAG, "BLE Host Task Started");
    nimble_port_run();  // This function will return only when nimble_port_stop() is executed
    nimble_port_freertos_deinit();
}

// ============================================================================
// FUNCTION: Initialize BLE
// ============================================================================
void ble_init(void) {
    ESP_LOGI(TAG, "Initializing BLE...");

    // Initialize NVS (required for BLE)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Initialize NimBLE
    ESP_ERROR_CHECK(nimble_port_init());

    // Initialize the BLE host configuration
    ble_hs_cfg.sync_cb = ble_app_on_sync;
    ble_hs_cfg.reset_cb = NULL;

    // Initialize GATT server
    ble_svc_gap_init();
    ble_svc_gatt_init();

    // Register our custom GATT services
    int rc = ble_gatts_count_cfg(gatt_svr_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error counting GATT services: %d", rc);
        return;
    }

    rc = ble_gatts_add_svcs(gatt_svr_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error adding GATT services: %d", rc);
        return;
    }

    // Set device name
    rc = ble_svc_gap_device_name_set(DEVICE_NAME);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error setting device name: %d", rc);
        return;
    }

    // Start BLE host task
    nimble_port_freertos_init(ble_host_task);

    ESP_LOGI(TAG, "✓ BLE initialization complete");
}

// ============================================================================
// FUNCTION: Initialize GPIO pins
// ============================================================================
void gpio_init_pins(void) {
    ESP_LOGI(TAG, "Initializing GPIO pins...");

    // Configure tilt sensor pin as input with pull-down resistor
    gpio_reset_pin((gpio_num_t)TILT_PIN);
    gpio_set_direction((gpio_num_t)TILT_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)TILT_PIN, GPIO_PULLDOWN_ONLY);
    ESP_LOGI(TAG, "  → Tilt sensor: GPIO %d (INPUT, pull-down)", TILT_PIN);

    // Configure buzzer pin as output, initially off
    gpio_reset_pin((gpio_num_t)BUZZER_PIN);
    gpio_set_direction((gpio_num_t)BUZZER_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)BUZZER_PIN, 0);
    ESP_LOGI(TAG, "  → Buzzer: GPIO %d (OUTPUT, initially OFF)", BUZZER_PIN);

    ESP_LOGI(TAG, "✓ GPIO initialization complete");
}

// ============================================================================
// MAIN APPLICATION
// ============================================================================
void app_main(void) {
    // Print startup banner
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "  SMART ASSET MONITORING SYSTEM");
    ESP_LOGI(TAG, "  Using Bluetooth Low Energy (NimBLE)");
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "");

    // Initialize hardware
    gpio_init_pins();
    ble_init();

    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "System ready!");
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "");

    // Main monitoring loop
    int last_tilt_state = 0;

    while (1) {
        // Read current tilt sensor state
        int tilt_detected = gpio_get_level((gpio_num_t)TILT_PIN);

        // Log tilt state changes (for debugging)
        if (tilt_detected != last_tilt_state) {
            ESP_LOGI(TAG, "Tilt sensor: %s", tilt_detected ? "TILTED" : "LEVEL");
            last_tilt_state = tilt_detected;
        }

        // If system is armed AND tilt detected
        if (system_armed && tilt_detected == 1) {
            ESP_LOGW(TAG, "");
            ESP_LOGW(TAG, "╔════════════════════════════════════╗");
            ESP_LOGW(TAG, "║  ⚠️  ALERT: TILT DETECTED! ⚠️   ║");
            ESP_LOGW(TAG, "╚════════════════════════════════════╝");
            ESP_LOGW(TAG, "");

            // Activate local buzzer alarm
            gpio_set_level((gpio_num_t)BUZZER_PIN, 1);
            ESP_LOGI(TAG, "→ Buzzer activated");

            // Send alert notification to mobile app
            send_ble_notification("ALERT:TILT");

            // Keep buzzer on for 500ms
            vTaskDelay(pdMS_TO_TICKS(500));
            gpio_set_level((gpio_num_t)BUZZER_PIN, 0);
            ESP_LOGI(TAG, "→ Buzzer deactivated");

            // Wait 1 second before next detection (debounce)
            vTaskDelay(pdMS_TO_TICKS(1000));
        } 
        else {
            // No tilt or system disarmed - keep buzzer off
            gpio_set_level((gpio_num_t)BUZZER_PIN, 0);
        }

        // Check sensor every 200ms
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}