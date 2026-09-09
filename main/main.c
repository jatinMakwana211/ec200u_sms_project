#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "driver/gpio.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "esp_err.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"

#define TAG "EC200U_MQTT"

/* ================= LTE CONFIG ================= */

// #define LTE_APN "jionet"
#define LTE_APN "airtelgprs.com"
    
/*
1 = IPv4
2 = IPv6
3 = IPv4v6
For Jio, IPv4v6 is usually better.
*/
// #define LTE_PDP_CONTEXT_TYPE 3
#define LTE_PDP_CONTEXT_TYPE 1

#define LTE_BOOT_EPS_WAIT_MS 90000u
#define QIDEACT_READ_MS      15000

/* ================= MQTT CONFIG ================= */
#define MQTT_HOST      "nodered-mqtt.bonrix.in"
#define MQTT_PORT      21883
#define MQTT_USERNAME  "nxon"
#define MQTT_PASSWORD  "nxon1234"

#define MQTT_CLIENT_IDX 0
#define MQTT_QOS        0

#define MQTT_PUBLISH_INTERVAL_MS 10000
#define MQTT_RESPONSE_TOPIC       "device/publish/responce"

/* ================= OTA CONFIG =================
   MQTT command to trigger OTA: OTA-Update
   Firmware URL is downloaded through EC200U HTTP/HTTPS AT commands.
   ESP-IDF writes the received binary into the inactive OTA partition
   and then changes boot parti tion for next restart.
*/
#define OTA_FIRMWARE_URL          "https://mysocietyfunds.com/ec200u_sms_project.bin"
#define OTA_HTTP_GET_TIMEOUT_SEC  120
#define OTA_HTTP_READ_TIMEOUT_SEC 120
#define OTA_WRITE_CHUNK_SIZE      2048
#define OTA_READ_IDLE_TIMEOUT_MS  30000
#define OTA_URL_MAX_LEN           256

/* ================= UART / MODEM CONFIG ================= */

#define UART_PORT      UART_NUM_1
#define UART_TX_PIN    18
#define UART_RX_PIN    17

#define MODEM_PWRKEY   GPIO_NUM_4

#define UART_RX_RING   4096
#define MODEM_RX_CAP   4096 

static char s_modem_rx[MODEM_RX_CAP];
static char s_at_line[512];

static bool s_pdp_active = false;
static bool s_lte_packet_cfg_done = false;
static bool s_mqtt_opened = false;
static bool s_mqtt_connected = false;
static bool s_mqtt_subscribed = false;
static bool s_ota_update_pending = false;
static bool s_ota_restart_pending = false;
static char s_ota_firmware_url[OTA_URL_MAX_LEN] = OTA_FIRMWARE_URL;

static char s_device_mac[32];
static char s_mqtt_topic[64];
static char s_mqtt_client_id[64];
static void mqtt_check_incoming(void);
static bool mqtt_is_ota_update_cmd(const char *data);
static bool mqtt_is_ota_restart_cmd(const char *data);
static void ota_restart_to_updated_firmware(void);
static void ota_publish_status_progress(const char *status, int progress, const char *message);
static bool mqtt_extract_json_string_value(const char *data, const char *key, char *out, size_t out_size);
static void ota_set_pending_url_from_mqtt(const char *data);
static void ota_start_update_from_url(const char *url);
static void ota_log_running_partition(void);
static bool mqtt_is_pump_start_cmd(const char *data);
static bool mqtt_is_pump_stop_cmd(const char *data);
static bool mqtt_parse_pump_timer_cmd(const char *data, int *minutes_out);
static bool mqtt_publish_payload(const char *payload);
static bool mqtt_publish_to_topic(const char *topic, const char *payload);
static void publish_pump_response(const char *response);
static void flow_sensor_init(void);
static void flow_monitor_task(void *arg);
static void flow_check_start(void);
static void flow_check_stop(void);
static void flow_check_finalize(void);
static void flow_rating_queue_publish(float rate_lpm);
static void start_pump_pulse(void);
static void stop_pump_pulse(void);
static void pump_timer_start(int minutes);
static void pump_timer_cancel(void);
static void pump_timer_check(void);
static void publish_timer_status(const char *status, int remaining_sec);

static bool lte_ensure_pdp(void);
static void mqtt_reset_state(void);
static bool mqtt_close_client(void);

/* ================= RELAY CONFIG =================
   Two channel relay module:
   RELAY1_GPIO = START motor button relay
   RELAY2_GPIO = STOP motor button relay

   Most relay modules are ACTIVE LOW:
   gpio_set_level(pin, 0) = relay ON
   gpio_set_level(pin, 1) = relay OFF
*/
#define RELAY1_GPIO GPIO_NUM_21
#define RELAY2_GPIO GPIO_NUM_14
#define RELAY_PULSE_MS 1300

/* ================= FLOW SENSOR CONFIG =================
   Flow sensor connected on GPIO 13.
   Pulse counting is done using GPIO interrupt.
   Flow checking runs in separate FreeRTOS task, so MQTT loop is NOT blocked.
*/
#define FLOW_SENSOR_GPIO GPIO_NUM_13
#define FLOW_MIN_RATE_LPM 0.5f
#define FLOW_RATING_PUBLISH_INTERVAL_SEC 5

static volatile uint32_t s_flow_pulse_count = 0;
static bool s_flow_check_active = false;
static int s_flow_check_timer_sec = 0;
static int s_flow_rating_publish_sec = 0;
static float s_flow_rate = 0.0f;
static float s_max_flow_rate = 0.0f;
static int64_t s_last_pump_command_us = 0;
static bool s_flow_response_pending = false;
static char s_flow_response_payload[160] = {0};
static bool s_flow_rating_pending = false;
static char s_flow_rating_payload[128] = {0};

/* ================= PUMP TIMER CONFIG =================
   MQTT command format supported:
   1) Raw payload / message text: settimer**10
   2) JSON payload msg field    : {"screen":"PumpControl","msg":"settimer**10"}

   On timer command, START relay is pulsed immediately.
   After timer minutes complete, STOP relay is pulsed automatically.
*/
#define PUMP_TIMER_MIN_MINUTES 1
#define PUMP_TIMER_MAX_MINUTES 1440
#define PUMP_TIMER_STATUS_INTERVAL_SEC 5

static bool s_pump_timer_active = false;
static int s_pump_timer_total_minutes = 0;
static int64_t s_pump_timer_end_us = 0;
static int64_t s_pump_timer_last_status_us = 0;

/* ================= BASIC MODEM FUNCTIONS ================= */

static void modem_send_line(const char *cmd)
{
    uart_write_bytes(UART_PORT, cmd, strlen(cmd));
    uart_write_bytes(UART_PORT, "\r\n", 2);

    ESP_LOGI(TAG, "SEND: %s", cmd);
}

static bool modem_has_final_response(const char *buf)
{
    if (!buf) {
        return false;
    }

    return strstr(buf, "\r\nOK\r\n") ||
           strstr(buf, "\nOK\r\n") ||
           strstr(buf, "\r\nERROR\r\n") ||
           strstr(buf, "+CME ERROR") ||
           strstr(buf, "+CMS ERROR") ||
           strstr(buf, "CONNECT") ||
           strstr(buf, ">") ||
           strstr(buf, "+QMTOPEN:") ||
           strstr(buf, "+QMTCONN:") ||
           strstr(buf, "+QMTSUB:") ||
           strstr(buf, "+QMTPUBEX:");
}

static int modem_read(char *buf, size_t cap, int timeout_ms)
{
    int total = 0;
    int64_t start_us = esp_timer_get_time();
    int64_t last_rx_us = start_us;

    if (cap == 0) {
        return 0;
    }

    buf[0] = '\0';

    while ((esp_timer_get_time() - start_us) < (int64_t)timeout_ms * 1000) {
        int remain = (int)cap - 1 - total;

        if (remain <= 0) {
            break;
        }

        int len = uart_read_bytes(
            UART_PORT,
            (uint8_t *)buf + total,
            remain,
            pdMS_TO_TICKS(100)
        );

        if (len > 0) {
            total += len;
            buf[total] = '\0';
            last_rx_us = esp_timer_get_time();

            if (modem_has_final_response(buf)) {
                break;
            }
        } else if (total > 0 &&
                   (esp_timer_get_time() - last_rx_us) > 300 * 1000) {
            break;
        }
    }

    if (total <= 0) {
        buf[0] = '\0';
        return 0;
    }

    return total;
}

static int modem_read_until(const char *need, char *buf, size_t cap, int timeout_ms)
{
    int total = 0;
    int64_t start_us = esp_timer_get_time();

    if (cap == 0) {
        return 0;
    }

    buf[0] = '\0';

    while ((esp_timer_get_time() - start_us) < (int64_t)timeout_ms * 1000) {
        int remain = (int)cap - 1 - total;

        if (remain <= 0) {
            break;
        }

        int len = uart_read_bytes(
            UART_PORT,
            (uint8_t *)buf + total,
            remain,
            pdMS_TO_TICKS(100)
        );

        if (len > 0) {
            total += len;
            buf[total] = '\0';

            if ((need && strstr(buf, need)) ||
                strstr(buf, "\r\nERROR\r\n") ||
                strstr(buf, "+CME ERROR") ||
                strstr(buf, "+CMS ERROR")) {
                break;
            }
        }
    }

    if (total <= 0) {
        buf[0] = '\0';
    }

    return total;
}

static void log_modem_rx(const char *data)
{
    if (data && data[0] != '\0') {
        ESP_LOGI(TAG, "RECV:\n%s", data);
    } else {
        ESP_LOGW(TAG, "NO RESPONSE");
    }
}

static bool modem_response_ok(const char *resp)
{
    return resp &&
           strstr(resp, "OK") &&
           !strstr(resp, "ERROR") &&
           !strstr(resp, "+CME ERROR") &&
           !strstr(resp, "+CMS ERROR");
}


/* ================= OTA FUNCTIONS ================= */

static void ota_log_running_partition(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *boot = esp_ota_get_boot_partition();

    if (running) {
        ESP_LOGI(TAG,
                 "RUNNING PARTITION: label=%s subtype=0x%02X offset=0x%lX size=%lu",
                 running->label,
                 running->subtype,
                 (unsigned long)running->address,
                 (unsigned long)running->size);
    }

    if (boot) {
        ESP_LOGI(TAG,
                 "BOOT PARTITION   : label=%s subtype=0x%02X offset=0x%lX size=%lu",
                 boot->label,
                 boot->subtype,
                 (unsigned long)boot->address,
                 (unsigned long)boot->size);
    }

    /* Safe when rollback is disabled also. */
    esp_ota_mark_app_valid_cancel_rollback();
}

static bool modem_wait_for_token(const char *token, int timeout_ms)
{
    if (!token || token[0] == '\0') {
        return false;
    }

    const size_t token_len = strlen(token);
    size_t matched = 0;
    int64_t start_us = esp_timer_get_time();

    while ((esp_timer_get_time() - start_us) < (int64_t)timeout_ms * 1000) {
        char c = 0;
        int len = uart_read_bytes(UART_PORT, (uint8_t *)&c, 1, pdMS_TO_TICKS(100));

        if (len == 1) {
            if (c == token[matched]) {
                matched++;
                if (matched >= token_len) {
                    return true;
                }
            } else {
                matched = (c == token[0]) ? 1 : 0;
            }
        }
    }

    ESP_LOGE(TAG, "Timeout waiting token: %s", token);
    return false;
}

static int modem_read_until_line_after_token(const char *need, char *buf, size_t cap, int timeout_ms)
{
    int total = 0;
    int64_t start_us = esp_timer_get_time();

    if (!need || cap == 0) {
        return 0;
    }

    buf[0] = '\0';

    while ((esp_timer_get_time() - start_us) < (int64_t)timeout_ms * 1000) {
        int remain = (int)cap - 1 - total;
        if (remain <= 0) {
            break;
        }

        int len = uart_read_bytes(UART_PORT,
                                  (uint8_t *)buf + total,
                                  remain,
                                  pdMS_TO_TICKS(100));

        if (len > 0) {
            total += len;
            buf[total] = '\0';

            const char *p = strstr(buf, need);
            if (p && strchr(p, '\n')) {
                break;
            }

            if (strstr(buf, "\r\nERROR\r\n") ||
                strstr(buf, "+CME ERROR") ||
                strstr(buf, "+CMS ERROR")) {
                break;
            }
        }
    }

    if (total <= 0) {
        buf[0] = '\0';
    }

    return total;
}

static void ota_publish_status_progress(const char *status, int progress, const char *message)
{
    char payload[384];
    const char *safe_status = status ? status : "unknown";
    const char *safe_message = message ? message : "";

    if (progress < 0) {
        progress = 0;
    }
    if (progress > 100) {
        progress = 100;
    }

    snprintf(payload,
             sizeof(payload),
             "{\"ota_status\":\"%s\",\"ota_progress\":%d,\"message\":\"%s\"}",
             safe_status,
             progress,
             safe_message);

    ESP_LOGI(TAG, "PUBLISH OTA STATUS: %s", payload);
    mqtt_publish_to_topic(MQTT_RESPONSE_TOPIC, payload);
}

static void ota_publish_status(const char *status)
{
    ota_publish_status_progress(status, 0, "");
}

static void ota_http_stop(void)
{
    modem_send_line("AT+QHTTPSTOP");
    modem_read(s_modem_rx, MODEM_RX_CAP, 10000);
    log_modem_rx(s_modem_rx);
}

static bool ota_http_configure(void)
{
    bool ok = true;

    ota_http_stop();

    modem_send_line("AT+QHTTPCFG=\"contextid\",1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    ok = ok && modem_response_ok(s_modem_rx);

    modem_send_line("AT+QHTTPCFG=\"responseheader\",0");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    ok = ok && modem_response_ok(s_modem_rx);

    modem_send_line("AT+QHTTPCFG=\"requestheader\",0");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    ok = ok && modem_response_ok(s_modem_rx);

    /* HTTPS configuration for EC200U.
       Error +QHTTPGET: 732 is SSL handshake failed. For many HTTPS hosts,
       SNI is mandatory. Keep certificate verification disabled here because
       no CA certificate is loaded into the modem UFS. */
    modem_send_line("AT+QSSLCFG=\"sslversion\",1,4");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    ok = ok && modem_response_ok(s_modem_rx);

    modem_send_line("AT+QSSLCFG=\"ciphersuite\",1,0xFFFF");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    ok = ok && modem_response_ok(s_modem_rx);

    modem_send_line("AT+QSSLCFG=\"seclevel\",1,0");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    ok = ok && modem_response_ok(s_modem_rx);

    modem_send_line("AT+QSSLCFG=\"ignorelocaltime\",1,1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    if (!modem_response_ok(s_modem_rx)) {
        ESP_LOGW(TAG, "ignorelocaltime not accepted, continuing");
    }

    modem_send_line("AT+QSSLCFG=\"ignoreinvalidcertsign\",1,1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    if (!modem_response_ok(s_modem_rx)) {
        ESP_LOGW(TAG, "ignoreinvalidcertsign not accepted, continuing");
    }

    modem_send_line("AT+QSSLCFG=\"ignoremulticertchainverify\",1,1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    if (!modem_response_ok(s_modem_rx)) {
        ESP_LOGW(TAG, "ignoremulticertchainverify not accepted, continuing");
    }

    modem_send_line("AT+QSSLCFG=\"sni\",1,1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    ok = ok && modem_response_ok(s_modem_rx);

    modem_send_line("AT+QHTTPCFG=\"sslctxid\",1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);
    ok = ok && modem_response_ok(s_modem_rx);

    if (!ok) {
        ESP_LOGE(TAG, "HTTP/HTTPS configuration failed");
    }

    return ok;
}

static bool ota_http_set_url(const char *url)
{
    if (!url || url[0] == '\0') {
        return false;
    }

    int url_len = strlen(url);

    snprintf(s_at_line, sizeof(s_at_line), "AT+QHTTPURL=%d,80", url_len);

    uart_flush_input(UART_PORT);
    modem_send_line(s_at_line);

    if (!modem_wait_for_token("CONNECT", 15000)) {
        ESP_LOGE(TAG, "QHTTPURL CONNECT prompt not received");
        return false;
    }

    uart_write_bytes(UART_PORT, url, url_len);

    modem_read_until("OK", s_modem_rx, MODEM_RX_CAP, 30000);
    log_modem_rx(s_modem_rx);

    if (!modem_response_ok(s_modem_rx)) {
        ESP_LOGE(TAG, "QHTTPURL failed");
        return false;
    }

    return true;
}

static bool ota_parse_httpget_result(const char *resp,
                                     int *err_code_out,
                                     int *http_status_out,
                                     int *content_len_out)
{
    if (!resp || !err_code_out || !http_status_out || !content_len_out) {
        return false;
    }

    const char *p = strstr(resp, "+QHTTPGET:");
    if (!p) {
        return false;
    }

    int err_code = -1;
    int http_status = -1;
    int content_len = -1;

    /* Success format: +QHTTPGET: <err>,<http_status>,<content_len>
       Error format  : +QHTTPGET: <err>
       Example from your log: +QHTTPGET: 732 */
    if (sscanf(p, "+QHTTPGET: %d,%d,%d", &err_code, &http_status, &content_len) == 3) {
        *err_code_out = err_code;
        *http_status_out = http_status;
        *content_len_out = content_len;
        return true;
    }

    if (sscanf(p, "+QHTTPGET: %d", &err_code) == 1) {
        *err_code_out = err_code;
        *http_status_out = -1;
        *content_len_out = -1;
        return true;
    }

    return false;
}

static bool ota_make_http_fallback_url(const char *https_url, char *http_url, size_t http_url_size)
{
    const char *https_prefix = "https://";

    if (!https_url || !http_url || http_url_size == 0) {
        return false;
    }

    if (strncmp(https_url, https_prefix, strlen(https_prefix)) != 0) {
        return false;
    }

    snprintf(http_url, http_url_size, "http://%s", https_url + strlen(https_prefix));
    return true;
}

static bool ota_http_get_content_length(const char *url, int *content_len_out)
{
    if (!content_len_out) {
        return false;
    }

    *content_len_out = 0;

    if (!ota_http_configure()) {
        return false;
    }

    if (!ota_http_set_url(url)) {
        return false;
    }

    snprintf(s_at_line, sizeof(s_at_line), "AT+QHTTPGET=%d", OTA_HTTP_GET_TIMEOUT_SEC);

    uart_flush_input(UART_PORT);
    modem_send_line(s_at_line);

    modem_read_until_line_after_token("+QHTTPGET:",
                                      s_modem_rx,
                                      MODEM_RX_CAP,
                                      (OTA_HTTP_GET_TIMEOUT_SEC + 30) * 1000);
    log_modem_rx(s_modem_rx);

    int err_code = -1;
    int http_status = -1;
    int content_len = -1;

    if (!ota_parse_httpget_result(s_modem_rx, &err_code, &http_status, &content_len)) {
        ESP_LOGE(TAG, "Failed to parse QHTTPGET result");
        return false;
    }

    ESP_LOGI(TAG,
             "QHTTPGET result: err=%d http_status=%d content_len=%d",
             err_code,
             http_status,
             content_len);

    if (err_code == 732) {
        ESP_LOGE(TAG, "HTTPS SSL handshake failed (+QHTTPGET: 732). Check SNI/TLS/server certificate or use HTTP firmware URL.");
        return false;
    }

    if (err_code != 0 || http_status != 200 || content_len <= 0) {
        ESP_LOGE(TAG, "HTTP GET failed or invalid firmware length");
        return false;
    }

    *content_len_out = content_len;
    return true;
}

static bool ota_read_http_body_to_partition(esp_ota_handle_t update_handle, int content_len)
{
    if (content_len <= 0) {
        return false;
    }

    uint8_t *buf = (uint8_t *)malloc(OTA_WRITE_CHUNK_SIZE);
    if (!buf) {
        ESP_LOGE(TAG, "OTA malloc failed");
        return false;
    }

    snprintf(s_at_line, sizeof(s_at_line), "AT+QHTTPREAD=%d", OTA_HTTP_READ_TIMEOUT_SEC);

    uart_flush_input(UART_PORT);
    modem_send_line(s_at_line);

    if (!modem_wait_for_token("CONNECT\r\n", 20000)) {
        ESP_LOGE(TAG, "QHTTPREAD CONNECT not received");
        free(buf);
        return false;
    }

    int remaining = content_len;
    int written = 0;
    int last_logged_percent = -1;
    int64_t last_rx_us = esp_timer_get_time();

    while (remaining > 0) {
        int request_len = remaining > OTA_WRITE_CHUNK_SIZE ? OTA_WRITE_CHUNK_SIZE : remaining;

        int len = uart_read_bytes(UART_PORT, buf, request_len, pdMS_TO_TICKS(1000));

        if (len > 0) {
            esp_err_t err = esp_ota_write(update_handle, buf, len);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
                free(buf);
                return false;
            }

            written += len;
            remaining -= len;
            last_rx_us = esp_timer_get_time();

            int percent = (written * 100) / content_len;
            if (percent >= last_logged_percent + 10 || percent == 100) {
                last_logged_percent = percent;
                ESP_LOGI(TAG,
                         "OTA download/write progress: %d%% (%d/%d bytes)",
                         percent,
                         written,
                         content_len);
            }
        } else {
            if ((esp_timer_get_time() - last_rx_us) >
                ((int64_t)OTA_READ_IDLE_TIMEOUT_MS * 1000LL)) {
                ESP_LOGE(TAG,
                         "OTA HTTP body read idle timeout. written=%d expected=%d",
                         written,
                         content_len);
                free(buf);
                return false;
            }
        }
    }

    free(buf);

    modem_read_until("OK", s_modem_rx, MODEM_RX_CAP, 30000);
    log_modem_rx(s_modem_rx);

    if (!modem_response_ok(s_modem_rx)) {
        ESP_LOGE(TAG, "QHTTPREAD final OK not received");
        return false;
    }

    return true;
}

static bool ota_download_and_flash(const char *url)
{
    int content_len = 0;

    if (!lte_ensure_pdp()) {
        ESP_LOGE(TAG, "PDP not ready for OTA");
        return false;
    }

    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *update_partition = esp_ota_get_next_update_partition(NULL);

    if (!update_partition) {
        ESP_LOGE(TAG, "No OTA update partition found. Check partition table.");
        return false;
    }

    ESP_LOGI(TAG,
             "OTA running from %s, writing new firmware to %s at offset 0x%lX size=%lu",
             running ? running->label : "unknown",
             update_partition->label,
             (unsigned long)update_partition->address,
             (unsigned long)update_partition->size);

    char active_url[OTA_URL_MAX_LEN];
    strncpy(active_url, url, sizeof(active_url) - 1);
    active_url[sizeof(active_url) - 1] = '\0';

    if (!ota_http_get_content_length(active_url, &content_len)) {
        char http_fallback_url[OTA_URL_MAX_LEN];

        if (ota_make_http_fallback_url(active_url, http_fallback_url, sizeof(http_fallback_url))) {
            ESP_LOGW(TAG, "HTTPS OTA failed. Retrying same firmware through HTTP: %s", http_fallback_url);
            ota_http_stop();
            strncpy(active_url, http_fallback_url, sizeof(active_url) - 1);
            active_url[sizeof(active_url) - 1] = '\0';

            if (!ota_http_get_content_length(active_url, &content_len)) {
                return false;
            }
        } else {
            return false;
        }
    }

    if ((uint32_t)content_len > update_partition->size) {
        ESP_LOGE(TAG,
                 "Firmware too large: %d bytes, partition size: %lu bytes",
                 content_len,
                 (unsigned long)update_partition->size);
        return false;
    }

    esp_ota_handle_t update_handle = 0;
    esp_err_t err = esp_ota_begin(update_partition, OTA_SIZE_UNKNOWN, &update_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        return false;
    }

    bool ok = ota_read_http_body_to_partition(update_handle, content_len);
    if (!ok) {
        esp_ota_abort(update_handle);
        return false;
    }

    err = esp_ota_end(update_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_ota_set_boot_partition(update_partition);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(TAG, "OTA completed successfully. Next boot partition: %s", update_partition->label);
    return true;
}

static void ota_restart_to_updated_firmware(void)
{
    ESP_LOGI(TAG, "OTA MANUAL RESTART COMMAND RECEIVED. Restarting now...");
    ota_publish_status_progress("restarting", 100, "Device restarting now to boot updated firmware");
    vTaskDelay(pdMS_TO_TICKS(1200));
    esp_restart();
}

static void ota_start_update_from_url(const char *url)
{
    ESP_LOGI(TAG, "OTA UPDATE REQUESTED. URL: %s", url);

    ota_publish_status_progress("started", 5, "Firmware download started");

    /* Stop MQTT before HTTP OTA because EC200U uses the same PDP/network service. */
    mqtt_close_client();
    uart_flush_input(UART_PORT);

    bool ok = ota_download_and_flash(url);

    ota_http_stop();
    mqtt_reset_state();

    if (ok) {
        ESP_LOGI(TAG, "OTA SUCCESS. New firmware is written. Waiting for OTA-Restart command.");
        ota_publish_status_progress("completed_waiting_restart",
                                    100,
                                    "Firmware downloaded successfully. Click restart device to boot updated firmware.");
        publish_pump_response("Firmware downloaded successfully. Click restart device to boot updated firmware.");
        return;
    }

    ESP_LOGE(TAG, "OTA FAILED. Keeping current firmware.");
    ota_publish_status_progress("failed_current_firmware_kept",
                                0,
                                "OTA failed. Current firmware kept.");
}

/* ================= MAC / TOPIC ================= */

static void prepare_device_mac_topic(void)
{
    uint8_t mac[6] = {0};

    esp_read_mac(mac, ESP_MAC_WIFI_STA);

    snprintf(
        s_device_mac,
        sizeof(s_device_mac),
        "%02X%02X%02X%02X%02X%02X",
        mac[0],
        mac[1],
        mac[2],
        mac[3],
        mac[4],
        mac[5]
    );

    snprintf(
        s_mqtt_topic,
        sizeof(s_mqtt_topic),
        "%s",
        s_device_mac
    );

    snprintf(
        s_mqtt_client_id,
        sizeof(s_mqtt_client_id),
        "ESP32_%s",
        s_device_mac
    );

    ESP_LOGI(TAG, "DEVICE MAC     : %s", s_device_mac);
    ESP_LOGI(TAG, "MQTT CLIENT ID : %s", s_mqtt_client_id);
    ESP_LOGI(TAG, "MQTT TOPIC     : %s", s_mqtt_topic);
}

/* ================= LTE FUNCTIONS ================= */

static int lte_cereg_stat_from(const char *resp)
{
    const char *p = strstr(resp, "+CEREG:");

    if (!p) {
        return -1;
    }

    int n = 0;
    int stat = -1;

    if (sscanf(p, "+CEREG: %d,%d", &n, &stat) == 2) {
        return stat;
    }

    return -1;
}

static bool lte_eps_registered(const char *resp)
{
    int s = lte_cereg_stat_from(resp);
    return s == 1 || s == 5;
}

static bool modem_wait_sim_ready(uint32_t max_wait_ms)
{
    const int64_t t0 = esp_timer_get_time();

    ESP_LOGI(TAG, "Waiting for SIM READY, up to %u seconds...",
             (unsigned)(max_wait_ms / 1000u));

    while ((esp_timer_get_time() - t0) < (int64_t)max_wait_ms * 1000) {
        uart_flush_input(UART_PORT);

        modem_send_line("AT+CPIN?");
        modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
        log_modem_rx(s_modem_rx);

        if (strstr(s_modem_rx, "+CPIN: READY")) {
            ESP_LOGI(TAG, "SIM READY");
            return true;
        }

        vTaskDelay(pdMS_TO_TICKS(3000));
    }

    ESP_LOGE(TAG, "SIM not ready");
    return false;
}

static void lte_log_attach_diag(void)
{
    modem_send_line("AT+QNWINFO");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+COPS?");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+CGREG?");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);
}

static void modem_lte_radio_bringup(void)
{
    uart_flush_input(UART_PORT);

    modem_send_line("ATE0");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+CMEE=2");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+CFUN=1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+CEREG=2");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+COPS=0");
    modem_read(s_modem_rx, MODEM_RX_CAP, 15000);
    log_modem_rx(s_modem_rx);

    ESP_LOGI(TAG, "LTE radio started. Waiting for network search...");
    vTaskDelay(pdMS_TO_TICKS(12000));
}

static bool lte_configure_packet_context_once(void)
{
    if (s_lte_packet_cfg_done) {
        return true;
    }

    modem_send_line("AT+QIDEACT=1");
    modem_read(s_modem_rx, MODEM_RX_CAP, QIDEACT_READ_MS);
    log_modem_rx(s_modem_rx);

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QICSGP=1,%d,\"%s\",\"\",\"\",1",
        LTE_PDP_CONTEXT_TYPE,
        LTE_APN
    );

    modem_send_line(s_at_line);
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);

    if (!modem_response_ok(s_modem_rx)) {
        ESP_LOGE(TAG, "QICSGP failed. Check APN or PDP type.");
        return false;
    }

    s_lte_packet_cfg_done = true;
    return true;
}

static bool lte_wait_eps_registered(uint32_t max_wait_ms)
{
    const int64_t t0 = esp_timer_get_time();
    int64_t last_diag_us = 0;

    ESP_LOGI(TAG, "Waiting for LTE EPS registration, up to %u seconds...",
             (unsigned)(max_wait_ms / 1000u));

    while ((esp_timer_get_time() - t0) < (int64_t)max_wait_ms * 1000) {
        uart_flush_input(UART_PORT);

        modem_send_line("AT+CEREG?");
        modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
        log_modem_rx(s_modem_rx);

        if (lte_eps_registered(s_modem_rx)) {
            ESP_LOGI(TAG, "LTE EPS registered");
            return true;
        }

        int stat = lte_cereg_stat_from(s_modem_rx);

        ESP_LOGW(TAG, "CEREG stat=%d. Need 1 or 5.", stat);

        int64_t now = esp_timer_get_time();

        if (now - last_diag_us > 25 * 1000000LL) {
            last_diag_us = now;
            lte_log_attach_diag();
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    ESP_LOGE(TAG, "LTE EPS registration failed");
    lte_log_attach_diag();

    return false;
}

static bool lte_query_pdp_active(void)
{
    uart_flush_input(UART_PORT);

    modem_send_line("AT+QIACT?");
    modem_read_until("+QIACT:", s_modem_rx, MODEM_RX_CAP, 15000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+QIACT: 1")) {
        ESP_LOGI(TAG, "PDP context 1 already active");
        s_pdp_active = true;
        return true;
    }

    return false;
}

static bool lte_ensure_pdp(void)
{
    if (s_pdp_active) {
        if (lte_query_pdp_active()) {
            return true;
        }

        s_pdp_active = false;
    }

    if (!lte_configure_packet_context_once()) {
        return false;
    }

    uart_flush_input(UART_PORT);

    modem_send_line("AT+CEREG?");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    if (!lte_eps_registered(s_modem_rx)) {
        ESP_LOGW(TAG, "LTE not registered. Waiting again...");
        if (!lte_wait_eps_registered(30000u)) {
            return false;
        }
    }

    modem_send_line("AT+CGATT?");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+CGATT: 0")) {
        modem_send_line("AT+CGATT=1");
        modem_read_until("OK", s_modem_rx, MODEM_RX_CAP, 30000);
        log_modem_rx(s_modem_rx);
    }

    if (lte_query_pdp_active()) {
        return true;
    }

    uart_flush_input(UART_PORT);

    modem_send_line("AT+QIACT=1");
    modem_read_until("OK", s_modem_rx, MODEM_RX_CAP, 60000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+CME ERROR") ||
        strstr(s_modem_rx, "+CMS ERROR") ||
        strstr(s_modem_rx, "\r\nERROR\r\n")) {

        ESP_LOGW(TAG, "QIACT returned error. Checking active PDP...");

        if (lte_query_pdp_active()) {
            return true;
        }

        ESP_LOGE(TAG, "PDP activation failed");
        return false;
    }

    if (!lte_query_pdp_active()) {
        ESP_LOGE(TAG, "PDP not active after QIACT");
        return false;
    }

    modem_send_line("AT+CGPADDR=1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+QIDNSCFG=1,\"8.8.8.8\",\"8.8.4.4\"");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    s_pdp_active = true;

    ESP_LOGI(TAG, "LTE data ready");

    return true;
}

/* ================= MQTT FUNCTIONS ================= */

static void mqtt_reset_state(void)
{
    s_mqtt_opened = false;
    s_mqtt_connected = false;
    s_mqtt_subscribed = false;
}

static bool mqtt_close_client(void)
{
    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QMTDISC=%d",
        MQTT_CLIENT_IDX
    );

    modem_send_line(s_at_line);
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QMTCLOSE=%d",
        MQTT_CLIENT_IDX
    );

    modem_send_line(s_at_line);
    modem_read_until("+QMTCLOSE:", s_modem_rx, MODEM_RX_CAP, 10000);
    log_modem_rx(s_modem_rx);

    mqtt_reset_state();

    return true;
}

static bool mqtt_open_network(void)
{
    if (s_mqtt_opened) {
        return true;
    }

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QMTCFG=\"recv/mode\",%d,0,1",
        MQTT_CLIENT_IDX
    );

    modem_send_line(s_at_line);
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QMTCFG=\"version\",%d,4",
        MQTT_CLIENT_IDX
    );

    modem_send_line(s_at_line);
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QMTOPEN=%d,\"%s\",%d",
        MQTT_CLIENT_IDX,
        MQTT_HOST,
        MQTT_PORT
    );

    uart_flush_input(UART_PORT);

    modem_send_line(s_at_line);
    modem_read_until("+QMTOPEN:", s_modem_rx, MODEM_RX_CAP, 60000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+QMTOPEN: 0,0") ||
        strstr(s_modem_rx, "+QMTOPEN: 0, 0")) {

        ESP_LOGI(TAG, "MQTT TCP opened");
        s_mqtt_opened = true;
        return true;
    }

    ESP_LOGE(TAG, "MQTT open failed");

    return false;
}

static bool mqtt_connect_client(void)
{
    if (s_mqtt_connected) {
        return true;
    }

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QMTCONN=%d,\"%s\",\"%s\",\"%s\"",
        MQTT_CLIENT_IDX,
        s_mqtt_client_id,
        MQTT_USERNAME,
        MQTT_PASSWORD
    );

    uart_flush_input(UART_PORT);

    modem_send_line(s_at_line);
    modem_read_until("+QMTCONN:", s_modem_rx, MODEM_RX_CAP, 30000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+QMTCONN: 0,0,0") ||
        strstr(s_modem_rx, "+QMTCONN: 0, 0, 0")) {

        ESP_LOGI(TAG, "MQTT connected");
        s_mqtt_connected = true;
        return true;
    }

    ESP_LOGE(TAG, "MQTT connect failed");

    return false;
}

static bool mqtt_subscribe_topic(void)
{
    if (s_mqtt_subscribed) {
        return true;
    }

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QMTSUB=%d,1,\"%s\",%d",
        MQTT_CLIENT_IDX,
        s_mqtt_topic,
        MQTT_QOS
    );

    uart_flush_input(UART_PORT);

    modem_send_line(s_at_line);
    modem_read_until("+QMTSUB:", s_modem_rx, MODEM_RX_CAP, 30000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+QMTSUB: 0,1,0") ||
        strstr(s_modem_rx, "+QMTSUB: 0, 1, 0")) {

        ESP_LOGI(TAG, "MQTT subscribed to topic: %s", s_mqtt_topic);
        s_mqtt_subscribed = true;
        return true;
    }

    ESP_LOGE(TAG, "MQTT subscribe failed");

    return false;
}

static bool mqtt_ensure_connected(void)
{
    if (!lte_ensure_pdp()) {
        ESP_LOGE(TAG, "PDP not ready. MQTT skipped.");
        return false;
    }

    if (!s_mqtt_opened) {
        if (!mqtt_open_network()) {
            mqtt_close_client();
            return false;
        }
    }

    if (!s_mqtt_connected) {
        if (!mqtt_connect_client()) {
            mqtt_close_client();
            return false;
        }
    }

    if (!s_mqtt_subscribed) {
        if (!mqtt_subscribe_topic()) {
            mqtt_close_client();
            return false;
        }
    }

    return true;
}

static bool mqtt_publish_to_topic(const char *topic, const char *payload)
{
    if (!topic || !payload) {
        return false;
    }

    if (!mqtt_ensure_connected()) {
        return false;
    }

    int payload_len = strlen(payload);

    ESP_LOGI(TAG, "MQTT PUBLISH TOPIC  : %s", topic);
    ESP_LOGI(TAG, "MQTT PUBLISH PAYLOAD: %s", payload);

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QMTPUBEX=%d,0,0,0,\"%s\",%d",
        MQTT_CLIENT_IDX,
        topic,
        payload_len
    );

    uart_flush_input(UART_PORT);

    modem_send_line(s_at_line);

    modem_read_until(">", s_modem_rx, MODEM_RX_CAP, 10000);
    log_modem_rx(s_modem_rx);

    if (!strstr(s_modem_rx, ">")) {
        ESP_LOGE(TAG, "MQTTPUB prompt not received");
        mqtt_close_client();
        return false;
    }

    uart_write_bytes(UART_PORT, payload, payload_len);

    modem_read_until("+QMTPUBEX:", s_modem_rx, MODEM_RX_CAP, 30000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+QMTPUBEX: 0,0,0") ||
        strstr(s_modem_rx, "+QMTPUBEX: 0, 0, 0")) {

        ESP_LOGI(TAG, "MQTT publish success");
        return true;
    }

    ESP_LOGE(TAG, "MQTT publish failed");
    mqtt_close_client();

    return false;
}

static bool mqtt_publish_payload(const char *payload)
{
    return mqtt_publish_to_topic(s_mqtt_topic, payload);
}

static bool mqtt_is_ota_update_cmd(const char *data)
{
    return data &&
           strstr(data, "+QMTRECV:") &&
           strstr(data, "OTA-Update");
}

static bool mqtt_is_ota_restart_cmd(const char *data)
{
    return data &&
           strstr(data, "+QMTRECV:") &&
           strstr(data, "OTA-Restart");
}

static bool mqtt_extract_json_string_value(const char *data,
                                           const char *key,
                                           char *out,
                                           size_t out_size)
{
    if (!data || !key || !out || out_size == 0) {
        return false;
    }

    out[0] = '\0';

    char pattern[64];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);

    const char *p = strstr(data, pattern);
    if (!p) {
        return false;
    }

    p += strlen(pattern);

    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
        p++;
    }

    if (*p != ':') {
        return false;
    }

    p++;

    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
        p++;
    }

    if (*p != '"') {
        return false;
    }

    p++;

    size_t i = 0;
    while (*p && *p != '"' && i < (out_size - 1)) {
        out[i++] = *p++;
    }

    out[i] = '\0';

    return i > 0;
}

static void ota_set_pending_url_from_mqtt(const char *data)
{
    char url[OTA_URL_MAX_LEN];

    if (mqtt_extract_json_string_value(data, "firmware_url", url, sizeof(url)) &&
        (strncmp(url, "http://", 7) == 0 || strncmp(url, "https://", 8) == 0)) {
        strncpy(s_ota_firmware_url, url, sizeof(s_ota_firmware_url) - 1);
        s_ota_firmware_url[sizeof(s_ota_firmware_url) - 1] = '\0';
    } else {
        strncpy(s_ota_firmware_url, OTA_FIRMWARE_URL, sizeof(s_ota_firmware_url) - 1);
        s_ota_firmware_url[sizeof(s_ota_firmware_url) - 1] = '\0';
    }

    ESP_LOGI(TAG, "OTA firmware URL selected: %s", s_ota_firmware_url);
}

static bool mqtt_is_own_status_echo(const char *data)
{
    return data &&
           strstr(data, "+QMTRECV:") &&
           strstr(data, "\"status\":\"online\"");
}

static bool mqtt_is_pump_start_cmd(const char *data)
{
    return data &&
           strstr(data, "+QMTRECV:") &&
           strstr(data, "\"screen\":\"PumpControl\"") &&
           (strstr(data, "\"msg\":\"Startmoter\"") ||
            strstr(data, "\"msg\":\"Startmotor\""));
}

static bool mqtt_is_pump_stop_cmd(const char *data)
{
    return data &&
           strstr(data, "+QMTRECV:") &&
           strstr(data, "\"screen\":\"PumpControl\"") &&
           (strstr(data, "\"msg\":\"Stopmoter\"") ||
            strstr(data, "\"msg\":\"Stopmotor\""));
}

static bool mqtt_parse_pump_timer_cmd(const char *data, int *minutes_out)
{
    if (!data || !minutes_out || !strstr(data, "+QMTRECV:")) {
        return false;
    }

    const char *p = strstr(data, "settimer**");
    if (!p) {
        return false;
    }

    p += strlen("settimer**");

    int minutes = 0;
    while (*p >= '0' && *p <= '9') {
        minutes = (minutes * 10) + (*p - '0');
        p++;
    }

    if (minutes < PUMP_TIMER_MIN_MINUTES || minutes > PUMP_TIMER_MAX_MINUTES) {
        ESP_LOGW(TAG, "Invalid timer minutes received: %d", minutes);
        return false;
    }

    *minutes_out = minutes;
    return true;
}

static void mqtt_check_incoming(void)
{
    size_t avail = 0;

    uart_get_buffered_data_len(UART_PORT, &avail);
    if (avail == 0) {
        return;
    }

    int len = modem_read(s_modem_rx, MODEM_RX_CAP, 500);
    if (len <= 0) {
        return;
    }

    ESP_LOGI(TAG, "MQTT / MODEM URC:\n%s", s_modem_rx);

    if (!strstr(s_modem_rx, "+QMTRECV:")) {
        /* fall through to other URC handlers below */
    } else if (mqtt_is_ota_restart_cmd(s_modem_rx)) {
        ESP_LOGI(TAG, "OTA RESTART COMMAND RECEIVED");
        ESP_LOGI(TAG, "%s", s_modem_rx);

        s_ota_restart_pending = true;
        publish_pump_response("OTA restart command received, device will restart now");
        return;
    } else if (mqtt_is_ota_update_cmd(s_modem_rx)) {
        ESP_LOGI(TAG, "OTA UPDATE COMMAND RECEIVED");
        ESP_LOGI(TAG, "%s", s_modem_rx);

        ota_set_pending_url_from_mqtt(s_modem_rx);
        s_ota_update_pending = true;
        publish_pump_response("OTA update command received, firmware download will start");
        return;
    } else if (mqtt_is_own_status_echo(s_modem_rx)) {
        ESP_LOGD(TAG, "Ignoring own online status MQTT echo");
        return;
    } else if (mqtt_is_pump_start_cmd(s_modem_rx)) {
        ESP_LOGI(TAG, "START MOTOR COMMAND RECEIVED");
        ESP_LOGI(TAG, "%s", s_modem_rx);

        s_last_pump_command_us = esp_timer_get_time();
        pump_timer_cancel();
        start_pump_pulse();
        flow_check_start();

        ESP_LOGI(TAG, "START MOTOR RELAY PULSE DONE");
        ESP_LOGI(TAG, "FLOW DETECTION STARTED (runs until Stopmoter command)");

        publish_pump_response("Moter start command received, flow checking started");
        return;
    } else if (mqtt_is_pump_stop_cmd(s_modem_rx)) {
        ESP_LOGI(TAG, "STOP MOTOR COMMAND RECEIVED");
        ESP_LOGI(TAG, "%s", s_modem_rx);

        s_last_pump_command_us = esp_timer_get_time();
        pump_timer_cancel();
        stop_pump_pulse();
        flow_check_stop();

        ESP_LOGI(TAG, "STOP MOTOR RELAY PULSE DONE");
        ESP_LOGI(TAG, "FLOW DETECTION STOPPED");

        publish_timer_status("cancelled", 0);
        publish_pump_response("Moter stop command received, flow checking stopped");
        return;
    } else {
        int timer_minutes = 0;
        if (mqtt_parse_pump_timer_cmd(s_modem_rx, &timer_minutes)) {
            ESP_LOGI(TAG, "PUMP TIMER COMMAND RECEIVED: %d minute(s)", timer_minutes);
            ESP_LOGI(TAG, "%s", s_modem_rx);

            pump_timer_start(timer_minutes);
            return;
        }
    }

    if (strstr(s_modem_rx, "+QMTRECV:")) {
        ESP_LOGD(TAG, "Ignoring unrelated MQTT message");
        return;
    }

    if (strstr(s_modem_rx, "+QMTSTAT:")) {
        ESP_LOGW(TAG, "MQTT status changed. Reconnecting...");
        mqtt_close_client();
        return;
    }

    if (strstr(s_modem_rx, "+QIURC: \"pdpdeact\"")) {
        ESP_LOGW(TAG, "PDP deactivated by network");
        s_pdp_active = false;
        mqtt_close_client();
        return;
    }
}

static void IRAM_ATTR flow_pulse_isr(void *arg)
{
    s_flow_pulse_count++;
}

static void flow_sensor_init(void)
{
    gpio_config_t flow_io = {
        .pin_bit_mask = (1ULL << FLOW_SENSOR_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE
    };

    gpio_config(&flow_io);

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(err));
        return;
    }

    gpio_isr_handler_add(FLOW_SENSOR_GPIO, flow_pulse_isr, NULL);

    ESP_LOGI(TAG, "FLOW SENSOR INITIALIZED GPIO=%d", FLOW_SENSOR_GPIO);
}

static void flow_check_finalize(void)
{
    char response_payload[160];

    if (s_max_flow_rate > FLOW_MIN_RATE_LPM) {
        snprintf(
            response_payload,
            sizeof(response_payload),
            "Water pump starting successfully | Max Flow: %.2f L/min",
            s_max_flow_rate
        );
    } else {
        snprintf(
            response_payload,
            sizeof(response_payload),
            "Water pump starting FAIL | No water flow | Max Flow: %.2f L/min",
            s_max_flow_rate
        );
    }

    ESP_LOGI("FLOW", "Flow Check Completed: %s", response_payload);

    strncpy(s_flow_response_payload, response_payload, sizeof(s_flow_response_payload) - 1);
    s_flow_response_payload[sizeof(s_flow_response_payload) - 1] = '\0';
    s_flow_response_pending = true;
}

static void flow_rating_queue_publish(float rate_lpm)
{
    snprintf(
        s_flow_rating_payload,
        sizeof(s_flow_rating_payload),
        "{\"flowsensor\":\"rattingsending\",\"rating\":\"%.2f L/min\"}",
        rate_lpm
    );

    s_flow_rating_pending = true;
}

static void flow_check_start(void)
{
    s_flow_response_pending = false;
    s_flow_response_payload[0] = '\0';
    s_flow_rating_pending = false;
    s_flow_rating_payload[0] = '\0';
    s_flow_check_active = false;
    s_flow_check_timer_sec = 0;
    s_flow_rating_publish_sec = 0;
    s_flow_rate = 0.0f;
    s_max_flow_rate = 0.0f;
    s_flow_pulse_count = 0;

    s_flow_check_active = true;
    flow_rating_queue_publish(0.0f);
}

static void flow_check_stop(void)
{
    if (!s_flow_check_active) {
        ESP_LOGW("FLOW", "Stop requested but flow detection was not active");
        return;
    }

    s_flow_check_active = false;
    s_flow_rating_pending = false;
    flow_check_finalize();

    s_flow_check_timer_sec = 0;
    s_flow_rating_publish_sec = 0;
    s_flow_rate = 0.0f;
    s_flow_pulse_count = 0;
}

static void flow_monitor_task(void *arg)
{
    while (1) {
        if (s_flow_check_active) {
            uint32_t pulses = s_flow_pulse_count;
            s_flow_pulse_count = 0;

            /* YF-S201 common formula: Pulse frequency / 7.5 = L/min */
            s_flow_rate = pulses / 7.5f;

            if (s_flow_rate > s_max_flow_rate) {
                s_max_flow_rate = s_flow_rate;
            }

            s_flow_check_timer_sec++;

            ESP_LOGI("FLOW", "Flow: %.2f L/min | Max: %.2f | Running: %d sec",
                     s_flow_rate,
                     s_max_flow_rate,
                     s_flow_check_timer_sec);

            s_flow_rating_publish_sec++;
            if (s_flow_rating_publish_sec >= FLOW_RATING_PUBLISH_INTERVAL_SEC) {
                s_flow_rating_publish_sec = 0;
                flow_rating_queue_publish(s_flow_rate);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static void start_pump_pulse(void)
{
    ESP_LOGI(TAG, "START MOTOR RELAY PULSE ON GPIO=%d", RELAY1_GPIO);

    /* Keep STOP relay OFF before START pulse */
    gpio_set_level(RELAY2_GPIO, 1);

    gpio_set_level(RELAY1_GPIO, 0);           // relay ON / button press
    vTaskDelay(pdMS_TO_TICKS(RELAY_PULSE_MS));
    gpio_set_level(RELAY1_GPIO, 1);           // relay OFF / button release

    ESP_LOGI(TAG, "START MOTOR RELAY PULSE DONE");
}

static void stop_pump_pulse(void)
{
    ESP_LOGI(TAG, "STOP MOTOR RELAY PULSE ON GPIO=%d", RELAY2_GPIO);

    /* Keep START relay OFF before STOP pulse */
    gpio_set_level(RELAY1_GPIO, 1);

    gpio_set_level(RELAY2_GPIO, 0);           // relay ON / button press
    vTaskDelay(pdMS_TO_TICKS(RELAY_PULSE_MS));
    gpio_set_level(RELAY2_GPIO, 1);           // relay OFF / button release

    ESP_LOGI(TAG, "STOP MOTOR RELAY PULSE DONE");
}

static void publish_timer_status(const char *status, int remaining_sec)
{
    char payload[192];

    if (remaining_sec < 0) {
        remaining_sec = 0;
    }

    snprintf(
        payload,
        sizeof(payload),
        "{\"timer_status\":\"%s\",\"timer_minutes\":%d,\"remaining_sec\":%d,\"motor_status\":\"%s\"}",
        status ? status : "unknown",
        s_pump_timer_total_minutes,
        remaining_sec,
        s_pump_timer_active ? "running" : "stopped"
    );

    ESP_LOGI(TAG, "PUBLISH TIMER STATUS: %s", payload);
    mqtt_publish_to_topic(MQTT_RESPONSE_TOPIC, payload);
}

static void pump_timer_cancel(void)
{
    if (!s_pump_timer_active) {
        return;
    }

    s_pump_timer_active = false;
    s_pump_timer_end_us = 0;
    s_pump_timer_last_status_us = 0;
    s_pump_timer_total_minutes = 0;
}

static void pump_timer_start(int minutes)
{
    if (minutes < PUMP_TIMER_MIN_MINUTES || minutes > PUMP_TIMER_MAX_MINUTES) {
        publish_pump_response("Invalid timer value. Use settimer**minutes, example settimer**10");
        return;
    }

    s_last_pump_command_us = esp_timer_get_time();

    /* If old timer is already active, replace it with new timer. */
    s_pump_timer_active = false;
    s_pump_timer_total_minutes = minutes;
    s_pump_timer_end_us = esp_timer_get_time() + ((int64_t)minutes * 60LL * 1000000LL);
    s_pump_timer_last_status_us = 0;
    s_pump_timer_active = true;

    start_pump_pulse();
    flow_check_start();

    publish_timer_status("started", minutes * 60);
    publish_pump_response("Timer started, motor started automatically");
}

static void pump_timer_check(void)
{
    if (!s_pump_timer_active) {
        return;
    }

    int64_t now_us = esp_timer_get_time();
    int remaining_sec = (int)((s_pump_timer_end_us - now_us + 999999LL) / 1000000LL);

    if (remaining_sec <= 0) {
        ESP_LOGI(TAG, "PUMP TIMER COMPLETED. AUTO STOPPING MOTOR.");

        s_last_pump_command_us = now_us;
        s_pump_timer_active = false;

        stop_pump_pulse();
        flow_check_stop();

        publish_timer_status("completed", 0);
        publish_pump_response("Timer completed, motor stopped automatically");

        s_pump_timer_total_minutes = 0;
        s_pump_timer_end_us = 0;
        s_pump_timer_last_status_us = 0;
        return;
    }

    if (s_pump_timer_last_status_us == 0 ||
        (now_us - s_pump_timer_last_status_us) >=
        ((int64_t)PUMP_TIMER_STATUS_INTERVAL_SEC * 1000000LL)) {
        s_pump_timer_last_status_us = now_us;
        publish_timer_status("running", remaining_sec);
    }
}

static void publish_pump_response(const char *response)
{
    char payload[128];

    snprintf(
        payload,
        sizeof(payload),
        "{\"responce\":\"%s\"}",
        response
    );

    ESP_LOGI(TAG, "PUBLISH PUMP RESPONSE: %s", payload);

    if (mqtt_publish_to_topic(MQTT_RESPONSE_TOPIC, payload)) {
        ESP_LOGI(TAG, "PUMP RESPONSE PUBLISHED SUCCESSFULLY ON TOPIC: %s", MQTT_RESPONSE_TOPIC);
    } else {
        ESP_LOGE(TAG, "FAILED TO PUBLISH PUMP RESPONSE");
    }
}


/* ================= APP MAIN ================= */

void app_main(void)
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    uart_driver_install(
        UART_PORT,
        UART_RX_RING,
        0,
        0,
        NULL,
        0
    );

    uart_param_config(UART_PORT, &uart_config);

    uart_set_pin(
        UART_PORT,
        UART_TX_PIN,
        UART_RX_PIN,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    );

    ESP_LOGI(TAG, "UART INITIALIZED TX=%d RX=%d",
             UART_TX_PIN,
             UART_RX_PIN);

    prepare_device_mac_topic();
    ota_log_running_partition();

    gpio_reset_pin(MODEM_PWRKEY);
    gpio_set_direction(MODEM_PWRKEY, GPIO_MODE_OUTPUT);

    gpio_reset_pin(RELAY1_GPIO);
    gpio_set_direction(RELAY1_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(RELAY1_GPIO, 1);   // relay OFF because relay is active LOW

    gpio_reset_pin(RELAY2_GPIO);
    gpio_set_direction(RELAY2_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(RELAY2_GPIO, 1);   // relay OFF because relay is active LOW

    ESP_LOGI(TAG, "START RELAY GPIO INITIALIZED PIN=%d", RELAY1_GPIO);
    ESP_LOGI(TAG, "STOP  RELAY GPIO INITIALIZED PIN=%d", RELAY2_GPIO);

    flow_sensor_init();
    xTaskCreate(flow_monitor_task, "flow_monitor_task", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "POWERING MODEM...");

    gpio_set_level(MODEM_PWRKEY, 1);
    vTaskDelay(pdMS_TO_TICKS(2000));
    gpio_set_level(MODEM_PWRKEY, 0);

    ESP_LOGI(TAG, "MODEM POWER KEY DONE");

    vTaskDelay(pdMS_TO_TICKS(5000));

    uart_flush_input(UART_PORT);

    modem_send_line("AT");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);

    modem_send_line("ATE0");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    if (!modem_wait_sim_ready(60000u)) {
        ESP_LOGE(TAG, "SIM not ready. Stop.");
        return;
    }

    modem_send_line("AT+CSQ");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);

    modem_lte_radio_bringup();

    if (!lte_configure_packet_context_once()) {
        ESP_LOGE(TAG, "LTE packet context failed. Stop.");
        return;
    }

    if (!lte_wait_eps_registered(LTE_BOOT_EPS_WAIT_MS)) {
        ESP_LOGE(TAG, "LTE network registration failed. Stop.");
        return;
    }

    if (!lte_ensure_pdp()) {
        ESP_LOGE(TAG, "PDP activation failed. Stop.");
        return;
    }

    if (!mqtt_ensure_connected()) {
        ESP_LOGE(TAG, "Initial MQTT connection failed.");
    }

    int64_t last_pub_us = 0;
    int counter = 0;

    while (1) {
        mqtt_check_incoming();
        pump_timer_check();

        if (s_ota_restart_pending) {
            s_ota_restart_pending = false;
            ota_restart_to_updated_firmware();
        }

        if (s_ota_update_pending) {
            char ota_url_copy[OTA_URL_MAX_LEN];

            s_ota_update_pending = false;
            strncpy(ota_url_copy, s_ota_firmware_url, sizeof(ota_url_copy) - 1);
            ota_url_copy[sizeof(ota_url_copy) - 1] = '\0';

            if (ota_url_copy[0] == '\0') {
                strncpy(ota_url_copy, OTA_FIRMWARE_URL, sizeof(ota_url_copy) - 1);
                ota_url_copy[sizeof(ota_url_copy) - 1] = '\0';
            }

            ota_start_update_from_url(ota_url_copy);
        }

        int64_t now_us = esp_timer_get_time();

        if (s_flow_rating_pending && s_flow_check_active) {
            char rating_payload[128];

            strncpy(rating_payload, s_flow_rating_payload, sizeof(rating_payload) - 1);
            rating_payload[sizeof(rating_payload) - 1] = '\0';

            s_flow_rating_pending = false;

            ESP_LOGI(TAG, "PUBLISH FLOW RATING: %s", rating_payload);
            if (mqtt_publish_payload(rating_payload)) {
                last_pub_us = now_us;
            }
        }

        if (s_flow_response_pending) {
            char flow_response_copy[160];

            strncpy(flow_response_copy, s_flow_response_payload, sizeof(flow_response_copy) - 1);
            flow_response_copy[sizeof(flow_response_copy) - 1] = '\0';

            s_flow_response_pending = false;
            s_flow_response_payload[0] = '\0';

            ESP_LOGI(TAG, "PUBLISH FLOW RESULT RESPONSE: %s", flow_response_copy);
            publish_pump_response(flow_response_copy);
            last_pub_us = now_us;
        }

        bool recently_handled_pump_command =
            s_flow_check_active ||
            ((s_last_pump_command_us > 0) &&
             ((now_us - s_last_pump_command_us) < 3000000LL));

        if (!recently_handled_pump_command &&
            (last_pub_us == 0 ||
             (now_us - last_pub_us) >=
             (int64_t)MQTT_PUBLISH_INTERVAL_MS * 1000)) {

            char payload[256];

            snprintf(
                payload,
                sizeof(payload),
                "{\"mac\":\"%s\",\"topic\":\"%s\",\"counter\":%d,\"status\":\"online\"}",
                s_device_mac,
                s_mqtt_topic,
                counter++
            );

            ESP_LOGI(TAG, "MQTT PUBLISH TOPIC  : %s", s_mqtt_topic);
            ESP_LOGI(TAG, "MQTT PUBLISH PAYLOAD: %s", payload);

            if (mqtt_publish_payload(payload)) {
                last_pub_us = now_us;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
