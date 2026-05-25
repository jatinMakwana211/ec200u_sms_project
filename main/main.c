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

#define TAG "EC200U_MQTT"

/* ================= LTE CONFIG ================= */

#define LTE_APN "jionet"

/*
1 = IPv4
2 = IPv6
3 = IPv4v6
For Jio, IPv4v6 is usually better.
*/
#define LTE_PDP_CONTEXT_TYPE 3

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

/* ================= UART / MODEM CONFIG ================= */

#define UART_PORT      UART_NUM_1
#define UART_TX_PIN    17
#define UART_RX_PIN    18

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

static char s_device_mac[32];
static char s_mqtt_topic[64];
static char s_mqtt_client_id[64];
static void mqtt_check_incoming(void);
static bool mqtt_is_pump_start_cmd(const char *data);
static bool mqtt_is_pump_stop_cmd(const char *data);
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

/* ================= RELAY CONFIG =================
   Two channel relay module:
   RELAY1_GPIO = START motor button relay
   RELAY2_GPIO = STOP motor button relay

   Most relay modules are ACTIVE LOW:
   gpio_set_level(pin, 0) = relay ON
   gpio_set_level(pin, 1) = relay OFF
*/
#define RELAY1_GPIO GPIO_NUM_14
#define RELAY2_GPIO GPIO_NUM_21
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
    } else if (mqtt_is_own_status_echo(s_modem_rx)) {
        ESP_LOGD(TAG, "Ignoring own online status MQTT echo");
        return;
    } else if (mqtt_is_pump_start_cmd(s_modem_rx)) {
        ESP_LOGI(TAG, "START MOTOR COMMAND RECEIVED");
        ESP_LOGI(TAG, "%s", s_modem_rx);

        s_last_pump_command_us = esp_timer_get_time();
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
        stop_pump_pulse();
        flow_check_stop();

        ESP_LOGI(TAG, "STOP MOTOR RELAY PULSE DONE");
        ESP_LOGI(TAG, "FLOW DETECTION STOPPED");

        publish_pump_response("Moter stop command received, flow checking stopped");
        return;
    } else if (strstr(s_modem_rx, "+QMTRECV:")) {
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
