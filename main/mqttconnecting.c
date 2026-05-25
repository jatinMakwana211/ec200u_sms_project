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

static bool mqtt_publish_payload(const char *payload)
{
    if (!payload) {
        return false;
    }

    if (!mqtt_ensure_connected()) {
        return false;
    }

    int payload_len = strlen(payload);

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QMTPUBEX=%d,0,0,0,\"%s\",%d",
        MQTT_CLIENT_IDX,
        s_mqtt_topic,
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

static void mqtt_check_incoming(void)
{
    int len = uart_read_bytes(
        UART_PORT,
        (uint8_t *)s_modem_rx,
        MODEM_RX_CAP - 1,
        pdMS_TO_TICKS(100)
    );

    if (len <= 0) {
        return;
    }

    s_modem_rx[len] = '\0';

    ESP_LOGI(TAG, "MQTT / MODEM URC:\n%s", s_modem_rx);

    if (strstr(s_modem_rx, "+QMTRECV:")) {
        ESP_LOGI(TAG, "MQTT MESSAGE RECEIVED ON SERIAL MONITOR");
        ESP_LOGI(TAG, "%s", s_modem_rx);
    }

    if (strstr(s_modem_rx, "+QMTSTAT:")) {
        ESP_LOGW(TAG, "MQTT status changed. Reconnecting...");
        mqtt_close_client();
    }

    if (strstr(s_modem_rx, "+QIURC: \"pdpdeact\"")) {
        ESP_LOGW(TAG, "PDP deactivated by network");
        s_pdp_active = false;
        mqtt_close_client();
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

        if (last_pub_us == 0 ||
            (now_us - last_pub_us) >=
            (int64_t)MQTT_PUBLISH_INTERVAL_MS * 1000) {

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