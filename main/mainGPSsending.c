#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "driver/gpio.h"

#include "esp_log.h"
#include "esp_timer.h"

#define TAG "EC200U_GPS"

#define LTE_APN "jionet"

/*
1 = IPv4
2 = IPv6
3 = IPv4v6  (BEST FOR JIO)
*/
#define LTE_PDP_CONTEXT_TYPE 3

/*
IMPORTANT:
- Private LAN URLs (192.168.x / 10.x) are NOT reachable from the carrier network.
- Jio often gives IPv6-only PDP (+CGPADDR shows 0.0.0.0 + IPv6). Then +CME ERROR 714
  on HTTP usually means DNS / no IPv4 path to an IPv4-only host — use a public hostname
  with AAAA (IPv6) or a tunnel (ngrok), or a server reachable over IPv6.
*/
#define HTTP_LOCATION_URL "https://payphone-kissable-fasting.ngrok-free.dev/location"

/** Quectel AT+QHTTPCFG "contenttype" value for JSON body (not a string — string form returns ERROR). */
#define HTTP_QHTTP_CONTENTTYPE_JSON 4

#define HTTP_POST_MIN_INTERVAL_MS 5000u

#define UART_PORT      UART_NUM_1
#define UART_TX_PIN    13
#define UART_RX_PIN    12

#define MODEM_PWRKEY   GPIO_NUM_4

#define UART_RX_RING   2048

#define MODEM_RX_CAP   2048

static char s_modem_rx[MODEM_RX_CAP];
static char s_at_line[256];
static char s_json_body[256];

#define QGPSLOC_POLL_MS       3000
#define QGPS_WARMUP_MS        5000

/** Wait properly for SIM/LTE before HTTP, otherwise raw JSON will never be sent. */
#define LTE_BOOT_EPS_WAIT_MS  90000u

#define QIDEACT_READ_MS       15000

static bool s_pdp_active = false;
static bool s_lte_packet_cfg_done = false;
static bool s_http_cfg_done = false;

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
           strstr(buf, "+QHTTPPOST:") ||
           strstr(buf, "+QHTTPREAD:");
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
            /* No more bytes after a partial response: return early instead of waiting full timeout. */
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
    if (data[0] != '\0') {
        ESP_LOGI(TAG, "RECV:\n%s", data);
    } else {
        ESP_LOGW(TAG, "NO RESPONSE");
    }
}

static bool modem_response_ok(const char *resp)
{
    return resp &&
           strstr(resp, "OK") &&
           !strstr(resp, "ERROR");
}

static int nmea_dm_token_to_deg(const char *tok, double *out_deg)
{
    size_t n = strlen(tok);

    if (n < 4) {
        return -1;
    }

    char hemi = (char)toupper((unsigned char)tok[n - 1]);

    double sign = 1.0;

    if (hemi == 'S' || hemi == 'W') {
        sign = -1.0;
    } else if (hemi != 'N' && hemi != 'E') {
        return -1;
    }

    char num[32];

    memcpy(num, tok, n - 1);

    num[n - 1] = '\0';

    double dm = strtod(num, NULL);

    double deg_int = floor(dm / 100.0);

    double min_frac = dm - deg_int * 100.0;

    *out_deg = sign * (deg_int + min_frac / 60.0);

    return 0;
}

static bool parse_qgpsloc(
    const char *resp,
    double *lat,
    double *lon,
    char *utc,
    size_t utc_sz)
{
    const char *p = strstr(resp, "+QGPSLOC:");

    if (!p) {
        return false;
    }

    p += strlen("+QGPSLOC:");

    while (*p == ' ' || *p == ':') {
        p++;
    }

    char utcbuf[32];
    char lat_tok[32];
    char lon_tok[32];

    if (sscanf(
            p,
            "%31[^,],%31[^,],%31[^,]",
            utcbuf,
            lat_tok,
            lon_tok) == 3) {

        size_t ln = strlen(lat_tok);
        size_t le = strlen(lon_tok);

        char hlat = toupper(lat_tok[ln - 1]);
        char hlon = toupper(lon_tok[le - 1]);

        if ((hlat == 'N' || hlat == 'S') &&
            (hlon == 'E' || hlon == 'W')) {

            snprintf(utc, utc_sz, "%s", utcbuf);

            if (nmea_dm_token_to_deg(lat_tok, lat) == 0 &&
                nmea_dm_token_to_deg(lon_tok, lon) == 0) {
                return true;
            }
        }
    }

    double la = 0.0;
    double lo = 0.0;

    if (sscanf(
            p,
            "%31[^,],%lf,%lf",
            utcbuf,
            &la,
            &lo) == 3) {

        if (fabs(la) <= 90.0 &&
            fabs(lo) <= 180.0) {

            snprintf(utc, utc_sz, "%s", utcbuf);

            *lat = la;
            *lon = lo;

            return true;
        }
    }

    return false;
}

/** Parse +CEREG: <n>,<stat> — stat 1=home 5=roaming EPS registered. */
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

    ESP_LOGI(TAG, "Waiting for SIM READY, up to %u s ...", (unsigned)(max_wait_ms / 1000u));

    while ((esp_timer_get_time() - t0) < (int64_t)max_wait_ms * 1000) {
        uart_flush_input(UART_PORT);
        modem_send_line("AT+CPIN?");
        modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
        log_modem_rx(s_modem_rx);

        if (strstr(s_modem_rx, "+CPIN: READY") != NULL) {
            ESP_LOGI(TAG, "SIM READY.");
            return true;
        }

        if (strstr(s_modem_rx, "+CME ERROR: 10") != NULL) {
            ESP_LOGW(TAG, "SIM not ready / SIM issue (+CME ERROR: 10). Retrying...");
        }

        vTaskDelay(pdMS_TO_TICKS(3000));
    }

    ESP_LOGE(TAG, "SIM not ready. LTE/HTTP cannot work until +CPIN: READY.");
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

/** Full RF + PLMN selection; call before GNSS so LTE can camp (some RF front-ends share resources). */
static void modem_lte_radio_bringup(void)
{
    uart_flush_input(UART_PORT);

    modem_send_line("AT+CFUN=1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+CEREG=2");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    /* Auto operator selection. If SIM is not ready this can return +CME ERROR: 10. */
    modem_send_line("AT+COPS=0");
    modem_read(s_modem_rx, MODEM_RX_CAP, 15000);
    log_modem_rx(s_modem_rx);

    ESP_LOGI(TAG, "LTE radio on (CFUN=1, CEREG=2, auto PLMN). Waiting 12s for cell search ...");
    vTaskDelay(pdMS_TO_TICKS(12000));
}

static bool lte_configure_packet_context_once(void)
{
    if (s_lte_packet_cfg_done) {
        return true;
    }

    modem_send_line("AT+QHTTPCFG=\"contextid\",1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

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
        ESP_LOGE(TAG, "QICSGP failed — check LTE_APN / LTE_PDP_CONTEXT_TYPE");
        return false;
    }

    s_lte_packet_cfg_done = true;
    return true;
}

/** Poll EPS registration at boot (before QGPS) so PDP is more likely when you start posting. */
static bool lte_wait_eps_at_boot(uint32_t max_wait_ms)
{
    const int64_t t0 = esp_timer_get_time();
    int64_t last_diag_us = 0;

    ESP_LOGI(TAG, "Waiting for EPS registration (CEREG stat 1 or 5), up to %u s …",
             (unsigned)(max_wait_ms / 1000u));

    while ((esp_timer_get_time() - t0) < (int64_t)max_wait_ms * 1000) {
        uart_flush_input(UART_PORT);
        modem_send_line("AT+CEREG?");
        modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
        log_modem_rx(s_modem_rx);

        if (lte_eps_registered(s_modem_rx)) {
            ESP_LOGI(TAG, "LTE EPS registered — OK to activate PDP.");
            return true;
        }

        int st = lte_cereg_stat_from(s_modem_rx);
        ESP_LOGI(TAG, "CEREG stat=%d (2=searching, 3=denied, 1/5=registered) …", st);

        int64_t now = esp_timer_get_time();
        if (now - last_diag_us > 25 * 1000000LL) {
            last_diag_us = now;
            lte_log_attach_diag();
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    ESP_LOGW(TAG, "EPS not registered within boot window — GNSS will run; HTTP retries when LTE attaches.");
    lte_log_attach_diag();
    return false;
}

static bool lte_query_pdp_active(void)
{
    uart_flush_input(UART_PORT);

    modem_send_line("AT+QIACT?");
    modem_read_until("+QIACT:", s_modem_rx, MODEM_RX_CAP, 15000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+QIACT: 1") != NULL) {
        ESP_LOGI(TAG, "PDP context 1 already active.");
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
        ESP_LOGW(TAG, "LTE not registered before PDP. Waiting again before skipping HTTP...");
        if (!lte_wait_eps_at_boot(30000u)) {
            static int64_t s_last_warn_us;
            int64_t now = esp_timer_get_time();
            if (s_last_warn_us == 0 || (now - s_last_warn_us) > 30 * 1000000LL) {
                s_last_warn_us = now;
                ESP_LOGW(TAG, "Skip QIACT / HTTP — CEREG stat=%d (need 1 or 5). Raw JSON cannot be sent until LTE is registered.",
                         lte_cereg_stat_from(s_modem_rx));
            }
            return false;
        }
    }

    modem_send_line("AT+CGATT?");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+CGATT: 0") != NULL) {
        modem_send_line("AT+CGATT=1");
        modem_read_until("OK", s_modem_rx, MODEM_RX_CAP, 30000);
        log_modem_rx(s_modem_rx);
    }

    /* Before activating, check if PDP is already active.
       If already active, AT+QIACT=1 may return ERROR, so do not blindly fail. */
    if (lte_query_pdp_active()) {
        return true;
    }

    uart_flush_input(UART_PORT);
    modem_send_line("AT+QIACT=1");

    /* QIACT can take time. Do NOT use the fast modem_read() here because it can
       return only echo like "AT+QIACT=1" and then the next command corrupts timing. */
    modem_read_until("OK", s_modem_rx, MODEM_RX_CAP, 60000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+CME ERROR") != NULL ||
        strstr(s_modem_rx, "+CMS ERROR") != NULL ||
        strstr(s_modem_rx, "\r\nERROR\r\n") != NULL) {

        ESP_LOGW(TAG, "QIACT returned ERROR. Checking whether PDP is already active...");

        if (lte_query_pdp_active()) {
            return true;
        }

        ESP_LOGE(TAG, "QIACT failed and PDP is not active");
        return false;
    }

    if (!lte_query_pdp_active()) {
        ESP_LOGE(TAG, "PDP context 1 not active after QIACT=1");
        return false;
    }

    modem_send_line("AT+CGPADDR=1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    ESP_LOGI(TAG, "LTE data up (PDP active).");
    s_pdp_active = true;

    /* Optional DNS config. Some EC200U firmware/network combinations reject this;
       ERROR here is not fatal, so we only log it. */
    modem_send_line("AT+QIDNSCFG=1,\"8.8.8.8\",\"8.8.4.4\"");
    modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
    log_modem_rx(s_modem_rx);

    return true;
}

static bool lte_http_config_once(void)
{
    if (s_http_cfg_done) {
        return true;
    }

    modem_send_line("AT+QHTTPCFG=\"contextid\",1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 2000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+QHTTPCFG=\"responseheader\",1");
    modem_read(s_modem_rx, MODEM_RX_CAP, 2000);
    log_modem_rx(s_modem_rx);

    modem_send_line("AT+QHTTPCFG=\"requestheader\",0");
    modem_read(s_modem_rx, MODEM_RX_CAP, 2000);
    log_modem_rx(s_modem_rx);

    /* Correct Quectel JSON mode: numeric 4 = application/json. */
    modem_send_line("AT+QHTTPCFG=\"contenttype\",4");
    modem_read(s_modem_rx, MODEM_RX_CAP, 2000);
    log_modem_rx(s_modem_rx);

    if (!modem_response_ok(s_modem_rx)) {
        ESP_LOGW(TAG, "HTTP content type config not accepted");
        return false;
    }

    s_http_cfg_done = true;
    return true;
}

static bool lte_http_post_location(double lat, double lon)
{
    if (!lte_ensure_pdp()) {
        return false;
    }

    if (!lte_http_config_once()) {
        return false;
    }

    const char *url = HTTP_LOCATION_URL;
    size_t url_len = strlen(url);

    /* IMPORTANT: clear old bytes before starting HTTP transaction. */
    uart_flush_input(UART_PORT);

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QHTTPURL=%u,10",
        (unsigned)url_len
    );

    modem_send_line(s_at_line);

    /* Do not return on echo only. Wait until CONNECT really arrives. */
    modem_read_until("CONNECT", s_modem_rx, MODEM_RX_CAP, 10000);
    log_modem_rx(s_modem_rx);

    if (!strstr(s_modem_rx, "CONNECT")) {
        ESP_LOGE(TAG, "QHTTPURL CONNECT FAILED");
        return false;
    }

    uart_write_bytes(UART_PORT, url, url_len);

    modem_read_until("OK", s_modem_rx, MODEM_RX_CAP, 10000);
    log_modem_rx(s_modem_rx);

    if (!modem_response_ok(s_modem_rx)) {
        ESP_LOGE(TAG, "URL SEND FAILED");
        return false;
    }

    int body_len = snprintf(
        s_json_body,
        sizeof(s_json_body),
        "{\"latitude\":%.6f,\"longitude\":%.6f}",
        lat,
        lon
    );

    if (body_len <= 0 || body_len >= (int)sizeof(s_json_body)) {
        ESP_LOGE(TAG, "JSON body overflow");
        return false;
    }

    ESP_LOGI(TAG, "RAW JSON BODY: %s", s_json_body);

    snprintf(
        s_at_line,
        sizeof(s_at_line),
        "AT+QHTTPPOST=%d,30,30",
        body_len
    );

    modem_send_line(s_at_line);

    /* CRITICAL FIX: QHTTPPOST CONNECT may arrive after 2-5 seconds.
       Never send another AT command while waiting for this CONNECT. */
    modem_read_until("CONNECT", s_modem_rx, MODEM_RX_CAP, 30000);
    log_modem_rx(s_modem_rx);

    if (!strstr(s_modem_rx, "CONNECT")) {
        ESP_LOGE(TAG, "QHTTPPOST CONNECT FAILED");
        return false;
    }

    /* Send only pure/raw JSON bytes. No manual HTTP headers, no form-data. */
    uart_write_bytes(UART_PORT, s_json_body, body_len);

    /* Wait for Quectel HTTP result: +QHTTPPOST: 0,<http_status>,<content_len> */
    modem_read_until("+QHTTPPOST:", s_modem_rx, MODEM_RX_CAP, 30000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+QHTTPPOST: 0,200") == NULL &&
        strstr(s_modem_rx, "+QHTTPPOST: 0,201") == NULL) {
        ESP_LOGE(TAG, "HTTP POST SERVER ERROR / VALIDATION ERROR");

        /* Read server response body. For 422 this tells which JSON field is missing/wrong. */
        modem_send_line("AT+QHTTPREAD=15");
        modem_read_until("+QHTTPREAD:", s_modem_rx, MODEM_RX_CAP, 15000);
        log_modem_rx(s_modem_rx);

        return false;
    }

    modem_send_line("AT+QHTTPREAD=15");
    modem_read_until("+QHTTPREAD:", s_modem_rx, MODEM_RX_CAP, 15000);
    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "201 Created") ||
        strstr(s_modem_rx, "200 OK") ||
        strstr(s_modem_rx, "Location saved successfully")) {
        ESP_LOGI(TAG, "HTTP RAW JSON POST SUCCESS");
        return true;
    }

    /* Some servers return JSON body only, but +QHTTPPOST already gave 200/201. */
    ESP_LOGI(TAG, "HTTP RAW JSON POST SUCCESS BY STATUS CODE");
    return true;
}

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

    ESP_LOGI(TAG, "UART INITIALIZED (TX=%d RX=%d)",
             UART_TX_PIN,
             UART_RX_PIN);

    gpio_reset_pin(MODEM_PWRKEY);

    gpio_set_direction(MODEM_PWRKEY, GPIO_MODE_OUTPUT);

    ESP_LOGI(TAG, "POWERING MODEM...");

    gpio_set_level(MODEM_PWRKEY, 1);

    vTaskDelay(pdMS_TO_TICKS(2000));

    gpio_set_level(MODEM_PWRKEY, 0);

    ESP_LOGI(TAG, "MODEM STARTED");

    modem_send_line("AT");

    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);

    log_modem_rx(s_modem_rx);

    if (!modem_wait_sim_ready(60000u)) {
        ESP_LOGE(TAG, "Stopping here because SIM is not ready. Check SIM insertion / PIN / supply.");
        return;
    }

    modem_send_line("AT+CSQ");

    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);

    log_modem_rx(s_modem_rx);

    modem_lte_radio_bringup();

    if (!lte_configure_packet_context_once()) {
        ESP_LOGW(TAG, "LTE packet context not configured — HTTP will retry when QICSGP succeeds.");
    } else {
        if (lte_wait_eps_at_boot(LTE_BOOT_EPS_WAIT_MS)) {
            if (lte_ensure_pdp()) {
                ESP_LOGI(TAG, "PDP brought up at boot — HTTP path ready.");
            }
        }
    }

    uart_flush_input(UART_PORT);

    modem_send_line("AT+QGPS=1");

    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);

    log_modem_rx(s_modem_rx);

    if (strstr(s_modem_rx, "+CMS ERROR: 504") != NULL) {
        ESP_LOGW(TAG, "QGPS=1 CMS 504 — reset GNSS and retry once.");
        modem_send_line("AT+QGPS=0");
        modem_read(s_modem_rx, MODEM_RX_CAP, 3000);
        vTaskDelay(pdMS_TO_TICKS(800));
        uart_flush_input(UART_PORT);
        modem_send_line("AT+QGPS=1");
        modem_read(s_modem_rx, MODEM_RX_CAP, 5000);
        log_modem_rx(s_modem_rx);
    }

    modem_send_line("AT+QGPSCFG=\"gnssconfig\",5");

    modem_read(s_modem_rx, MODEM_RX_CAP, 5000);

    log_modem_rx(s_modem_rx);

    ESP_LOGI(TAG,
             "GNSS STARTED - WAITING FOR SATELLITE FIX");

    vTaskDelay(pdMS_TO_TICKS(QGPS_WARMUP_MS));

    uart_flush_input(UART_PORT);

    int64_t last_http_us = 0;

    while (1) {

        modem_send_line("AT+QGPSLOC=2");

        modem_read(s_modem_rx, MODEM_RX_CAP, 4000);

        log_modem_rx(s_modem_rx);

        if (strstr(s_modem_rx, "+CMS ERROR: 516") ||
            strstr(s_modem_rx, "+CME ERROR: 516")) {

            ESP_LOGW(TAG,
                     "GPS NOT FIXED YET...");
        }

        double lat = 0.0;
        double lon = 0.0;

        char utc[32] = {0};

        if (parse_qgpsloc(
                s_modem_rx,
                &lat,
                &lon,
                utc,
                sizeof(utc))) {

            ESP_LOGI(TAG, "========================");
            ESP_LOGI(TAG, "Latitude  : %.6f", lat);
            ESP_LOGI(TAG, "Longitude : %.6f", lon);
            ESP_LOGI(TAG, "UTC Time  : %s", utc);
            ESP_LOGI(TAG, "========================");

            int64_t now_us = esp_timer_get_time();

            if (last_http_us == 0 ||
                (now_us - last_http_us) >=
                (int64_t)HTTP_POST_MIN_INTERVAL_MS * 1000) {

                ESP_LOGI(TAG,
                         "POSTING LOCATION OVER LTE...");

                uart_flush_input(UART_PORT);

                if (lte_http_post_location(lat, lon)) {

                    last_http_us = now_us;
                }

                uart_flush_input(UART_PORT);
            }

        } else if (strstr(s_modem_rx, "+QGPSLOC:") &&
                   strstr(s_modem_rx, ",,,")) {

            ESP_LOGW(TAG,
                     "GPS STILL ACQUIRING...");
        }

        vTaskDelay(pdMS_TO_TICKS(QGPSLOC_POLL_MS));
    }
}