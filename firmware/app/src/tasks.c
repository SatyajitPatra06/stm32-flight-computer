/* The application tasks. Highest priority first:
 *   health 6  20 Hz    watchdog, mode, LEDs
 *   imu    5  1 kHz    woken by the IMU's data-ready pin
 *   can    4  ~2 ms    commands, telemetry, servos
 *   baro   3  25 Hz
 *   gps    3  on data
 *   log    2           SD card
 */
#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "app.h"
#include "baro.h"
#include "board.h"
#include "cmd.h"
#include "fc_bus.h"
#include "ff.h"
#include "health.h"
#include "sched.h"
#include "task.h"

fc_state_t g_state;
logq_t g_logq;
volatile bool g_req_baro_zero, g_req_log_on = true;
volatile uint8_t g_inject_hang;

static TaskHandle_t handles[TASK_COUNT];
static uint8_t logq_mem[32768];

uint32_t now_ms(void) { return xTaskGetTickCount(); }

int current_task_index(void)
{
    TaskHandle_t me = xTaskGetCurrentTaskHandle();
    for (int i = 0; i < TASK_COUNT; i++)
        if (handles[i] && handles[i] == me) return i;
    return -1;
}

void task_alive(int task)
{
    while (g_inject_hang == task + 1) { } /* simulated hang, test builds only */
    health_checkin(task, now_ms());
}

void log_record(log_type_t type, const void *payload, uint8_t len)
{
    uint8_t frame[LOG_MAX_FRAME];
    if (g_state.log_state != LOGST_LOGGING) return;
    size_t n = logfmt_encode((uint8_t)type, now_ms(), payload, len, frame);
    if (n) logq_push(&g_logq, frame, n);
}

static int16_t clamp16(float v) { return (int16_t)(v > 32767.0f ? 32767.0f : (v < -32768.0f ? -32768.0f : v)); }

/* ---- IMU -------------------------------------------------------------------- */

void task_imu(void *arg)
{
    (void)arg;
    icm_accum_t acc = {0};
    icm_raw_t raw, mean;
    uint16_t samples = 0;
    for (;;) {
        while (!imu_init()) {
            g_state.imu_ok = false;
            for (int i = 0; i < 20; i++) { task_alive(TASK_IMU); vTaskDelay(pdMS_TO_TICKS(50)); }
        }
        memset(&acc, 0, sizeof(acc));
        for (int misses = 0; misses < 5;) {
            task_alive(TASK_IMU);
            if (!imu_wait_ready(20) || !imu_read(&raw)) { misses++; continue; }
            misses = 0;
            samples++;
            log_imu_t rec = {raw.ax, raw.ay, raw.az, raw.gx, raw.gy, raw.gz, raw.temp};
            log_record(LOG_IMU, &rec, sizeof(rec));
            icm_accum_add(&acc, &raw);
            if (acc.n >= 10) {
                icm_accum_take(&acc, &mean);
                taskENTER_CRITICAL();
                g_state.imu = mean;
                g_state.imu_samples = samples;
                g_state.imu_ok = true;
                taskEXIT_CRITICAL();
            }
        }
    }
}

/* ---- barometer ---------------------------------------------------------------- */

void task_baro(void *arg)
{
    (void)arg;
    uint16_t prom[8];
    for (;;) {
        while (!baro_init(prom)) {
            g_state.baro_ok = false;
            task_alive(TASK_BARO);
            vTaskDelay(pdMS_TO_TICKS(200));
        }
        altfilt_t filt;
        altfilt_init(&filt, 0.2f, 0.02f);
        float ref = 0.0f, sum = 0.0f;
        int n = 0;
        TickType_t wake = xTaskGetTickCount();
        for (int misses = 0; misses < 5;) {
            task_alive(TASK_BARO);
            uint32_t d1, d2;
            if (!baro_convert(MS5611_CMD_CONV_D1, &d1) || !baro_convert(MS5611_CMD_CONV_D2, &d2)) { misses++; continue; }
            misses = 0;
            ms5611_result_t r = ms5611_compensate(prom, d1, d2);
            if (g_req_baro_zero) { g_req_baro_zero = false; n = 0; sum = 0.0f; altfilt_init(&filt, 0.2f, 0.02f); }
            if (n < 25) { /* the first second sets the zero-altitude pressure */
                sum += (float)r.press_pa;
                if (++n == 25) ref = sum / 25.0f;
            } else {
                altfilt_update(&filt, baro_altitude_m((float)r.press_pa, ref), 0.04f);
            }
            taskENTER_CRITICAL();
            g_state.press_pa = r.press_pa;
            g_state.baro_temp_cdeg = r.temp_cdeg;
            g_state.alt_m = filt.alt;
            g_state.vspeed = filt.vs;
            g_state.baro_ref_set = n >= 25;
            g_state.baro_ok = true;
            taskEXIT_CRITICAL();
            log_baro_t rec = {(uint32_t)r.press_pa * 100u, (int16_t)r.temp_cdeg, (int32_t)(filt.alt * 100.0f)};
            log_record(LOG_BARO, &rec, sizeof(rec));
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(40));
        }
    }
}

/* ---- GPS --------------------------------------------------------------------------- */

static gps_parser_t gps;

static void gps_bytes(void *ctx, const uint8_t *d, size_t len)
{
    (void)ctx;
    gps_solution_t s;
    for (size_t i = 0; i < len; i++) {
        if (!gps_parser_feed(&gps, d[i], &s)) continue;
        taskENTER_CRITICAL();
        g_state.gps = s;
        g_state.gps_ms = now_ms();
        taskEXIT_CRITICAL();
        log_gps_t rec = {s.lat_e7, s.lon_e7, s.alt_msl_mm, s.fix_type, s.num_sv, s.hdop_e2};
        log_record(LOG_GPS, &rec, sizeof(rec));
    }
}

/* Listen until `ms` pass without a valid message. True if any arrived. */
static bool gps_listen(uint32_t ms)
{
    uint32_t good = gps.stats.nmea_ok + gps.stats.ubx_ok, last = now_ms();
    bool any = false;
    while (now_ms() - last < ms) {
        task_alive(TASK_GPS);
        gps_uart_poll(100, gps_bytes, NULL);
        uint32_t g = gps.stats.nmea_ok + gps.stats.ubx_ok;
        if (g != good) { good = g; last = now_ms(); any = true; }
    }
    return any;
}

void task_gps(void *arg)
{
    (void)arg;
    static const uint32_t bauds[] = {115200, 38400, 9600};
    uint8_t cfg[48];
    size_t len = gps_ubx_m10_config(115200, 200, cfg, sizeof(cfg));
    gps_parser_init(&gps);
    for (int i = 0;; i = (i + 1) % 3) {
        /* Ask a u-blox M10 at this speed to switch to 115200 and 5 Hz UBX. */
        gps_uart_set_baud(bauds[i]);
        gps_uart_send(cfg, (uint16_t)len);
        gps_uart_set_baud(115200);
        if (gps_listen(1500)) continue;
        /* Any other receiver: take whatever NMEA it sends at this speed. */
        gps_uart_set_baud(bauds[i]);
        gps_listen(1500);
    }
}

/* ---- SD card logger ------------------------------------------------------------------ */

static FATFS fs;
static FIL file;
static uint8_t chunk[4096] __attribute__((aligned(4)));

static bool log_open(void)
{
    char name[16] = "LOG00000.BIN";
    FILINFO info;
    if (f_mount(&fs, "", 1) != FR_OK) { g_state.log_state = LOGST_NO_CARD; return false; }
    for (uint32_t n = 1; n <= 65535; n++) {
        for (uint32_t v = n, i = 7; i >= 3; i--, v /= 10) name[i] = (char)('0' + v % 10);
        task_alive(TASK_LOG);
        FRESULT r = f_stat(name, &info);
        if (r == FR_OK) continue;
        if (r != FR_NO_FILE || f_open(&file, name, FA_WRITE | FA_CREATE_NEW) != FR_OK) break;
        logq_init(&g_logq, logq_mem, sizeof(logq_mem));
        g_state.log_file = (uint16_t)n;
        g_state.log_kib = 0;
        g_state.log_state = LOGST_LOGGING;
        log_boot_t b = {(uint8_t)g_boot.cause, (uint8_t)g_boot.mode, (uint8_t)g_boot.fault.type,
                        (uint8_t)g_boot.fault.task_index, g_boot.boot_count, g_boot.fault.pc,
                        g_boot.fault.lr, g_boot.fault.cfsr, (uint16_t)g_boot.fault.aux};
        log_record(LOG_BOOT, &b, sizeof(b));
        return true;
    }
    g_state.log_state = LOGST_ERROR;
    return false;
}

static bool log_flush(uint32_t min_bytes, uint32_t *total)
{
    while (logq_used(&g_logq) >= min_bytes && logq_used(&g_logq) > 0) {
        size_t n = logq_pop(&g_logq, chunk, sizeof(chunk));
        UINT wrote;
        if (f_write(&file, chunk, n, &wrote) != FR_OK || wrote != n) return false;
        *total += n;
        g_state.log_kib = *total / 1024;
        task_alive(TASK_LOG);
    }
    return true;
}

void task_log(void *arg)
{
    (void)arg;
    for (;;) {
        task_alive(TASK_LOG);
        if (!g_req_log_on) { g_state.log_state = LOGST_IDLE; vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        if (!log_open()) {
            f_mount(NULL, "", 0);
            for (int i = 0; i < 20; i++) { task_alive(TASK_LOG); vTaskDelay(pdMS_TO_TICKS(100)); }
            continue;
        }
        uint32_t total = 0, last_sync = now_ms();
        bool ok = true;
        while (ok && g_req_log_on) {
            task_alive(TASK_LOG);
            ok = log_flush(sizeof(chunk), &total);
            if (ok && now_ms() - last_sync >= 1000) { /* lose at most ~1 s on power loss */
                last_sync = now_ms();
                ok = log_flush(1, &total) && f_sync(&file) == FR_OK;
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        g_state.log_state = ok ? LOGST_IDLE : LOGST_ERROR;
        if (ok) log_flush(1, &total);
        f_close(&file);
        f_mount(NULL, "", 0);
        if (!ok) vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* ---- CAN: commands, telemetry, servos --------------------------------------------------- */

#define SEND(ID, name, msg) do { uint8_t d_[8]; int n_ = fc_bus_##name##_pack(d_, &(msg), sizeof(d_)); \
    if (n_ >= 0) can_send(ID, d_, (uint8_t)n_); } while (0)

static servo_t servo;

static void send_boot_report(void)
{
    struct fc_bus_fc_boot_t b = {
        .reset_cause = (uint8_t)g_boot.cause, .mode = (uint8_t)g_boot.mode,
        .boot_count = (uint16_t)g_boot.boot_count, .fault_valid = g_boot.fault_valid,
        .fw_major = FW_VERSION_MAJOR, .fw_minor = FW_VERSION_MINOR, .fw_patch = FW_VERSION_PATCH};
    SEND(FC_BUS_FC_BOOT_FRAME_ID, fc_boot, b);
    if (g_boot.fault_valid) {
        struct fc_bus_fc_fault_a_t a = {.pc = g_boot.fault.pc, .lr = g_boot.fault.lr};
        struct fc_bus_fc_fault_b_t c = {.cfsr = g_boot.fault.cfsr, .fault_type = (uint8_t)g_boot.fault.type,
                                        .task_index = (uint8_t)g_boot.fault.task_index, .aux = (uint16_t)g_boot.fault.aux};
        SEND(FC_BUS_FC_FAULT_A_FRAME_ID, fc_fault_a, a);
        SEND(FC_BUS_FC_FAULT_B_FRAME_ID, fc_fault_b, c);
    }
}

static void handle_command(const can_frame_t *f)
{
    struct fc_bus_fc_cmd_t c;
    if (fc_bus_fc_cmd_unpack(&c, f->data, f->dlc) != 0) return;
    cmd_ctx_t ctx = {.injection_enabled = FC_ENABLE_FAULT_INJECTION, .safe_mode = g_boot.mode == MODE_SAFE,
                     .card_present = g_state.log_state != LOGST_NO_CARD};
    struct fc_bus_fc_cmd_ack_t ack = {.cmd = c.cmd, .seq = c.seq, .status = (uint8_t)cmd_validate(c.cmd, c.arg, &ctx)};
    SEND(FC_BUS_FC_CMD_ACK_FRAME_ID, fc_cmd_ack, ack);
    if (ack.status != ACK_OK) return;
    switch (c.cmd) {
    case CMD_LOG_START: g_req_log_on = true; break;
    case CMD_LOG_STOP: g_req_log_on = false; break;
    case CMD_BARO_ZERO: g_req_baro_zero = true; break;
    case CMD_CLEAR_FAULT: g_boot.fault_valid = false; taskENTER_CRITICAL(); bootmgr_mark_stable(&g_persist); taskEXIT_CRITICAL(); break;
    case CMD_REBOOT: vTaskDelay(pdMS_TO_TICKS(20)); NVIC_SystemReset(); break; /* let the reply go out */
    case CMD_INJECT_FAULT: vTaskDelay(pdMS_TO_TICKS(20)); inject_fault(c.arg); break;
    default: break;
    }
}

static void send_telemetry(sched_slot_t *s, uint32_t now)
{
    static uint8_t counter, stat_task;
    fc_state_t st;
    STATE_COPY(st, g_state);

    if (sched_due(&s[0], now) && st.imu_ok) { /* 100 Hz */
        struct fc_bus_fc_imu_accel_t a = {
            .ax = clamp16(icm_accel_g(st.imu.ax) * 1000.0f), .ay = clamp16(icm_accel_g(st.imu.ay) * 1000.0f),
            .az = clamp16(icm_accel_g(st.imu.az) * 1000.0f), .temp = clamp16(icm_temp_c(st.imu.temp) * 100.0f)};
        struct fc_bus_fc_imu_gyro_t g = {
            .gx = clamp16(icm_gyro_dps(st.imu.gx) * 16.0f), .gy = clamp16(icm_gyro_dps(st.imu.gy) * 16.0f),
            .gz = clamp16(icm_gyro_dps(st.imu.gz) * 16.0f), .sample_ctr = st.imu_samples};
        SEND(FC_BUS_FC_IMU_ACCEL_FRAME_ID, fc_imu_accel, a);
        SEND(FC_BUS_FC_IMU_GYRO_FRAME_ID, fc_imu_gyro, g);
    }
    if (sched_due(&s[1], now) && st.baro_ok) { /* 25 Hz */
        struct fc_bus_fc_baro_t b = {.pressure = (uint32_t)st.press_pa * 100u, .temp = (int16_t)st.baro_temp_cdeg};
        struct fc_bus_fc_alt_t a = {.alt = (int32_t)lroundf(st.alt_m * 100.0f), .vspeed = clamp16(st.vspeed * 100.0f),
                                    .ref_set = st.baro_ref_set};
        SEND(FC_BUS_FC_BARO_FRAME_ID, fc_baro, b);
        SEND(FC_BUS_FC_ALT_FRAME_ID, fc_alt, a);
    }
    if (sched_due(&s[2], now)) { /* 5 Hz */
        bool fresh = st.gps_ms != 0 && now - st.gps_ms < 2000;
        struct fc_bus_fc_gps_status_t g = {0};
        if (fresh) {
            g.fix_type = st.gps.fix_type; g.num_sv = st.gps.num_sv; g.hdop = st.gps.hdop_e2;
            g.alt_msl = st.gps.alt_msl_mm / 10;
        }
        SEND(FC_BUS_FC_GPS_STATUS_FRAME_ID, fc_gps_status, g);
        if (g.fix_type >= 2 && g.fix_type <= 4) {
            struct fc_bus_fc_gps_pos_t p = {.lat = st.gps.lat_e7, .lon = st.gps.lon_e7};
            SEND(FC_BUS_FC_GPS_POS_FRAME_ID, fc_gps_pos, p);
        }
        led_set(LED_GPS, g.fix_type == 3);
    }
    if (sched_due(&s[3], now)) { /* 10 Hz */
        struct fc_bus_fc_heartbeat_t h = {.uptime_ms = now, .mode = (uint8_t)st.mode, .task_ok_mask = st.task_ok_mask,
                                          .counter = counter++, .cpu_load = st.cpu_load_x2};
        SEND(FC_BUS_FC_HEARTBEAT_FRAME_ID, fc_heartbeat, h);

        uint16_t us[SERVO_COUNT];
        bool failsafe = servo_outputs(&servo, now, us);
        struct fc_bus_fc_servo_status_t v = {.s1 = us[0], .s2 = us[1], .s3 = us[2], .s4 = us[3], .failsafe = failsafe};
        SEND(FC_BUS_FC_SERVO_STATUS_FRAME_ID, fc_servo_status, v);

        if (handles[stat_task]) {
            uint32_t age = health_age_ms(stat_task, now);
            struct fc_bus_fc_task_stats_t t = {.task_index = stat_task,
                .stack_free = (uint16_t)uxTaskGetStackHighWaterMark(handles[stat_task]),
                .checkin_age = (uint16_t)(age > 65535 ? 65535 : age), .flags = (uint8_t)((st.task_ok_mask >> stat_task) & 1)};
            SEND(FC_BUS_FC_TASK_STATS_FRAME_ID, fc_task_stats, t);
        }
        stat_task = (uint8_t)((stat_task + 1) % TASK_COUNT);
    }
    if (sched_due(&s[4], now)) { /* 1 Hz */
        uint32_t dropped = g_logq.dropped;
        struct fc_bus_fc_log_status_t l = {.state = (uint8_t)st.log_state, .file_idx = st.log_file,
            .dropped = (uint16_t)(dropped > 65535 ? 65535 : dropped), .kib_written = st.log_kib & 0xFFFFFF};
        SEND(FC_BUS_FC_LOG_STATUS_FRAME_ID, fc_log_status, l);
    }
}

void task_can(void *arg)
{
    (void)arg;
    static const uint16_t period[5] = {10, 40, 200, 100, 1000}, phase[5] = {0, 3, 7, 5, 9};
    sched_slot_t s[5], boot;
    uint32_t now = now_ms();
    int boots = 0;
    servo_init(&servo);
    can_init();
    while (!can_start()) { task_alive(TASK_CAN); vTaskDelay(pdMS_TO_TICKS(100)); }
    for (int i = 0; i < 5; i++) sched_init(&s[i], period[i], phase[i], now);
    sched_init(&boot, 100, 0, now);
    for (;;) {
        can_frame_t f;
        task_alive(TASK_CAN);
        if (can_receive(&f, 2)) {
            if (f.id == FC_BUS_FC_CMD_FRAME_ID) handle_command(&f);
            struct fc_bus_fc_servo_cmd_t c;
            if (f.id == FC_BUS_FC_SERVO_CMD_FRAME_ID && g_boot.mode != MODE_SAFE &&
                fc_bus_fc_servo_cmd_unpack(&c, f.data, f.dlc) == 0) {
                const uint16_t us[SERVO_COUNT] = {c.s1, c.s2, c.s3, c.s4};
                servo_command(&servo, us, now_ms());
            }
        }
        now = now_ms();
        uint16_t out[SERVO_COUNT];
        servo_outputs(&servo, now, out);
        servo_pwm_write(out);
        if (boots < 3 && sched_due(&boot, now)) { send_boot_report(); boots++; }
        send_telemetry(s, now);
    }
}

/* ---- health: the only place that refreshes the watchdog --------------------------------- */

static void task_health(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    uint32_t last_total = runtime_counter(), last_idle = 0;
    bool stable = false;
    for (uint32_t n = 0;; n++) {
        uint32_t now = now_ms();
        health_result_t h = health_evaluate(now);
        if (h.kick) {
            watchdog_kick();
        } else {
            /* Name the culprit, then let the watchdog reset the chip. */
            fault_record_t f = {.type = FAULT_WATCHDOG, .uptime_ms = now, .task_index = 0xFF};
            for (int i = 0; i < TASK_COUNT; i++) {
                const health_entry_t *e = health_entry(i);
                if ((h.stale_mask >> i & 1) && e && e->critical) { f.task_index = (uint32_t)i; break; }
            }
            taskENTER_CRITICAL();
            bootmgr_record_fault(&g_persist, &f);
            for (;;) { }
        }
        bool all_good = !h.stale_mask && g_state.imu_ok && g_state.baro_ok;
        g_state.mode = g_boot.mode == MODE_SAFE ? MODE_SAFE
                     : all_good ? MODE_NOMINAL : (now < 2000 ? MODE_BOOT : MODE_DEGRADED);
        g_state.task_ok_mask = h.ok_mask;
        if (n % 20 == 0) { /* CPU load over the last second */
            uint32_t total = runtime_counter(), idle = ulTaskGetIdleRunTimeCounter();
            uint32_t dt = total - last_total, di = idle - last_idle;
            if (dt) g_state.cpu_load_x2 = (uint8_t)(200.0f * (1.0f - fminf(1.0f, (float)di / (float)dt)));
            last_total = total;
            last_idle = idle;
        }
        if (!stable && now >= STABLE_UPTIME_MS) {
            stable = true;
            taskENTER_CRITICAL();
            bootmgr_mark_stable(&g_persist);
            taskEXIT_CRITICAL();
        }
        led_set(LED_STATUS, (now / 500) & 1);
        led_set(LED_FAULT, g_state.mode != MODE_NOMINAL);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(50));
    }
}

void tasks_start(void)
{
    static const struct { TaskFunction_t fn; const char *name; uint16_t stack; uint8_t prio; uint16_t deadline; bool critical; } t[TASK_COUNT] = {
        [TASK_CAN]  = {task_can,  "can",  768,  4, 300,  true},
        [TASK_IMU]  = {task_imu,  "imu",  512,  5, 200,  true},
        [TASK_BARO] = {task_baro, "baro", 512,  3, 500,  false},
        [TASK_GPS]  = {task_gps,  "gps",  512,  3, 1000, false},
        [TASK_LOG]  = {task_log,  "log",  1024, 2, 5000, false},
    };
    logq_init(&g_logq, logq_mem, sizeof(logq_mem));
    health_init(0);
    /* After three bad resets in a row, run CAN and health only. */
    int count = g_boot.mode == MODE_SAFE ? 1 : TASK_COUNT;
    for (int i = 0; i < count; i++) {
        configASSERT(xTaskCreate(t[i].fn, t[i].name, t[i].stack, NULL, t[i].prio, &handles[i]) == pdPASS);
        configASSERT(health_register(t[i].name, t[i].deadline, t[i].critical, 0) == i);
    }
    configASSERT(xTaskCreate(task_health, "health", 384, NULL, 6, NULL) == pdPASS);
}
