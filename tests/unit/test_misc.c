#include <string.h>

#include "baro.h"
#include "bootmgr.h"
#include "cmd.h"
#include "fc_bus.h"
#include "health.h"
#include "imu_conv.h"
#include "logq.h"
#include "sched.h"
#include "servo.h"
#include "test.h"

TEST(test_baro_altitude_isa)
{
    CHECK_NEAR(baro_altitude_m(101325.0f, 101325.0f), 0.0, 0.01);
    CHECK_NEAR(baro_altitude_m(89874.6f, 101325.0f), 1000.0, 2.0);
    CHECK_NEAR(baro_altitude_m(54019.9f, 101325.0f), 5000.0, 10.0);
    CHECK_NEAR(baro_altitude_m(0.0f, 101325.0f), 0.0, 0.0);
}

/* Worked example from the MS5611-01BA03 datasheet: 20.07 degC, 1000.09 mbar. */
static const uint16_t ds_prom[8] = {0, 40127, 36924, 23317, 23282, 33464, 28312, 0};

TEST(test_ms5611_datasheet_example)
{
    ms5611_result_t r = ms5611_compensate(ds_prom, 9085466, 8569150);
    CHECK_EQ(r.temp_cdeg, 2007);
    CHECK_EQ(r.press_pa, 100009);
}

TEST(test_ms5611_crc_and_cold)
{
    /* Example PROM and CRC from TE application note AN520. */
    uint16_t p[8] = {0x3132, 0x3334, 0x3536, 0x3738, 0x3940, 0x4142, 0x4344, 0x4500};
    CHECK_EQ(ms5611_crc4(p), 0xB);
    p[7] |= 0xB;
    CHECK(ms5611_prom_valid(p));
    p[3] ^= 0x0010;
    CHECK(!ms5611_prom_valid(p));
    uint16_t zero[8] = {0}, ones[8];
    memset(ones, 0xFF, sizeof(ones));
    CHECK(!ms5611_prom_valid(zero));
    CHECK(!ms5611_prom_valid(ones));
    /* Second-order correction only makes cold readings colder. */
    uint32_t d2 = 8569150 - 1200000;
    int64_t dT = (int64_t)d2 - 33464LL * 256;
    int32_t first_order = (int32_t)(2000 + dT * 28312 / 8388608);
    CHECK(first_order < -1500);
    CHECK(ms5611_compensate(ds_prom, 9085466, d2).temp_cdeg < first_order);
}

TEST(test_altfilt_tracks_climb)
{
    altfilt_t f;
    altfilt_init(&f, 0.2f, 0.02f);
    for (int i = 0; i < 1000; i++) altfilt_update(&f, 100.0f + 3.0f * (float)i * 0.04f, 0.04f);
    CHECK_NEAR(f.vs, 3.0, 0.05);
    CHECK_NEAR(f.alt, 100.0 + 3.0 * 999 * 0.04, 0.1);
}

TEST(test_imu_unpack_and_convert)
{
    const uint8_t b[14] = {0x00, 0x00, 0x08, 0x00, 0xF8, 0x00, 0x7F, 0xFF, 0x00, 0xA4, 0xFF, 0x5C, 0x80, 0x00};
    icm_raw_t r;
    icm_unpack(b, &r);
    CHECK_EQ(r.ax, 2048); CHECK_EQ(r.ay, -2048); CHECK_EQ(r.az, 32767); CHECK_EQ(r.gz, -32768);
    CHECK_NEAR(icm_accel_g(r.ax), 1.0, 1e-6);
    CHECK_NEAR(icm_accel_g(r.ay), -1.0, 1e-6);
    CHECK_NEAR(icm_gyro_dps(r.gx), 10.0, 1e-4);
    CHECK_NEAR(icm_gyro_dps(r.gy), -10.0, 1e-4);
    CHECK_NEAR(icm_temp_c(r.temp), 25.0, 1e-6);
}

TEST(test_imu_accum_rounding)
{
    icm_accum_t a; memset(&a, 0, sizeof(a));
    icm_raw_t r = {0}, m;
    CHECK_EQ(icm_accum_take(&a, &m), 0);
    r.ax = 1; r.ay = -1; icm_accum_add(&a, &r);
    r.ax = 2; r.ay = -2; icm_accum_add(&a, &r);
    CHECK_EQ(icm_accum_take(&a, &m), 2);
    CHECK_EQ(m.ax, 2); CHECK_EQ(m.ay, -2);
    for (int i = 0; i < 10; i++) { r.ax = 32767; r.ay = -32768; icm_accum_add(&a, &r); }
    icm_accum_take(&a, &m);
    CHECK_EQ(m.ax, 32767); CHECK_EQ(m.ay, -32768);
}

TEST(test_health_kick_logic)
{
    health_init(0);
    int imu = health_register("imu", 100, true, 0);
    int log = health_register("log", 500, false, 0);
    CHECK_EQ(imu, 0); CHECK_EQ(log, 1);
    CHECK(health_evaluate(100).kick);
    health_checkin(imu, 600);
    health_result_t r = health_evaluate(650); /* logger stale: degraded, still kicking */
    CHECK(r.kick); CHECK_EQ(r.ok_mask, 1); CHECK_EQ(r.stale_mask, 2);
    health_checkin(log, 700);
    r = health_evaluate(701);                 /* IMU stale: stop kicking */
    CHECK(!r.kick); CHECK(r.critical_stale); CHECK_EQ(r.stale_mask, 1);
    for (int i = 2; i < HEALTH_MAX_TASKS; i++) CHECK_EQ(health_register("x", 1, false, 0), i);
    CHECK_EQ(health_register("full", 1, false, 0), -1);
}

TEST(test_health_wraparound)
{
    health_init(0);
    int id = health_register("t", 100, true, 0xFFFFFFF0u);
    CHECK(health_evaluate(0x00000010u).kick);
    CHECK_EQ(health_age_ms(id, 0x10u), 0x20);
    CHECK(!health_evaluate(0x00000100u).kick);
}

TEST(test_bootmgr_decode_csr)
{
    CHECK_EQ(bootmgr_decode_csr(CSR_PORRSTF | CSR_PINRSTF | CSR_BORRSTF), RESET_POWER_ON);
    CHECK_EQ(bootmgr_decode_csr(CSR_IWDGRSTF | CSR_PINRSTF), RESET_IWDG);
    CHECK_EQ(bootmgr_decode_csr(CSR_SFTRSTF | CSR_PINRSTF), RESET_SOFTWARE);
    CHECK_EQ(bootmgr_decode_csr(CSR_BORRSTF | CSR_PINRSTF), RESET_BROWNOUT);
    CHECK_EQ(bootmgr_decode_csr(CSR_PINRSTF), RESET_PIN);
    CHECK_EQ(bootmgr_decode_csr(0), RESET_UNKNOWN);
}

TEST(test_bootmgr_power_on_then_fault)
{
    persist_t p; memset(&p, 0, sizeof(p));
    boot_report_t r = bootmgr_on_boot(&p, RESET_POWER_ON);
    CHECK_EQ(r.boot_count, 1); CHECK_EQ(r.mode, MODE_NOMINAL); CHECK(!r.fault_valid);
    fault_record_t f = {.type = FAULT_HARDFAULT, .pc = 0x08001234};
    bootmgr_record_fault(&p, &f);
    r = bootmgr_on_boot(&p, RESET_SOFTWARE);
    CHECK_EQ(r.boot_count, 2); CHECK(r.fault_valid); CHECK_EQ(r.fault.pc, 0x08001234);
    r = bootmgr_on_boot(&p, RESET_SOFTWARE); /* reported once only */
    CHECK(!r.fault_valid);
}

TEST(test_bootmgr_boot_loop_enters_safe_mode)
{
    persist_t p; memset(&p, 0, sizeof(p));
    bootmgr_on_boot(&p, RESET_POWER_ON);
    CHECK_EQ(bootmgr_on_boot(&p, RESET_IWDG).mode, MODE_NOMINAL);
    CHECK_EQ(bootmgr_on_boot(&p, RESET_IWDG).mode, MODE_NOMINAL);
    boot_report_t r = bootmgr_on_boot(&p, RESET_IWDG);
    CHECK_EQ(r.mode, MODE_SAFE); CHECK_EQ(r.fault.type, FAULT_WATCHDOG);
    CHECK_EQ(bootmgr_on_boot(&p, RESET_PIN).mode, MODE_NOMINAL);
    bootmgr_on_boot(&p, RESET_IWDG);
    bootmgr_on_boot(&p, RESET_IWDG);
    bootmgr_mark_stable(&p);
    CHECK_EQ(bootmgr_on_boot(&p, RESET_IWDG).mode, MODE_NOMINAL);
}

TEST(test_bootmgr_keeps_first_fault)
{
    persist_t p; memset(&p, 0, sizeof(p));
    bootmgr_on_boot(&p, RESET_POWER_ON);
    fault_record_t a = {.type = FAULT_ASSERT, .aux = 42}, b = {.type = FAULT_HARDFAULT};
    bootmgr_record_fault(&p, &a);
    bootmgr_record_fault(&p, &b);
    boot_report_t r = bootmgr_on_boot(&p, RESET_IWDG);
    CHECK_EQ(r.fault.type, FAULT_ASSERT); CHECK_EQ(r.fault.aux, 42);
}

TEST(test_bootmgr_garbage_ram)
{
    persist_t p; memset(&p, 0xA7, sizeof(p));
    CHECK(!persist_valid(&p));
    boot_report_t r = bootmgr_on_boot(&p, RESET_PIN);
    CHECK_EQ(r.boot_count, 1); CHECK(!r.fault_valid); CHECK(persist_valid(&p));
}

TEST(test_sched_periodic_and_wrap)
{
    sched_slot_t s;
    uint32_t start = 0xFFFFFF00u;
    sched_init(&s, 100, 0, start);
    int fired = 0;
    for (uint32_t i = 0; i < 1000; i++) fired += sched_due(&s, start + i);
    CHECK_EQ(fired, 10);
    CHECK(sched_due(&s, start + 5000));  /* fell behind: once, no burst */
    CHECK(!sched_due(&s, start + 5001));
    CHECK_EQ(sched_wait_ms(&s, start + 5001), 99);
}

TEST(test_cmd_validation)
{
    cmd_ctx_t c = {.injection_enabled = false, .safe_mode = false, .card_present = true};
    CHECK_EQ(cmd_validate(CMD_PING, 0, &c), ACK_OK);
    CHECK_EQ(cmd_validate(CMD_REBOOT, 0, &c), ACK_BAD_ARG);
    CHECK_EQ(cmd_validate(CMD_REBOOT, CMD_REBOOT_MAGIC, &c), ACK_OK);
    CHECK_EQ(cmd_validate(CMD_INJECT_FAULT, INJECT_HANG_IMU, &c), ACK_REFUSED);
    CHECK_EQ(cmd_validate(99, 0, &c), ACK_UNKNOWN_CMD);
    c.injection_enabled = true;
    CHECK_EQ(cmd_validate(CMD_INJECT_FAULT, INJECT_HANG_IMU, &c), ACK_OK);
    CHECK_EQ(cmd_validate(CMD_INJECT_FAULT, 0, &c), ACK_BAD_ARG);
    CHECK_EQ(cmd_validate(CMD_INJECT_FAULT, INJECT_MAX + 1, &c), ACK_BAD_ARG);
    c.card_present = false;
    CHECK_EQ(cmd_validate(CMD_LOG_START, 0, &c), ACK_FAILED);
    c.safe_mode = true;
    CHECK_EQ(cmd_validate(CMD_LOG_START, 0, &c), ACK_REFUSED);
}

TEST(test_logq_push_pop_drop)
{
    uint8_t mem[16], out[16];
    logq_t q;
    CHECK(!logq_init(&q, mem, 15));
    CHECK(logq_init(&q, mem, 16));
    CHECK(logq_push(&q, (const uint8_t *)"0123456789", 10));
    CHECK(!logq_push(&q, (const uint8_t *)"abcdefg", 7)); /* 6 free: all or nothing */
    CHECK_EQ(q.dropped, 1); CHECK_EQ(logq_used(&q), 10);
    CHECK_EQ(logq_pop(&q, out, 8), 8);
    CHECK(logq_push(&q, (const uint8_t *)"abcdefg", 7)); /* wraps */
    CHECK_EQ(logq_pop(&q, out, 16), 9);
    CHECK(memcmp(out, "89abcdefg", 9) == 0);
}

TEST(test_servo_clamp_and_failsafe)
{
    servo_t s; uint16_t o[4];
    const uint16_t cmd[4] = {1200, 0, 65535, 2000};
    servo_init(&s);
    CHECK(servo_outputs(&s, 0, o)); CHECK_EQ(o[0], 1500);
    servo_command(&s, cmd, 0xFFFFFFF0u);
    CHECK(!servo_outputs(&s, 100, o));
    CHECK_EQ(o[0], 1200); CHECK_EQ(o[1], 1000); CHECK_EQ(o[2], 2000); CHECK_EQ(o[3], 2000);
    CHECK(servo_outputs(&s, 600, o)); CHECK_EQ(o[0], 1500);
    CHECK(servo_outputs(&s, 0xFFFFFFF1u, o)); /* stays latched */
}

TEST(test_can_codec_heartbeat)
{
    uint8_t d[8];
    struct fc_bus_fc_heartbeat_t h = {.uptime_ms = 0x01020304, .mode = 1, .task_ok_mask = 0x3F, .counter = 9, .cpu_load = 50}, g;
    CHECK_EQ(fc_bus_fc_heartbeat_pack(d, &h, 8), 8);
    CHECK_EQ(d[0], 0x04); CHECK_EQ(d[3], 0x01); CHECK_EQ(d[5], 0x3F);
    CHECK_EQ(fc_bus_fc_heartbeat_unpack(&g, d, 8), 0);
    CHECK_EQ(g.uptime_ms, h.uptime_ms); CHECK_EQ(g.cpu_load, 50);
}

TEST(test_can_codec_scaling)
{
    CHECK_EQ(fc_bus_fc_imu_accel_ax_encode(1.0f), 1000);
    CHECK_EQ(fc_bus_fc_imu_gyro_gx_encode(-2.0f), -32);
    CHECK_NEAR(fc_bus_fc_imu_gyro_gx_decode(-32), -2.0, 1e-6);
}
