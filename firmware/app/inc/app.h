#ifndef APP_H
#define APP_H

#include "bootmgr.h"
#include "gps_parser.h"
#include "imu_conv.h"
#include "logfmt.h"
#include "logq.h"

/* Task indexes: used in FC_HEARTBEAT.task_ok_mask and fault records. */
enum { TASK_CAN = 0, TASK_IMU, TASK_BARO, TASK_GPS, TASK_LOG, TASK_COUNT };

typedef enum { LOGST_IDLE = 0, LOGST_LOGGING = 1, LOGST_ERROR = 2, LOGST_NO_CARD = 3 } log_state_t;

/* Latest values from each task. Copy in and out with STATE_COPY. */
typedef struct {
    icm_raw_t imu;            /* mean of 10 samples */
    uint16_t imu_samples;
    bool imu_ok;
    int32_t press_pa, baro_temp_cdeg;
    float alt_m, vspeed;
    bool baro_ok, baro_ref_set;
    gps_solution_t gps;
    uint32_t gps_ms;          /* time of last solution, 0 = never */
    log_state_t log_state;
    uint16_t log_file;
    uint32_t log_kib;
    fc_mode_t mode;
    uint8_t task_ok_mask;
    uint8_t cpu_load_x2;
} fc_state_t;

extern fc_state_t g_state;
extern logq_t g_logq;
extern boot_report_t g_boot;
extern persist_t g_persist;

/* Requests from the CAN task to other tasks. */
extern volatile bool g_req_baro_zero, g_req_log_on;
extern volatile uint8_t g_inject_hang; /* TASK_x + 1, or 0 */

#define STATE_COPY(dst, src) do { taskENTER_CRITICAL(); (dst) = (src); taskEXIT_CRITICAL(); } while (0)

uint32_t now_ms(void);
void task_alive(int task);  /* health check-in; also where test hangs happen */
void log_record(log_type_t type, const void *payload, uint8_t len);
int current_task_index(void);
void inject_fault(uint32_t what);
void tasks_start(void);

void task_can(void *arg);
void task_imu(void *arg);
void task_baro(void *arg);
void task_gps(void *arg);
void task_log(void *arg);

#endif
