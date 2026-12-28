#ifndef APP_TYPES_H_
#define APP_TYPES_H_

#include <stdbool.h>
#include <stdint.h>

/* Protocol version embedded in telemetry[19] low nibble */
#define CO_MON_PROTO_VER        1U
#define CO_MON_AGING_TARGET_S   (48UL * 3600UL) /* 48 h ME2-CO conditioning requirement */

/* Sentinel values in wire payloads */
#define CO_PPM_X10_INVALID      INT16_MIN
#define CO_PPM_X10_OVERRANGE    INT16_MAX
#define TEMP_C_X100_INVALID     INT16_MIN
#define RH_X100_INVALID         UINT16_MAX

/* Explicit measurement state machine (telemetry byte 16 low nibble) */
enum co_meas_state {
	MEAS_STATE_BOOT         = 0,
	MEAS_STATE_CONDITIONING = 1, /* < 48 h cumulative powered aging */
	MEAS_STATE_UNCALIBRATED = 2, /* >= 48 h aged, awaiting zero + span cal */
	MEAS_STATE_VALID        = 3, /* Aged & calibrated */
	MEAS_STATE_OVER_RANGE   = 4, /* Saturated in hazardous direction -> alarm */
	MEAS_STATE_SENSOR_FAULT = 5, /* VOUT rail underflow / implausible cell */
	MEAS_STATE_AFE_FAULT    = 6, /* LMP91000 I2C or readback mismatch */
	MEAS_STATE_STORAGE      = 7, /* Monitoring explicitly disabled (WE-RE FET shorted) */
};

/* Alarm state (telemetry byte 16 high nibble) */
enum co_alarm_state {
	ALARM_STATE_OK       = 0,
	ALARM_STATE_PREWARN  = 1,
	ALARM_STATE_ALARM    = 2,
	ALARM_STATE_HUSHED   = 3,
	ALARM_STATE_FAULT    = 4,
	ALARM_STATE_DISABLED = 5, /* Monitoring disabled (storage FET short) */
};

/* Selectable LMP91000 TIA gain options (all use R_LOAD = 33 Ohm per Rev.C1) */
enum lmp_gain_idx {
	LMP_GAIN_35K  = 0, /* TIACN = 0x15 (35 kOhm, 33 Ohm) */
	LMP_GAIN_120K = 1, /* TIACN = 0x19 (120 kOhm, 33 Ohm) */
	LMP_GAIN_350K = 2, /* TIACN = 0x1D (350 kOhm, 33 Ohm — default for ME2-CO-14x5 1.2-3.5 nA/ppm) */
};

/* Telemetry flags (byte 17) */
#define FLAG_VBUS_PRESENT   (1U << 0)
#define FLAG_CHARGING       (1U << 1)
#define FLAG_CHARGE_FULL    (1U << 2)
#define FLAG_CHG_TEMP_WARN  (1U << 3) /* Ambient outside 10..35 C while VBUS present */
#define FLAG_CAL_ZERO_DONE  (1U << 4)
#define FLAG_CAL_SPAN_DONE  (1U << 5)
#define FLAG_AGING_48H_DONE (1U << 6)
#define FLAG_CFG_ARMED      (1U << 7) /* 30 s physical-button armed window for cal/config */

/* Fault bitmask (byte 18) */
#define FAULT_LMP_I2C       (1U << 0)
#define FAULT_LMP_READBACK  (1U << 1)
#define FAULT_VOUT_LOW      (1U << 2) /* < 350 mV */
#define FAULT_VOUT_HIGH     (1U << 3) /* > 2800 mV (hazardous saturation) */
#define FAULT_SHT40         (1U << 4)
#define FAULT_VBAT_LOW      (1U << 5) /* < 3300 mV */
#define FAULT_ADC           (1U << 6)
#define FAULT_STORAGE       (1U << 7)

/* Persistent NVS configuration & calibration */
struct co_cal_config {
	uint32_t magic;
	uint16_t version;
	uint8_t  gain_idx;           /* enum lmp_gain_idx */
	uint8_t  cal_flags;          /* bit0=zero done, bit1=span done */
	/* Ratiometric zero: expected CO_VOUT / AFE_VDD ratio * 10000 (nominal 2000 = 20.00%) */
	uint16_t zero_ratio_x10000;
	/* Sensitivity in 0.1 uV / ppm (e.g. 2.2 nA/ppm * 350 kOhm = 770 uV/ppm -> 7700) */
	uint16_t span_uv_per_ppm_x10;
	uint16_t prewarn_ppm;        /* default 30 ppm */
	uint16_t alarm_ppm;          /* default 70 ppm */
	uint32_t aging_seconds;      /* cumulative powered conditioning seconds */
	uint32_t crc32;
};

/* Live system telemetry snapshot */
struct co_telemetry {
	uint32_t uptime_s;
	uint32_t unix_ts;            /* 0 if unsynced; informational only */
	int16_t  co_ppm_x10;         /* Filtered display/BLE ppm*10 or sentinel */
	int16_t  co_raw_ppm_x10;     /* Unfiltered fast-path ppm*10 or sentinel */
	int16_t  temp_c_x100;
	uint16_t rh_x100;
	uint16_t vbat_mv;
	uint16_t co_vout_mv;
	uint16_t afe_vdd_mv;
	uint8_t  meas_state;
	uint8_t  alarm_state;
	uint8_t  flags;
	uint8_t  fault_mask;
	uint8_t  gain_idx;
	bool     storage_fet_short;
};

/* Compact 16-byte wire/flash history record (fixed little-endian) */
struct __packed co_log_record {
	uint32_t seq;                /* Monotonic sequence number */
	uint32_t ts_s;               /* Unix epoch if synced, else uptime_s (bit31=1 means uptime) */
	int16_t  co_ppm_x10;
	int16_t  temp_c_x100;
	uint16_t rh_x100;
	uint16_t vbat_mv;
};

/* Control commands (BLE Control characteristic ...0003) */
enum co_ctrl_cmd {
	CMD_SELF_TEST       = 0x01, /* No ARM required: electronic self-test (NOT gas test) */
	CMD_HUSH            = 0x02, /* Single-episode hush (<200 ppm, no remote extension) */
	CMD_SET_TIME        = 0x03, /* [u32 unix_s] wall clock for log timestamps only */
	CMD_SYNC_LOGS       = 0x04, /* [u32 from_seq] start/resume circular history download */
	CMD_SYNC_STOP       = 0x05, /* Stop active history stream */
	CMD_CAL_ZERO        = 0x10, /* REQUIRES physical ARM: capture current zero ratio */
	CMD_CAL_SPAN        = 0x11, /* REQUIRES physical ARM: [u16 ref_ppm_x10] span cal */
	CMD_CAL_RESET       = 0x12, /* REQUIRES physical ARM: restore nominal factory defaults */
	CMD_SET_GAIN        = 0x13, /* REQUIRES physical ARM: [u8 gain_idx 0..2] */
	CMD_SET_THRESHOLDS  = 0x14, /* REQUIRES physical ARM: [u16 prewarn_ppm, u16 alarm_ppm] */
	CMD_CLEAR_LOGS      = 0x15, /* REQUIRES physical ARM: erase circular history partition */
	CMD_SET_FET_SHORT   = 0x16, /* REQUIRES physical ARM: [u8 enable 0/1] storage shorting */
};

enum co_ctrl_status {
	CTRL_OK             = 0x00,
	CTRL_ERR_NEED_ARM   = 0x01,
	CTRL_ERR_BAD_ARG    = 0x02,
	CTRL_ERR_BUSY       = 0x03,
	CTRL_ERR_FAULT      = 0x04,
	CTRL_ERR_REJECTED   = 0x05,
};

#endif /* APP_TYPES_H_ */
