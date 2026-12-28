#include "storage.h"
#include "lmp91000.h"

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kernel.h>
#include <zephyr/kvss/nvs.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/crc.h>

LOG_MODULE_REGISTER(storage, LOG_LEVEL_INF);

#define CAL_CFG_MAGIC       0x434F4331UL /* "COC1" */
#define CAL_CFG_VERSION     1U
#define NVS_ID_CAL_CFG      1U

#define LOG_SECTOR_MAGIC    0x434F4C47UL /* "COLG" */
#define LOG_COMMIT_MAGIC    0xA55AC0DEUL
#define LOG_SECTOR_SIZE     4096U

struct __packed log_sector_hdr {
	uint32_t magic;
	uint32_t generation;
	uint32_t reserved;
	uint32_t hdr_crc32;
};

struct __packed log_flash_slot {
	struct co_log_record rec; /* 16 B */
	uint16_t crc16;           /* 2 B */
	uint16_t reserved;        /* 2 B */
	uint32_t commit_word;     /* 4 B — written LAST */
};

BUILD_ASSERT(sizeof(struct log_sector_hdr) == 16U, "sector header must be 16B");
BUILD_ASSERT(sizeof(struct log_flash_slot) == 24U, "log slot must be 24B");

#define SLOTS_PER_SECTOR  ((LOG_SECTOR_SIZE - sizeof(struct log_sector_hdr)) / sizeof(struct log_flash_slot))
#define SPARK_CAP         64U

static struct nvs_fs g_nvs;
static bool g_nvs_ready;

static const struct flash_area *g_log_fa;
static uint32_t g_num_sectors;
static uint32_t g_cur_sector;
static uint32_t g_cur_gen;
static uint32_t g_cur_slot;
static uint32_t g_next_seq = 1U;
static uint32_t g_est_count;

/* Incremental non-blocking clear state */
static bool g_clear_busy;
static uint32_t g_clear_next_sector;

static int16_t g_spark[SPARK_CAP];
static size_t g_spark_head;
static size_t g_spark_len;

static K_MUTEX_DEFINE(g_log_mutex);

static uint32_t calc_cfg_crc(const struct co_cal_config *cfg)
{
	return crc32_ieee((const uint8_t *)cfg, offsetof(struct co_cal_config, crc32));
}

static uint32_t calc_hdr_crc(const struct log_sector_hdr *h)
{
	return crc32_ieee((const uint8_t *)h, offsetof(struct log_sector_hdr, hdr_crc32));
}

static uint16_t calc_rec_crc16(const struct co_log_record *r)
{
	return crc16_ccitt(0xFFFFU, (const uint8_t *)r, sizeof(*r));
}

static uint32_t next_nonzero_u32(uint32_t v)
{
	v++;
	if (v == 0U || v == UINT32_MAX) {
		v = 1U;
	}
	return v;
}

static bool seq_ge_mod(uint32_t a, uint32_t b)
{
	return (int32_t)(a - b) >= 0;
}

static bool gen_gt_mod(uint32_t a, uint32_t b)
{
	return (int32_t)(a - b) > 0;
}

void storage_default_config(struct co_cal_config *cfg)
{
	memset(cfg, 0, sizeof(*cfg));
	cfg->magic = CAL_CFG_MAGIC;
	cfg->version = CAL_CFG_VERSION;
	cfg->gain_idx = (uint8_t)LMP_GAIN_350K;
	cfg->cal_flags = 0U;
	cfg->zero_ratio_x10000 = 2000U;
	cfg->span_uv_per_ppm_x10 = lmp91000_default_span_uv_per_ppm_x10(LMP_GAIN_350K);
	cfg->prewarn_ppm = 30U;
	cfg->alarm_ppm = 70U;
	cfg->aging_seconds = 0U;
	cfg->crc32 = calc_cfg_crc(cfg);
}

static bool config_is_valid(const struct co_cal_config *cfg)
{
	if (cfg->magic != CAL_CFG_MAGIC || cfg->version != CAL_CFG_VERSION) {
		return false;
	}
	if (cfg->gain_idx > (uint8_t)LMP_GAIN_350K) {
		return false;
	}
	if (cfg->zero_ratio_x10000 < 500U || cfg->zero_ratio_x10000 > 5000U) {
		return false;
	}
	if (cfg->span_uv_per_ppm_x10 < 100U || cfg->span_uv_per_ppm_x10 > 50000U) {
		return false;
	}
	if (cfg->prewarn_ppm < 10U || cfg->alarm_ppm <= cfg->prewarn_ppm || cfg->alarm_ppm > 400U) {
		return false;
	}
	return cfg->crc32 == calc_cfg_crc(cfg);
}

static bool hdr_is_valid(const struct log_sector_hdr *h)
{
	return h->magic == LOG_SECTOR_MAGIC &&
	       h->generation != 0U &&
	       h->generation != UINT32_MAX &&
	       h->hdr_crc32 == calc_hdr_crc(h);
}

static bool slot_is_valid(const struct log_flash_slot *slot)
{
	if (slot->commit_word != LOG_COMMIT_MAGIC) {
		return false;
	}
	if (slot->rec.seq == 0U || slot->rec.seq == UINT32_MAX) {
		return false;
	}
	return slot->crc16 == calc_rec_crc16(&slot->rec);
}

static bool slot_is_erased(const struct log_flash_slot *slot)
{
	const uint32_t *w = (const uint32_t *)slot;

	for (size_t i = 0; i < sizeof(*slot) / 4U; i++) {
		if (w[i] != 0xFFFFFFFFUL) {
			return false;
		}
	}
	return true;
}

static int init_sector_header(uint32_t sector_idx, uint32_t generation)
{
	uint32_t off = sector_idx * LOG_SECTOR_SIZE;
	int err = flash_area_erase(g_log_fa, off, LOG_SECTOR_SIZE);

	if (err != 0) {
		return err;
	}

	struct log_sector_hdr hdr = {
		.magic = LOG_SECTOR_MAGIC,
		.generation = generation,
		.reserved = 0U,
		.hdr_crc32 = 0U,
	};
	hdr.hdr_crc32 = calc_hdr_crc(&hdr);
	return flash_area_write(g_log_fa, off, &hdr, sizeof(hdr));
}

static void spark_push(int16_t co_ppm_x10)
{
	g_spark[g_spark_head] = co_ppm_x10;
	g_spark_head = (g_spark_head + 1U) % SPARK_CAP;
	if (g_spark_len < SPARK_CAP) {
		g_spark_len++;
	}
}

/* Caller must hold g_log_mutex. Returns 0 on success, <0 on flash read I/O failure. */
static int collect_sorted_sectors_locked(uint32_t *sec_out, size_t max_out, size_t *count_out)
{
	struct {
		uint32_t sector;
		uint32_t gen;
	} tmp[64];
	size_t n = 0U;

	for (uint32_t s = 0; s < g_num_sectors && n < ARRAY_SIZE(tmp); s++) {
		struct log_sector_hdr hdr;
		int rerr = flash_area_read(g_log_fa, s * LOG_SECTOR_SIZE, &hdr, sizeof(hdr));

		if (rerr != 0) {
			return rerr; /* Propagate flash I/O error; never misclassify as empty! */
		}
		if (hdr_is_valid(&hdr)) {
			tmp[n].sector = s;
			tmp[n].gen = hdr.generation;
			n++;
		}
	}

	/* Modular generation insertion sort */
	for (size_t i = 1; i < n; i++) {
		uint32_t sec = tmp[i].sector;
		uint32_t gen = tmp[i].gen;
		size_t j = i;

		while (j > 0 && gen_gt_mod(tmp[j - 1].gen, gen)) {
			tmp[j] = tmp[j - 1];
			j--;
		}
		tmp[j].sector = sec;
		tmp[j].gen = gen;
	}

	size_t out_n = (n < max_out) ? n : max_out;
	for (size_t i = 0; i < out_n; i++) {
		sec_out[i] = tmp[i].sector;
	}
	*count_out = out_n;
	return 0;
}

static int log_partition_recover_locked(void)
{
	if (!g_log_fa) {
		int err = flash_area_open(PARTITION_ID(log_partition), &g_log_fa);
		if (err != 0) {
			LOG_ERR("Failed to open log_partition (%d)", err);
			return err;
		}
		g_num_sectors = (uint32_t)(g_log_fa->fa_size / LOG_SECTOR_SIZE);
		if (g_num_sectors < 2U || g_num_sectors > 64U) {
			return -EINVAL;
		}
	}

	uint32_t sorted_secs[64];
	size_t n_valid = 0U;
	int err = collect_sorted_sectors_locked(sorted_secs, ARRAY_SIZE(sorted_secs), &n_valid);

	if (err != 0) {
		LOG_ERR("Flash read error during log recovery (%d); NOT wiping partition", err);
		return err;
	}

	g_spark_head = 0U;
	g_spark_len = 0U;

	if (n_valid == 0U) {
		err = init_sector_header(0U, 1U);
		if (err != 0) {
			return err;
		}
		g_cur_sector = 0U;
		g_cur_gen = 1U;
		g_cur_slot = 0U;
		g_next_seq = 1U;
		g_est_count = 0U;
		return 0;
	}

	uint32_t total_valid = 0U;
	uint32_t last_seq = 0U;
	bool have_seq = false;

	for (size_t idx = 0; idx < n_valid; idx++) {
		uint32_t s = sorted_secs[idx];
		bool is_newest = (idx + 1U == n_valid);
		uint32_t first_erased = SLOTS_PER_SECTOR;

		for (uint32_t k = 0; k < SLOTS_PER_SECTOR; k++) {
			struct log_flash_slot slot;
			uint32_t off = s * LOG_SECTOR_SIZE + sizeof(struct log_sector_hdr) + k * sizeof(slot);

			err = flash_area_read(g_log_fa, off, &slot, sizeof(slot));
			if (err != 0) {
				return err;
			}
			if (slot_is_erased(&slot)) {
				if (first_erased == SLOTS_PER_SECTOR) {
					first_erased = k;
				}
				break;
			}
			if (slot_is_valid(&slot)) {
				total_valid++;
				if (!have_seq || gen_gt_mod(slot.rec.seq, last_seq)) {
					last_seq = slot.rec.seq;
					have_seq = true;
				}
				spark_push(slot.rec.co_ppm_x10);
			}
		}

		if (is_newest) {
			struct log_sector_hdr hdr;
			err = flash_area_read(g_log_fa, s * LOG_SECTOR_SIZE, &hdr, sizeof(hdr));
			if (err != 0) {
				return err;
			}
			g_cur_sector = s;
			g_cur_gen = hdr.generation;
			g_cur_slot = first_erased;
		}
	}

	g_est_count = total_valid;
	g_next_seq = have_seq ? next_nonzero_u32(last_seq) : 1U;

	LOG_INF("Circular log recovered: sectors=%u cur=%u gen=%u slot=%u/%u count=%u next_seq=%u",
		g_num_sectors, g_cur_sector, g_cur_gen, g_cur_slot,
		(unsigned)SLOTS_PER_SECTOR, g_est_count, g_next_seq);
	return 0;
}

int storage_init(struct co_cal_config *cfg_out)
{
	struct flash_pages_info info;
	int err;

	g_nvs.flash_device = PARTITION_DEVICE(storage_partition);
	if (!device_is_ready(g_nvs.flash_device)) {
		LOG_ERR("Flash device not ready");
		storage_default_config(cfg_out);
		return -ENODEV;
	}

	g_nvs.offset = PARTITION_OFFSET(storage_partition);
	err = flash_get_page_info_by_offs(g_nvs.flash_device, g_nvs.offset, &info);
	if (err != 0) {
		storage_default_config(cfg_out);
		return err;
	}
	g_nvs.sector_size = info.size;
	g_nvs.sector_count = PARTITION_SIZE(storage_partition) / info.size;

	err = nvs_mount(&g_nvs);
	if (err == 0) {
		g_nvs_ready = true;
		struct co_cal_config loaded;
		ssize_t rc = nvs_read(&g_nvs, NVS_ID_CAL_CFG, &loaded, sizeof(loaded));

		if (rc == (ssize_t)sizeof(loaded) && config_is_valid(&loaded)) {
			*cfg_out = loaded;
			LOG_INF("Loaded NVS config: gain=%u zero=%u span=%u aged=%us cal=0x%02x",
				loaded.gain_idx, loaded.zero_ratio_x10000,
				loaded.span_uv_per_ppm_x10, loaded.aging_seconds, loaded.cal_flags);
		} else if (rc == -ENOENT) {
			/* Genuine first boot: write clean defaults */
			storage_default_config(cfg_out);
			(void)storage_save_config(cfg_out);
			LOG_INF("Initialized default NVS config on first boot");
		} else if (rc > 0) {
			/* Corrupt/incompatible record -> reset to defaults */
			LOG_WRN("NVS config CRC/version mismatch (rc=%d), restoring defaults", (int)rc);
			storage_default_config(cfg_out);
			(void)storage_save_config(cfg_out);
		} else {
			/* Transient flash I/O error: do NOT overwrite existing NVS record! */
			LOG_ERR("NVS read I/O error (%d); running defaults in RAM only", (int)rc);
			storage_default_config(cfg_out);
			err = (int)rc;
		}
	} else {
		LOG_ERR("NVS mount failed (%d), using defaults", err);
		storage_default_config(cfg_out);
	}

	k_mutex_lock(&g_log_mutex, K_FOREVER);
	int log_err = log_partition_recover_locked();
	k_mutex_unlock(&g_log_mutex);

	return (err != 0) ? err : log_err;
}

int storage_save_config(const struct co_cal_config *cfg)
{
	if (!g_nvs_ready) {
		return -ENODEV;
	}

	struct co_cal_config copy = *cfg;

	copy.magic = CAL_CFG_MAGIC;
	copy.version = CAL_CFG_VERSION;
	copy.crc32 = calc_cfg_crc(&copy);

	if (!config_is_valid(&copy)) {
		return -EINVAL;
	}

	ssize_t rc = nvs_write(&g_nvs, NVS_ID_CAL_CFG, &copy, sizeof(copy));

	return (rc < 0) ? (int)rc : 0;
}

int storage_log_append(const struct co_log_record *rec)
{
	if (!g_log_fa) {
		return -ENODEV;
	}

	k_mutex_lock(&g_log_mutex, K_FOREVER);

	if (g_clear_busy) {
		k_mutex_unlock(&g_log_mutex);
		return -EBUSY;
	}

	if (g_cur_slot >= SLOTS_PER_SECTOR) {
		uint32_t next_sector = (g_cur_sector + 1U) % g_num_sectors;
		uint32_t next_gen = next_nonzero_u32(g_cur_gen);

		/* Count actual valid slots in the sector about to be rotated */
		uint32_t overwritten_valid = 0U;
		struct log_sector_hdr old_hdr;
		if (flash_area_read(g_log_fa, next_sector * LOG_SECTOR_SIZE, &old_hdr, sizeof(old_hdr)) == 0 &&
		    hdr_is_valid(&old_hdr)) {
			for (uint32_t k = 0; k < SLOTS_PER_SECTOR; k++) {
				struct log_flash_slot tmp_s;
				uint32_t o = next_sector * LOG_SECTOR_SIZE + sizeof(struct log_sector_hdr) + k * sizeof(tmp_s);
				if (flash_area_read(g_log_fa, o, &tmp_s, sizeof(tmp_s)) != 0 || slot_is_erased(&tmp_s)) {
					break;
				}
				if (slot_is_valid(&tmp_s)) {
					overwritten_valid++;
				}
			}
		}

		int err = init_sector_header(next_sector, next_gen);
		if (err != 0) {
			/* Re-recover on uncertain erase failure */
			(void)log_partition_recover_locked();
			k_mutex_unlock(&g_log_mutex);
			return err;
		}

		/* Only update accounting AFTER rotation succeeds (P1-3) */
		if (g_est_count >= overwritten_valid) {
			g_est_count -= overwritten_valid;
		} else {
			g_est_count = 0U;
		}
		g_cur_sector = next_sector;
		g_cur_gen = next_gen;
		g_cur_slot = 0U;
	}

	struct log_flash_slot slot;

	slot.rec = *rec;
	slot.rec.seq = g_next_seq;
	slot.crc16 = calc_rec_crc16(&slot.rec);
	slot.reserved = 0U;
	slot.commit_word = LOG_COMMIT_MAGIC;

	uint32_t off = g_cur_sector * LOG_SECTOR_SIZE +
		       sizeof(struct log_sector_hdr) +
		       g_cur_slot * sizeof(struct log_flash_slot);

	/* Consume slot before writing so a failed/partial write NEVER reuses dirty flash (P1-2) */
	g_cur_slot++;

	int err = flash_area_write(g_log_fa, off, &slot, offsetof(struct log_flash_slot, commit_word));
	if (err == 0) {
		err = flash_area_write(g_log_fa,
				       off + offsetof(struct log_flash_slot, commit_word),
				       &slot.commit_word,
				       sizeof(slot.commit_word));
	}

	if (err == 0) {
		g_next_seq = next_nonzero_u32(g_next_seq);
		g_est_count++;
		spark_push(slot.rec.co_ppm_x10);
	}

	k_mutex_unlock(&g_log_mutex);
	return err;
}

int storage_log_clear_begin(void)
{
	if (!g_log_fa) {
		return -ENODEV;
	}
	k_mutex_lock(&g_log_mutex, K_FOREVER);
	if (g_clear_busy) {
		k_mutex_unlock(&g_log_mutex);
		return -EBUSY;
	}
	g_clear_busy = true;
	g_clear_next_sector = 0U;
	k_mutex_unlock(&g_log_mutex);
	return 0;
}

bool storage_log_clear_is_busy(void)
{
	return g_clear_busy;
}

int storage_log_clear_step(void)
{
	if (!g_log_fa) {
		return -ENODEV;
	}

	k_mutex_lock(&g_log_mutex, K_FOREVER);
	if (!g_clear_busy) {
		k_mutex_unlock(&g_log_mutex);
		return 0;
	}

	uint32_t s = g_clear_next_sector;
	int err = flash_area_erase(g_log_fa, s * LOG_SECTOR_SIZE, LOG_SECTOR_SIZE);

	if (err != 0) {
		g_clear_busy = false;
		(void)log_partition_recover_locked();
		k_mutex_unlock(&g_log_mutex);
		return err;
	}

	g_clear_next_sector++;
	if (g_clear_next_sector < g_num_sectors) {
		k_mutex_unlock(&g_log_mutex);
		return 1; /* More sectors remaining */
	}

	/* Final sector erased: write clean sector 0 header without erasing it twice */
	struct log_sector_hdr hdr = {
		.magic = LOG_SECTOR_MAGIC,
		.generation = 1U,
		.reserved = 0U,
		.hdr_crc32 = 0U,
	};
	hdr.hdr_crc32 = calc_hdr_crc(&hdr);
	err = flash_area_write(g_log_fa, 0U, &hdr, sizeof(hdr));
	g_clear_busy = false;

	if (err == 0) {
		g_cur_sector = 0U;
		g_cur_gen = 1U;
		g_cur_slot = 0U;
		g_next_seq = 1U;
		g_est_count = 0U;
		g_spark_head = 0U;
		g_spark_len = 0U;
	} else {
		(void)log_partition_recover_locked();
	}

	k_mutex_unlock(&g_log_mutex);
	return err;
}

uint32_t storage_log_get_count(void)
{
	return g_est_count;
}

uint32_t storage_log_get_newest_seq(void)
{
	return (g_next_seq > 1U) ? (g_next_seq - 1U) : 0U;
}

int storage_cursor_open(struct log_read_cursor *cur, uint32_t from_seq)
{
	if (!g_log_fa || !cur) {
		return -EINVAL;
	}
	memset(cur, 0, sizeof(*cur));
	cur->from_seq = (from_seq == 0U) ? 1U : from_seq;

	k_mutex_lock(&g_log_mutex, K_FOREVER);
	if (g_clear_busy) {
		k_mutex_unlock(&g_log_mutex);
		return -EBUSY;
	}
	int err = collect_sorted_sectors_locked(cur->sectors, ARRAY_SIZE(cur->sectors), &cur->sector_count);
	k_mutex_unlock(&g_log_mutex);

	if (err == 0) {
		cur->active = true;
	}
	return err;
}

int storage_cursor_next(struct log_read_cursor *cur, struct co_log_record *out,
			size_t max_out, size_t *read_out, bool *eof_out)
{
	if (!g_log_fa || !cur || !out || !read_out || !eof_out || max_out == 0U) {
		return -EINVAL;
	}
	*read_out = 0U;
	*eof_out = false;

	if (!cur->active) {
		*eof_out = true;
		return 0;
	}

	k_mutex_lock(&g_log_mutex, K_FOREVER);
	if (g_clear_busy) {
		cur->active = false;
		k_mutex_unlock(&g_log_mutex);
		return -EBUSY;
	}

	int err = 0;
	while (cur->sector_idx < cur->sector_count && *read_out < max_out) {
		uint32_t s = cur->sectors[cur->sector_idx];

		while (cur->slot_idx < SLOTS_PER_SECTOR && *read_out < max_out) {
			struct log_flash_slot slot;
			uint32_t off = s * LOG_SECTOR_SIZE +
				       sizeof(struct log_sector_hdr) +
				       cur->slot_idx * sizeof(slot);

			err = flash_area_read(g_log_fa, off, &slot, sizeof(slot));
			if (err != 0) {
				cur->active = false;
				k_mutex_unlock(&g_log_mutex);
				return err;
			}
			if (slot_is_erased(&slot)) {
				/* End of populated slots in this sector */
				cur->slot_idx = SLOTS_PER_SECTOR;
				break;
			}
			cur->slot_idx++;
			if (slot_is_valid(&slot) && seq_ge_mod(slot.rec.seq, cur->from_seq)) {
				out[*read_out] = slot.rec;
				(*read_out)++;
			}
		}

		if (cur->slot_idx >= SLOTS_PER_SECTOR) {
			cur->sector_idx++;
			cur->slot_idx = 0U;
		}
	}

	if (cur->sector_idx >= cur->sector_count) {
		cur->active = false;
		*eof_out = true;
	}

	k_mutex_unlock(&g_log_mutex);
	return 0;
}

size_t storage_recent_co_sparkline(int16_t *out, size_t max_out)
{
	k_mutex_lock(&g_log_mutex, K_FOREVER);
	size_t n = (g_spark_len < max_out) ? g_spark_len : max_out;
	size_t start = (g_spark_head + SPARK_CAP - n) % SPARK_CAP;

	for (size_t i = 0; i < n; i++) {
		out[i] = g_spark[(start + i) % SPARK_CAP];
	}
	k_mutex_unlock(&g_log_mutex);
	return n;
}
