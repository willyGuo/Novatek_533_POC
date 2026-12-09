#include "nuc.h"
#include "nuc_files.h"

#include <errno.h>
#include <inttypes.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#if defined(__LINUX)
#include <fcntl.h>
#endif

#include "../../Config/app_config.h"
#include "../BPR/bpr.h"
#include "vendor_gfx.h"


#define NUC_TABLE_FILE_COUNT 2U
#define NUC_TABLE_STAGE_SUFFIX ".new"
#define NUC_TABLE_BACKUP_SUFFIX ".bak"
#define MENU_OPTION_REFRESH (-2)


typedef struct {
	UINTPTR k_va;
	UINTPTR b_plus_va;
	UINTPTR b_minus_va;
	UINT32 table_size;
	UINT32 raw_width;
	UINT32 raw_height;
	UINT32 active_x;
	UINT32 active_y;
	UINT32 active_width;
	UINT32 active_height;
	int enabled;
	int table_loaded;
	NUC_CAPTURE_RAW_CB capture_raw;
	NUC_CALIBRATION_STATE_CB calibration_state;
} NUC_CONTEXT;


typedef struct {
	char final_path[128];
	char stage_path[128];
	char backup_path[128];
	int had_original;
	int installed;
} NUC_TABLE_TRANSACTION_FILE;


static NUC_CONTEXT g_nuc;
static UINT32 g_nuc_generation;
UINT32 nuc_correction_generation(void)
{
    return __atomic_load_n(&g_nuc_generation, __ATOMIC_RELAXED);
}

static void nuc_sync_table_dir(const char *dir)
{
#if defined(__LINUX)
	int dir_fd = open(dir, O_RDONLY);

	if (dir_fd < 0) {
		printf("warning: open NUC table directory (%s) fail: %s\n",
		       dir, strerror(errno));
		return;
	}
	if (fsync(dir_fd) != 0) {
		printf("warning: sync NUC table directory (%s) fail: %s\n",
		       dir, strerror(errno));
	}
	close(dir_fd);
#else
	(void)dir;
#endif
}

static int nuc_read_option(void)
{
	char buf[32];
	char *end;
	unsigned long value;

	printf(">> ");
	if (fgets(buf, sizeof(buf), stdin) == 0) {
		return -1;
	}

	if (buf[0] == 'q' || buf[0] == 'Q') {
		return -1;
	}

	value = strtoul(buf, &end, 0);
	if (end == buf) {
		if (buf[0] != '\n' && buf[0] != '\r') {
			printf("Invalid option\n");
		}
		return MENU_OPTION_REFRESH;
	}
	while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') {
		end++;
	}
	if (*end != '\0' || value > INT_MAX) {
		printf("Invalid option\n");
		return MENU_OPTION_REFRESH;
	}

	return (int)value;
}

static int nuc_read_file_to_mem_internal(const char *path, void *addr,
					 UINT32 size, int verbose)
{
	FILE *fp;
	UINT32 read_len;

	fp = fopen(path, "rb");
	if (fp == 0) {
		if (verbose) {
			printf("open file (%s) fail\n", path);
		}
		return -1;
	}

	read_len = (UINT32)fread(addr, 1, size, fp);
	fclose(fp);

	if (read_len != size) {
		if (verbose) {
			printf("read file (%s) len error, read=%u expect=%u\n",
			       path, read_len, size);
		}
		return -1;
	}

	return 0;
}

static int nuc_read_file_to_mem(const char *path, void *addr, UINT32 size)
{
	return nuc_read_file_to_mem_internal(path, addr, size, 1);
}

static int nuc_write_mem_to_file(const char *path, const void *addr, UINT32 size)
{
	FILE *fp = NULL;
	UINT32 write_len;
	int saved_errno;

	fp = fopen(path, "wb");
	if (fp == 0) {
		printf("open file (%s) fail\n", path);
		return -1;
	}

	write_len = (UINT32)fwrite(addr, 1, size, fp);
	if (write_len != size || ferror(fp)) {
		printf("write file (%s) len error, write=%u expect=%u\n",
		       path, write_len, size);
		goto fail;
	}
	if (fflush(fp) != 0) {
		printf("flush file (%s) fail: %s\n", path, strerror(errno));
		goto fail;
	}
#if defined(__LINUX)
	if (fsync(fileno(fp)) != 0) {
		printf("sync file (%s) fail: %s\n", path, strerror(errno));
		goto fail;
	}
#endif
	if (fclose(fp) != 0) {
		fp = NULL;
		printf("close file (%s) fail: %s\n", path, strerror(errno));
		goto fail;
	}
	fp = NULL;

	return 0;

fail:
	saved_errno = errno;
	if (fp != NULL) {
		fclose(fp);
	}
	if (remove(path) != 0 && errno != ENOENT) {
		printf("remove incomplete file (%s) fail: %s\n",
		       path, strerror(errno));
	}
	errno = saved_errno;
	return -1;
}

static int nuc_validate_table_file_internal(const char *path, int verbose)
{
	struct stat file_stat;

	if (stat(path, &file_stat) != 0) {
		if (verbose) {
			printf("NUC table file missing: %s\n", path);
		}
		return -1;
	}
	if ((UINT64)file_stat.st_size != g_nuc.table_size) {
		if (verbose) {
			printf("NUC table size error: %s, size=%lld, expect=%u\n",
			       path, (long long)file_stat.st_size,
			       g_nuc.table_size);
		}
		return -1;
	}

	return 0;
}

static int nuc_validate_table_file(const char *path)
{
	return nuc_validate_table_file_internal(path, 1);
}

static UINT32 nuc_prepare_table_transaction(NUC_TABLE_TRANSACTION_FILE *files,
                                             const char *dir)
{
    static const char *types[] = {"K", "B"};
    UINT32 i;

    memset(files, 0, NUC_TABLE_FILE_COUNT * sizeof(*files));
    for (i = 0; i < NUC_TABLE_FILE_COUNT; i++) {
        snprintf(files[i].final_path, sizeof(files[i].final_path),
                 "%s/%s.bin", dir, types[i]);
        snprintf(files[i].stage_path, sizeof(files[i].stage_path),
                 "%s/%s.bin%s", dir, types[i], NUC_TABLE_STAGE_SUFFIX);
        snprintf(files[i].backup_path, sizeof(files[i].backup_path),
                 "%s/%s.bin%s", dir, types[i], NUC_TABLE_BACKUP_SUFFIX);
    }
    return NUC_TABLE_FILE_COUNT;
}

static int nuc_cleanup_staged_tables(const char *dir)
{
	NUC_TABLE_TRANSACTION_FILE files[NUC_TABLE_FILE_COUNT];
	UINT32 file_count;
	UINT32 i;
	int ret = 0;
	int changed = 0;

	file_count = nuc_prepare_table_transaction(files, dir);
	for (i = 0; i < file_count; i++) {
		if (remove(files[i].stage_path) == 0) {
			changed = 1;
		} else if (errno != ENOENT) {
			printf("remove staged NUC table fail: %s\n",
			       files[i].stage_path);
			ret = -1;
		}
	}
	if (changed) {
		nuc_sync_table_dir(dir);
	}

	return ret;
}

static int nuc_restore_table_backup(
	const NUC_TABLE_TRANSACTION_FILE *file)
{
	void *table = NULL;
	int ret = -1;

	table = malloc(g_nuc.table_size);
	if (table == NULL) {
		printf("allocate NUC table recovery buffer fail\n");
		return -1;
	}
	if (nuc_read_file_to_mem(file->backup_path, table,
				 g_nuc.table_size) != 0) {
		goto exit;
	}
	if (nuc_write_mem_to_file(file->stage_path, table,
				  g_nuc.table_size) != 0) {
		goto exit;
	}
	if (rename(file->stage_path, file->final_path) != 0) {
		printf("restore NUC table backup fail: %s, %s\n",
		       file->final_path, strerror(errno));
		goto exit;
	}

	ret = 0;

exit:
	free(table);
	return ret;
}

static int nuc_recover_tables(const char *dir, const char *name)
{
	NUC_TABLE_TRANSACTION_FILE files[NUC_TABLE_FILE_COUNT];
	int stage_exists[NUC_TABLE_FILE_COUNT] = {0};
	int backup_exists[NUC_TABLE_FILE_COUNT] = {0};
	UINT32 file_count;
	UINT32 i;
	int stage_found = 0;
	int backup_found = 0;
	int interrupted = 0;
	int changed = 0;
	int ret = 0;

	if (access(dir, F_OK) != 0) {
		if (errno == ENOENT) {
			return 0;
		}
		printf("check %s table directory fail: %s\n",
		       name, strerror(errno));
		return -1;
	}

	file_count = nuc_prepare_table_transaction(files, dir);
	for (i = 0; i < file_count; i++) {
		if (access(files[i].stage_path, F_OK) == 0) {
			stage_exists[i] = 1;
			stage_found = 1;
		} else if (errno != ENOENT) {
			printf("check staged NUC table fail: %s\n",
			       files[i].stage_path);
			return -1;
		}
		if (access(files[i].backup_path, F_OK) == 0) {
			backup_exists[i] = 1;
			backup_found = 1;
		} else if (errno != ENOENT) {
			printf("check NUC table backup fail: %s\n",
			       files[i].backup_path);
			return -1;
		}
	}
	interrupted = stage_found && backup_found;

	if (interrupted) {
		printf("Interrupted %s table update found, restoring previous tables\n",
		       name);
		for (i = 0; i < file_count; i++) {
			if (backup_exists[i]) {
				if (nuc_restore_table_backup(&files[i]) != 0) {
					ret = -1;
				}
				changed = 1;
			} else if (!stage_exists[i]) {
				/* Installed during the interrupted update without an old file. */
				if (remove(files[i].final_path) == 0) {
					changed = 1;
				} else if (errno != ENOENT) {
					printf("remove incomplete NUC table fail: %s\n",
					       files[i].final_path);
					ret = -1;
				}
			}
		}
		if (ret != 0) {
			if (changed) {
				nuc_sync_table_dir(dir);
			}
			return -1;
		}
	} else if (stage_found) {
		/* Calibration stopped before any final table was backed up. */
		printf("Incomplete staged NUC tables found, discarding stages\n");
	}

	if (nuc_cleanup_staged_tables(dir) != 0) {
		ret = -1;
	}
	for (i = 0; i < file_count; i++) {
		if (!backup_exists[i]) {
			continue;
		}

		if (!interrupted && access(files[i].final_path, F_OK) != 0) {
			if (errno != ENOENT ||
			    nuc_restore_table_backup(&files[i]) != 0) {
				ret = -1;
				continue;
			}
		}
		if (remove(files[i].backup_path) == 0) {
			changed = 1;
		} else if (errno != ENOENT) {
			printf("remove stale NUC table backup fail: %s\n",
			       files[i].backup_path);
			ret = -1;
		}
	}
	if (changed) {
		nuc_sync_table_dir(dir);
	}
	if (interrupted && ret == 0) {
		printf("Previous %s tables restored\n", name);
	}

	return ret;
}

static int nuc_make_output_dir(void)
{
	if (mkdir(NUC_DIR, 0755) != 0 && access(NUC_DIR, F_OK) != 0) {
		printf("create dir (%s) fail\n", NUC_DIR);
		return -1;
	}

	return 0;
}

static int nuc_validate_image_layout(void)
{
	if (g_nuc.raw_width == 0 || g_nuc.raw_height == 0 ||
	    g_nuc.active_width == 0 || g_nuc.active_height == 0 ||
	    g_nuc.active_x >= g_nuc.raw_width ||
	    g_nuc.active_y >= g_nuc.raw_height ||
	    g_nuc.active_width > g_nuc.raw_width - g_nuc.active_x ||
	    g_nuc.active_height > g_nuc.raw_height - g_nuc.active_y ||
	    (UINT64)g_nuc.raw_width * g_nuc.raw_height * sizeof(UINT16) !=
		g_nuc.table_size) {
		printf("NUC image layout is invalid\n");
		return -1;
	}

	return 0;
}

static int nuc_stage_tables(const UINT16 *k_table, const UINT16 *b_table)
{
    if (nuc_make_output_dir() != 0 ||
        nuc_write_mem_to_file(NUC_DIR "/K.bin.new", k_table, g_nuc.table_size) != 0 ||
        nuc_write_mem_to_file(NUC_DIR "/B.bin.new", b_table, g_nuc.table_size) != 0) {
        return -1;
    }
    nuc_sync_table_dir(NUC_DIR);
    return 0;
}

static int nuc_commit_staged_tables(void)
{
	NUC_TABLE_TRANSACTION_FILE files[NUC_TABLE_FILE_COUNT];
	UINT32 file_count;
	UINT32 i;
	int ret = -1;

	file_count = nuc_prepare_table_transaction(
		files, NUC_DIR);
	for (i = 0; i < file_count; i++) {
		if (nuc_validate_table_file(files[i].stage_path) != 0) {
			printf("NUC staged table validation failed\n");
			goto rollback;
		}
	}
	nuc_sync_table_dir(NUC_DIR);

	for (i = 0; i < file_count; i++) {
		if (access(files[i].final_path, F_OK) == 0) {
			if (rename(files[i].final_path,
				   files[i].backup_path) != 0) {
				printf("backup NUC table fail: %s\n",
				       files[i].final_path);
				goto rollback;
			}
			files[i].had_original = 1;
			nuc_sync_table_dir(NUC_DIR);
		} else if (errno != ENOENT) {
			printf("check NUC table fail: %s\n",
			       files[i].final_path);
			goto rollback;
		}

	}

	for (i = 0; i < file_count; i++) {
		if (rename(files[i].stage_path, files[i].final_path) != 0) {
			printf("install staged NUC table fail: %s\n",
			       files[i].final_path);
			goto rollback;
		}
		files[i].installed = 1;
		nuc_sync_table_dir(NUC_DIR);
	}

	for (i = 0; i < file_count; i++) {
		if (files[i].had_original &&
		    remove(files[i].backup_path) != 0 && errno != ENOENT) {
			printf("remove old NUC table backup fail: %s\n",
			       files[i].backup_path);
		}
	}
	nuc_sync_table_dir(NUC_DIR);

	printf("Fixed two-point NUC K/B tables committed\n");
	return 0;

rollback:
	for (i = file_count; i > 0; i--) {
		NUC_TABLE_TRANSACTION_FILE *file = &files[i - 1U];

		if (file->installed &&
		    remove(file->final_path) != 0 && errno != ENOENT) {
			printf("remove new NUC table during rollback fail: %s\n",
			       file->final_path);
		}
		if (file->had_original &&
		    rename(file->backup_path, file->final_path) != 0) {
			printf("restore old NUC table fail: %s\n",
			       file->final_path);
		}
		nuc_sync_table_dir(NUC_DIR);
	}
	nuc_cleanup_staged_tables(NUC_DIR);
	nuc_sync_table_dir(NUC_DIR);
	return ret;
}

void nuc_bind_runtime(UINTPTR k_va, UINTPTR b_plus_va, UINTPTR b_minus_va, UINT32 table_size,
		      const NUC_IMAGE_LAYOUT *layout)
{
	g_nuc.k_va = k_va;
	g_nuc.b_plus_va = b_plus_va;
	g_nuc.b_minus_va = b_minus_va;
	g_nuc.table_size = table_size;
	if (layout != NULL) {
		g_nuc.raw_width = layout->raw_width;
		g_nuc.raw_height = layout->raw_height;
		g_nuc.active_x = layout->active_x;
		g_nuc.active_y = layout->active_y;
		g_nuc.active_width = layout->active_width;
		g_nuc.active_height = layout->active_height;
	} else {
		g_nuc.raw_width = 0;
		g_nuc.raw_height = 0;
		g_nuc.active_x = 0;
		g_nuc.active_y = 0;
		g_nuc.active_width = 0;
		g_nuc.active_height = 0;
	}
	__atomic_store_n(&g_nuc.table_loaded, 0, __ATOMIC_RELEASE);
	__atomic_store_n(&g_nuc.enabled, 0, __ATOMIC_RELEASE);
}

void nuc_bind_capture_callback(NUC_CAPTURE_RAW_CB capture_raw)
{
	g_nuc.capture_raw = capture_raw;
}

void nuc_bind_calibration_state_callback(
	NUC_CALIBRATION_STATE_CB calibration_state)
{
	g_nuc.calibration_state = calibration_state;
}

static int nuc_validate_gain_table(const UINT16 *k_table)
{
    for (UINT32 i = 0; i < g_nuc.table_size / sizeof(*k_table); ++i) {
        if (k_table[i] == 0 || k_table[i] > 255U) {
            printf("NUC K[%u]=%u outside Q7 GFX range 1..255\n", i, k_table[i]);
            return -1;
        }
    }
    return 0;
}

/* The caller excludes RAW correction while replacing the DMA planes. */
static int nuc_write_pair(const UINT16 *k_table, const UINT16 *b_table)
{
    __atomic_store_n(&g_nuc.table_loaded, 0, __ATOMIC_RELEASE);
    UINT32 count = g_nuc.table_size / sizeof(UINT16);
    for (UINT32 i = 0; i < count; ++i) {
        INT16 value = (INT16)b_table[i];
        ((UINT8 *)g_nuc.k_va)[i] = (UINT8)k_table[i];
        ((UINT16 *)g_nuc.b_plus_va)[i] = value > 0 ? (UINT16)value : 0;
        ((UINT16 *)g_nuc.b_minus_va)[i] = value < 0 ? (UINT16)(-value) : 0;
    }
    if (hd_common_mem_flush_cache((void *)g_nuc.k_va, count) != HD_OK ||
        hd_common_mem_flush_cache((void *)g_nuc.b_plus_va, g_nuc.table_size) != HD_OK ||
        hd_common_mem_flush_cache((void *)g_nuc.b_minus_va, g_nuc.table_size) != HD_OK) {
        printf("NUC table cache sync failed\n");
        return -1;
    }
    return 0;
}

static void nuc_publish_pair(void)
{
    __atomic_store_n(&g_nuc.table_loaded, 1, __ATOMIC_RELEASE);
    __atomic_add_fetch(&g_nuc_generation, 1U, __ATOMIC_RELAXED);
    printf("Fixed two-point NUC loaded: " NUC_DIR "/K.bin, B.bin\n");
}

int nuc_reload_table(void)
{
    UINT16 *k_table = NULL;
    UINT16 *b_table = NULL;
    int ret = -1;

    if (!g_nuc.k_va || !g_nuc.b_plus_va || !g_nuc.b_minus_va ||
        nuc_validate_image_layout() != 0) {
        printf("NUC runtime buffer is not ready\n");
        return -1;
    }
    if (nuc_recover_tables(NUC_DIR, "fixed two-point NUC") != 0 ||
        nuc_validate_table_file(NUC_DIR "/K.bin") != 0 ||
        nuc_validate_table_file(NUC_DIR "/B.bin") != 0) goto exit;

    k_table = (UINT16 *)malloc(g_nuc.table_size);
    b_table = (UINT16 *)malloc(g_nuc.table_size);
    if (!k_table || !b_table) goto exit;
    if (nuc_read_file_to_mem(NUC_DIR "/K.bin", k_table, g_nuc.table_size) != 0 ||
        nuc_read_file_to_mem(NUC_DIR "/B.bin", b_table, g_nuc.table_size) != 0) goto exit;
    if (nuc_validate_gain_table(k_table) != 0) goto exit;
    if (nuc_write_pair(k_table, b_table) != 0) goto exit;
    nuc_publish_pair();
    ret = 0;
exit:
    free(k_table);
    free(b_table);
    if (ret != 0)
        printf("NUC reload failed; %s\n", nuc_table_is_loaded() ?
               "previous runtime tables retained" : "runtime correction unavailable");
    return ret;
}

/* Remote callers serialize phase changes with Liveview Start/Stop. */
static struct {
    int phase;
    int previous_bpr;
    int frame_sent;
} remote_nuc;

static void nuc_finish_remote(int restore_bpr)
{
    if (restore_bpr && bpr_is_enabled() != remote_nuc.previous_bpr)
        app_config_update_int("bpr_correction", remote_nuc.previous_bpr);
    memset(&remote_nuc, 0, sizeof(remote_nuc));
    g_nuc.calibration_state("NUC", 0);
}

const char *nuc_install_table_pair(const char *path, int activate)
{
    if (g_nuc.table_size != NUC_TABLE_BYTES || nuc_validate_image_layout() != 0)
        return "NUC_LAYOUT_UNAVAILABLE";
    if (activate && remote_nuc.phase != NUC_WAIT_PAIR)
        return "NUC_WRONG_PHASE";
    if (activate && !bpr_is_enabled())
        return "NUC_DPC_REQUIRED";

    FILE *file = fopen(path, "rb");
    if (!file)
        return "NUC_PAIR_READ_FAILED";
    UINT16 *pair = malloc(2U * NUC_TABLE_BYTES);
    if (!pair) {
        fclose(file);
        return "NUC_MEMORY_FAILED";
    }
    const char *error = NULL;
    if (fread(pair, 1, 2U * NUC_TABLE_BYTES, file) != 2U * NUC_TABLE_BYTES ||
        fgetc(file) != EOF || ferror(file))
        error = "NUC_PAIR_READ_FAILED";
    if (fclose(file) && !error)
        error = "NUC_PAIR_READ_FAILED";
    if (!error && nuc_validate_gain_table(pair) != 0)
        error = "NUC_GAIN_OUT_OF_RANGE";
    UINT16 *offsets = pair + NUC_TABLE_BYTES / sizeof(*pair);
    if (!error && nuc_recover_tables(NUC_DIR, "fixed two-point NUC") != 0)
        error = "NUC_STORAGE_FAILED";
    if (!error) {
        /* The manual calibration gate keeps the DMA planes out of use until
         * the write and the on-disk transaction both succeed. */
        if (nuc_stage_tables(pair, offsets) != 0)
            error = "NUC_SAVE_FAILED";
        else if (activate && nuc_write_pair(pair, offsets) != 0)
            error = "NUC_CACHE_SYNC_FAILED";
        else if (nuc_commit_staged_tables() != 0)
            error = "NUC_SAVE_FAILED";
        if (error)
            nuc_cleanup_staged_tables(NUC_DIR);
    }
    if (!error && activate) {
        nuc_publish_pair();
        if (app_config_update_int("nuc_correction", 1) != 0 || !nuc_is_enabled())
            error = "NUC_ENABLE_FAILED";
        nuc_finish_remote(0);
    }
    free(pair);
    return error;
}

const char *nuc_calibration_begin(void)
{
    if (!g_nuc.capture_raw || !g_nuc.calibration_state ||
        !g_nuc.k_va || !g_nuc.b_plus_va || !g_nuc.b_minus_va)
        return "NUC_LIVEVIEW_REQUIRED";
    if (g_nuc.table_size != NUC_TABLE_BYTES || nuc_validate_image_layout() != 0 ||
        g_nuc.active_width != g_nuc.raw_width || g_nuc.active_height != g_nuc.raw_height)
        return "NUC_LAYOUT_UNAVAILABLE";
    if (remote_nuc.phase || g_nuc.calibration_state("NUC", 1) != 0)
        return "NUC_BUSY";
    remote_nuc.previous_bpr = bpr_is_enabled();
    if (bpr_load_table() != 0 || app_config_update_int("bpr_correction", 1) != 0 ||
        !bpr_is_enabled()) {
        nuc_finish_remote(1);
        return "NUC_DPC_REQUIRED";
    }
    remote_nuc.phase = NUC_WAIT_LOW;
    return NULL;
}

const char *nuc_calibration_capture(int high, void *raw)
{
    if (remote_nuc.phase != (high ? NUC_WAIT_HIGH : NUC_WAIT_LOW))
        return "NUC_WRONG_PHASE";
    if (!bpr_is_enabled()) {
        nuc_finish_remote(1);
        return "NUC_DPC_REQUIRED";
    }
    if (g_nuc.capture_raw((UINTPTR)raw, g_nuc.table_size) != 0) {
        nuc_finish_remote(1);
        return high ? "NUC_HIGH_CAPTURE_FAILED" : "NUC_LOW_CAPTURE_FAILED";
    }
    return NULL;
}

int nuc_calibration_frame_sent(int high)
{
    if (remote_nuc.phase != (high ? NUC_WAIT_HIGH : NUC_WAIT_LOW))
        return -1;
    remote_nuc.frame_sent = 1;
    return 0;
}

const char *nuc_calibration_finish_point(int high)
{
    if (remote_nuc.phase != (high ? NUC_WAIT_HIGH : NUC_WAIT_LOW) || !remote_nuc.frame_sent)
        return "NUC_WRONG_PHASE";
    remote_nuc.phase = high ? NUC_WAIT_PAIR : NUC_WAIT_HIGH;
    remote_nuc.frame_sent = 0;
    return NULL;
}

void nuc_calibration_cancel(void)
{
    if (remote_nuc.phase)
        nuc_finish_remote(1);
}

int nuc_calibration_phase(void) { return remote_nuc.phase; }
int nuc_table_is_loaded(void) { return __atomic_load_n(&g_nuc.table_loaded, __ATOMIC_ACQUIRE); }

int nuc_init_table(void)
{
    __atomic_store_n(&g_nuc.table_loaded, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_nuc.enabled, 0, __ATOMIC_RELEASE);
    if (nuc_reload_table() != 0) {
        printf("Fixed NUC tables missing or invalid; NUC off\n");
        return -1;
    }
    nuc_set_enabled(1);
    return 0;
}

void nuc_set_enabled(int enable)
{
	if (enable && !nuc_table_is_loaded()) {
		printf("NUC table not loaded, keep NUC off\n");
		__atomic_store_n(&g_nuc.enabled, 0, __ATOMIC_RELEASE);
		printf("NUC off\n");
		return;
	}

	__atomic_store_n(&g_nuc.enabled, !!enable, __ATOMIC_RELEASE);
	printf("NUC %s\n", enable ? "on" : "off");
}

int nuc_is_enabled(void)
{
	return __atomic_load_n(&g_nuc.enabled, __ATOMIC_ACQUIRE) && nuc_table_is_loaded();
}

static int nuc_reload_table_from_menu(void)
{
	NUC_CALIBRATION_STATE_CB calibration_state = g_nuc.calibration_state;
	int ret;

	if (calibration_state && calibration_state("NUC table reload", 1) != 0)
		return -1;
	ret = nuc_reload_table();
	if (calibration_state != NULL) {
		calibration_state("NUC table reload", 0);
	}

	return ret;
}

int nuc_menu_run(void)
{
    int option;
    int ret = 0;
    for (;;) {
        printf("----------------------------------------\n");
        printf("NUC menu (fixed two-point)\n");
        printf("Calculate two-point K/B in Toolkit -> Serial Terminal -> Calibrate NUC\n");
        printf("2. Reload fixed K/B table\n");
        printf("0. Back\n");
        printf("runtime: NUC=%s, table=%s, Q7 gain\n",
               nuc_is_enabled() ? "on" : "off",
               nuc_table_is_loaded() ? "loaded" : "not loaded");
        printf("Tables: " NUC_DIR "/K.bin, B.bin\n");
        printf("Settings: CFG Setting -> NUC setting\n");
        option = nuc_read_option();
        switch (option) {
        case 2: ret = nuc_reload_table_from_menu(); break;
        case 0:
        case -1: return ret;
        case MENU_OPTION_REFRESH: break;
        default: printf("Invalid option\n"); break;
        }
    }
}

HD_RESULT nuc_apply(HD_VIDEO_FRAME *in_frame,
		    HD_VIDEO_FRAME *out_frame,
		    UINTPTR k_frame_pa,
		    UINTPTR b_plus_pa,
		    UINTPTR b_minus_pa,
		    UINTPTR nuc_minus_pa,
		    UINTPTR nuc_plus_pa,
		    UINTPTR out_pa,
		    HD_COMMON_MEM_VB_BLK out_blk,
		    UINT32 raw_width,
		    UINT32 raw_height)
{
	VENDOR_GFX_GRPH_TRIGGER_PARAM param_minus = {0};
	VENDOR_GFX_GRPH_TRIGGER_PARAM param_plus = {0};
	VENDOR_GFX_GRPH_TRIGGER_PARAM param_mul = {0};
	HD_RESULT ret;

	memcpy(out_frame, in_frame, sizeof(HD_VIDEO_FRAME));

	// NUC apply: (K*x >> 7) + b = Kx + b
	

	// Once: Multiplication setting adjustment 
	param_mul.command = VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV;
	param_mul.format = VENDOR_GFX_GRPH_FORMAT_8BITS;
	param_mul.property[0].en = 1;
	param_mul.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
	param_mul.property[0].data.property = VENDOR_GFX_GRPH_MULT_PROPTY(FALSE, 0, 0, NUC_GAIN_SHIFT);			// NUC_GAIN_SHIFT

	param_mul.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
	param_mul.images[0].dram_addr = in_frame->phy_addr[0];
	param_mul.images[0].lineoffset = raw_width * 2;
	param_mul.images[0].width = raw_width * 2;
	param_mul.images[0].height = raw_height;

	param_mul.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
	param_mul.images[1].dram_addr = k_frame_pa;
	param_mul.images[1].lineoffset = raw_width;

	param_mul.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
	param_mul.images[2].dram_addr = nuc_minus_pa;
	param_mul.images[2].lineoffset = raw_width * 2;

	ret = vendor_gfx_grph_trigger(0, &param_mul);
	if (ret != HD_OK) {
		printf("NUC minus frame fail=%d\n", ret);
	}

	// K*()>>7
	param_mul.command = VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV;
	param_mul.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
	param_mul.property[0].en = 1;
	param_mul.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
	param_mul.property[0].data.property = VENDOR_GFX_GRPH_MULT_PROPTY(FALSE, 0, 0, NUC_GAIN_SHIFT);			// NUC_GAIN_SHIFT has no effect.

	param_mul.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
	param_mul.images[0].dram_addr = in_frame->phy_addr[0];
	param_mul.images[0].lineoffset = raw_width * 2;
	param_mul.images[0].width = raw_width * 2;
	param_mul.images[0].height = raw_height;

	param_mul.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
	param_mul.images[1].dram_addr = k_frame_pa;
	param_mul.images[1].lineoffset = raw_width;

	param_mul.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
	param_mul.images[2].dram_addr = nuc_minus_pa;
	param_mul.images[2].lineoffset = raw_width * 2;

	ret = vendor_gfx_grph_trigger(0, &param_mul);
	if (ret != HD_OK) {
		printf("NUC minus frame fail=%d\n", ret);
	}

	// (x-b)
	param_minus.command = VENDOR_GFX_GRPH_CMD_MINUS_SHF;
	param_minus.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
	param_minus.property[0].en = 1;
	param_minus.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
	param_minus.property[0].data.property = 0;

	param_minus.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
	param_minus.images[0].dram_addr = nuc_minus_pa;
	param_minus.images[0].lineoffset = raw_width * 2;
	param_minus.images[0].width = raw_width * 2;
	param_minus.images[0].height = raw_height;

	param_minus.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
	param_minus.images[1].dram_addr = b_minus_pa;
	param_minus.images[1].lineoffset = raw_width * 2;

	param_minus.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
	param_minus.images[2].dram_addr = nuc_plus_pa;
	param_minus.images[2].lineoffset = raw_width * 2;

	ret = vendor_gfx_grph_trigger(0, &param_minus);
	if (ret != HD_OK) {
		printf("NUC minus frame fail=%d\n", ret);
	}

	// (x+b)
	param_plus.command = VENDOR_GFX_GRPH_CMD_PLUS_SHF;
	param_plus.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
	param_plus.property[0].en = 1;
	param_plus.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
	param_plus.property[0].data.property = 0;

	param_plus.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
	param_plus.images[0].dram_addr = nuc_plus_pa;
	param_plus.images[0].lineoffset = raw_width * 2;
	param_plus.images[0].width = raw_width * 2;
	param_plus.images[0].height = raw_height;

	param_plus.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
	param_plus.images[1].dram_addr = b_plus_pa;
	param_plus.images[1].lineoffset = raw_width * 2;

	param_plus.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
	param_plus.images[2].dram_addr = out_pa;
	param_plus.images[2].lineoffset = raw_width * 2;


	ret = vendor_gfx_grph_trigger(0, &param_plus);
	if (ret != HD_OK) {
		printf("vendor_gfx_grph_trigger fail=%d\n", ret);
	}

	out_frame->phy_addr[0] = out_pa;
	out_frame->blk = out_blk;

	return ret;
}
