#include "nuc.h"
#include "../../Control/Menu/menu.h"
#include "nuc_files.h"
#include "../BPR/bpr_table.h"

#include <errno.h>
#include <inttypes.h>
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
#include "vendor_gfx.h"


#define NUC_PAIR_FILE_COUNT 2U
#define NUC_PENDING NUC_DIR "/.nuc.pending"
#define NUC_PENDING_PAIR 0xA0U
#define NUC_PENDING_JOINT 0xA8U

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
	int b_plus_is_zero;
	int b_minus_is_zero;
	NUC_CAPTURE_RAW_CB capture_raw;
	NUC_CALIBRATION_STATE_CB calibration_state;
} NUC_CONTEXT;


typedef struct {
    const char *final_path, *stage_path, *backup_path;
    UINT32 size;
} NUC_TABLE_TRANSACTION_FILE;

/* Standalone DPC uploads own dpc_table.bin.bak. Keep the joint backup separate. */
static const NUC_TABLE_TRANSACTION_FILE nuc_files[] = {
    {NUC_DIR "/K_q7.bin", NUC_DIR "/K_q7.bin.new", NUC_DIR "/K_q7.bin.bak", NUC_TABLE_BYTES},
    {NUC_DIR "/B_x8.bin", NUC_DIR "/B_x8.bin.new", NUC_DIR "/B_x8.bin.bak", NUC_TABLE_BYTES},
    {BPR_DPC_PATH, BPR_DPC_PATH ".nuc.new", BPR_DPC_PATH ".nuc.bak", BPR_DPC_TABLE_BYTES},
};

static NUC_CONTEXT g_nuc;
static UINT32 g_nuc_generation;
UINT32 nuc_correction_generation(void)
{
    return __atomic_load_n(&g_nuc_generation, __ATOMIC_RELAXED);
}

static int nuc_sync_table_dir(const char *dir)
{
#if defined(__LINUX)
    int fd = open(dir, O_RDONLY);
    if (fd < 0) {
        printf("Open calibration directory %s failed: %s\n", dir, strerror(errno));
        return -1;
    }
    int ret = fsync(fd);
    if (ret) printf("Sync calibration directory %s failed: %s\n", dir, strerror(errno));
    close(fd);
    return ret;
#else
    (void)dir;
    return 0;
#endif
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

static int nuc_remove_if_present(const char *path)
{
    return remove(path) == 0 || errno == ENOENT ? 0 : -1;
}

static int nuc_cleanup_staged_tables(unsigned count)
{
    int ret = 0;
    for (unsigned i = 0; i < count; ++i)
        if (nuc_remove_if_present(nuc_files[i].stage_path)) ret = -1;
    return ret;
}

/* The journal records which originals existed, including a first installation
 * with no backups. It stays present until every rename is durable. Recovery
 * can safely resume after a second interruption while restoring the old set. */
int nuc_recover_pending_tables(void)
{
    FILE *fp = fopen(NUC_PENDING, "rb");
    if (!fp) return errno == ENOENT ? 0 : -1;
    int state = fgetc(fp);
    int valid = state != EOF && fgetc(fp) == EOF && !ferror(fp);
    if (fclose(fp) || !valid) return -1;
    unsigned count;
    if ((state & 0xFC) == NUC_PENDING_PAIR)
        count = NUC_PAIR_FILE_COUNT;
    else if ((state & 0xF8) == NUC_PENDING_JOINT)
        count = NUC_PAIR_FILE_COUNT + 1;
    else
        return -1;

    for (unsigned i = 0; i < count; ++i) {
        const NUC_TABLE_TRANSACTION_FILE *f = &nuc_files[i];
        if (state & (1U << i)) {
            if (rename(f->backup_path, f->final_path) != 0 &&
                (errno != ENOENT || access(f->final_path, F_OK) != 0))
                return -1;
        } else if (nuc_remove_if_present(f->final_path)) {
            return -1;
        }
    }
    if (nuc_cleanup_staged_tables(count) || nuc_sync_table_dir(NUC_DIR)) return -1;
    if (remove(NUC_PENDING) || nuc_sync_table_dir(NUC_DIR)) return -1;
    printf("Recovered previous calibration tables (%u files)\n", count);
    return 0;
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

static int nuc_recover_tables(void)
{
	const char *dir = NUC_DIR;
	const char *name = "fixed two-point NUC";
	int stage_exists[NUC_PAIR_FILE_COUNT] = {0};
	int backup_exists[NUC_PAIR_FILE_COUNT] = {0};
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

	if (nuc_recover_pending_tables() != 0) return -1;
	/* Legacy pair-only updates used .new/.bak without a journal. */
	file_count = NUC_PAIR_FILE_COUNT;
	for (i = 0; i < file_count; i++) {
		if (access(nuc_files[i].stage_path, F_OK) == 0) {
			stage_exists[i] = 1;
			stage_found = 1;
		} else if (errno != ENOENT) {
			printf("check staged NUC table fail: %s\n",
			       nuc_files[i].stage_path);
			return -1;
		}
		if (access(nuc_files[i].backup_path, F_OK) == 0) {
			backup_exists[i] = 1;
			backup_found = 1;
		} else if (errno != ENOENT) {
			printf("check NUC table backup fail: %s\n",
			       nuc_files[i].backup_path);
			return -1;
		}
	}
	interrupted = stage_found && backup_found;

	if (interrupted) {
		printf("Interrupted %s table update found, restoring previous tables\n",
		       name);
		for (i = 0; i < file_count; i++) {
			if (backup_exists[i]) {
				if (nuc_restore_table_backup(&nuc_files[i]) != 0) {
					ret = -1;
				}
				changed = 1;
			} else if (!stage_exists[i]) {
				/* Installed during the interrupted update without an old file. */
				if (remove(nuc_files[i].final_path) == 0) {
					changed = 1;
				} else if (errno != ENOENT) {
					printf("remove incomplete NUC table fail: %s\n",
					       nuc_files[i].final_path);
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

	if (nuc_cleanup_staged_tables(file_count) != 0) {
		ret = -1;
	}
	for (i = 0; i < file_count; i++) {
		if (!backup_exists[i]) {
			continue;
		}

		if (!interrupted && access(nuc_files[i].final_path, F_OK) != 0) {
			if (errno != ENOENT ||
			    nuc_restore_table_backup(&nuc_files[i]) != 0) {
				ret = -1;
				continue;
			}
		}
		if (remove(nuc_files[i].backup_path) == 0) {
			changed = 1;
		} else if (errno != ENOENT) {
			printf("remove stale NUC table backup fail: %s\n",
			       nuc_files[i].backup_path);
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

static int nuc_stage_tables(const UINT16 *k_table, const UINT16 *b_table, const unsigned char *dpc)
{
    const void *tables[] = {k_table, b_table, dpc};
    unsigned count = NUC_PAIR_FILE_COUNT + (dpc != NULL);
    if (nuc_make_output_dir() != 0) return -1;
    for (unsigned i = 0; i < count; i++) {
        if (nuc_write_mem_to_file(nuc_files[i].stage_path, tables[i], nuc_files[i].size))
            return -1;
    }
    return 0;
}

static int nuc_commit_staged_tables(int joint)
{
    unsigned count = NUC_PAIR_FILE_COUNT + !!joint;
    unsigned char state = joint ? NUC_PENDING_JOINT : NUC_PENDING_PAIR;
    struct stat st;

    for (unsigned i = 0; i < count; ++i) {
        const NUC_TABLE_TRANSACTION_FILE *f = &nuc_files[i];
        if (stat(f->stage_path, &st) || (UINT64)st.st_size != f->size ||
            nuc_remove_if_present(f->backup_path))
            return -1;
        if (stat(f->final_path, &st) == 0) {
            if (!S_ISREG(st.st_mode)) return -1;
            state |= 1U << i;
        } else if (errno != ENOENT) {
            return -1;
        }
    }
    if (nuc_write_mem_to_file(NUC_PENDING ".tmp", &state, 1) ||
        rename(NUC_PENDING ".tmp", NUC_PENDING))
        return -1;
    if (nuc_sync_table_dir(NUC_DIR)) goto rollback;

    for (unsigned i = 0; i < count; ++i)
        if ((state & (1U << i)) && rename(nuc_files[i].final_path, nuc_files[i].backup_path))
            goto rollback;
    if (nuc_sync_table_dir(NUC_DIR)) goto rollback;
    for (unsigned i = 0; i < count; ++i)
        if (rename(nuc_files[i].stage_path, nuc_files[i].final_path)) goto rollback;
    if (nuc_sync_table_dir(NUC_DIR) || remove(NUC_PENDING)) goto rollback;
    /* After commit, keep backups if the journal deletion cannot be synced. */
    if (nuc_sync_table_dir(NUC_DIR)) return 0;
    for (unsigned i = 0; i < count; ++i)
        if (nuc_remove_if_present(nuc_files[i].backup_path))
            printf("Failed to remove obsolete calibration backup: %s\n", nuc_files[i].backup_path);
    return 0;

rollback:
    if (nuc_recover_pending_tables() != 0)
        printf("Calibration rollback pending: %s\n", NUC_PENDING);
    return -1;
}

void nuc_bind_runtime(UINTPTR k_va, UINTPTR b_plus_va, UINTPTR b_minus_va, UINT32 table_size,
		      const NUC_IMAGE_LAYOUT *layout)
{
	g_nuc.k_va = k_va;
	g_nuc.b_plus_va = b_plus_va;
	g_nuc.b_minus_va = b_minus_va;
	g_nuc.table_size = table_size;
	g_nuc.b_plus_is_zero = 0;
	g_nuc.b_minus_is_zero = 0;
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
    UINT16 plus_bits = 0, minus_bits = 0;
    for (UINT32 i = 0; i < count; ++i) {
        INT16 value = (INT16)b_table[i];
        UINT16 plus = value > 0 ? (UINT16)value : 0;
        UINT16 minus = value < 0 ? (UINT16)(-value) : 0;
        ((UINT8 *)g_nuc.k_va)[i] = (UINT8)k_table[i];
        ((UINT16 *)g_nuc.b_plus_va)[i] = plus;
        ((UINT16 *)g_nuc.b_minus_va)[i] = minus;
        plus_bits |= plus;
        minus_bits |= minus;
    }
    if (hd_common_mem_flush_cache((void *)g_nuc.k_va, count) != HD_OK ||
        hd_common_mem_flush_cache((void *)g_nuc.b_plus_va, g_nuc.table_size) != HD_OK ||
        hd_common_mem_flush_cache((void *)g_nuc.b_minus_va, g_nuc.table_size) != HD_OK) {
        printf("NUC table cache sync failed\n");
        return -1;
    }
    g_nuc.b_plus_is_zero = plus_bits == 0;
    g_nuc.b_minus_is_zero = minus_bits == 0;
    return 0;
}

static void nuc_publish_pair(void)
{
    __atomic_store_n(&g_nuc.table_loaded, 1, __ATOMIC_RELEASE);
    __atomic_add_fetch(&g_nuc_generation, 1U, __ATOMIC_RELAXED);
    printf("Fixed two-point NUC loaded: " NUC_DIR "/K_q7.bin, B_x8.bin\n");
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
    if (nuc_recover_tables() != 0 ||
        nuc_validate_table_file(NUC_DIR "/K_q7.bin") != 0 ||
        nuc_validate_table_file(NUC_DIR "/B_x8.bin") != 0) goto exit;

    k_table = (UINT16 *)malloc(g_nuc.table_size);
    b_table = (UINT16 *)malloc(g_nuc.table_size);
    if (!k_table || !b_table) goto exit;
    if (nuc_read_file_to_mem(NUC_DIR "/K_q7.bin", k_table, g_nuc.table_size) != 0 ||
        nuc_read_file_to_mem(NUC_DIR "/B_x8.bin", b_table, g_nuc.table_size) != 0) goto exit;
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
    int frame_sent;
} remote_nuc;

static void nuc_finish_remote(void)
{
    memset(&remote_nuc, 0, sizeof(remote_nuc));
    g_nuc.calibration_state("NUC", 0);
}

static int nuc_dpc_matches_pair(const unsigned char *dpc, const UINT16 *k, const UINT16 *b)
{
    unsigned row = 0;
    /* Called only after the SIE row markers and coordinates have been validated. */
    for (unsigned i = 0; i < BPR_DPC_TABLE_BYTES; i += 2) {
        unsigned word = dpc[i] | (dpc[i + 1] << 8);
        if (word == 0xffff) return 1;
        if (word & 0x8000)
            row = (word & 0x7fff) * BPR_RAW_WIDTH;
        else if (k[row + word] != NUC_GAIN_ONE || b[row + word] != 0)
            return 0;
    }
    return 0;
}

/* The active pair can differ from the saved files. Keep the exact running
 * values for rollback while calibration owns the DMA planes. */
static UINT16 *nuc_snapshot_pair(void)
{
    UINT16 *saved = malloc(2U * NUC_TABLE_BYTES);
    if (!saved) return NULL;
    UINT32 count = NUC_TABLE_BYTES / sizeof(*saved);
    for (UINT32 i = 0; i < count; ++i) {
        saved[i] = ((UINT8 *)g_nuc.k_va)[i];
        saved[count + i] = (UINT16)(((UINT16 *)g_nuc.b_plus_va)[i] - ((UINT16 *)g_nuc.b_minus_va)[i]);
    }
    return saved;
}

static const char *nuc_install_tables(const char *path, int activate, int joint)
{
    if (g_nuc.table_size != NUC_TABLE_BYTES || nuc_validate_image_layout() != 0)
        return "NUC_LAYOUT_UNAVAILABLE";
    if (activate && remote_nuc.phase != NUC_WAIT_PAIR)
        return "NUC_WRONG_PHASE";

    FILE *file = fopen(path, "rb");
    if (!file)
        return "NUC_PAIR_READ_FAILED";
    const size_t size = 2U * NUC_TABLE_BYTES + (joint ? BPR_DPC_TABLE_BYTES : 0);
    UINT16 *pair = malloc(size);
    if (!pair) {
        fclose(file);
        return "NUC_MEMORY_FAILED";
    }
    const char *error = NULL;
    if (fread(pair, 1, size, file) != size ||
        fgetc(file) != EOF || ferror(file))
        error = "NUC_PAIR_READ_FAILED";
    if (fclose(file) && !error)
        error = "NUC_PAIR_READ_FAILED";
    if (!error && nuc_validate_gain_table(pair) != 0)
        error = "NUC_GAIN_OUT_OF_RANGE";
    UINT16 *offsets = pair + NUC_TABLE_BYTES / sizeof(*pair);
    const unsigned char *dpc = joint ? (const unsigned char *)pair + 2U * NUC_TABLE_BYTES : NULL;
    BPR_PLAN *plan = NULL;
    UINT16 *saved = NULL;
    if (!error && joint) {
        if (!bpr_dpc_table_valid(dpc, BPR_DPC_TABLE_BYTES))
            error = "DPC_FORMAT_REJECTED";
        else if (!nuc_dpc_matches_pair(dpc, pair, offsets))
            error = "NUC_DPC_MISMATCH";
        else if (!(plan = bpr_prepare_table(dpc)))
            error = "NUC_MEMORY_FAILED";
    }
    if (!error && nuc_recover_tables() != 0)
        error = "NUC_STORAGE_FAILED";
    if (!error && activate && nuc_table_is_loaded() && !(saved = nuc_snapshot_pair()))
        error = "NUC_MEMORY_FAILED";
    if (!error) {
        /* Complete all validation and allocations before touching either correction. */
        int wrote_dma = 0;
        if (nuc_stage_tables(pair, offsets, dpc) != 0) {
            error = "NUC_SAVE_FAILED";
        } else if (activate) {
            wrote_dma = 1;
            if (nuc_write_pair(pair, offsets) != 0)
                error = "NUC_CACHE_SYNC_FAILED";
        }
        if (!error && nuc_commit_staged_tables(joint) != 0)
            error = "NUC_SAVE_FAILED";
        if (error) {
            nuc_cleanup_staged_tables(NUC_PAIR_FILE_COUNT + joint);
            if (wrote_dma && saved) {
                if (nuc_write_pair(saved, saved + NUC_TABLE_BYTES / sizeof(*saved)) == 0)
                    __atomic_store_n(&g_nuc.table_loaded, 1, __ATOMIC_RELEASE);
                else
                    error = "NUC_CACHE_SYNC_FAILED";
            }
        }
    }
    free(saved);
    free(pair);
    if (!error && activate) {
        if (plan) bpr_publish_table(plan);
        nuc_publish_pair();
        if (app_config_update_int("nuc_correction", 1) != 0 || !nuc_is_enabled())
            error = "NUC_ENABLE_FAILED";
        nuc_finish_remote();
    } else {
        bpr_discard_table(plan);
    }
    return error;
}

const char *nuc_install_table_pair(const char *path, int activate)
{
    return nuc_install_tables(path, activate, 0);
}

const char *nuc_install_calibration_bundle(const char *path)
{
    return nuc_install_tables(path, 1, 1);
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
    remote_nuc.phase = NUC_WAIT_LOW;
    return NULL;
}

const char *nuc_calibration_capture(int high, void *raw)
{
    if (remote_nuc.phase != (high ? NUC_WAIT_HIGH : NUC_WAIT_LOW))
        return "NUC_WRONG_PHASE";
    if (g_nuc.capture_raw((UINTPTR)raw, g_nuc.table_size) != 0) {
        nuc_finish_remote();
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
        nuc_finish_remote();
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
        printf("runtime: NUC=%s, table=%s, Q7 gain, B and output in 1/8 DN\n",
               nuc_is_enabled() ? "on" : "off",
               nuc_table_is_loaded() ? "loaded" : "not loaded");
        printf("Tables: " NUC_DIR "/K_q7.bin, B_x8.bin\n");
        printf("Settings: CFG Setting -> NUC setting\n");
        option = menu_read_option();
        switch (option) {
        case 2: ret = nuc_reload_table_from_menu(); break;
        case 0:
        case -1: return ret;
        case MENU_OPTION_REFRESH: break;
        default: printf("Invalid option\n"); break;
        }
    }
}

int nuc_has_negative_offset(void)
{
	return !g_nuc.b_minus_is_zero;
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
	VENDOR_GFX_GRPH_TRIGGER_PARAM param_mul = {0};
	const int add_offset = !g_nuc.b_plus_is_zero;
	const int subtract_offset = b_minus_pa && nuc_has_negative_offset();
	HD_RESULT ret;

	/* The NT533 driver's 8-bit multiply programs the product shift register.
	 * The following 16-bit multiply reuses it and overwrites the scratch
	 * output, so programming the shift only needs one row. */
	param_mul.command = VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV;
	param_mul.format = VENDOR_GFX_GRPH_FORMAT_8BITS;
	param_mul.property[0].en = 1;
	param_mul.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
	param_mul.property[0].data.property = VENDOR_GFX_GRPH_MULT_PROPTY(FALSE, 0, 0, NUC_PRODUCT_SHIFT);

	param_mul.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
	param_mul.images[0].dram_addr = in_frame->phy_addr[0];
	param_mul.images[0].lineoffset = in_frame->loff[0];
	param_mul.images[0].width = raw_width;
	param_mul.images[0].height = 1;

	param_mul.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
	param_mul.images[1].dram_addr = k_frame_pa;
	param_mul.images[1].lineoffset = raw_width;

	param_mul.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
	param_mul.images[2].dram_addr = nuc_minus_pa;
	param_mul.images[2].lineoffset = raw_width * 2;

	ret = vendor_gfx_grph_trigger(0, &param_mul);
	if (ret != HD_OK) {
		printf("NUC gain shift setup failed=%d\n", ret);
		return ret;
	}

	/* Q7 gain with a 4-bit shift leaves the output and signed B in 1/8 DN. */
	param_mul.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
	param_mul.images[0].width = raw_width * 2;
	param_mul.images[0].height = raw_height;
	if (!add_offset && !subtract_offset)
		param_mul.images[2].dram_addr = out_pa;

	ret = vendor_gfx_grph_trigger(0, &param_mul);
	if (ret != HD_OK) {
		printf("NUC gain failed=%d\n", ret);
		return ret;
	}

	if (subtract_offset || add_offset) {
		VENDOR_GFX_GRPH_TRIGGER_PARAM offset = {0};
		offset.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
		offset.property[0].en = 1;
		offset.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
		offset.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
		offset.images[0].dram_addr = nuc_minus_pa;
		offset.images[0].lineoffset = raw_width * 2;
		offset.images[0].width = raw_width * 2;
		offset.images[0].height = raw_height;
		offset.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
		offset.images[1].lineoffset = raw_width * 2;
		offset.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
		offset.images[2].lineoffset = raw_width * 2;

		if (subtract_offset) {
			offset.command = VENDOR_GFX_GRPH_CMD_MINUS_SHF;
			offset.images[1].dram_addr = b_minus_pa;
			offset.images[2].dram_addr = add_offset ? nuc_plus_pa : out_pa;
			ret = vendor_gfx_grph_trigger(0, &offset);
			if (ret != HD_OK) {
				printf("NUC negative offset failed=%d\n", ret);
				return ret;
			}
		}
		if (add_offset) {
			offset.command = VENDOR_GFX_GRPH_CMD_PLUS_SHF;
			offset.images[0].dram_addr = subtract_offset ? nuc_plus_pa : nuc_minus_pa;
			offset.images[1].dram_addr = b_plus_pa;
			offset.images[2].dram_addr = out_pa;
			ret = vendor_gfx_grph_trigger(0, &offset);
			if (ret != HD_OK) {
				printf("NUC positive offset failed=%d\n", ret);
				return ret;
			}
		}
	}

	*out_frame = *in_frame;
	out_frame->phy_addr[0] = out_pa;
	out_frame->blk = out_blk;
	out_frame->loff[0] = raw_width * 2;
	out_frame->ph[0] = raw_height;

	return HD_OK;
}
