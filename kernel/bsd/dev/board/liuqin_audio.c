/*
 * Xiaomi Pad 6 Pro (liuqin, SM8475) 4-speaker audio driver:
 *   - 4x Cirrus Logic CS35L41 amplifiers on QUP2 SE0 (i2c15: TL@0x43, TR@0x40)
 *     and QUP2 SE2 (i2c17: BR@0x40, BL@0x41), Tertiary MI2S SD1 (gpio121..124).
 *   - ADSP AudioReach GPR over GLINK channel "adsp_apps" (exported by adsp.c).
 *   - Feeds 48 kHz 16-bit stereo PCM from /dev/hakios-audio (HakiosAudio.driver)
 *     and tracks iOS volume via hakios_audio_volume().
 *
 * Boot-arg:
 *   liuqin_audio=1   enable live /dev/hakios-audio output
 *   liuqin_audio=2   play a brief gentle 300 ms boot test tone (-24 dB), then live output
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/audio.h>
#include <sys/systm.h>

#define HAKIOS_MMIO_SYNC
#include "mmio.h"
#include "board.h"
#include "kernel.h"
#include "log.h"
#include "time.h"
#include "geni_i2c.h"
#include "liuqin_cs35l41.h"
#include "liuqin_gpr.h"
#include "liuqin_audioreach.h"
#include "liuqin_smmu_bypass.h"

extern volatile int hakios_adsp_state;
extern void hakios_adsp_gpr_set_rx(void (*cb)(const uint8_t *data, uint32_t length));
extern bool hakios_adsp_gpr_open(void);
extern int hakios_adsp_gpr_send(const void *data, uint32_t length);

/* Exact LDR/STR helpers for hypervisor-trapped APPS SMMU */
static uint32_t __attribute__((noinline))
smmu_exact_rd(void *ctx, unsigned offset)
{
	vm_offset_t addr = (vm_offset_t)ctx + offset;
	uint32_t val;
	__asm__ volatile ("ldr %w0, [%1]" : "=r" (val) : "r" (addr) : "memory");
	return val;
}

static void __attribute__((noinline))
smmu_exact_wr(void *ctx, unsigned offset, uint32_t val)
{
	vm_offset_t addr = (vm_offset_t)ctx + offset;
	__asm__ volatile ("str %w0, [%1]\n\tdsb sy" : : "r" (val), "r" (addr) : "memory");
}

static void
cache_clean_range(const void *p, size_t len)
{
	uint64_t ctr;
	__asm__ volatile ("mrs %0, ctr_el0" : "=r" (ctr));
	const size_t line = (size_t)4u << ((ctr >> 16) & 15u);
	uintptr_t a = (uintptr_t)p & ~(line - 1u);
	uintptr_t end = (uintptr_t)p + len;
	for (; a < end; a += line) {
		__asm__ volatile ("dc cvac, %0" : : "r" (a) : "memory");
	}
	__asm__ volatile ("dsb sy" : : : "memory");
}

/* SM8475 liuqin hardware constants */
#define LIUQIN_GCC_PHYS         0x00100000ULL
#define LIUQIN_TLMM_PHYS        0x0f100000ULL
#define LIUQIN_SMMU_PHYS        0x15000000ULL
#define LIUQIN_SMMU_SIZE        0x000d0000UL
#define LIUQIN_SE0_PHYS         0x00880000ULL   /* QUP2 SE0 (i2c15: TL@0x43, TR@0x40) */
#define LIUQIN_SE2_PHYS         0x00888000ULL   /* QUP2 SE2 (i2c17: BR@0x40, BL@0x41) */
#define LIUQIN_AUDIO_SMMU_SID   0x1801u
#define LIUQIN_DMA_PA_DEFAULT   0xfc000000ULL   /* clean 32-bit HLOS DXE heap above rmtfs */
#define LIUQIN_DMA_BYTES        (64u * 1024u)

#define LIUQIN_GPR_PORT         0x2001u
#define LIUQIN_RATE             48000u
#define LIUQIN_CHANNELS         2u
#define LIUQIN_PERIOD_FRAMES    480u            /* 10 ms */
#define LIUQIN_PERIOD_BYTES     (LIUQIN_PERIOD_FRAMES * LIUQIN_CHANNELS * 2u) /* 1920 bytes */
#define LIUQIN_SLOTS            8u
#define LIUQIN_INFLIGHT         4u
#define LIUQIN_IDLE_STOP_MS     5000u

/* Lock-free PCM ring buffer fed by /dev/hakios-audio sink */
#define PCM_RING_FRAMES         16384u          /* ~341 ms stereo 48 kHz */
#define PCM_RING_MASK           (PCM_RING_FRAMES - 1u)

/* GPR RX ring from ADSP GLINK thread */
#define GPR_RX_RING             32u
#define GPR_RX_MAX              128u

static LCK_GRP_DECLARE(la_lck_grp, "liuqin-audio");
static LCK_MTX_DECLARE(la_rx_lock, &la_lck_grp);

static struct {
	int             mode;           /* 1 = live, 2 = boot tone + live */
	vm_offset_t     tlmm;
	vm_offset_t     gcc_low;
	vm_offset_t     gcc_2e;
	vm_offset_t     gcc_33;
	vm_offset_t     gcc_vote;
	vm_offset_t     smmu;
	struct hakios_geni_i2c bus[2];

	uint64_t        dma_pa;
	uint64_t        dsp_addr;
	uint8_t        *dma_va;
	uint32_t        mem_handle;
	uint32_t        token;
	uint32_t        amps_found;
	int             last_vol_1_8db;
	uint32_t        last_vol_gen;

	/* GPR RX ring */
	struct {
		uint32_t len;
		uint8_t  data[GPR_RX_MAX];
	} rx[GPR_RX_RING];
	uint32_t        rx_head;
	uint32_t        rx_count;

	/* Playback PCM ring (non-blocking producer in hakios_audio_sink) */
	int16_t         pcm[PCM_RING_FRAMES * LIUQIN_CHANNELS];
	uint32_t        pcm_w;          /* frames written (monotonic) */
	uint32_t        pcm_r;          /* frames consumed (monotonic) */
	uint64_t        last_write_us;
	uint32_t        want_play;

	bool            running;
	bool            run_checked;
	uint32_t        inflight;
	uint32_t        run_peak;
	uint32_t        run_nonzero;
	uint64_t        next_seq;
	uint64_t        done_seq;
	uint64_t        stop_asked_us;
} la;

static const int16_t la_sine64[64] = {
	0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170, 25329, 27245, 28898, 30273, 31356, 32137, 32609,
	32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329, 23170, 20787, 18204, 15446, 12539, 9512, 6393, 3212,
	0, -3212, -6393, -9512, -12539, -15446, -18204, -20787, -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
	-32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329, -23170, -20787, -18204, -15446, -12539, -9512, -6393, -3212
};

/* ---- GPR RX queue ---- */

static void
la_gpr_rx(const uint8_t *data, uint32_t length)
{
	if (data == NULL || length == 0) {
		return;
	}
	lck_mtx_lock(&la_rx_lock);
	if (la.rx_count < GPR_RX_RING) {
		uint32_t slot = (la.rx_head + la.rx_count) % GPR_RX_RING;
		uint32_t n = length > GPR_RX_MAX ? GPR_RX_MAX : length;
		memcpy(la.rx[slot].data, data, n);
		la.rx[slot].len = n;
		la.rx_count++;
	}
	lck_mtx_unlock(&la_rx_lock);
}

static bool
la_gpr_next(ArAnswer *out, uint32_t timeout_ms)
{
	uint64_t deadline = now_us() + (uint64_t)timeout_ms * 1000ULL;
	for (;;) {
		uint8_t buf[GPR_RX_MAX];
		uint32_t len = 0;

		lck_mtx_lock(&la_rx_lock);
		if (la.rx_count > 0) {
			len = la.rx[la.rx_head].len;
			memcpy(buf, la.rx[la.rx_head].data, len);
			la.rx_head = (la.rx_head + 1u) % GPR_RX_RING;
			la.rx_count--;
		}
		lck_mtx_unlock(&la_rx_lock);

		if (len > 0) {
			if (ar_parse(buf, len, out) != ArBad) {
				return true;
			}
			continue;
		}
		if (now_us() >= deadline) {
			return false;
		}
		sleep_ms(1);
	}
}

static bool
la_gpr_cmd(uint32_t len, const uint8_t *pkt, uint32_t expected_opcode)
{
	uint32_t tok = la.token;
	int rc = len == 0 ? -2 : hakios_adsp_gpr_send(pkt, len);
	if (rc != 0) {
		hakios_say("liuqin-audio: GPR op %#x send fail len=%u rc=%d\n", expected_opcode, len, rc);
		return false;
	}
	uint64_t deadline = now_us() + 2000000ULL;
	while (now_us() < deadline) {
		ArAnswer a;
		if (!la_gpr_next(&a, 200)) {
			continue;
		}
		if (a.dst_domain != GPR_DOMAIN_APPS || a.dst_port != LIUQIN_GPR_PORT || a.token != tok) {
			continue;
		}
		if (expected_opcode == AR_OP_MEM_MAP && a.opcode == AR_OP_MEM_MAP_DONE) {
			la.mem_handle = a.handle;
			return true;
		}
		if (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == expected_opcode) {
			if (a.status != 0) {
				hakios_say("liuqin-audio: GPR op %#x failed status=%u\n", expected_opcode, a.status);
				return false;
			}
			return true;
		}
	}
	hakios_say("liuqin-audio: GPR op %#x timed out\n", expected_opcode);
	return false;
}

#include "liuqin_mic.h"

static bool
la_dsp_ready(void)
{
	uint8_t pkt[GPR_MAX_PACKET];
	for (unsigned q = 0; q < 80; q++) {
		GprPacket hdr = {
			.dst_domain = GPR_DOMAIN_ADSP,
			.src_domain = GPR_DOMAIN_APPS,
			.src_port = LIUQIN_GPR_PORT,
			.dst_port = GPR_PORT_APM,
			.token = ++la.token,
			.opcode = GPR_OP_APM_GET_SPF_STATE,
		};
		uint32_t n = gpr_encode(pkt, sizeof(pkt), &hdr, NULL, 0);
		if (n > 0 && hakios_adsp_gpr_send(pkt, n) == 0) {
			uint64_t end = now_us() + 500000ULL;
			while (now_us() < end) {
				ArAnswer a;
				if (!la_gpr_next(&a, 100)) {
					continue;
				}
				if (a.src_domain == GPR_DOMAIN_ADSP && a.dst_port == LIUQIN_GPR_PORT &&
				    a.token == hdr.token && a.opcode == GPR_OP_APM_SPF_STATE) {
					if (a.status == 1) {
						return true;
					}
					break;
				}
			}
		}
		sleep_ms(100);
	}
	return false;
}

/* ---- CS35L41 I2C helpers ---- */

static bool
la_cs35_xfer(unsigned amp, const Cs35Action *act, uint32_t *rx_val)
{
	struct hakios_geni_i2c *bus = &la.bus[cs35_bus(amp)];
	uint8_t addr = cs35_address(amp);
	uint8_t tx[8];
	memcpy(tx, act->bytes, act->length);

	if (act->read_length > 0) {
		uint8_t rx[4] = { 0 };
		struct hakios_geni_i2c_msg msgs[2] = {
			{ .addr = addr, .read = false, .buf = tx, .length = act->length },
			{ .addr = addr, .read = true,  .buf = rx, .length = act->read_length },
		};
		if (hakios_geni_i2c_transfer(bus, msgs, 2) != NULL) {
			return false;
		}
		if (rx_val != NULL) {
			*rx_val = ((uint32_t)rx[0] << 24) | ((uint32_t)rx[1] << 16) |
			          ((uint32_t)rx[2] << 8)  | (uint32_t)rx[3];
		}
		return true;
	} else {
		struct hakios_geni_i2c_msg msg = {
			.addr = addr, .read = false, .buf = tx, .length = act->length,
		};
		return hakios_geni_i2c_transfer(bus, &msg, 1) == NULL;
	}
}

static bool
la_cs35_run(unsigned amp, const Cs35Step *steps, unsigned count, Cs35Run *run)
{
	cs35_run_start(run, steps, count);
	for (;;) {
		Cs35Action act;
		int k = cs35_run_next(run, &act);
		if (k == Cs35Finished) {
			return true;
		}
		if (k == Cs35Wait) {
			sleep_ms(act.delay_ms);
			continue;
		}
		uint32_t val = 0;
		if (!la_cs35_xfer(amp, &act, act.read_length ? &val : NULL)) {
			return false;
		}
		cs35_run_result(run, val);
	}
}

static void
la_set_amps_volume(int vol_1_8db)
{
	if (vol_1_8db > -16) {
		vol_1_8db = -16;        /* -2 dB safety ceiling */
	}
	if (vol_1_8db < -816) {
		vol_1_8db = -816;       /* -102 dB mute */
	}
	if (vol_1_8db == la.last_vol_1_8db) {
		return;
	}
	Cs35Step step = {
		.op = Cs35Update,
		.reg = CS35_AMP_DIG_VOL_CTRL,
		.mask = 0x7ffu << 3,
		.value = ((uint32_t)vol_1_8db & 0x7ffu) << 3,
	};
	Cs35Run run;
	for (unsigned amp = 0; amp < CS35_AMPS; amp++) {
		if (la.amps_found & (1u << amp)) {
			(void)la_cs35_run(amp, &step, 1, &run);
		}
	}
	la.last_vol_1_8db = vol_1_8db;
}

static void
la_sync_ios_volume(void)
{
	uint32_t below = 0, gen = 0;
	bool muted = false;
	if (!hakios_audio_volume(&below, &muted, &gen) || gen == la.last_vol_gen) {
		return;
	}
	la.last_vol_gen = gen;
	(void)below;
	(void)muted;
	/* Keep hardware amps at -2 dB; HakiosAudio applies smooth software gain */
	la_set_amps_volume(CS35_VOL_DEFAULT);
}

static void
la_power_up_amps(void)
{
	Cs35Step steps[CS35_MAX_STEPS];
	Cs35Run run;
	unsigned n = cs35_power_up_program(steps);
	for (unsigned amp = 0; amp < CS35_AMPS; amp++) {
		if (la.amps_found & (1u << amp)) {
			(void)la_cs35_run(amp, steps, n, &run);
		}
	}
}

static void
la_power_down_amps(void)
{
	Cs35Step steps[CS35_MAX_STEPS];
	Cs35Run run;
	unsigned n = cs35_power_down_program(steps);
	for (unsigned amp = 0; amp < CS35_AMPS; amp++) {
		if (la.amps_found & (1u << amp)) {
			(void)la_cs35_run(amp, steps, n, &run);
		}
	}
}

/* ---- Hardware bring-up: pins, clocks, I2C, SMMU, DMA buffer ---- */

static bool
la_setup_hw(void)
{
	/* 1. Map 64 KiB low 32-bit DMA buffer for ADSP */
	la.dma_pa = LIUQIN_DMA_PA_DEFAULT;
	PE_parse_boot_argn("audio-pa", &la.dma_pa, sizeof(la.dma_pa));
	la.dma_va = (uint8_t *)ml_io_map_wcomb(la.dma_pa, LIUQIN_DMA_BYTES);
	if (la.dma_va == NULL) {
		hakios_say("liuqin-audio: failed to map DMA buffer at %#llx\n", la.dma_pa);
		return false;
	}
	memset(la.dma_va, 0, LIUQIN_DMA_BYTES);
	la.dsp_addr = la.dma_pa | (1ULL << 32);

	/* 2. Configure APPS SMMU bypass for ADSP audio stream 0x1801 */
	la.smmu = ml_io_map(LIUQIN_SMMU_PHYS, LIUQIN_SMMU_SIZE);
	if (la.smmu == 0) {
		hakios_say("liuqin-audio: failed to map APPS SMMU\n");
		return false;
	}
	struct smmu_io sio = { (void *)la.smmu, smmu_exact_rd, smmu_exact_wr };
	struct smmu_plan plan = smmu_plan_bypass(&sio, LIUQIN_AUDIO_SMMU_SID, la.dma_pa, LIUQIN_DMA_BYTES);
	const char *serr = plan.error ? plan.error : smmu_configure_bypass(&sio, &plan, LIUQIN_AUDIO_SMMU_SID);
	if (serr != NULL) {
		hakios_say("liuqin-audio: SMMU bypass 0x%x failed: %s\n", LIUQIN_AUDIO_SMMU_SID, serr);
		return false;
	}

	/* 3. TLMM pins: Tertiary MI2S (121..124), I2C15 (56/57), I2C17 (64/65), CS35L41 resets (1/3/92/87) */
	la.tlmm = ml_io_map(LIUQIN_TLMM_PHYS, 0x100000UL);
	if (la.tlmm == 0) {
		hakios_say("liuqin-audio: failed to map TLMM\n");
		return false;
	}
	static const unsigned mi2s_pins[4] = { 121, 122, 123, 124 };
	static const unsigned i2c_pins[4]  = { 56, 57, 64, 65 };
	for (unsigned i = 0; i < 4; i++) {
		wr(la.tlmm + 0x1000UL * mi2s_pins[i], (1u << 2) | (3u << 6));           /* func 1, 8 mA */
	}
	for (unsigned i = 0; i < 4; i++) {
		wr(la.tlmm + 0x1000UL * i2c_pins[i], (1u << 2) | (0u << 6) | 3u);       /* func 1, 2 mA, pull-up */
	}
	for (unsigned a = 0; a < CS35_AMPS; a++) {
		unsigned g = cs35_reset_gpio(a);
		wr(la.tlmm + 0x1000UL * g + 4, 0);
		wr(la.tlmm + 0x1000UL * g, 1u << 9);
	}
	sleep_ms(3);
	for (unsigned a = 0; a < CS35_AMPS; a++) {
		unsigned g = cs35_reset_gpio(a);
		wr(la.tlmm + 0x1000UL * g + 4, 1u << 1);                                /* active-high release */
	}
	sleep_ms(5);

	/* 4. GCC clocks for QUP2 SE0 (i2c15) and QUP2 SE2 (i2c17) */
	la.gcc_low  = ml_io_map(LIUQIN_GCC_PHYS, 0x1000);
	la.gcc_2e   = ml_io_map(LIUQIN_GCC_PHYS + 0x2e000, 0x1000);
	la.gcc_33   = ml_io_map(LIUQIN_GCC_PHYS + 0x33000, 0x1000);
	la.gcc_vote = ml_io_map(LIUQIN_GCC_PHYS + 0x62000, 0x1000);
	if (!la.gcc_low || !la.gcc_2e || !la.gcc_33 || !la.gcc_vote) {
		hakios_say("liuqin-audio: failed to map GCC\n");
		return false;
	}
	/* GPLL0 vote (0x62018 bit 0) + wait lock (0x00000 bit 31) */
	wr(la.gcc_vote + 0x018, rd(la.gcc_vote + 0x018) | 1u);
	for (unsigned i = 0; i < 10000 && !(rd(la.gcc_low) & (1u << 31)); i++) {
		spin_us(10);
	}
	const uint32_t vote2_bits = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 6);
	wr(la.gcc_vote + 0x010, rd(la.gcc_vote + 0x010) | vote2_bits);
	static const uint32_t halts[6] = { 0x33280, 0x2e008, 0x2e004, 0x3328c, 0x2e00c, 0x2e274 };
	bool clk_ok = false;
	for (unsigned t = 0; t < 2000 && !clk_ok; t++) {
		clk_ok = true;
		for (unsigned i = 0; i < 6; i++) {
			vm_offset_t pg = (halts[i] >> 12) == 0x2e ? la.gcc_2e : la.gcc_33;
			uint32_t v = rd(pg + (halts[i] & 0xfff));
			if ((v & (1u << 31)) && !(v & 2u)) {
				clk_ok = false;
			}
		}
		if (!clk_ok) {
			spin_us(10);
		}
	}
	if (!clk_ok) {
		hakios_say("liuqin-audio: QUP2 clocks did not unhalt\n");
		return false;
	}

	/* 5. GENI I2C setup on QUP2 SE0 (0x880000) and SE2 (0x888000) at 400 kHz */
	static const uint64_t se_phys[2] = { LIUQIN_SE0_PHYS, LIUQIN_SE2_PHYS };
	static const char *const se_name[2] = { "i2c15(qup2se0)", "i2c17(qup2se2)" };
	static const uint32_t rcg_off[2] = { 0x014, 0x27c };
	for (unsigned b = 0; b < 2; b++) {
		vm_offset_t base = ml_io_map(se_phys[b], 0x4000);
		if (base == 0) {
			hakios_say("liuqin-audio: failed to map %s\n", se_name[b]);
			return false;
		}
		/* Find the 19.2 MHz DFS level (XO src==0, div2<=1) */
		unsigned dfs_level = 0;
		for (unsigned l = 0; l < 8; l++) {
			uint32_t pcfg = rd(la.gcc_2e + rcg_off[b] + 0xd0 + 4 * l);
			uint32_t src = (pcfg >> 8) & 7u;
			uint32_t div2 = pcfg & 0x1fu;
			if (src == 0 && div2 <= 1u) {
				dfs_level = l;
				break;
			}
		}
		memset(&la.bus[b], 0, sizeof(la.bus[b]));
		la.bus[b].se.base = base;
		la.bus[b].se.name = se_name[b];
		la.bus[b].source_hz = 19200000;
		la.bus[b].clock_select = dfs_level;
		const char *ierr = hakios_geni_i2c_setup(&la.bus[b], 400000);
		if (ierr != NULL) {
			hakios_say("liuqin-audio: %s setup failed: %s\n", se_name[b], ierr);
			return false;
		}
	}

	/* 6. Identify and initialize all 4 CS35L41 amplifiers */
	la.amps_found = 0;
	la.last_vol_1_8db = CS35_VOL_DEFAULT; /* -2 dB */
	Cs35Step steps[CS35_MAX_STEPS];
	Cs35Run run;
	for (unsigned amp = 0; amp < CS35_AMPS; amp++) {
		unsigned n = cs35_init_program(steps, cs35_slot(amp), CS35_GAIN_DEFAULT, la.last_vol_1_8db);
		if (la_cs35_run(amp, steps, n, &run) &&
		    (run.reads[0] == CS35_CHIP_ID || run.reads[0] == CS35_CHIP_ID_R)) {
			la.amps_found |= (1u << amp);
		} else {
			hakios_say("liuqin-audio: amp %u (bus %u @0x%02x) init failed (id=%#x rev=%#x)\n",
			    amp, cs35_bus(amp), cs35_address(amp), run.reads[0], run.reads[1]);
		}
	}
	hakios_say("liuqin-audio: CS35L41 amps found mask=%#x (of 0xf)\n", la.amps_found);
	return la.amps_found != 0;
}

/* ---- AudioReach playback graph & PCM feeder ---- */

static bool
la_open_graphs(void)
{
	uint8_t b[GPR_MAX_PACKET];
	const ArFormat f = { LIUQIN_RATE, 16, LIUQIN_CHANNELS };

	if (!la_gpr_cmd(ar_open_speaker_device(b, sizeof(b), LIUQIN_GPR_PORT, ++la.token), b, AR_OP_GRAPH_OPEN)) return false;
	if (!la_gpr_cmd(ar_config_speaker_device(b, sizeof(b), LIUQIN_GPR_PORT, ++la.token, &f), b, AR_OP_SET_CFG)) return false;
	if (!la_gpr_cmd(ar_open_playback_stream(b, sizeof(b), LIUQIN_GPR_PORT, ++la.token), b, AR_OP_GRAPH_OPEN)) return false;
	if (!la_gpr_cmd(ar_config_playback_stream(b, sizeof(b), LIUQIN_GPR_PORT, ++la.token, &f), b, AR_OP_SET_CFG)) return false;
	if (!la_gpr_cmd(ar_config_playback_shmem(b, sizeof(b), LIUQIN_GPR_PORT, ++la.token, &f), b, AR_OP_SET_CFG)) return false;
	if (!la_gpr_cmd(ar_map(b, sizeof(b), LIUQIN_GPR_PORT, ++la.token, la.dsp_addr, LIUQIN_DMA_BYTES), b, AR_OP_MEM_MAP)) return false;
	hakios_say("liuqin-audio: AudioReach graphs open, mem_handle=%#x\n", la.mem_handle);
	return true;
}

static bool
la_graphs_cmd(uint32_t opcode)
{
	uint8_t b[GPR_MAX_PACKET];
	uint32_t first  = (opcode == AR_OP_GRAPH_STOP) ? AR_SG_PLAY : AR_SG_SPEAKER;
	uint32_t second = (first == AR_SG_PLAY) ? AR_SG_SPEAKER : AR_SG_PLAY;
	bool ok1 = la_gpr_cmd(ar_graph_command(b, sizeof(b), LIUQIN_GPR_PORT, ++la.token, opcode, first), b, opcode);
	bool ok2 = la_gpr_cmd(ar_graph_command(b, sizeof(b), LIUQIN_GPR_PORT, ++la.token, opcode, second), b, opcode);
	return ok1 && ok2;
}

static bool
la_submit_period(bool tone_mode)
{
	uint8_t pkt[GPR_MAX_PACKET];
	uint32_t slot = (uint32_t)(la.next_seq % LIUQIN_SLOTS);
	int16_t *dst = (int16_t *)(la.dma_va + slot * LIUQIN_PERIOD_BYTES);

	if (tone_mode) {
		for (uint32_t i = 0; i < LIUQIN_PERIOD_FRAMES; i++) {
			int16_t s = (int16_t)(la_sine64[(la.next_seq * LIUQIN_PERIOD_FRAMES + i) & 63u] >> 2); /* -12 dB */
			dst[2 * i] = s;
			dst[2 * i + 1] = s;
		}
	} else {
		uint32_t w = __atomic_load_n(&la.pcm_w, __ATOMIC_ACQUIRE);
		uint32_t r = la.pcm_r;
		uint32_t avail = w - r;
		if (avail > PCM_RING_FRAMES) {
			/* Overflow: jump to most recent audio */
			r = w - (LIUQIN_PERIOD_FRAMES * 4u);
			avail = w - r;
		}
		uint32_t take = avail < LIUQIN_PERIOD_FRAMES ? avail : LIUQIN_PERIOD_FRAMES;
		for (uint32_t i = 0; i < take; i++) {
			uint32_t idx = (r + i) & PCM_RING_MASK;
			int16_t l = la.pcm[2 * idx];
			int16_t rr = la.pcm[2 * idx + 1];
			dst[2 * i]     = l;
			dst[2 * i + 1] = rr;
			uint32_t al = l < 0 ? (uint32_t)-(int32_t)l : (uint32_t)l;
			uint32_t ar = rr < 0 ? (uint32_t)-(int32_t)rr : (uint32_t)rr;
			if (al > la.run_peak) la.run_peak = al;
			if (ar > la.run_peak) la.run_peak = ar;
			if (al > 16 || ar > 16) la.run_nonzero++;
		}
		if (take < LIUQIN_PERIOD_FRAMES) {
			memset(&dst[2 * take], 0, (LIUQIN_PERIOD_FRAMES - take) * LIUQIN_CHANNELS * 2u);
		}
		la.pcm_r = r + take;
	}

	cache_clean_range(dst, LIUQIN_PERIOD_BYTES);
	uint32_t n = ar_write(pkt, sizeof(pkt), LIUQIN_GPR_PORT, (uint32_t)la.next_seq,
	    la.dsp_addr + (uint64_t)slot * LIUQIN_PERIOD_BYTES, la.mem_handle, LIUQIN_PERIOD_BYTES);
	if (n == 0 || hakios_adsp_gpr_send(pkt, n) != 0) {
		return false;
	}
	la.next_seq++;
	la.inflight++;
	return true;
}

static bool
la_start_output(bool tone_mode)
{
	if (la.running || lm.capturing) {
		return true;
	}
	la_sync_ios_volume();
	la_power_up_amps();
	if (!la_graphs_cmd(AR_OP_GRAPH_PREPARE) || !la_graphs_cmd(AR_OP_GRAPH_START)) {
		la_power_down_amps();
		hakios_say("liuqin-audio: start_output FAILED (graphs)\n");
		return false;
	}
	la.inflight = 0;
	la.run_peak = 0;
	la.run_nonzero = 0;
	la.run_checked = false;
	la.running = true;
	while (la.inflight < LIUQIN_INFLIGHT && la_submit_period(tone_mode)) {
	}
	hakios_say("liuqin-audio: start_output ok (inflight=%u amps=%#x vol=%d)\n",
	    la.inflight, la.amps_found, la.last_vol_1_8db);
	return true;
}

static void
la_stop_output(void)
{
	if (!la.running) {
		return;
	}
	la.running = false;
	(void)la_graphs_cmd(AR_OP_GRAPH_STOP);
	la_power_down_amps();
	hakios_say("liuqin-audio: stop_output (done=%llu peak=%u nonzero=%u)\n",
	    la.done_seq, la.run_peak, la.run_nonzero);
}

/* Non-blocking sink called from mediaserverd's write() to /dev/hakios-audio */
static uint32_t
liuqin_audio_sink(const int16_t *frames, uint32_t count)
{
	if (frames == NULL || count == 0) {
		return 0;
	}
	uint32_t w = __atomic_load_n(&la.pcm_w, __ATOMIC_RELAXED);
	uint32_t take = count > PCM_RING_FRAMES ? PCM_RING_FRAMES : count;
	for (uint32_t i = 0; i < take; i++) {
		uint32_t idx = (w + i) & PCM_RING_MASK;
		la.pcm[2 * idx]     = frames[2 * i];
		la.pcm[2 * idx + 1] = frames[2 * i + 1];
	}
	__atomic_store_n(&la.pcm_w, w + take, __ATOMIC_RELEASE);
	__atomic_store_n(&la.last_write_us, now_us(), __ATOMIC_RELEASE);
	__atomic_store_n(&la.want_play, 1u, __ATOMIC_RELEASE);
	return take;
}

static void
liuqin_audio_thread(__unused void *arg, __unused wait_result_t wait)
{
	/* Wait for ADSP boot + GLINK "adsp_apps" channel open */
	for (unsigned w = 0; w < 300; w++) {
		if (hakios_adsp_state >= 1 && hakios_adsp_gpr_open()) {
			break;
		}
		sleep_ms(100);
	}
	if (!hakios_adsp_gpr_open()) {
		hakios_say("liuqin-audio: ADSP GLINK channel \"adsp_apps\" did not open\n");
		thread_terminate(current_thread());
		return;
	}

	hakios_adsp_gpr_set_rx(la_gpr_rx);

	if (!la_setup_hw()) {
		hakios_say("liuqin-audio: hardware setup failed, audio disabled\n");
		thread_terminate(current_thread());
		return;
	}
	if (!la_dsp_ready()) {
		hakios_say("liuqin-audio: ADSP APM SPF not ready\n");
		thread_terminate(current_thread());
		return;
	}
	if (!la_open_graphs()) {
		hakios_say("liuqin-audio: AudioReach graph open failed\n");
		thread_terminate(current_thread());
		return;
	}

	/* Optional 300 ms boot test tone when liuqin_audio=2 */
	if (la.mode == 2 && la_start_output(true)) {
		bool checked = false;
		uint64_t tone_end = now_us() + 1000000ULL;
		while (now_us() < tone_end) {
			ArAnswer a;
			if (la_gpr_next(&a, 50) && a.opcode == AR_OP_WRITE_DONE) {
				if (la.inflight > 0) la.inflight--;
				la.done_seq++;
				if (!checked && la.done_seq >= 10) {
					checked = true;
					Cs35Step st[CS35_MAX_STEPS];
					Cs35Run sr;
					unsigned sn = cs35_status_program(st);
					uint32_t locked = 0, errs = 0, s1 = 0, s3 = 0;
					for (unsigned amp = 0; amp < CS35_AMPS; amp++) {
						if ((la.amps_found & (1u << amp)) && la_cs35_run(amp, st, sn, &sr)) {
							s1 = sr.reads[0]; s3 = sr.reads[1];
							if (s3 & CS35_EINT2_PLL_LOCK) locked |= (1u << amp);
							if (s1 & CS35_EINT1_ERRORS) errs |= (1u << amp);
						}
					}
					hakios_say("liuqin-audio: amp status locked=%#x err=%#x (last s1=%#x s3=%#x)\n", locked, errs, s1, s3);
				}
				while (la.inflight < LIUQIN_INFLIGHT && la_submit_period(true)) {
				}
			}
		}
		la_stop_output();
		hakios_say("liuqin-audio: boot test tone done (periods=%llu)\n", la.done_seq);
	}

	/* Register as /dev/hakios-audio sink */
	if (lm.enabled) { (void)la_mic_bringup(); }
	hakios_audio_set_sink("liuqin-cs35l41", liuqin_audio_sink);
	hakios_say("liuqin-audio: ready (4x CS35L41 + AudioReach Tertiary MI2S SD1)\n");

	/* Serve live playback and volume updates */
	for (;;) {
		la_sync_ios_volume();
		uint32_t mic_want = __atomic_load_n(&lm.want, __ATOMIC_ACQUIRE);
		if (mic_want && !lm.capturing && lm.ready) { (void)la_mic_start_capture(); }
		if (!mic_want && lm.capturing) { la_mic_stop_capture(); }
		uint32_t want = __atomic_load_n(&la.want_play, __ATOMIC_ACQUIRE);
		uint64_t last_w = __atomic_load_n(&la.last_write_us, __ATOMIC_ACQUIRE);
		uint64_t now = now_us();

		if (want && !la.running) {
			la.pcm_r = __atomic_load_n(&la.pcm_w, __ATOMIC_ACQUIRE);
			if (la.pcm_r > LIUQIN_PERIOD_FRAMES * 2u) {
				la.pcm_r -= LIUQIN_PERIOD_FRAMES * 2u;
			}
			(void)la_start_output(false);
		} else if (la.running && now > last_w && (now - last_w) > (uint64_t)LIUQIN_IDLE_STOP_MS * 1000ULL) {
			__atomic_store_n(&la.want_play, 0u, __ATOMIC_RELEASE);
			la_stop_output();
		}

		ArAnswer a;
		if (la_gpr_next(&a, la.running ? 20 : 100)) {
			if (a.opcode == AR_OP_READ_DONE) {
				la_mic_handle_read_done(&a);
			} else if (a.opcode == AR_OP_WRITE_DONE) {
				if (la.inflight > 0) la.inflight--;
				la.done_seq++;
				if (la.running && !la.run_checked && la.done_seq >= 10) {
					la.run_checked = true;
					Cs35Step st[CS35_MAX_STEPS];
					Cs35Run sr;
					unsigned sn = cs35_status_program(st);
					uint32_t locked = 0, errs = 0;
					for (unsigned amp = 0; amp < CS35_AMPS; amp++) {
						if ((la.amps_found & (1u << amp)) && la_cs35_run(amp, st, sn, &sr)) {
							if (sr.reads[1] & CS35_EINT2_PLL_LOCK) locked |= (1u << amp);
							if (sr.reads[0] & CS35_EINT1_ERRORS) errs |= (1u << amp);
						}
					}
					hakios_say("liuqin-audio: live amp status locked=%#x err=%#x peak=%u\n",
					    locked, errs, la.run_peak);
				}
				if (la.running) {
					while (la.inflight < LIUQIN_INFLIGHT && la_submit_period(false)) {
					}
				}
			}
		}
	}
}

void
hakios_liuqin_audio_init(void)
{
	int32_t asked = 0;

	if (strcmp(hakios_board()->name, "liuqin") != 0) {
		return;
	}
	if (!PE_parse_boot_argn("liuqin_audio", &asked, sizeof(asked)) || asked <= 0) {
		return;
	}
	la.mode = asked;
	int32_t mic_asked = 0;
	if (PE_parse_boot_argn("liuqin_mic", &mic_asked, sizeof(mic_asked)) && mic_asked > 0) {
		lm.enabled = mic_asked;
	}
	thread_t th = THREAD_NULL;
	if (kernel_thread_start(liuqin_audio_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
		hakios_say("liuqin-audio: started (mode=%d)\n", la.mode);
	}
}
