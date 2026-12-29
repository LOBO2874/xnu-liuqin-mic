/*
 * Xiaomi Pad 6 Pro (liuqin, SM8475) WCD938x + SoundWire + AudioReach microphone driver.
 * Ported from verified AudioProbe.cpp (SM8475 LPASS TX SoundWire v1.7.0 + WCD938x AMIC3 -> ADC2 -> CODEC_DMA_TX_3).
 * Exposes /dev/hakios-mic (48 kHz mono 16-bit signed PCM, O_RDONLY | O_NONBLOCK) for HakiosAudio.driver.
 */
#ifndef HAKIOS_LIUQIN_MIC_H
#define HAKIOS_LIUQIN_MIC_H

#include <kern/kalloc.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/fcntl.h>
#include <sys/uio.h>
#include "cmd_db.h"
#include "rpmh.h"

#define MIC_CAP_OFFSET          32768u          /* second half of 64 KiB AudioReach DMA buffer */
#define MIC_CAP_SLOTS           4u
#define MIC_CAP_FRAMES          480u            /* 10 ms @ 48 kHz mono */
#define MIC_CAP_BYTES           (MIC_CAP_FRAMES * 2u) /* 960 bytes */
#define MIC_RING_FRAMES         16384u          /* ~341 ms mono */
#define MIC_RING_MASK           (MIC_RING_FRAMES - 1u)

#define MIC_LPASS_TLMM_PHYS     0x03440000ULL
#define MIC_LPASS_SLEW_PHYS     0x034da000ULL
#define MIC_TX_MACRO_PHYS       0x03220000ULL
#define MIC_VA_MACRO_PHYS       0x033f0000ULL
#define MIC_SWR_TX_PHYS         0x033b0000ULL
#define MIC_WCD_RESET_PIN       43u

static struct {
	int             enabled;        /* boot-arg liuqin_mic=1 */
	bool            ready;
	bool            capturing;
	uint32_t        open_count;
	uint32_t        want;
	uint32_t        inflight;
	uint64_t        cap_next;
	uint64_t        cap_done;
	uint32_t        cap_peak;

	vm_offset_t     swr;
	vm_offset_t     tx_macro;
	uint8_t         swr_id;
	uint8_t         dev_num;

	int16_t         ring[MIC_RING_FRAMES];
	uint32_t        ring_w;
	uint32_t        ring_r;
} lm;

static void
la_cache_inv_range(void *p, size_t len)
{
	uint64_t ctr;
	__asm__ volatile ("mrs %0, ctr_el0" : "=r" (ctr));
	const size_t line = (size_t)4u << ((ctr >> 16) & 15u);
	uintptr_t a = (uintptr_t)p & ~(line - 1u);
	uintptr_t end = (uintptr_t)p + len;
	for (; a < end; a += line) {
		__asm__ volatile ("dc civac, %0" : : "r" (a) : "memory");
	}
	__asm__ volatile ("dsb sy" : : : "memory");
}

static bool
la_gpr_cmd_port(uint32_t port, uint32_t len, const uint8_t *pkt, uint32_t expected_opcode, uint32_t *out_status)
{
	uint32_t tok = la.token;
	if (out_status) *out_status = 0xffu;
	int rc = len == 0 ? -2 : hakios_adsp_gpr_send(pkt, len);
	if (rc != 0) {
		hakios_say("liuqin-mic: GPR port=%#x op=%#x send fail rc=%d\n", port, expected_opcode, rc);
		return false;
	}
	uint64_t deadline = now_us() + 2000000ULL;
	while (now_us() < deadline) {
		ArAnswer a;
		if (!la_gpr_next(&a, 200)) {
			continue;
		}
		if (a.dst_domain != GPR_DOMAIN_APPS || a.dst_port != port || a.token != tok) {
			continue;
		}
		if (expected_opcode == AR_OP_PRM_REQUEST && a.opcode == AR_OP_PRM_REQUEST_DONE) {
			if (out_status) *out_status = a.status;
			return a.status == 0;
		}
		if (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == expected_opcode) {
			if (out_status) *out_status = a.status;
			if (a.status != 0) {
				hakios_say("liuqin-mic: GPR op=%#x failed status=%u\n", expected_opcode, a.status);
				return false;
			}
			return true;
		}
	}
	hakios_say("liuqin-mic: GPR port=%#x op=%#x timed out\n", port, expected_opcode);
	return false;
}

static inline uint32_t
swr_pack(uint8_t data, uint8_t dev, uint8_t id, uint16_t reg)
{
	return (uint32_t)reg | ((uint32_t)id << 16) | ((uint32_t)dev << 20) | ((uint32_t)data << 24);
}

static inline uint8_t
swr_next_id(void)
{
	lm.swr_id = lm.swr_id < 14 ? (uint8_t)(lm.swr_id + 1) : 0;
	return lm.swr_id;
}

static bool
swr_write(uint8_t dev, uint16_t reg, uint8_t val)
{
	for (unsigned i = 0; i < 100 && ((rd(lm.swr + 0x30c) >> 8) & 0x1fu) >= 8; i++) {
		delay(50);
	}
	wr(lm.swr + 0x300, swr_pack(val, dev, swr_next_id(), reg));
	return true;
}

static bool
swr_read(uint8_t dev, uint16_t reg, uint8_t *val)
{
	uint8_t id = swr_next_id();
	wr(lm.swr + 0x304, swr_pack(1, dev, id, reg));
	for (unsigned i = 0; i < 200; i++) {
		if ((rd(lm.swr + 0x30c) >> 16) & 0x1fu) {
			uint32_t v = rd(lm.swr + 0x318);
			if (((v >> 8) & 0xfu) == id) {
				*val = (uint8_t)v;
				return true;
			}
			wr(lm.swr + 0x308, 1);
			break;
		}
		delay(50);
	}
	return false;
}

static bool
swr_update(uint8_t dev, uint16_t reg, uint8_t mask, uint8_t val)
{
	uint8_t cur = 0;
	if (!swr_read(dev, reg, &cur)) {
		return false;
	}
	return swr_write(dev, reg, (uint8_t)((cur & ~mask) | (val & mask)));
}

static bool
la_mic_rail(void)
{
	const size_t db_size = 0x20000;
	uint8_t *db = kalloc_data(db_size, Z_WAITOK);
	if (!db) {
		return false;
	}
	vm_offset_t db_io = ml_io_map(0x80860000ULL, db_size);
	vm_offset_t rsc = ml_io_map(0x17a20000ULL, 0x10000);
	if (!db_io || !rsc) {
		kfree_data(db, db_size);
		return false;
	}
	for (size_t i = 0; i < db_size; i += 4) {
		uint32_t w = rd(db_io + i);
		memcpy(db + i, &w, 4);
	}
	const struct cmd_db_entry *s10 = hakios_cmd_db_find((const struct cmd_db_header *)db, (uint32_t)db_size, "smpb10", CMD_DB_ANY, NULL);
	const struct cmd_db_entry *bob = hakios_cmd_db_find((const struct cmd_db_header *)db, (uint32_t)db_size, "bobc1", CMD_DB_ANY, NULL);
	if (!s10) {
		hakios_say("liuqin-mic: cmd-db missing smpb10\n");
		kfree_data(db, db_size);
		return false;
	}
	uint32_t s10_addr = s10->address;
	uint32_t bob_addr = bob ? bob->address : 0;
	kfree_data(db, db_size);

	uint32_t a, v;
	const char *err;
	a = s10_addr + 8; v = 7;    err = hakios_rpmh_send_shared(rsc, 0xd00, &a, &v, 1, false);
	if (!err) { a = s10_addr;     v = 1800; err = hakios_rpmh_send_shared(rsc, 0xd00, &a, &v, 1, false); }
	if (!err) { a = s10_addr + 4; v = 1;    err = hakios_rpmh_send_shared(rsc, 0xd00, &a, &v, 1, false); }
	if (err) {
		hakios_say("liuqin-mic: smpb10 RPMh vote failed: %s\n", err);
		return false;
	}
	if (bob_addr) {
		a = bob_addr + 8; v = 2;    err = hakios_rpmh_send_shared(rsc, 0xd00, &a, &v, 1, false);
		if (!err) { a = bob_addr;     v = 3300; err = hakios_rpmh_send_shared(rsc, 0xd00, &a, &v, 1, false); }
		if (!err) { a = bob_addr + 4; v = 1;    err = hakios_rpmh_send_shared(rsc, 0xd00, &a, &v, 1, false); }
		if (err) {
			hakios_say("liuqin-mic: bobc1 RPMh vote failed: %s\n", err);
			return false;
		}
	}
	hakios_say("liuqin-mic: rails ok (smpb10=%#x bobc1=%#x)\n", s10_addr, bob_addr);
	return true;
}

static bool
la_mic_prm(void)
{
	uint8_t pkt[GPR_MAX_PACKET];
	uint32_t st1 = 0, st2 = 0, stc = 0;
	bool ok1 = la_gpr_cmd_port(AR_PRM_IID, ar_prm_vote(pkt, sizeof(pkt), AR_PRM_IID, ++la.token, AR_HW_MACRO, 1),
	    pkt, AR_OP_PRM_REQUEST, &st1);
	bool ok2 = la_gpr_cmd_port(AR_PRM_IID, ar_prm_vote(pkt, sizeof(pkt), AR_PRM_IID, ++la.token, AR_HW_DCODEC, 1),
	    pkt, AR_OP_PRM_REQUEST, &st2);
	static const struct { uint32_t hz, attr; } clocks[3] = {
		{ 19200000, 1 }, { 9600000, 1 }, { 19200000, 0 }
	};
	unsigned taken = 0;
	for (unsigned i = 0; i < 3 && !taken; i++) {
		if (la_gpr_cmd_port(AR_PRM_IID,
		    ar_prm_clock_attr(pkt, sizeof(pkt), AR_PRM_IID, ++la.token, AR_CLK_TX_CORE_MCLK, clocks[i].hz, clocks[i].attr),
		    pkt, AR_OP_PRM_REQUEST, &stc)) {
			taken = i + 1;
		}
	}
	hakios_say("liuqin-mic: PRM macro=%d(%u) dcodec=%d(%u) clk_taken=%u(%u)\n",
	    ok1, st1, ok2, st2, taken, stc);
	return ok1 && ok2;
}

static bool
la_mic_submit_read(void)
{
	uint8_t pkt[GPR_MAX_PACKET];
	uint32_t slot = (uint32_t)(lm.cap_next % MIC_CAP_SLOTS);
	uint32_t n = ar_read(pkt, sizeof(pkt), LIUQIN_GPR_PORT, (uint32_t)lm.cap_next,
	    la.dsp_addr + MIC_CAP_OFFSET + (uint64_t)slot * MIC_CAP_BYTES, la.mem_handle, MIC_CAP_BYTES);
	if (n == 0 || hakios_adsp_gpr_send(pkt, n) != 0) {
		return false;
	}
	lm.cap_next++;
	lm.inflight++;
	return true;
}

static void
la_mic_handle_read_done(const ArAnswer *a)
{
	if (lm.inflight > 0) lm.inflight--;
	lm.cap_done++;
	uint64_t base = la.dsp_addr + MIC_CAP_OFFSET;
	uint32_t slot = (a->address >= base) ? (uint32_t)(((a->address - base) / MIC_CAP_BYTES) % MIC_CAP_SLOTS) : 0;
	uint8_t *buf = la.dma_va + MIC_CAP_OFFSET + (size_t)slot * MIC_CAP_BYTES;
	la_cache_inv_range(buf, MIC_CAP_BYTES);
	const int16_t *p = (const int16_t *)buf;
	uint32_t count = (a->data_bytes ? a->data_bytes : MIC_CAP_BYTES) / 2u;
	if (count > MIC_CAP_FRAMES) count = MIC_CAP_FRAMES;

	uint32_t w = __atomic_load_n(&lm.ring_w, __ATOMIC_RELAXED);
	for (uint32_t i = 0; i < count; i++) {
		int16_t s = p[i];
		lm.ring[(w + i) & MIC_RING_MASK] = s;
		uint32_t av = s < 0 ? (uint32_t)-(int32_t)s : (uint32_t)s;
		if (av > lm.cap_peak) lm.cap_peak = av;
	}
	__atomic_store_n(&lm.ring_w, w + count, __ATOMIC_RELEASE);

	if (lm.capturing) {
		while (lm.inflight < MIC_CAP_SLOTS && la_mic_submit_read()) {
		}
	}
}

static bool
la_mic_start_capture(void)
{
	if (lm.capturing || !lm.ready) {
		return lm.capturing;
	}
	uint8_t pkt[GPR_MAX_PACKET];
	static const uint32_t up[2] = { AR_SG_MIC, AR_SG_CAPTURE };
	for (unsigned i = 0; i < 2; i++) {
		if (!la_gpr_cmd(ar_graph_command(pkt, sizeof(pkt), LIUQIN_GPR_PORT, ++la.token, AR_OP_GRAPH_PREPARE, up[i]),
		    pkt, AR_OP_GRAPH_PREPARE)) {
			return false;
		}
	}
	for (unsigned i = 0; i < 2; i++) {
		if (!la_gpr_cmd(ar_graph_command(pkt, sizeof(pkt), LIUQIN_GPR_PORT, ++la.token, AR_OP_GRAPH_START, up[i]),
		    pkt, AR_OP_GRAPH_START)) {
			return false;
		}
	}
	lm.inflight = 0;
	lm.cap_peak = 0;
	lm.capturing = true;
	while (lm.inflight < MIC_CAP_SLOTS && la_mic_submit_read()) {
	}
	hakios_say("liuqin-mic: capture started (inflight=%u)\n", lm.inflight);
	return true;
}

static void
la_mic_stop_capture(void)
{
	if (!lm.capturing) {
		return;
	}
	lm.capturing = false;
	uint8_t pkt[GPR_MAX_PACKET];
	static const uint32_t down[2] = { AR_SG_CAPTURE, AR_SG_MIC };
	for (unsigned i = 0; i < 2; i++) {
		(void)la_gpr_cmd(ar_graph_command(pkt, sizeof(pkt), LIUQIN_GPR_PORT, ++la.token, AR_OP_GRAPH_STOP, down[i]),
		    pkt, AR_OP_GRAPH_STOP);
	}
	hakios_say("liuqin-mic: capture stopped (periods=%llu peak=%u)\n", lm.cap_done, lm.cap_peak);
}

/* /dev/hakios-mic char device */
static int
liuqin_mic_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	if (!lm.ready) {
		return ENXIO;
	}
	uint32_t prev = __atomic_fetch_add(&lm.open_count, 1u, __ATOMIC_ACQ_REL);
	if (prev == 0) {
		uint32_t w = __atomic_load_n(&lm.ring_w, __ATOMIC_ACQUIRE);
		__atomic_store_n(&lm.ring_r, w, __ATOMIC_RELEASE);
		__atomic_store_n(&lm.want, 1u, __ATOMIC_RELEASE);
	}
	return 0;
}

static int
liuqin_mic_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	uint32_t prev = __atomic_fetch_sub(&lm.open_count, 1u, __ATOMIC_ACQ_REL);
	if (prev <= 1u) {
		__atomic_store_n(&lm.want, 0u, __ATOMIC_RELEASE);
	}
	return 0;
}

static int
liuqin_mic_read(__unused dev_t dev, struct uio *uio, int ioflag)
{
	uint32_t w = __atomic_load_n(&lm.ring_w, __ATOMIC_ACQUIRE);
	uint32_t r = __atomic_load_n(&lm.ring_r, __ATOMIC_RELAXED);
	uint32_t avail = w - r;
	if (avail > MIC_RING_FRAMES) {
		r = w - (MIC_CAP_FRAMES * 2u);
		avail = w - r;
	}
	if (avail == 0) {
		return 0;
	}
	user_ssize_t resid = uio_resid(uio);
	if (resid < 2) {
		return 0;
	}
	uint32_t want_frames = (uint32_t)(resid / 2);
	uint32_t take = avail < want_frames ? avail : want_frames;
	int16_t tmp[512];
	uint32_t done = 0;
	while (done < take) {
		uint32_t n = take - done;
		if (n > 512u) n = 512u;
		for (uint32_t i = 0; i < n; i++) {
			tmp[i] = lm.ring[(r + done + i) & MIC_RING_MASK];
		}
		int err = uiomove((caddr_t)tmp, (int)(n * 2u), uio);
		if (err != 0) {
			__atomic_store_n(&lm.ring_r, r + done, __ATOMIC_RELEASE);
			return err;
		}
		done += n;
	}
	__atomic_store_n(&lm.ring_r, r + done, __ATOMIC_RELEASE);
	return 0;
}

static const struct cdevsw liuqin_mic_cdevsw = {
	.d_open = liuqin_mic_open, .d_close = liuqin_mic_close,
	.d_read = liuqin_mic_read, .d_write = eno_rdwrt,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset,
	.d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static bool
la_mic_bringup(void)
{
	hakios_say("liuqin-mic: bringup start\n");
	if (!la_mic_rail()) {
		return false;
	}
	/* Release WCD938x reset (GPIO43 active low) */
	vm_offset_t rpin = la.tlmm + 0x1000UL * MIC_WCD_RESET_PIN;
	wr(rpin + 4, 0);
	wr(rpin, (1u << 9) | (7u << 6));
	sleep_ms(20);
	wr(rpin + 4, 1u << 1);
	sleep_ms(20);

	if (!la_mic_prm()) {
		return false;
	}

	/* LPASS TLMM TX SoundWire pins (0, 1, 2, 14) + slew */
	vm_offset_t lpi = ml_io_map(MIC_LPASS_TLMM_PHYS, 0xf000);
	vm_offset_t slew = ml_io_map(MIC_LPASS_SLEW_PHYS, 0x1000);
	vm_offset_t va = ml_io_map(MIC_VA_MACRO_PHYS, 0x1000);
	vm_offset_t tx = ml_io_map(MIC_TX_MACRO_PHYS, 0x1000);
	vm_offset_t m = ml_io_map(MIC_SWR_TX_PHYS, 0x2000);
	if (!lpi || !slew || !va || !tx || !m) {
		hakios_say("liuqin-mic: MMIO map failed\n");
		return false;
	}
	lm.swr = m;
	lm.tx_macro = tx;

	static const struct { unsigned pin, slew_shift; uint32_t pull; } pins[4] = {
		{ 0, 0, 0 }, { 1, 2, 2 }, { 2, 4, 2 }, { 14, 6, 2 }
	};
	uint32_t sv = rd(slew);
	for (unsigned i = 0; i < 4; i++) {
		wr(lpi + pins[i].pin * 0x1000UL, (1u << 2) | pins[i].pull);
		sv = (sv & ~(3u << pins[i].slew_shift)) | (1u << pins[i].slew_shift);
	}
	wr(slew, sv);

	/* VA macro fsgen + TX macro MCLK & SoundWire clock */
	wr(va + 0x0, rd(va + 0x0) | 1u);
	wr(va + 0x4, rd(va + 0x4) | 3u);
	wr(va + 0x4, (rd(va + 0x4) & ~2u) | 1u);
	wr(va + 0x80, rd(va + 0x80) | 2u);
	for (uint32_t r = 0xd0; r <= 0xd8; r += 4) {
		wr(va + r, (rd(va + r) & ~0xeeu) | 0xccu);
	}
	wr(va + 0x8, rd(va + 0x8) | 2u);
	wr(va + 0x8, rd(va + 0x8) | 1u);
	wr(va + 0x8, rd(va + 0x8) & ~2u);

	wr(tx + 0x90, rd(tx + 0x90) | 1u);
	wr(tx + 0x0, rd(tx + 0x0) | 1u);
	wr(tx + 0x4, rd(tx + 0x4) | 1u);
	wr(tx + 0x8, rd(tx + 0x8) | 2u);
	wr(tx + 0x8, rd(tx + 0x8) | 1u);
	wr(tx + 0x8, rd(tx + 0x8) & ~2u);

	uint32_t swr_ver = rd(m + 0x00);
	if ((swr_ver >> 24) != 1u) {
		hakios_say("liuqin-mic: unexpected SWR version %#x\n", swr_ver);
		return false;
	}
	wr(m + 0x008, 1);
	sleep_ms(1);
	wr(m + 0x101c, (1u << 3) | 7u);
	wr(m + 0x500, 1);
	wr(m + 0x204, 0x1ffff);
	wr(m + 0x1048, (rd(m + 0x1048) & ~(0x1fu << 17)) | (0x1fu << 17));
	wr(m + 0x018, 1);
	wr(m + 0x1044, 2u << 1);
	wr(m + 0x314, 7u | (1u << 31));
	wr(m + 0x004, 1);
	wr(m + 0x004, 2);
	wr(m + 0x208, 0xffffffffu);
	wr(m + 0x210, 0x1ffff);
	wr(m + 0x004, 3);
	for (unsigned i = 0; i < 500 && !(rd(m + 0x014) & 1u); i++) {
		sleep_ms(1);
	}

	uint32_t slaves = 0;
	for (unsigned i = 0; i < 200 && !((slaves = rd(m + 0x1090)) & 0x3fffcu); i++) {
		sleep_ms(5);
	}
	if (!(slaves & 0x3fffcu)) {
		hakios_say("liuqin-mic: no SoundWire slave enumerated (ver=%#x stat=%#x)\n", swr_ver, rd(m + 0x014));
		return false;
	}
	uint8_t dev = 1;
	while (dev < 11 && ((slaves >> (2 * dev)) & 3u) == 0) {
		dev++;
	}
	lm.dev_num = dev;
	uint8_t efuse = 0, id0 = 0, id1 = 0;
	(void)swr_read(dev, 0x34b0, &efuse);
	(void)swr_read(dev, 0x50, &id0);
	(void)swr_read(dev, 0x51, &id1);
	hakios_say("liuqin-mic: WCD938x enumerated dev=%u slaves=%#x id=%02x%02x efuse=%#x\n",
	    dev, slaves, id1, id0, efuse);

	/* WCD938x io_init */
	bool ok = swr_update(dev, 0x3103, 0x0e, 0x0e) && swr_update(dev, 0x3103, 0x80, 0x80);
	sleep_ms(1);
	ok = ok && swr_update(dev, 0x3103, 0x40, 0x40);
	sleep_ms(1);
	ok = ok && swr_update(dev, 0x312a, 0x10, 0) && swr_update(dev, 0x3029, 0xf0, 0x80) &&
	     swr_update(dev, 0x3001, 0x80, 0x80) && swr_update(dev, 0x3001, 0x40, 0x40);
	sleep_ms(10);
	ok = ok && swr_update(dev, 0x3001, 0x40, 0) && swr_update(dev, 0x345b, 0x02, 0x02) &&
	     swr_update(dev, 0x31e1, 0xff, 0x14) && swr_update(dev, 0x31df, 0x1f, 0x08);
	static const uint8_t fb[5] = { 0x55, 0x44, 0x11, 0, 0 };
	for (unsigned i = 0; i < 5 && ok; i++) ok = swr_write(dev, (uint16_t)(0x34d0 + i), fb[i]);
	static const uint16_t rlist[4] = { 0x306b, 0x306e, 0x3071, 0x3074 };
	for (unsigned i = 0; i < 4 && ok; i++) ok = swr_update(dev, rlist[i], 0xe0, 0xe0);
	ok = ok && swr_update(dev, 0x308f, 0x01, 0);
	if (!ok) {
		hakios_say("liuqin-mic: WCD938x io_init failed\n");
		return false;
	}

	/* Micbias 3 (2.75V) + AMIC3 -> ADC2 (gain 18) */
	ok = swr_update(dev, 0x3025, 0x3f, 0x23) && swr_update(dev, 0x3409, 0xf0, 0xf0) &&
	     swr_update(dev, 0x3408, 0x10, 0x10) && swr_update(dev, 0x3417, 0x01, 0x01) &&
	     swr_update(dev, 0x3025, 0xc0, 0x40) && swr_update(dev, 0x3127, 0x80, 0x80) &&
	     swr_update(dev, 0x3408, 0x18, 0x18) && swr_update(dev, 0x3457, 0x03, 0x02) &&
	     swr_update(dev, 0x300f, 0x20, 0x20) && swr_update(dev, 0x3410, 0xf0, 0x30) &&
	     swr_update(dev, 0x3409, 0x20, 0x20) && swr_update(dev, 0x300f, 0x20, 0) &&
	     swr_update(dev, 0x300f, 0x1f, 18);
	if (!ok) {
		hakios_say("liuqin-mic: WCD938x ADC2 setup failed\n");
		return false;
	}

	/* Slave DP1 Ch2 + Master Port 1 + TX Decimator 0 */
	for (uint16_t bank = 0; bank <= 0x10 && ok; bank += 0x10) {
		ok = swr_write(dev, (uint16_t)(0x122 + bank), 1) && swr_write(dev, (uint16_t)(0x123 + bank), 0) &&
		     swr_write(dev, (uint16_t)(0x124 + bank), 0) && swr_write(dev, (uint16_t)(0x125 + bank), 0) &&
		     swr_write(dev, (uint16_t)(0x126 + bank), 0xff) && swr_write(dev, (uint16_t)(0x128 + bank), 2);
	}
	ok = ok && swr_write(dev, 0x102, 0) && swr_write(dev, 0x103, 0) && swr_write(dev, 0x105, 0x02);
	for (uint16_t bank = 0; bank <= 0x10 && ok; bank += 0x10) {
		ok = swr_write(dev, (uint16_t)(0x120 + bank), 0x02);
	}
	if (!ok) {
		hakios_say("liuqin-mic: SoundWire DP1 setup failed\n");
		return false;
	}
	for (uint32_t bank = 0; bank < 2; bank++) {
		wr(m + 0x1124 + 0x40 * bank, 0x01u | (0x02u << 24));
		wr(m + 0x1128 + 0x40 * bank, 0x02);
		wr(m + 0x1134 + 0x40 * bank, 0xf0);
	}
	wr(m + 0x112c, 0);

	/* TX macro decimator 0: SWR_MIC1 -> SWR_MIC, 48 kHz, 150 Hz HPF, clock on, muted initially */
	wr(tx + 0x100, (rd(tx + 0x100) & ~0xfu) | 2u);
	wr(tx + 0x104, (rd(tx + 0x104) & ~3u) | 1u);
	wr(tx + 0x404, (rd(tx + 0x404) & ~((3u << 5) | (3u << 1))) | (2u << 5));
	wr(tx + 0x400, (rd(tx + 0x400) & ~0x3fu) | 4u | 0x10u);
	wr(tx + 0x400, rd(tx + 0x400) | 0x20u);

	/* Open & configure AudioReach capture graphs */
	uint8_t pkt[GPR_MAX_PACKET];
	ArFormat f = { LIUQIN_RATE, 16, 1 };
	if (!la_gpr_cmd(ar_open_mic_device(pkt, sizeof(pkt), LIUQIN_GPR_PORT, ++la.token), pkt, AR_OP_GRAPH_OPEN) ||
	    !la_gpr_cmd(ar_config_mic_device(pkt, sizeof(pkt), LIUQIN_GPR_PORT, ++la.token, &f, 1u), pkt, AR_OP_SET_CFG) ||
	    !la_gpr_cmd(ar_open_capture_stream(pkt, sizeof(pkt), LIUQIN_GPR_PORT, ++la.token), pkt, AR_OP_GRAPH_OPEN) ||
	    !la_gpr_cmd(ar_config_capture_stream(pkt, sizeof(pkt), LIUQIN_GPR_PORT, ++la.token, &f), pkt, AR_OP_SET_CFG)) {
		hakios_say("liuqin-mic: AudioReach capture graph open/cfg failed\n");
		return false;
	}

	/* Quick 500 ms (50 periods) boot self-test to verify real room audio samples */
	lm.ready = true;
	if (!la_mic_start_capture()) {
		lm.ready = false;
		hakios_say("liuqin-mic: selftest start failed\n");
		return false;
	}
	sleep_ms(300);
	wr(tx + 0x400, rd(tx + 0x400) & ~0x10u); /* unmute decimator 0 */

	uint64_t sum = 0, total_samples = 0;
	uint32_t peak = 0, nonzero = 0, back = 0;
	while (back < 50) {
		ArAnswer a;
		if (!la_gpr_next(&a, 1000)) {
			hakios_say("liuqin-mic: selftest timeout at period %u\n", back);
			break;
		}
		if (a.opcode == AR_OP_READ_DONE) {
			la_mic_handle_read_done(&a);
			uint64_t base = la.dsp_addr + MIC_CAP_OFFSET;
			uint32_t slot = (a.address >= base) ? (uint32_t)(((a.address - base) / MIC_CAP_BYTES) % MIC_CAP_SLOTS) : 0;
			const int16_t *p = (const int16_t *)(la.dma_va + MIC_CAP_OFFSET + (size_t)slot * MIC_CAP_BYTES);
			uint32_t cnt = (a.data_bytes ? a.data_bytes : MIC_CAP_BYTES) / 2u;
			if (cnt > MIC_CAP_FRAMES) cnt = MIC_CAP_FRAMES;
			for (uint32_t i = 0; i < cnt; i++) {
				uint32_t v = p[i] < 0 ? (uint32_t)-(int32_t)p[i] : (uint32_t)p[i];
				sum += v; total_samples++;
				if (v > peak) peak = v;
				if (v) nonzero++;
			}
			back++;
		}
	}
	la_mic_stop_capture();
	hakios_say("liuqin-mic: selftest periods=%u/50 peak=%u mean=%llu nonzero=%u\n",
	    back, peak, total_samples ? (sum / total_samples) : 0ULL, nonzero);

	if (back < 10) {
		lm.ready = false;
		return false;
	}

	/* Register /dev/hakios-mic for Darwin HakiosAudio.driver */
	int major = cdevsw_add(-1, &liuqin_mic_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-mic") == NULL) {
		hakios_say("liuqin-mic: failed to create /dev/hakios-mic\n");
		return false;
	}
	hakios_say("liuqin-mic: THE MICROPHONE IS DARWIN'S (/dev/hakios-mic, WCD938x AMIC3 -> AudioReach)\n");
	return true;
}

#endif /* HAKIOS_LIUQIN_MIC_H */
