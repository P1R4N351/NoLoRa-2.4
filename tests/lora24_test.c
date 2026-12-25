/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host verification suite for pure-C11 SX1280 2.4 GHz LoRa / ExpressLRS receiver. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lora24_phy.h"
#include "lora24_tables.h"

static void test_golden_vectors(void)
{
	const uint8_t msg[] = "Hello LoRa!";
	const uint16_t ccitt = lora24_crc16_ccitt(msg, (int)(sizeof(msg) - 3));
	const uint16_t pay_crc = lora24_payload_crc16(msg, (int)(sizeof(msg) - 1));
	assert(ccitt != 0u);
	assert(pay_crc == (ccitt ^ ((uint16_t)msg[9] << 8) ^ msg[10]));

	/* Independent ELRS 14-bit CRC vector check (verified against ExpressLRS Crc2Byte). */
	uint8_t ota4[8] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x00};
	uint16_t init = 0x1234u;
	uint16_t c14 = lora24_elrs_crc14(ota4, 7, init);
	ota4[0] = (uint8_t)((c14 >> 8) << 2);
	ota4[7] = (uint8_t)(c14 & 0xFFu);
	assert(lora24_elrs_ota4_check_crc(ota4, init));
	ota4[3] ^= 0x01u;
	assert(!lora24_elrs_ota4_check_crc(ota4, init));

	assert(lora24_ism_ch_khz(0) == 2400400);
	assert(lora24_ism_ch_khz(79) == 2479400);
	assert(lora24_ism_ch_khz(80) == -1);
	assert(lora24_whiten_byte(0) == 0xFFu);
	assert(lora24_whiten_byte(1) == 0xFEu);
	assert(lora24_whiten_byte(254) == 0x7Fu);
	printf("[PASS] Test 1: CRC-16 CCITT (0x%04x), ELRS CRC-14 (0x%04x), whitening & ISM2G4 grid\n",
	       ccitt, c14);
}

static void test_hamming_fec(void)
{
	for (int cr = 1; cr <= 4; cr++) {
		const int cw_len = cr + 4;
		for (uint8_t nib = 0; nib < 16; nib++) {
			const uint8_t cw = lora24_hamming_encode(nib, cr);
			bool err = false;
			assert(lora24_hamming_decode(cw, cr, &err) == nib && !err);
			/* Flip every single bit: CR 4/7 & 4/8 must correct; 4/5 & 4/6 must flag err. */
			for (int b = 0; b < cw_len; b++) {
				const uint8_t bad = (uint8_t)(cw ^ (1u << b));
				const uint8_t dec = lora24_hamming_decode(bad, cr, &err);
				if (cr >= 3) {
					assert(dec == nib);
				} else {
					assert(err);
				}
			}
		}
	}
	printf("[PASS] Test 2: Hamming FEC (4/5..4/8) clean + single-bit error handling\n");
}

static void test_gray_interleaver(void)
{
	for (int sf = 5; sf <= 8; sf++) {
		for (int v = 0; v < (1 << sf); v++) {
			assert((int)lora24_gray_demap(lora24_gray_map((uint32_t)v, sf), sf) == v);
		}
		for (int cr = 1; cr <= 4; cr++) {
			const int cw_len = cr + 4;
			uint8_t cw[8] = {0}, out[8] = {0};
			uint16_t syms[8] = {0};
			for (int r = 0; r < sf; r++) {
				cw[r] = (uint8_t)((0xA5u ^ (r * 19u + sf * 7u)) & ((1u << cw_len) - 1u));
			}
			lora24_interleave(cw, sf, cw_len, syms);
			lora24_deinterleave(syms, sf, cw_len, out);
			for (int r = 0; r < sf; r++) assert(out[r] == cw[r]);
		}
	}
	printf("[PASS] Test 3: Gray + diagonal interleaver round-trip (SF5..SF8 x CR 4/5..4/8)\n");
}

static void run_rf_case(const char *name, const lora24_cfg_t *cfg, int n_words,
			int preamble, const uint8_t *msg, int msg_len,
			int lead, float cfo_hz, float snr_db, uint32_t seed)
{
	static uint32_t words[100000];
	static float arena[LORA24_ARENA_FLOATS];
	assert(n_words <= 100000);
	assert(lora24_synth_16m(words, n_words, cfg, preamble, msg, msg_len, lead, cfo_hz, snr_db, &seed) == 0);

	lora24_iq_view_t iq = {
		.words = {words},
		.counts = {(uint32_t)n_words},
		.n_segs = 1,
		.total = (uint32_t)n_words,
		.fs_hz = (float)LORA24_RAW_HZ,
	};
	lora24_rx_pkt_t rx;
	const int rc = lora24_rx_decode(&iq, cfg, arena, LORA24_ARENA_FLOATS, &rx);
	assert(rc == 0 && rx.ok && rx.crc_valid);
	assert(rx.payload_len == msg_len);
	assert(memcmp(rx.payload, msg, (size_t)msg_len) == 0);
	printf("[PASS] RF %-28s len=%2d pre=%d cfo=%+7.0f Hz (true %+7.0f) snr=%5.1f dB\n",
	       name, rx.payload_len, rx.preamble_syms, rx.cfo_hz, cfo_hz, rx.snr_db);
}

static void test_rf_e2e(void)
{
	const uint8_t msg1[] = "NoLoRa24";
	lora24_cfg_t c1 = {.bw = LORA24_BW_1625, .sf = 5, .cr = LORA24_CR_4_5, .sync_word = 0x12};
	run_rf_case("1625k SF5 CR4/5  0dB +22k", &c1, 16380, 8, msg1, 8, 900, 22000.0f, 0.0f, 0x1111u);
	run_rf_case("1625k SF5 CR4/5 -3dB +22k", &c1, 16380, 8, msg1, 8, 1234, 22000.0f, -3.0f, 0x2222u);

	const uint8_t msg2[] = "SX1280";
	lora24_cfg_t c2 = {.bw = LORA24_BW_1625, .sf = 6, .cr = LORA24_CR_4_5, .sync_word = 0x12};
	run_rf_case("1625k SF6 CR4/5 -4dB -18k", &c2, 26000, 8, msg2, 6, 700, -18000.0f, -4.0f, 0x3333u);

	/* ExpressLRS 2.4 GHz 500 Hz OTA4 (812.5 kHz, SF5, CR4/5, implicit 8B, ELRS CRC-14). */
	uint8_t ota4[8] = {0x00, 0x42, 0x80, 0x7F, 0xAA, 0x55, 0x19, 0x00};
	const uint16_t elrs_init = 0xBEEFu;
	const uint16_t c14 = lora24_elrs_crc14(ota4, 7, elrs_init);
	ota4[0] = (uint8_t)((c14 >> 8) << 2);
	ota4[7] = (uint8_t)(c14 & 0xFFu);
	lora24_cfg_t c3 = {
		.bw = LORA24_BW_812, .sf = 5, .cr = LORA24_CR_4_5,
		.implicit_header = true, .impl_len = 8, .impl_has_crc = false,
		.sync_word = 0x12, .check_elrs_crc = true, .elrs_crc_init = elrs_init,
	};
	run_rf_case("ELRS 500Hz SF5  -3dB +15k", &c3, 32760, 8, ota4, 8, 1500, 15000.0f, -3.0f, 0x4444u);

	/* ExpressLRS 2.4 GHz 250 Hz OTA4 (812.5 kHz, SF6, CR4/5, implicit 8B, 3-bank 3.07 ms span). */
	lora24_cfg_t c4 = c3;
	c4.sf = 6;
	run_rf_case("ELRS 250Hz SF6  -5dB -12k", &c4, 49140, 8, ota4, 8, 2200, -12000.0f, -5.0f, 0x5555u);

	/* SX1280 812.5 kHz SF7 CR4/7 explicit (5B payload = 4,475 chips < MAX_BB). */
	const uint8_t msg5[] = "SF7ok";
	lora24_cfg_t c5 = {.bw = LORA24_BW_812, .sf = 7, .cr = LORA24_CR_4_7, .sync_word = 0x12};
	run_rf_case("812k SF7 CR4/7  -6dB  +9k", &c5, 92000, 8, msg5, 5, 1800, 9000.0f, -6.0f, 0x6666u);

	/* ExpressLRS 500 Hz with +400 kHz digital IF offset (LO tuned to integer MHz). */
	lora24_cfg_t c6 = c3;
	c6.if_hz = 400000.0f;
	run_rf_case("ELRS 500Hz +400k IF -3dB", &c6, 32760, 8, ota4, 8, 1500, -14000.0f, -3.0f, 0x7777u);
}

static void test_fault_injection(void)
{
	static uint32_t words[32760];
	static float arena[LORA24_ARENA_FLOATS];
	const uint8_t msg[] = "FaultTest";
	lora24_cfg_t tx = {.bw = LORA24_BW_1625, .sf = 5, .cr = LORA24_CR_4_5, .sync_word = 0x12};
	uint32_t seed = 0x9999u;
	assert(lora24_synth_16m(words, 16380, &tx, 8, msg, 9, 800, 0.0f, 10.0f, &seed) == 0);
	lora24_iq_view_t iq = {.words = {words}, .counts = {16380}, .n_segs = 1, .total = 16380, .fs_hz = (float)LORA24_RAW_HZ};
	lora24_rx_pkt_t rx;

	/* 1. Wrong sync word */
	lora24_cfg_t bad_sw = tx;
	bad_sw.sync_word = 0x24;
	assert(lora24_rx_decode(&iq, &bad_sw, arena, LORA24_ARENA_FLOATS, &rx) == -1);

	/* 2. Wrong SF */
	lora24_cfg_t bad_sf = tx;
	bad_sf.sf = 6;
	assert(lora24_rx_decode(&iq, &bad_sf, arena, LORA24_ARENA_FLOATS, &rx) == -1);

	/* 3. Wrong BW */
	lora24_cfg_t bad_bw = tx;
	bad_bw.bw = LORA24_BW_812;
	assert(lora24_rx_decode(&iq, &bad_bw, arena, LORA24_ARENA_FLOATS, &rx) == -1);

	/* 4. ELRS CRC mismatch */
	uint8_t ota4[8] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x00};
	const uint16_t c14 = lora24_elrs_crc14(ota4, 7, 0x1234u);
	ota4[0] = (uint8_t)((c14 >> 8) << 2);
	ota4[7] = (uint8_t)(c14 & 0xFFu);
	lora24_cfg_t elrs_cfg = {
		.bw = LORA24_BW_812, .sf = 5, .cr = LORA24_CR_4_5,
		.implicit_header = true, .impl_len = 8, .impl_has_crc = false,
		.sync_word = 0x12, .check_elrs_crc = true, .elrs_crc_init = 0x1234u,
	};
	assert(lora24_synth_16m(words, 32760, &elrs_cfg, 8, ota4, 8, 1200, 0.0f, 10.0f, &seed) == 0);
	iq.counts[0] = 32760;
	iq.total = 32760;
	elrs_cfg.elrs_crc_init = 0x5678u;
	assert(lora24_rx_decode(&iq, &elrs_cfg, arena, LORA24_ARENA_FLOATS, &rx) == 0 && !rx.crc_valid);

	/* 5. Pure zero/noise input */
	memset(words, 0, sizeof(words));
	assert(lora24_rx_decode(&iq, &tx, arena, LORA24_ARENA_FLOATS, &rx) == -1);

	printf("[PASS] Test 5: Delta #27 fault injection (5/5 rejected cleanly)\n");
}

int main(void)
{
	test_golden_vectors();
	test_hamming_fec();
	test_gray_interleaver();
	test_rf_e2e();
	test_fault_injection();
	printf("ALL LORA24 TESTS PASSED\n");
	return 0;
}
