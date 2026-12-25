/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoLoRa-2.4 standalone ESP-IDF receive-only SX1280 / ExpressLRS scanner.
 * Uses bare ESP32-S3 Wi-Fi radio via esp_sdr in RX-only mode (no SX1280 chip). */
#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_sdr/esp_sdr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lora24_phy.h"
#include "lora24_tables.h"

#define NL24_CMD_MAX 96
#define NL24_SWEEP_COUNT 10
#define NL24_IF_COUNT 8
#define NL24_MAX_DWELL_S 300

typedef enum {
	SCAN_MODE_ELRS = 0,
	SCAN_MODE_LORA = 1,
	SCAN_MODE_ALL = 2,
} scan_mode_t;

static float *g_arena;
static const char *g_arena_loc = "none";
static uint32_t g_captures;
static uint32_t g_packets;

static const uint32_t g_center_mhz[NL24_SWEEP_COUNT] = {
	2404u, 2412u, 2420u, 2428u, 2436u,
	2444u, 2452u, 2460u, 2468u, 2476u,
};

static const int32_t g_if_khz[NL24_IF_COUNT] = {
	-3600, -2600, -1600, -600, 400, 1400, 2400, 3400,
};

static bool alloc_arena(void)
{
	const size_t bytes = (size_t)LORA24_ARENA_FLOATS * sizeof(float);
	g_arena = (float *)heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	if (g_arena) {
		g_arena_loc = "INTERNAL";
		return true;
	}
	g_arena = (float *)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (g_arena) {
		g_arena_loc = "PSRAM";
		return true;
	}
	return false;
}

static bool wrap_span(const struct esp_sdr_rx_span *span, lora24_iq_view_t *view)
{
	if (!span || !view || span->segs == 0u || span->segs > LORA24_MAX_SEGS) {
		return false;
	}
	memset(view, 0, sizeof(*view));
	for (unsigned int i = 0; i < span->segs; i++) {
		view->words[i] = span->seg[i].words;
		view->counts[i] = span->seg[i].count;
	}
	view->n_segs = span->segs;
	view->total = span->count;
	view->fs_hz = (float)LORA24_RAW_HZ;
	return true;
}

static void print_packet(uint32_t lo_mhz, int32_t if_khz, int bw_hz, const lora24_rx_pkt_t *rx)
{
	const float freq_mhz = (float)lo_mhz + (float)if_khz * 0.001f;
	printf("[PKT] f=%.1f MHz bw=%d sf=%d cr=4/%d sw=0x%02x cfo=%+.0f snr=%.1f crc=%s len=%d hex=",
	       freq_mhz, bw_hz, rx->sf, rx->cr + 4, rx->sync_word,
	       rx->cfo_hz, rx->snr_db, rx->crc_valid ? "OK" : "BAD", rx->payload_len);
	const int show = (rx->payload_len < 32) ? rx->payload_len : 32;
	for (int i = 0; i < show; i++) {
		printf("%02x", rx->payload[i]);
	}
	putchar('\n');
	g_packets++;
}

static int probe_cfg(const lora24_iq_view_t *view, uint32_t lo_mhz, int32_t if_khz,
		     const lora24_cfg_t *cfg)
{
	lora24_rx_pkt_t rx;
	if (lora24_rx_decode(view, cfg, g_arena, LORA24_ARENA_FLOATS, &rx) == 0 && rx.ok) {
		print_packet(lo_mhz, if_khz, (int)cfg->bw, &rx);
		return 1;
	}
	return 0;
}

static int probe_channel(const lora24_iq_view_t *view, uint32_t lo_mhz, int32_t if_khz,
			 scan_mode_t mode)
{
	int hits = 0;
	if (mode == SCAN_MODE_ELRS || mode == SCAN_MODE_ALL) {
		lora24_cfg_t elrs500 = {
			.bw = LORA24_BW_812, .sf = 5, .cr = LORA24_CR_4_5,
			.implicit_header = true, .impl_len = 8, .impl_has_crc = false,
			.sync_word = 0x00, .if_hz = (float)if_khz * 1000.0f,
		};
		hits += probe_cfg(view, lo_mhz, if_khz, &elrs500);
		lora24_cfg_t elrs250 = elrs500;
		elrs250.sf = 6;
		hits += probe_cfg(view, lo_mhz, if_khz, &elrs250);
	}
	if (mode == SCAN_MODE_LORA || mode == SCAN_MODE_ALL) {
		lora24_cfg_t l1625 = {
			.bw = LORA24_BW_1625, .sf = 5, .cr = LORA24_CR_4_5,
			.sync_word = 0x00, .if_hz = (float)if_khz * 1000.0f,
		};
		hits += probe_cfg(view, lo_mhz, if_khz, &l1625);
		l1625.sf = 6;
		hits += probe_cfg(view, lo_mhz, if_khz, &l1625);
		lora24_cfg_t l812 = {
			.bw = LORA24_BW_812, .sf = 7, .cr = LORA24_CR_4_5,
			.sync_word = 0x00, .if_hz = (float)if_khz * 1000.0f,
		};
		hits += probe_cfg(view, lo_mhz, if_khz, &l812);
	}
	return hits;
}

static void cmd_scan(const char *arg)
{
	scan_mode_t mode = SCAN_MODE_ELRS;
	if (arg && strcmp(arg, "lora") == 0) {
		mode = SCAN_MODE_LORA;
	} else if (arg && strcmp(arg, "all") == 0) {
		mode = SCAN_MODE_ALL;
	}
	printf("[SCAN] mode=%s centers=%d if_offsets=%d (2400.4..2479.4 MHz)\n",
	       (mode == SCAN_MODE_ELRS) ? "elrs" : (mode == SCAN_MODE_LORA) ? "lora" : "all",
	       NL24_SWEEP_COUNT, NL24_IF_COUNT);

	int total_hits = 0;
	const int64_t t_start = esp_timer_get_time();
	for (int c = 0; c < NL24_SWEEP_COUNT; c++) {
		const uint32_t mhz = g_center_mhz[c];
		const int trc = esp_sdr_set_freq(mhz);
		if (trc != 0 && trc != -ERANGE) {
			printf("[SCAN] tune %" PRIu32 " MHz failed: %d\n", mhz, trc);
			continue;
		}
		struct esp_sdr_rx_span span;
		const int crc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX,
							   0, 0, NULL, NULL, &span);
		if (crc != 0) {
			printf("[SCAN] capture %" PRIu32 " MHz failed: %d\n", mhz, crc);
			vTaskDelay(1);
			continue;
		}
		g_captures++;
		lora24_iq_view_t view;
		if (wrap_span(&span, &view)) {
			for (int k = 0; k < NL24_IF_COUNT; k++) {
				total_hits += probe_channel(&view, mhz, g_if_khz[k], mode);
			}
		}
		vTaskDelay(1);
	}
	const int64_t elapsed_ms = (esp_timer_get_time() - t_start) / 1000;
	printf("[SCAN] Done: %d center(s), %d hit(s), %" PRId64 " ms\n",
	       NL24_SWEEP_COUNT, total_hits, elapsed_ms);
}

static lora24_bw_t parse_bw(int bw_khz)
{
	if (bw_khz <= 250) return LORA24_BW_203;
	if (bw_khz <= 500) return LORA24_BW_406;
	if (bw_khz <= 1000) return LORA24_BW_812;
	return LORA24_BW_1625;
}

static void cmd_dwell(const char *args)
{
	uint32_t mhz = 0;
	int32_t if_khz = 0;
	int bw_khz = 812, sf = 5, secs = 5;
	if (!args || sscanf(args, "%" PRIu32 " %" PRId32 " %d %d %d",
			    &mhz, &if_khz, &bw_khz, &sf, &secs) < 4) {
		printf("usage: dwell <mhz> <if_khz> <bw_khz> <sf> [secs]\n");
		return;
	}
	if (sf < 5 || sf > 8 || secs < 1 || secs > NL24_MAX_DWELL_S) {
		printf("[DWELL] invalid params (sf=5..8, secs=1..%d)\n", NL24_MAX_DWELL_S);
		return;
	}
	if (esp_sdr_set_freq(mhz) != 0) {
		printf("[DWELL] tune %" PRIu32 " MHz failed\n", mhz);
		return;
	}
	const lora24_cfg_t cfg = {
		.bw = parse_bw(bw_khz), .sf = sf, .cr = LORA24_CR_4_5,
		.sync_word = 0x00, .if_hz = (float)if_khz * 1000.0f,
	};
	const int64_t deadline = esp_timer_get_time() + (int64_t)secs * 1000000LL;
	int hits = 0;
	uint32_t caps = 0;
	for (uint32_t iter = 0; iter < 10000u && esp_timer_get_time() < deadline; iter++) {
		struct esp_sdr_rx_span span;
		if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX,
					       0, 0, NULL, NULL, &span) == 0) {
			g_captures++;
			caps++;
			lora24_iq_view_t view;
			if (wrap_span(&span, &view)) {
				hits += probe_cfg(&view, mhz, if_khz, &cfg);
			}
		}
		vTaskDelay(1);
	}
	printf("[DWELL] Done: %" PRIu32 " capture(s), %d hit(s)\n", caps, hits);
}

static void cmd_status(void)
{
	printf("[STATUS] ready=%d freq=%" PRIu32 " MHz corr=%" PRId32 " ppb arena=%s(%u B) caps=%" PRIu32 " pkts=%" PRIu32 "\n",
	       esp_sdr_ready ? 1 : 0, esp_sdr_get_freq(), esp_sdr_get_freq_corr_ppb(),
	       g_arena_loc, (unsigned)(LORA24_ARENA_FLOATS * sizeof(float)), g_captures, g_packets);
}

static void dispatch_cmd(char *line)
{
	char *arg = strchr(line, ' ');
	if (arg) {
		*arg++ = '\0';
		while (*arg == ' ') arg++;
	}
	if (line[0] == '\0' || strcmp(line, "help") == 0) {
		printf("Commands: help | status | scan [elrs|lora|all] | dwell <mhz> <if_khz> <bw_khz> <sf> [secs] | gain <auto|idx> | corr <ppb>\n");
	} else if (strcmp(line, "status") == 0) {
		cmd_status();
	} else if (strcmp(line, "scan") == 0) {
		cmd_scan(arg);
	} else if (strcmp(line, "dwell") == 0) {
		cmd_dwell(arg);
	} else if (strcmp(line, "gain") == 0 && arg) {
		const int idx = (strcmp(arg, "auto") == 0) ? ESP_SDR_RX_GAIN_AUTO : atoi(arg);
		printf("[GAIN] rc=%d\n", esp_sdr_rx_set_gain(idx));
	} else if (strcmp(line, "corr") == 0 && arg) {
		printf("[CORR] rc=%d ppb=%" PRId32 "\n",
		       esp_sdr_set_freq_corr_ppb((int32_t)strtol(arg, NULL, 10)),
		       esp_sdr_get_freq_corr_ppb());
	} else {
		printf("[ERR] unknown command: %s\n", line);
	}
}

static void read_line(char *buf, size_t max_len)
{
	size_t pos = 0;
	while (pos + 1u < max_len) {
		const int ch = getchar();
		if (ch == EOF) {
			vTaskDelay(pdMS_TO_TICKS(10));
			continue;
		}
		if (ch == '\r' || ch == '\n') {
			if (pos > 0u) {
				putchar('\n');
				break;
			}
			continue;
		}
		if (ch == 0x08 || ch == 0x7f) {
			if (pos > 0u) pos--;
			continue;
		}
		buf[pos++] = (char)ch;
		putchar(ch);
		(void)fflush(stdout);
	}
	buf[pos] = '\0';
}

void app_main(void)
{
	printf("\nNoLoRa-2.4 (RX-only bare ESP32-S3 SX1280/ELRS CSS scanner)\n");
	if (!alloc_arena()) {
		printf("[ERR] arena allocation failed\n");
		return;
	}
	const int irc = esp_sdr_init();
	if (irc != 0) {
		printf("[ERR] esp_sdr_init failed: %d\n", irc);
		return;
	}
	(void)esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
	(void)esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);
	cmd_status();
	char line[NL24_CMD_MAX];
	for (uint32_t cmd_seq = 0; cmd_seq < UINT32_MAX; cmd_seq++) {
		printf("> ");
		(void)fflush(stdout);
		read_line(line, sizeof(line));
		dispatch_cmd(line);
	}
}
