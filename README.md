# NoLoRa-2.4

Receive-only modemless 2.4 GHz **SX1280 LoRa & ExpressLRS** Chirp Spread Spectrum (CSS) demodulator running on a bare **ESP32-S3** Wi-Fi radio — no SX1280 chip required.

## Architecture

- **`main/lora24/lora24_tables.{h,c}`**: Pure-C11 tables, Gray mapping, diagonal interleaver, Hamming (4/5..4/8) encoder/decoder, 255-byte whitening sequence, LoRa header checksum, LoRa CRC-16 CCITT, ExpressLRS 14-bit CRC (`poly=0x2E57`, OTA4 8-byte layout), and ISM 2.4 GHz channel grid (`2400.4..2479.4 MHz`, 80 channels).
- **`main/lora24/lora24_phy.{h,c}`**: Zero-dependency, zero-heap, zero-`.bss` CSS receiver operating directly on packed 10-bit `esp_sdr` IQ words (`I` in bits 19:10, `Q` in bits 9:0):
  - Hann-windowed sinc LPF rational downconverter (`16 MS/s -> BW`, exact ratios `128/13`, `256/13`, `512/13`, `1024/13`) with continuous digital IF mixing.
  - 2-phase half-symbol preamble search with modulo-`N` symbol-boundary alignment (`aligned_end`) before SFD search to avoid `±N/2` wraparound.
  - Stage 2 4× zero-padded joint upchirp+downchirp CFO/STO refinement.
  - Max-log-MAP soft-decision Gray demapping, diagonal deinterleaving, and ML Hamming decoding (for both explicit headers and payload blocks).
  - Multi-segment span wrapper (`LORA24_MAX_SEGS = 6`) for gapless 3-bank 46,080-sample (`2.88 ms`) captures from `esp_sdr_rx_capture_span_at`.
  - Strictly receive-only on target (`-DLORA24_RX_ONLY=1` compiles out the host synthesizer; post-build `no_tx.cmake` verifies zero `esp_sdr_dac_*` / `esp_sdr_tx_*` symbols).
- **`main/app_main.c`**: Standalone ESP-IDF v6.1.1 USB-Serial-JTAG CLI scanner (`help`, `status`, `scan [elrs|lora|all]`, `dwell <mhz> <if_khz> <bw_khz> <sf> [secs]`, `gain <auto|idx>`, `corr <ppb>`). Sweeps 10 center frequencies (`2404..2476 MHz`) with 8 digital IF offsets (`-3600..+3400 kHz`) to cover all 80 ISM2G4 channels.

## Host Tests

```bash
cc -std=c11 -O2 -Wall -Wextra -Werror -Imain/lora24 \
  main/lora24/lora24_tables.c main/lora24/lora24_phy.c tests/lora24_test.c \
  -lm -o /tmp/lora24_test && /tmp/lora24_test
```

Verifies:
1. Golden CRC-16 CCITT, ELRS CRC-14, whitening, and ISM2G4 grid vectors.
2. Hamming FEC (4/5..4/8) clean and single-bit error handling.
3. Gray + diagonal interleaver round-trip across SF5..SF8 × CR 4/5..4/8.
4. End-to-end RF synthesis & demodulation across 7 cases (down to `-6 dB` SNR and `+400 kHz` digital IF offset).
5. Fault injection (wrong sync word, SF, BW, ELRS CRC mismatch, zero/noise input).

## ESP-IDF Build

```bash
source "$IDF_PATH/export.sh"
idf.py set-target esp32s3
idf.py build
```

Tested with ESP-IDF v6.1.1. Post-build `no_tx.cmake` enforces a TX-free binary.

## Attribution & License

- `components/esp_sdr/`, `components/sdr_os/`, and `third_party/esp-sdr/` are vendored from `NoModem` / `ESPARGOS/esp-sdr` (GPL-3.0-or-later).
- Whitening sequence, Gray map, Hamming LUTs, header checksum, and LoRa CRC-16 match `tapparelj/gr-lora_sdr`.
- ELRS 14-bit CRC and ISM2G4 channel grid match `ExpressLRS/ExpressLRS` (`3.x`).
- `NoLoRa-2.4` receiver & app code: **AGPL-3.0-or-later**.
