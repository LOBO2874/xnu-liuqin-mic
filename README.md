# xnu-liuqin-mic

Xiaomi Pad 6 Pro (`liuqin`, Qualcomm SM8475 / Snapdragon 8+ Gen 1) native WCD938x SoundWire + AudioReach microphone and audio driver for **XNU (macOS / iPadOS / Darwin)**, ported based on **HakiOS**.

小米平板 6 Pro（`liuqin`，骁龙 8+ Gen 1 / SM8475）在 **XNU（macOS / iPadOS / Darwin 通用）** 下的原生 WCD938x SoundWire + AudioReach 麦克风与音频驱动（基于 **HakiOS** 移植）。

---

## Hardware Support / 硬件支持

| Component / 组件 | Hardware / 硬件 | Status / 状态 |
| :--- | :--- | :--- |
| Audio Codec / 音频编解码器 | Qualcomm WCD938x (`AMIC3 -> ADC2`, reset GPIO 43) | 48 kHz mono 16-bit signed PCM capture |
| SoundWire Bus / SoundWire 总线 | LPASS TX SoundWire (`swr2 @ 0x033b0000`), TX Macro (`0x03220000`), VA Macro (`0x033f0000`), LPASS TLMM (`0x03440000`) | Device enumeration, register R/W, TX port bring-up |
| Power & Clocks / 电源与时钟 | RPMh (`smpb10` / `bobc1`) + ADSP PRM (`AR_PRM_IID`, `AR_CLK_TX_CORE_MCLK`, `AR_CLK_VA_CORE_MCLK`, `AR_HW_MACRO`, `AR_HW_DCODEC`) | Automatic power rail voting & LPASS clock setup |
| ADSP AudioReach / 音频 DSP 图 | `AR_SG_MIC` (`0x4007`) + `AR_SG_CAPTURE` (`0x4003`), `CODEC_DMA_TX_3` over GPR/GLINK | 4-slot 10 ms DMA capture ring (480 frames/slot) |
| Device & HAL / 设备与音频框架 | `/dev/hakios-mic` (`O_RDONLY \| O_NONBLOCK`) + `HakiosAudio.driver` CoreAudio HAL plugin | Native CoreAudio / `AVAudioRecorder` capture |
| Companion Speakers / 伴随扬声器通路 | 4× Cirrus Logic CS35L41 + AudioReach playback (`AR_SG_PLAY` / `AR_SG_SPEAKER` / `AR_SG_TDM`) | Shared ADSP / GPR / SMMU audio subsystem |

---

## Repository Structure / 目录结构

- `kernel/bsd/dev/board/`
  - `liuqin_mic.h` — WCD938x + SoundWire (`swr2 @ 0x033b0000`) + RPMh (`smpb10`/`bobc1`) + PRM + AudioReach (`AR_SG_MIC`/`AR_SG_CAPTURE`, `CODEC_DMA_TX_3`) microphone capture driver & `/dev/hakios-mic` character device
  - `liuqin_audio.c` — Top-level `liuqin` audio subsystem entry (`hakios_liuqin_audio_init`), ADSP GPR bring-up, DMA buffer management, speaker + mic coordination
  - `liuqin_audioreach.c` / `liuqin_audioreach.h` — AudioReach APM & PRM GPR packet builders and response parser (`AR_SG_MIC`, `AR_SG_CAPTURE`, `AR_SG_PLAY`, `AR_SG_SPEAKER`, `AR_SG_TDM`)
  - `liuqin_gpr.c` / `liuqin_gpr.h` — Qualcomm Generic Packet Router (GPR) header encoder/decoder over GLINK
  - `liuqin_cs35l41.c` / `liuqin_cs35l41.h` — Cirrus Logic CS35L41 smart amplifier I2C setup (companion speaker path)
  - `liuqin_smmu_bypass.h` — LPASS/AudioReach SMMU bypass helpers
- `userspace/audio/`
  - `audio_plugin.c` / `audio_plugin.plist` — `HakiosAudio.driver` CoreAudio `AudioServerPlugIn` bridging `/dev/hakios-mic` (`Codec` input) and `/dev/hakios-audio` (`Speaker` output) into `mediaserverd`
  - `record_test.c` / `record_test.entitlements` — End-to-end `AVAudioSession` / `AVAudioRecorder` microphone capture verification tool

---

## Usage / 使用说明

### 1. Kernel & Userspace Integration
1. Drop `kernel/bsd/dev/board/*` into your HakiOS XNU `bsd/dev/board/` tree, ensure `hakios_liuqin_audio_init()` is called during board driver init (`drivers.c`), and rebuild the kernel.
2. Build `HakiosAudio.driver` from `userspace/audio/audio_plugin.c` + `audio_plugin.plist` and install it under `/System/Library/Audio/Plug-Ins/HAL/HakiosAudio.driver/`.
3. Optionally build `record_test` from `userspace/audio/record_test.c` (signed with `record_test.entitlements`) to verify live recording through CoreAudio.

### 2. Boot Arguments
Append the following to your `boot-args`:
```text
adsp=1 liuqin_audio=1 liuqin_mic=1
```

---

### Microphone noise suppression / 麦克风降噪

Build the HAL with `mic_ns.h` next to `audio_plugin.c`. The filter processes
48 kHz signed 16-bit mono samples before channel duplication. It estimates
noise per frequency bin and smooths gain changes across time and frequency.
A 512-sample window and 256-sample hop add 10.67 ms of input latency.
The speaker path and hardware gain are unchanged.

降噪对使用该 HAL 的新录音生效。真机使用五路输入配置测试，用户确认底噪减小、
人声自然。仓库保留原有通道配置。可录制一段包含安静停顿和正常说话的短片，
用相同播放音量对比底噪、清晰度和音画同步。

Run the host regression from the repository root. It checks synthetic
noise, tone retention, silence after reset and irregular callback sizes.

```sh
cc -std=c11 -O2 -Wall -Wextra -Werror tests/test_ns.c -lm -o /tmp/liuqin-test-ns
/tmp/liuqin-test-ns
```

## Disclaimer / 免责声明

This repository contains **only** clean-room / open-source driver code and tooling. No Apple or Qualcomm proprietary firmware, binaries, or device trees are included.
