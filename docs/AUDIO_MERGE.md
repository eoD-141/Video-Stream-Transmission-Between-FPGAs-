# Merging live audio into the video link

Audio part: Yusuf. Video part and the shared `top.v`: Ayad.
Audio repository: https://github.com/YusufAlghoneimy/FPGA-Real-Time-Audio-Video-Setup

This document is for Ayad, and for any AI assistant helping him. It says
what the audio part is, what this pull request adds, what is left to do on
the video side, and the rules for doing it without breaking either part.

## 1. The goal

Board A sends live video and live microphone audio. Board B shows the video
on VGA and plays the audio on a PCM5102A DAC. Both travel on the existing
six-wire link as UDP traffic, with the same MAC and IP addresses:
**UDP port 5000 is video, UDP port 5001 is audio.**

An audio packet is a normal 294-byte frame of this design, so every size,
length and checksum check stays as it is:

| Field | Video line | Audio packet |
|---|---|---|
| UDP source and destination port | 5000 | **5001** |
| frame_id (2 bytes) | frame number | audio sequence number (16 bits, wraps) |
| line_num (2 bytes) | 0 to 119 | 0 |
| timestamp (4 bytes) | send time | send time |
| 240 data bytes | 160 pixels of 12 bits | 80 samples of 24 bits, as 160 halves of 12 bits |

Sample k is half 2k = `sample[23:12]`, then half 2k+1 = `sample[11:0]`.
`udp_ip_tx`'s existing pixel packing then puts each sample on the wire MSB
first, and `udp_ip_rx`'s existing unpacking gives the halves back unchanged.
No packing code changes.

Rates: one audio packet every 1.64 ms, 25 us on the wire. A video line goes
out every 278 us (`LINE_PERIOD_CLKS`), so audio always fits between two
lines. Link load goes from about 9.0% to about 10.6%.

## 2. What this pull request adds

It only adds files; no existing file is changed, so all 30 checks of
`scripts/run_all_tests.sh` are unaffected.

| Path | What it is |
|---|---|
| `rtl/audio/audio_tx.v` | Board A audio block: mic, I2S, 256-sample FIFO, packet source |
| `rtl/audio/audio_rx.v` | Board B audio block: packet sink with loss concealment, 1024-sample jitter buffer, playback with drift control, DAC |
| `rtl/audio/*.v` (the other 8) | the modules those two use |
| `tb/audio/tb_audio_pkt_source.v` | 40 packets through the packet source: order, half split, sequence, slow reader |
| `tb/audio/tb_audio_pkt_sink.v` | packet sink: in order, 1/2/5 missing, broken packet, wrap, sender reset, overflow |
| `tb/audio/tb_audio_link.v` | **audio through this repository's real link** (`udp_ip_tx`, `mac_tx`, `mii_tx`, wires, `mii_rx`, `mac_rx`, `udp_ip_rx`) with a video line every 278 us and the two boards 100 ppm apart |
| `docs/AUDIO_MERGE.md` | this file |

The `rtl/audio` files are copies from the audio repository. **Do not edit
them here.** If an audio file needs a change, ask Yusuf (or change it in his
repository first) and copy it again, so the two never drift apart.

All four tests pass from this repository today, against `main` at 244eb8a:

```
PASS: audio_pkt_source, 40 packets, 3200 samples in order, split and sequence correct
PASS: audio_pkt_sink, in order, 1/2/5 missing, broken, wrap, reset, overflow
PASS: audio over the Ethernet/UDP link, scenario 0     (183 packets, every sample bit exact)
PASS: audio over the Ethernet/UDP link, scenario 1     (3 audio + 13 video frames corrupted; 3 lost packets concealed, no break)
```

Commands (Icarus Verilog, from the repository root):

```bash
iverilog -g2005 -o s.vvp tb/audio/tb_audio_pkt_source.v rtl/audio/sync_fifo.v rtl/audio/audio_pkt_source.v && vvp -n s.vvp
iverilog -g2005 -o k.vvp tb/audio/tb_audio_pkt_sink.v rtl/audio/audio_pkt_sink.v && vvp -n k.vvp
R=rtl; for s in 0 1; do
  iverilog -g2005 -DSIMULATION -I rtl -o l$s.vvp -Ptb_audio_link.SCENARIO=$s tb/audio/tb_audio_link.v rtl/audio/*.v \
    $R/reset_sync.v $R/sync_2ff.v $R/async_fifo.v $R/udp_ip_tx.v $R/ip_checksum.v $R/mac_tx.v $R/crc32.v \
    $R/mii_tx.v $R/ip/tx_dcfifo.v $R/ip/ddr_clk_out.v $R/mii_rx.v $R/mac_rx.v $R/udp_ip_rx.v
  vvp -n l$s.vvp; done        # about 4 minutes each
```

`tb_audio_link` does not need any video change yet: it sends audio as line 0
with port 5000 and keeps the video stand-in on lines 1 to 119, then routes
line 0 writes to the audio block. When the tasks below are done it should be
switched to port 5001 (task 7).

## 3. The two audio blocks

Both run on `clk_sys` (50 MHz straight from the pin) and take `rst_sys`
(active high, from this repository's `reset_sync`). Neither uses a PLL
clock, and neither needs anything from `project_params.vh`.

### `audio_tx` (sending)

| Port | Dir | Meaning |
|---|---|---|
| `clk`, `rst` | in | `clk_sys`, `rst_sys` |
| `mic_sck`, `mic_ws` | out | to the mic: `GPIO[26]`, `GPIO[28]` (header 31, 33) |
| `mic_sd` | in | from the mic: `GPIO[30]` (header 35) |
| `aud_ready` | out | a packet is waiting |
| `aud_seq[15:0]` | out | its sequence number: goes to `frame_id` |
| `aud_taken` | in | one-clock pulse: `udp_ip_tx` took the **audio** packet |
| `aud_rd_addr[7:0]` | in | half index 0..159: `rd_addr[7:0]` while audio is sent (line 0, so `rd_addr` = x) |
| `aud_rd_half[11:0]` | out | that half, one clock later: goes to `rd_pixel` |
| `fifo_overflow` | out | sticky: mic samples were lost (must stay 0) |
| `cnt_sent[15:0]` | out | audio packets sent |

### `audio_rx` (receiving)

| Port | Dir | Meaning |
|---|---|---|
| `clk`, `rst` | in | `clk_sys`, `rst_sys` |
| `aud_wr_en` | in | a verified audio half is being written |
| `aud_wr_idx[7:0]` | in | its index 0..159 (= x) |
| `aud_wr_half[11:0]` | in | the half |
| `aud_seq[15:0]` | in | `frame_id` of the packet being written, held during all 160 writes |
| `dac_bck`, `dac_lck`, `dac_din` | out | to the DAC: `GPIO[27]`, `GPIO[29]`, `GPIO[31]` (header 32, 34, 36) |
| `playing` | out | audio is playing |
| `error` | out | sticky: lost packet, buffer ran dry or overflowed |
| `cnt_good`, `cnt_lost`, `cnt_filled`, `underruns` | out | 16-bit counters |
| `level[10:0]` | out | samples in the jitter buffer (holds near 300) |

## 4. Tasks on the video side

Each task says what "done" means.

1. **`project_params.vh`**: add `localparam [15:0] UDP_PORT_AUDIO = 16'd5001;`.

2. **`udp_ip_tx`**: add input `is_audio`, latched with the other line fields
   in `S_IDLE` when `line_ready` is taken. When the latched value is 1, both
   UDP ports in the header are `UDP_PORT_AUDIO`; otherwise `UDP_PORT`.
   Nothing else changes (UDP checksum stays 0; the IP checksum does not
   cover the ports). Done: `tb_udp_ip_tx` checks one audio line has ports
   5001 and every video line still has 5000.

3. **Link arbiter** (new module, for example `rtl/link_arbiter.v`, or inside
   `top.v`), between `line_scheduler`, `audio_tx` and `udp_ip_tx`. A working
   model is in `tb/audio/tb_audio_link.v`, section "link arbiter model":
   - while not offering: if `line_ready` (video) is 1, offer video; else if
     `aud_ready` is 1, offer audio. Register the choice (`off_aud`) and hold
     it until `udp_ip_tx`'s `line_taken`.
   - to `udp_ip_tx`: `line_ready = offering`,
     `line_num = off_aud ? 7'd0 : sched_line_num`,
     `frame_id = off_aud ? aud_seq : sched_frame_id`, `is_audio = off_aud`.
   - `aud_taken = line_taken & off_aud`; the scheduler's
     `line_taken = line_taken & ~off_aud`.
   - on `line_taken`, store `cur_aud <= off_aud`. Choose the data with the
     same one-clock delay as the read:
     `rd_is_aud = line_taken ? off_aud : cur_aud`, register it once, then
     `rd_pixel = rd_is_aud_d ? aud_rd_half : video_rd_pixel`.
   - `video_source` keeps getting `rd_addr` and `rd_line` as now; reading it
     during an audio packet is harmless because its output is not used.
   Done: video timing unchanged (`late` never fires because of audio: an
   audio packet delays a line by at most 25 us of its 278 us slot), and
   `tb_audio_link` passes through the real arbiter.

4. **`udp_ip_rx`**:
   - accept destination port 5000 **or** 5001 (5001 is a `udp_drop` today)
     and remember which one the frame had;
   - for audio, skip the line number check;
   - on commit of a good audio frame, drive the 160 halves to new outputs
     `aud_wr_en`, `aud_wr_idx` (= x), `aud_wr_half`, plus `aud_seq` = the
     frame's frame_id, held for the whole copy. `wr_en` (frame buffer) stays
     0 for audio;
   - audio frames must **not** pulse `frame_ok`, `frame_commit`,
     `line_missing` or `latency_valid`, and must **not** update
     `cur_frame`, `have_frame` or `exp_line` (video bookkeeping). Use a
     separate register for the audio frame_id;
   - frames that fail any check are dropped exactly as now, audio or video.
   Done: `tb_udp_ip_rx` has an audio case (goes only to the audio outputs),
   a 5001 frame with a bad IP checksum (dropped), and all old cases pass.

5. **`top.v`**: instantiate `audio_tx` and `audio_rx` on **both** boards (the
   same bitstream runs on both, as now). The mic and the DAC use different
   pins, so no pin changes direction with SW9: each board simply has the mic
   or the DAC plugged in.
   ```verilog
   audio_tx u_audio_tx (.clk(clk_sys), .rst(rst_sys),
       .mic_sck(GPIO[26]), .mic_ws(GPIO[28]), .mic_sd(GPIO[30]),
       .aud_ready(aud_ready), .aud_seq(aud_seq), .aud_taken(aud_taken),
       .aud_rd_addr(rd_addr[7:0]), .aud_rd_half(aud_rd_half),
       .fifo_overflow(aud_tx_ovf), .cnt_sent(aud_sent));
   audio_rx u_audio_rx (.clk(clk_sys), .rst(rst_sys),
       .aud_wr_en(aud_wr_en), .aud_wr_idx(aud_wr_idx),
       .aud_wr_half(aud_wr_half), .aud_seq(aud_rx_seq),
       .dac_bck(GPIO[27]), .dac_lck(GPIO[29]), .dac_din(GPIO[31]),
       .playing(aud_playing), .error(aud_error),
       .cnt_good(aud_good), .cnt_lost(aud_lost), .cnt_filled(aud_filled),
       .underruns(aud_underruns), .level(aud_level));
   ```
   Replace `assign GPIO[35:26] = {10{1'bz}};` with `z` on 32 to 35 only.

6. **Pins and LEDs**:
   - `.qsf`: keep `GPIO[26..31]` as 3.3-V LVTTL; add
     `set_instance_assignment -name WEAK_PULL_UP_RESISTOR ON -to GPIO[30]`
     (an unplugged mic then reads as near silence).
   - add `rtl/audio/*.v` to `video_stream.qsf` and `video_stream_sdram.qsf`.
   - `LEDR8 = aud_playing`, `LEDR9 = aud_error | aud_tx_ovf` (today they
     repeat SW3-2 in `stats_display`). Update the LED list in `top.v`'s
     header and the README.
   - `top.sdc`: nothing new; audio runs on `clk_sys`. `GPIO[30]` is
     synchronised inside `i2s_rx`, so it can be a false path like the other
     slow inputs.

7. **Tests**:
   - in `tb/audio/tb_audio_link.v`, replace the arbiter and demux models with
     the real `link_arbiter` and the new `udp_ip_rx` ports, and send audio as
     port 5001 (video lines can then use line 0 too). Both scenarios must
     pass.
   - extend `tb_top_loopback` (or add `tb_top_loopback_audio`): put the mic
     model on `GPIO[30]` and the DAC checker on `GPIO[27,29,31]` (both are in
     `tb_audio_link.v`); video and audio must both pass.
   - add the four audio tests to `scripts/run_all_tests.sh`.
   - all existing checks must still pass.

8. **Optional, PC dashboard**: a 16th probe word in `hmi_status` with
   `aud_good`, `aud_lost`, `aud_filled`, `aud_level`; update `hmi_app.py`.

9. **Quartus**: compile both revisions and record LEs, M9K, and the worst
   slacks. Audio adds about 1,500 LEs and about 5 M9K blocks (123 to about
   128 of 182 in the M9K build).

## 5. Notes for an AI assistant doing these tasks

Read in this order before writing code:

1. This file, then `README.md`, `docs/STATUS.md`, `docs/cdc_and_fifo_usage.md`.
2. `rtl/project_params.vh` (frame layout, offsets, ports).
3. `rtl/udp_ip_tx.v`: the `S_IDLE` state (what is latched on `line_taken`),
   the pixel read pipeline (`can_issue`, `rd_d1`, `rd_d2`) and the packing in
   `next_byte`.
4. `rtl/udp_ip_rx.v`: the header checks (`chk_udp`, offsets 36 and 37), the
   commit copy (`cp_start`, `cp_busy`, `wr_en`) and the video bookkeeping
   (`cur_frame`, `have_frame`, `exp_line`).
5. `rtl/top.v`: the sending path, the receiving path and the GPIO assigns.
6. `rtl/audio/audio_tx.v`, `audio_pkt_source.v`, `audio_rx.v`,
   `audio_pkt_sink.v`: only the port lists and header comments are needed.
7. `tb/audio/tb_audio_link.v`: the arbiter and demux models show exactly
   how the blocks must be driven.

Rules:

- **Do not change files in `rtl/audio/`.** They are tested in the audio
  repository. If something there looks wrong, stop and report it.
- The audio modules use an asynchronous active-low reset inside, driven by
  `~rst_sys`. That is deliberate (it is the audio repository's style) and
  safe, because `rst_sys` is already synchronised. Do not "fix" it. New
  video-side code follows this repository's rule: synchronous resets only.
- Everything audio-related is in the `clk_sys` domain. No new clock
  crossings are needed; do not add any.
- Facts checked in the code, so the timing is right the first time:
  - `udp_ip_tx` pulses `line_taken` one clock after it latches the line, and
    puts its first read address on `rd_addr` one clock after that.
    `audio_tx` also returns correct data if a read starts on the
    `aud_taken` clock itself.
  - `rd_pixel` is expected one clock after `rd_addr`; `aud_rd_half` has
    exactly that latency.
  - `udp_ip_rx` only commits a frame after the FCS, size, IP checksum and
    every header field passed, so `audio_rx` never sees a bad packet; it
    only handles missing ones (by sequence number).
  - `udp_ip_rx`'s commit copy writes x = 0..159 in order, one per clock
    after a one-clock read delay. `audio_rx` needs exactly that: in order,
    pauses allowed, `aud_seq` held for the whole copy.
  - Audio packets are at least about 1,250 clocks apart on the link;
    `audio_rx` needs only a few hundred.
- Do not change the frame size, the packing, the IP header or the scheduler
  rate. Audio was designed to fit them as they are.
- A video line must never wait behind more than one audio packet. The
  arbiter's "video first" rule guarantees this; keep it.
- After every change: the 30 existing checks, the 4 audio tests, and the
  new or extended tests must pass. Report the PASS lines.

## 6. Wiring with audio

The link wires do not change (Board A header 1 to 6 to Board B header 23
to 28, plus GND 12 to 12).

| Header pin | Board A: INMP441 | Header pin | Board B: PCM5102A |
|---|---|---|---|
| 31 | SCK | 32 | BCK |
| 33 | WS | 34 | LCK |
| 35 | SD | 36 | DIN |
| 29 (3.3 V) | VDD | 11 (5 V) | VIN |
| 30 (GND) | GND, and L/R to GND | 30 (GND) | GND |
| | | 29 (3.3 V) | XSMT |

On the PCM5102A board, SCK, FLT, DEMP and FMT go to GND. A wiring diagram is
in the audio repository's `docs/wiring.png`.

## 7. Board bring-up order

1. Audio alone (audio repository, already built): `fpga1_mictest`,
   `fpga2_dactest`, then `audio_loopback` (mic to DAC on one board through
   the packet code, SW0 drops every 50th packet to show concealment).
2. Video alone on the two boards, as in `docs/integration.md`.
3. The merged bitstream on both boards: video on the monitor, LEDR8 on
   Board B, and clean sound from the speaker. Then SW4 error injection: the
   error counters rise, the picture stays correct, and the sound stays
   clean (lost audio packets are concealed).
