# The PCM stream contract

How samples move between blocks inside a mixer core. From FPGAmixer `docs/architecture_modules.md` §2.1 (Phase 9, decisions C1/C2/C6), in the form of the library foundation's decision LF1 (2026-10-26: a chain may span frames).

## Signals

| Signal | Definition |
|---|---|
| `clk`, `rst_n` | the audio clock (`mclk`, 256 cycles per sample frame) |
| `frame` | the frame strobe: one cycle in 256, where the core's input is captured |
| `s_valid` | one beat |
| `s_ch` | channel index, `$clog2(N)` bits (1 bit for N = 1) |
| `s_data` | the sample, signed, `SW` bits (24 in FPGAmixer) |

## Rules

- **Each channel exactly once per frame, in ascending order 0 … N−1.** Idle cycles between beats are allowed.
- **Channel 0 marks a frame.** A frame is complete before the next frame's channel 0.
- **A fixed schedule:** consecutive frames' beats arrive exactly `FRAME` (256) cycles apart, so a block's timing is the same every frame.
- **A frame may cross strobes** (LF1). Latency is a stated number of cycles, not bounded by a frame. The links of a platform take the core's output on the first strobe after it updates.
- **Every block keeps up with the frame rate:** it is done with frame *k* before frame *k*+1 needs anything *k* still uses (coefficient reads, a sample buffer, a filter's history). Each block states the condition in its package (`fits`) and checks it at elaboration.
- **No back-pressure.** Schedules are static; each producer's timing is known at elaboration.
- **Every block states its timing** in its header and package: its output beats in cycles after its input beats (or after the strobe for blocks at the core's edges). Cycle numbering: the edge that samples `frame` high is edge 0, and cycle *c* is the interval after edge *c*.

`sim/pcm_stream_monitor.sv` checks all of this. With `SPANS = 1` it checks the LF1 form: channel 0 marks a frame, starts are `FRAME` cycles apart, the stated first and last beats land at their cycle after the frame's own strobe (beyond 256 if need be). Its default (`SPANS = 0`) checks the older, stricter form, "all beats of a frame between its strobe and the next", for blocks whose frames never cross a strobe.
