# Macroscope serial protocol (v1)

Binary packets over Teensy USB serial (baud rate ignored). All integers little-endian. The host must assert DTR (the web app does); the firmware treats loss of DTR as "host gone": stops the Z stage, stops ADC streaming, blocks the beam.

```
+------+------+------+----------+-----------+---------+
| 0xA5 | 0x5A | type | len u16  | payload   | crc u16 |
+------+------+------+----------+-----------+---------+
```
CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, check value for "123456789" = 0x29B1) over `type, len, payload`. Receivers resync by scanning for `A5 5A` and discarding on CRC failure. Firmware accepts payloads up to 64 bytes; the web app accepts up to 4096 (room for future pixel blocks).

## PC -> MCU (0x01-0x7F)

| Type | Name | Payload | Notes |
|---|---|---|---|
| 0x01 | PING | any | echoed in PONG |
| 0x02 | GET_INFO | - | replies INFO, Z_CONFIG, STATUS |
| 0x10 | BLANK | u8 (1 = block beam) | beam is blocked at boot |
| 0x11 | GALVO_SET | u16 x, u16 y | host galvo coordinates, 0x8000 = centre; the firmware inverts X and Y (`XY2_INVERT_X/Y`) so they match the view of the sample |
| 0x20 | ADC_READ | - | one ADC_SAMPLE |
| 0x21 | ADC_STREAM | u16 rate Hz (0 = off, max 5000) | periodic ADC_SAMPLE |
| 0x22 | ADC_CONFIG | u8 averages (1,4,8,16,32) | replies INFO |
| 0x30 | Z_MOVE_REL | i32 steps | relative to current *target* (clicks accumulate), clamped to soft limits |
| 0x31 | Z_MOVE_ABS | i32 steps | clamped to soft limits |
| 0x32 | Z_STOP | - | decelerates to a stop |
| 0x33 | Z_SET_POS | i32 | redefine current position (refused while moving) |
| 0x34 | Z_CONFIG | u32 max steps/s, u32 accel steps/s², i32 limit min, i32 limit max | replies Z_CONFIG |
| 0x35 | Z_ENABLE | u8 | driver enable pin |
| 0x36 | Z_JOG | i8 dir (-1/+1 run to soft limit, 0 stop) | for hold-to-jog |
| 0x40 | SCAN_SETUP | see below (28 bytes) | validates, replies SCAN_ACK (or ERROR 3) |
| 0x41 | SCAN_START | u16 frame id | runs the scan set up last; replies with SCAN_DATA packets, then SCAN_DONE |
| 0x42 | SCAN_ABORT | - | stops a running scan (SCAN_DONE status 1) |
| 0x50 | DEMO | u8 mode (0 off, 1 bounding box, 2 pong, 3 ball only), u16 x0, y0, x1, y1 (top-left, bottom-right) | see "Demo modes"; resending with the same mode restarts it on the new corners |
| 0x43-0x4F, 0x51-0x5F | reserved | | volume scans etc. |

## MCU -> PC

| Type | Name | Payload |
|---|---|---|
| 0x81 | PONG | echo of PING |
| 0x82 | INFO | u8 proto ver, u8 fw major, u8 fw minor, u8 n ADC ch, u8 ADC bits, u8 averages, u32 Z tick Hz, u32 CPU Hz, u16 max rx payload, u16 max scan pixels per axis, u16 XY2 frame time (0.1 µs), u16 ADC conversion time (0.1 µs) |
| 0x83 | STATUS (every 50 ms) | u32 ms, i32 z pos, i32 z target, u8 flags, u16 galvo x, u16 galvo y |
| 0x84 | Z_CONFIG | same as the command |
| 0x90 | ADC_SAMPLE | u32 µs timestamp, u8 n channels, n × u16 (0-65535 = 0-3.3 V) |
| 0xA0 | SCAN_DATA | u16 frame id, u32 index of first pixel, then ADC values (u16, channels interleaved per pixel) |
| 0xA1 | SCAN_ACK | u32 total pixels, u32 estimated plane time µs, u32 minimum dwell µs, u8 channels |
| 0xA2 | SCAN_DONE | u16 frame id, u8 status (0 complete, 1 aborted), u32 pixels sent, u32 elapsed µs, u32 late (galvo frame underruns + lost ADC samples) |
| 0xA3-0xAF | reserved | |
| 0xE0 | ERROR | u8 command type, u8 code (1 length, 2 unknown, 3 param, 4 Z disabled, 5 Z busy, 6 busy (scan running), 7 no scan set up) |
| 0xE1 | TEXT | ASCII debug message |

STATUS flags: bit0 Z moving, bit1 beam blocked, bit2 Z enabled, bit3 ADC streaming, bit4 at min limit, bit5 at max limit, bit6 demo running, bit7 demo is Pong or ball-only (else bounding box).

## Demo modes

Run from the firmware's main loop with ordinary galvo frames; the beam is opened when a demo starts and blocked when it stops (DEMO 0, loss of DTR). While one runs, SCAN_SETUP, SCAN_START, GALVO_SET and BLANK are refused with ERROR 6; Z, ADC and PING still work. DEMO is refused with ERROR 6 during a scan and with ERROR 3 for a Pong field smaller than 200 counts.

- **Bounding box (1):** walks top-left, top-right, bottom-right, bottom-left and back, 50 counts every 500 µs (0.1 count/µs), so the spot is slow enough to see on fluorescent media.
- **Pong (2):** the field is the box between the two corners. Paddles (20 % of the height) sit on the left and right edges, the ball is a circle of 5 % of the height, and everything is drawn as a vector display (about 150 µs per point). The ball bounces off the paddles and the top/bottom edges; reaching the left or right edge scores for the other side, followed by a 1.2 s pause (blinking ball in the centre) and a serve in a random direction. The computer plays both paddles and deliberately misses about 11 % of the returns. The score is sent as TEXT (`Pong L-R`).

## 2D scan

`SCAN_SETUP` payload (28 bytes):

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | pattern: bit0 = zigzag, bit1 = Y is the fast axis (0 raster-X, 1 zigzag-X, 2 raster-Y, 3 zigzag-Y) |
| 1 | u8 | channel mask (bit n = ADC channel n) |
| 2 | u8 | flags: bit0 = auto blank (the beam is opened once at the start of the plane, after the park move and before the start settle, stays open for the whole plane and is blocked again when it ends; the shutter is slow, so make the start settle at least its opening time) |
| 3 | u8 | reserved (0) |
| 4 | u16 x 4 | x0, y0 (first pixel / top-left), x1, y1 (last pixel / bottom-right), galvo counts |
| 12 | u16 x 2 | nx, ny (pixels, 1..4096) |
| 16 | u32 | dwell µs: pixel period (must be >= `ceil(nch x (conversion + 1.5 µs)) + 1 µs`, conversion from INFO; SCAN_ACK reports the minimum) |
| 20 | u32 | line settle µs (rounded up to whole ADC trigger periods; after raster fly-back, or between zigzag lines if non-zero) |
| 24 | u32 | start settle µs (after moving to the first pixel) |

**Pixel positions.** Pixel `i` along an axis is at `c0 + (c1 - c0) * i / (n - 1)` (integer division, toward zero). The corners may be in either order, which flips the image.

**Pixel order.** With `nfast` = nx (X fast) or ny (Y fast), pixel `k` is on line `k / nfast` at position `k % nfast`. For zigzag, odd lines run backwards (`pos = nfast - 1 - pos`). X fast: `ix = pos, iy = line`. Y fast: `ix = line, iy = pos`. The firmware sends no coordinates, only values; `SCAN_DATA` carries the index of its first pixel so the host can detect lost data. Channels are interleaved per pixel in ascending channel order.

**Timing (hardware-timed; needs the Teensy at 96 MHz).** The two streams below are paced by FTM1 and FTM2 compare events used as DMA requests. At 72 MHz the DMA cannot sustain the 4 MB/s galvo byte stream (measured about 92 %), so the firmware warns at compile time. Two hardware streams run from the same bus clock, with no CPU or interrupt involvement in their timing: (1) a DMA channel streams back-to-back XY2-100 frames (62.5 kHz update rate) into the galvo port, and (2) a second DMA channel starts one ADC conversion every `dwell / (nch x M)` and a third stores the results. `M` is the largest integer (up to 65535) that gives a conversion period of at least `conversion + 1.5 µs` and divides the dwell exactly; the pixel value is the mean of its `M` samples per channel. The CPU only keeps the galvo frame ring filled, sums samples and sends USB packets; the rings absorb about 2 ms (galvo) and several ms (ADC) of CPU delay.

Along the fast axis the galvo follows a continuous ramp that passes through each pixel position at the middle of that pixel's samples, so the galvo update rate is independent of the dwell (dwell can be much shorter than the 16 µs frame period; the galvo's own response smooths the 16 µs steps). Raster mode jumps back to the start of the next line and waits the line settle time (the galvo needs this time to fly back); zigzag reverses the ramp. The slow axis steps after the settle region (at the nearest frame when the settle is 0).

`SCAN_DONE.late` counts galvo frames that underran (the CPU did not refill the ring in time) plus ADC samples lost to ring overrun; both should be 0.

**Estimated plane time** = nx*ny*dwell + start settle + (lines - 1) * line settle (rounded up to a trigger period).

## 3D scan (host-side)

A volume needs no extra commands. For each plane the web app sends `Z_MOVE_ABS`, waits until STATUS shows the stage at the target and not moving, waits the Z settle time, then runs a normal `SCAN_SETUP` / `SCAN_START` / `SCAN_DONE` cycle with the 2D scan settings. Plane `i` is at `round(z0 + (z1 - z0) * i / (n - 1))` steps. Z commands are refused while a plane is scanning (ERROR 6), which is why the Z moves happen between planes.

While a scan runs, only PING, GET_INFO, Z_STOP and SCAN_ABORT are accepted (others get ERROR 6). The scan is also aborted, with the beam blocked, if the host drops DTR.
- **Ball only (3):** the Pong ball alone, served from the centre at once in a random direction at constant speed, bouncing off all four edges. No paddles, no score.
