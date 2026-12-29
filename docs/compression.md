# Compression

RAW 4K footage takes up a lot of space, so I added compression to be able to record for longer on my 512GB SSD. It still records a normal CinemaDNG sequence (one DNG per frame) but the image inside each DNG is compressed.

The code for it is in `cinepi/cdng_codec.cpp` and `cinepi/cdng_codec.hpp`, which is then used by `cinepi/dng_encoder.cpp`. Those first two files don't rely on anything else in the project, so if you only want the compression you should be able to just take those.

## Choosing a mode

The mode is set using Redis and is used from the next recording onwards:

```bash
redis-cli set compress 5
redis-cli publish cp_controls compress
```

`0` is uncompressed, `1` is lossless and `3`, `5` and `7` are the lossy ratios.

I tested each mode on my camera in 4K 12-bit at 24 fps and ISO 1000, filming a fairly dim room.

| Mode | Per frame | Per second |
|---|---|---|
| Uncompressed | 13.6 MB | ~326 MB/s |
| Lossless | 6.8 MB | ~163 MB/s |
| 3:1 | 4.5 MB | ~108 MB/s |
| 5:1 | 2.8 MB | ~67 MB/s |
| 7:1 | 2.1 MB | ~50 MB/s |

The size of a lossless frame depends on what you're filming, as noise and fine detail don't compress as well. The lossy modes always aim for the same size, so if there is a lot going on in the shot you lose a bit of quality instead.

## How it works

Each frame is split up into tiles (4K is 4x3 tiles of 960x720) and every tile is compressed as its own JPEG.

- **Lossless** uses the same type of lossless JPEG as Adobe's DNG SDK, so most software that can open a DNG should be able to open these.
- **Lossy** uses the same layout as the compressed CinemaDNG from the original Blackmagic Pocket Cinema Camera, along with a log curve that gets saved in the file. I've tested these in DaVinci Resolve and they work great, but most other RAW software can't open them.

The layout and curve both come from the OpenCine CinemaDNG specification.

## Getting it to keep up

The lossy modes were dropping frames at first. This was because the Pi 5 was staying at 1.6 GHz while recording rather than going up to its full 2.4 GHz. My version of Cinemate now switches it to full speed for each recording, but you can also do it yourself:

```bash
echo performance | sudo tee /sys/devices/system/cpu/cpufreq/policy0/scaling_governor
```

You can swap `performance` for `ondemand` to put it back to normal afterwards.

It was also running out of camera buffers, since each one is in use until its frame has been compressed. I raised it from 6 to 12 which fixed that. These are the options I run cinepi-raw with:

```bash
--encode-workers 4 --encode-affinity 1-3 --encode-nice -10 \
--disk-workers 2 --disk-affinity 2 --disk-nice -5 \
--buffer-count 12 --queue-depth 4 --capture-rt-priority 10
```

For `--capture-rt-priority` to work it needs permission to use realtime priority (`LimitRTPRIO` if you are starting it with systemd).

The lossy modes use more of the CPU than lossless does, so at high frame rates it will automatically record in lossless instead of dropping frames. You can change when this happens with `lossyMaxMpx` in `cdng_codec.hpp`.
