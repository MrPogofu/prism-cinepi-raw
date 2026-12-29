# Performance

The fps used to be a lot lower than it is now. The camera could go up to 44 fps in 4K, but when I tested recording in 12-bit back in August it only managed about 34 fps. I've since made quite a few changes to the software and it can now record 4K at 60 fps.

| Mode | Before | After |
|---|---|---|
| 3840x2160 (4K) | 44 fps | 60 fps |
| 3840x1600 (2.40:1) | Didn't have this mode | 90 fps |

The other modes are the same as before, with 1920x1080 at up to 70 fps and the 2048x1152 crop at up to 90 fps.

The 60 and 90 fps modes work best in lossless. I tested both with 8 second recordings and neither dropped any frames. Uncompressed works too, but only for about 13 seconds before the RAM fills up. For how the lossy modes do, see [compression](compression.md).

## Going past 44 fps

The 44 fps limit wasn't from the sensor or cinepi-raw. Everything from the camera goes through a chip on the Pi 5 called the RP1, which couldn't take in 4K any faster than that. Overclocking it from 200 MHz to 400 MHz is what allows for the higher frame rates.

My first attempt at this (at 333 MHz) gave me green noise and dropped frames, so I had to undo it. It turned out that it was probably also speeding up another part of the chip that it shouldn't have. The version I use now keeps everything else at its normal speed, and is based on how OpenCine does it. I haven't had any issues with it since and it doesn't seem to make the Pi any hotter.

The files are in `extras/rp1-overclock`. There are three parts to it: the overclock, a small service that saves the current speed when the Pi starts, and a change to libcamera so that it uses that speed for its limit. If you take the overclock off again, libcamera goes back to the normal limit by itself.

```bash
cd extras/rp1-overclock
dtc -@ -I dts -O dtb -o rp1-400mhz-pr585r.dtbo rp1-400mhz-pr585r.dts
sudo cp rp1-400mhz-pr585r.dtbo /boot/firmware/overlays/
sudo cp rp1-clock-export.service /etc/systemd/system/
sudo systemctl enable rp1-clock-export.service
patch -d ~/libcamera -p1 < libcamera-rp1-clock.patch
sudo ninja -C ~/libcamera/build install
```

Then add this to `/boot/firmware/config.txt` and restart:

```ini
dtoverlay=rp1-400mhz-pr585r
```

This is an overclock, so it's at your own risk. I've only tested it on my own Pi 5 with kernel 6.12. After restarting, `cat /run/rp1-clk-sys-hz` should show `400000000`.

## The 3840x1600 mode

I added a 2.40:1 mode to the sensor driver. It uses the full width of the sensor but skips the top and bottom, so there is less to read for each frame and it can run faster. It gets 58 fps without the overclock and 90 fps with it.

The changes are in `extras/imx585-driver` and go on top of [Will Whang's driver](https://github.com/will127534/imx585-v4l2-driver). They also add the 2048x1152 mode and a cropped HDR mode.

```bash
cd ~/imx585-v4l2-driver
git am ~/cinepi-raw/extras/imx585-driver/*.patch
sudo bash setup.sh
```

## Optimising the pipeline

The overclock let the frames into the Pi faster, but cinepi-raw then couldn't keep up with them. Most of the work was done on the pipeline, which is everything that happens to a frame between coming off the sensor and being saved on the SSD. I tested each change by recording short clips and counting how many frames were lost.

| Test | Before | After |
|---|---|---|
| 4K 43 fps uncompressed, 10 seconds | 7-27 frames lost | 0-1 frames lost |
| 4K 60 fps lossless, 8 seconds | About a third lost | 0 lost |
| 3840x1600 90 fps lossless, 8 seconds | About half lost | 0 lost |
| Compressing a 3840x1600 frame in lossless (one core) | 43.7 ms | 16.8 ms |

The first test was before the overclock and the others were after it.

### Preview

- The Pi was making a second full 4K copy of every frame that nothing was using, which was about 535 MB/s of extra data at 43 fps. It's now the same size as the preview. This was the biggest single improvement for 4K at 43 fps.
- The preview is limited to 30 fps no matter what is being recorded (`--preview-fps`). The recording still gets every frame.
- The live stats get sent out 10 times a second instead of on every frame.
- A new thread was being started for every single frame of the preview, so it now reuses the same two.

### Compression

- Lossless uses lookup tables and handles more of the image at once using the Pi's NEON instructions. This took a 3840x1600 frame from 43.7 ms to about 23 ms.
- The 3840x1600 mode was being split into tiles that didn't fit it, so it was compressing a lot of empty space below the picture. Changing the tile size got it from about 23 ms to 16.8 ms and made the files smaller too (5.8 MB to 4.4 MB).
- Lossy had similar changes. At around 4:1 it went from 70 ms to 49 ms per frame, with some smaller improvements after that. It's still slower than lossless, which is why it isn't used for the highest frame rates.
- Packing uncompressed 12-bit and 10-bit frames also uses NEON now.

I checked the faster compression against the old version, and the files came out exactly the same when using the same tile size.

### RAM

Frames wait in RAM when the SSD can't keep up, so this is what decides how long you can record for at high frame rates.

- After one long recording it would only use the space for 260 frames instead of 660, as it was counting its own memory as being used by something else.
- Compressed frames were being counted as if they were full size. Fixing this took lossless 3840x1600 at 90 fps from 23 seconds to 46 seconds before the RAM filled up (with my SSD at its slowest).
- For uncompressed, the memory is now set up ahead of time by a separate thread. It was being set up as it was needed, which dropped a few frames.
- After changing the resolution, the old memory was being cleared at the start of the next recording and dropped about 12 frames. That now happens in the background.

### Writing to the SSD

- Frames go straight from RAM to the SSD using `O_DIRECT`. Before this Linux was making its own copy of everything first, which used up more of the CPU and some of the RAM.
- The SSD is told to properly save everything once a second. This isn't for speed, but I once pulled the power while recording and lost the whole clip. Now you should only lose the last few seconds.

### Capture

- The part that receives frames from the camera gets priority over everything else (`--capture-rt-priority`).
- There are 12 camera buffers but only 4 are queued at once (`--queue-depth`). With all 12 queued, changing something like the ISO took about 14 frames to show up. Now it takes about 7.

### Things that didn't help

- Taking the denoise and sharpening out of the tuning file made no difference, as cinepi-raw already turns the denoise off.
- Making Linux write each frame out straight away was no faster than leaving it to do it by itself (464 MB/s compared to 460 MB/s).

### CPU speed

My version of Cinemate also puts the CPU at its full speed while recording, and lets the compression use all four cores above 30 fps. Since that isn't included here, you would need to set the CPU speed yourself (it's in the [compression notes](compression.md)) and use `--encode-affinity 0-3` for the higher frame rates. I had both of these on for the 60 and 90 fps results above.
