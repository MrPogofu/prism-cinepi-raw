# Audio

My camera records 24-bit 48 kHz stereo audio using a matched pair of Primo EM272 mics. They connect to a small mic bias board that I designed, which then goes into the AUX IN of a Raspberry Pi Codec Zero.

## Parts

- Matched pair of Primo EM272 mics with wires (Micbooster)
- 10mm rubber microphone sleeves (Micbooster)
- 10mm acoustic vents (Micbooster)
- Raspberry Pi Codec Zero (Farnell)
- MB-272D mic bias board, which I had made by PCBWay
- Parts for the board: one 220Ω resistor, two 3.9kΩ resistors, one 470µF capacitor, one 100nF capacitor and two 4.7µF bipolar capacitors

## The mic bias board

You can't connect the mics directly to the Codec Zero as they need to be what's called 'biased'. I designed this board in KiCad to do that and to power them from the Pi, based on mic bias boards I found online and the Primo datasheet. It takes 5V from the Pi and smooths it, then each mic gets its power through a 3.9kΩ resistor. The 4.7µF capacitors then block that power so only the sound carries on (at least I think that's how bias boards work).

It is the first PCB I've ever designed, but it works great. The files are all in `hardware/mic-bias-board`, including the KiCad project, schematic, 3D model and the Gerbers. I changed some of the text on the board after exporting the Gerbers, so that looks slightly different, but the copper is the same.

| Connector | Pin 1 | Pin 2 | Pin 3 | Pin 4 |
|---|---|---|---|---|
| J1, mics in | Left + | Right + | Ground | Ground |
| J2, to AUX IN | Left | Right | Ground | |
| J3, power | 5V | Ground | | |

The AUX IN pads on the Codec Zero go left, ground, right, ground (starting from the square pad). This is a different order to J2, so be careful when wiring them together.

## Wiring the Codec Zero

I wired the Codec Zero to the Pi instead of stacking it on top. Each of these pins goes to the same pin number on the Pi:

| Signal | GPIO | Header pin |
|---|---|---|
| 5V | | 2 |
| 3.3V | | 1 |
| Ground | | 6 and 39 |
| I2C SDA | 2 | 3 |
| I2C SCL | 3 | 5 |
| I2S bit clock | 18 | 12 |
| I2S frame clock | 19 | 35 |
| I2S data in | 20 | 38 |

The wires should be kept quite short (ideally under 15cm). The Pi can't detect the Codec Zero automatically when it's wired like this, so you need to add this to `/boot/firmware/config.txt`:

```ini
dtoverlay=rpi-codeczero
```

## Setting up the Codec Zero

Getting the drivers to use the AUX IN rather than its built in mics was a bit tricky at first. You need to load the AUX IN profile from Raspberry Pi:

```bash
git clone https://github.com/raspberrypi/Pi-Codec.git
sudo alsactl restore -f Pi-Codec/Codec_Zero_AUXIN_record_and_HP_playback.state
```

Then these are the gain settings I use:

```bash
amixer -c Zero cset name="Aux Volume" 57,57          # +6 dB
amixer -c Zero cset name="Mixin PGA Volume" 3,3      # 0 dB
amixer -c Zero cset name="ADC HPF Switch" on
amixer -c Zero cset name="ADC HPF Cutoff" 3
sudo alsactl store
```

I had the gain a lot higher at first (+30 dB in total) but bumping the desk or the camera would make it clip. Turning it down to +6 dB fixed that and made almost no difference to the background noise. The recordings are quite quiet because of this, with speech at around -35 dBFS, so you will need to turn them up when editing.

You also need to add this to `/etc/asound.conf`. It lets more than one program use the mics at the same time, as Cinemate uses them for its audio meter while cinepi-raw is recording:

```
pcm.mic_codeczero_dsnoop {
  type dsnoop
  ipc_key 5980
  ipc_perm 0666
  ipc_key_add_uid false
  slave {
    pcm "hw:CARD=Zero,DEV=0"
    format S32_LE
    rate 48000
    channels 2
    period_size 1024
    buffer_size 32768
  }
  bindings.0 0
  bindings.1 1
}

pcm.mic_codeczero { type plug; slave.pcm "mic_codeczero_dsnoop" }
```

The `period_size` and `buffer_size` lines are important, as without them I was losing small parts of the audio.

To test that it's working you can make a 5 second recording:

```bash
arecord -D mic_codeczero -f S24_3LE -c 2 -r 48000 -d 5 test.wav
```

## Syncing the audio

The code for this is in `cinepi/cinepi_sound.cpp`. The sensor doesn't run at exactly 24 fps (mine is about 23.98) so the audio would slowly go out of sync on longer recordings. To fix this the audio is timed using the same clock as the frames, and then very slightly stretched to match them once the recording has finished.

The WAV file starts on the first frame and has the same timecode as the DNGs, so DaVinci Resolve sees them as one clip. I tested it by clapping in front of the camera and it was within about 10 ms. If yours is out you can adjust it (a higher number makes the audio later):

```bash
redis-cli set audio_sync_offset_ms 8
```

## Noise reduction

I did try adding noise reduction to remove the fan noise (`cinepi/audio_denoise.cpp`) but it can ruin the raw quality of the recordings a bit. It is on by default, so I would turn it off:

```bash
redis-cli set audio_noise_reduction 0
```

If you do want to try it, the original audio is also saved in a folder called `audio_unprocessed`.

## Fan noise

What helped the most with the fan noise was just keeping the fan slower while recording. I measured how much noise the fan adds at each speed, compared to when it's off:

| Fan speed | Added noise |
|---|---|
| ~1390 rpm | +0.2 dB |
| ~1990 rpm | +0.4 dB |
| ~3340 rpm | +5 dB |
| ~4410 rpm | +11 dB |

The two slower speeds add almost nothing, but after about 45 seconds of recording in 4K the Pi would get warm enough to go up to the third one.

To stop this I made a small service, which is in `extras/fan-quiet`. While the camera is recording it stops the fan from speeding up until the Pi reaches 75°C, and then puts it back to normal afterwards. You can install it with:

```bash
cd extras/fan-quiet
sudo make enable
```

I tested the slower fan speed with a 5 minute 4K recording and the Pi went from 59°C to 72°C without any thermal throttling. It was still going up slowly at the end, so keep an eye on the temperature for longer recordings.

Each mic also sits in a 10mm rubber sleeve inside a printed housing on the front of the camera, with an acoustic vent to stop dirt getting in.
