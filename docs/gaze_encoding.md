# Gaze-directed encoding

On Linux, build Sunshine with VA-API and the gaze receiver using:

```bash
./scripts/build-gaze.sh
```

The script uses `cmake-build-gaze-local` and requires Sunshine's Linux build dependencies, CMake, and Ninja.
It accepts additional CMake configuration arguments and uses `CMAKE_BUILD_PARALLEL_LEVEL` to control build jobs
(default 2). It builds the executable without the test suite, CUDA, Vulkan, or the system tray.

Enable `gaze_qp_enabled` in the VA-API settings, select `encoder = vaapi`, and restart Sunshine.
`gaze_qp_strength` defaults to 12 and accepts integer percentages from 0 to 100; zero disables the effect.
`gaze_qp_radius_scale` defaults to 25 and accepts integer percentages from 1 to 100.
Restart Sunshine after changing these settings; saving them does not update a running stream.
The selected codec, profile, GPU, and rate-control mode must support ROI QP deltas with at least two regions.
The startup log reports the usable region count or explains that ordinary encoding is being used.
Supported metadata submission must still be confirmed by testing decoded output on the target GPU.

This feature changes encoder quantization only. It performs no gaze-dependent image filtering.
Negative QP offsets preserve more detail around gaze; positive offsets compress the periphery more strongly.
Strength is a fraction of each codec's quantizer range, so equal settings need not look equal across codecs.
FFmpeg converts the normalized offsets for H.264/HEVC bit depth and AV1's quantizer range.
The five quality-band offsets are `{-s, -s/2, 0, +s/2, +s}`; rectangles earlier in the array take priority.
Sunshine approximates the four circular boundaries with horizontal rectangular strips and reserves one
ROI slot for the full-frame periphery. It preserves the quality bands first, then distributes spare slots
in pairs, starting with the core, to keep each circle's approximation symmetric before frame clipping.
For four distinct positive radii, five or six supported regions use one square per boundary;
seven use three strips for the core; thirteen use three strips for each boundary. Larger budgets refine
the circles further, up to the driver-advertised limit (at most 255 regions).
Each strip encloses the widest circle chord in its vertical interval, with narrower strips near the poles.
Boundaries round outward to pixels, preserving the intended circular coverage; the encoder may expand them
further to coding-block boundaries. With fewer than five supported regions, Sunshine preserves the core
and periphery and merges outer bands: four regions use radii 1, 2, 4; three use radii 1, 4; two use radius 1,
followed by the full frame. Zero and repeated radii are omitted, retaining the inner offset and making more
slots available for strips. Empty or fully covered strips are omitted, and adjacent strips with identical
horizontal bounds and offsets are merged.

## Gaze input

The existing sender from the gaze proof of concept can send the unchanged
`protocol/gaze_packet.fbs` FlatBuffer, protocol version 1 and file identifier `BGZ1`.
The receiver starts when an enabled, compatible encoder is initialized. It listens on IPv4 UDP port 48001;
`SUNSHINE_GAZE_PORT` overrides the port. A bind failure leaves ordinary encoding available.

`center_x` and `center_y` are in [0, 1], measured from the top-left of the selected captured display.
Each of the four ordered circular radii is normalized to display width, between zero and two.
The host multiplies these received radii by `gaze_qp_radius_scale / 100` when building encoder regions.
The default scale of 25 turns tracker radii `{0.3, 0.4, 0.5, 0.6}` into
`{0.075, 0.10, 0.125, 0.15}`. At centered gaze this makes the core 15% of the content width,
compared with 60% at a scale of 100. Set the scale to 100 to retain the original tracker sizes.
Scaling preserves the gaze point, ordered boundaries, and configured quantizer offsets.
Coordinate conversion follows the encoder's scaled content rectangle, including letterbox offsets.
Desktop-wide or multi-display gaze coordinates must be mapped to the selected display by the sender.
The sender protocol is unchanged; Sunshine chooses the strip approximation from the encoder's ROI budget.

Valid packets require a finite, nonnegative tracker timestamp, confidence 1 through 3, ordered finite radii,
and the sender's validity flag. Invalid samples immediately suspend gaze quantization.
Malformed or unsupported-version datagrams are ignored. Duplicate or older sequence numbers are ignored
while the sender is active; sequence wraparound is supported. After more than 250 ms without an accepted
sample, gaze expires and a restarted sender may begin a new sequence. Expiration uses local monotonic
reception time, so sender and host clocks do not need synchronization.

Set `SUNSHINE_GAZE_CSV` to a writable filename for optional packet acceptance telemetry.
It records host time, accepted sequence, tracker timestamp, gaze point, and acceptance status.
No file is created by default. This telemetry confirms reception, not encoder application.
Do not run both proof-of-concept Sunshine and this build on the same gaze port.

## Diagnose an unchanged picture

The Advanced **Quantization Parameter** (`qp`) is separate from **Gaze quantization strength**
(`gaze_qp_strength`). VA-API CBR/VBR determines the base quantizer from the bitrate target and does not
apply `qp`. Gaze strength controls the spatial offsets around that base quantizer.

After restarting Sunshine and connecting a client, look for `Gaze QP:` messages in the host log:

- `submitting encoder ROI metadata` confirms actual frame metadata submission and reports strength and radius scale,
  followed by the region count, gaze point, received tracker radii, effective core bounds in encoded pixels,
  and the number of horizontal strips in the core.
  The startup message `supported with ... regions` only confirms capability.
- `waiting for valid gaze received within 250 ms` means the stream has no fresh valid tracker sample.
  Check the sender, UDP destination/port, firewall, and packet acceptance CSV.
- `gaze regions are empty` means accepted samples have no usable area; check the sender radii.
- `encoder does not support gaze ROI` or `strength is zero` explains why quantization is inactive.

These messages report status changes rather than every frame. To see FFmpeg's converted integer deltas,
set `min_log_level = verbose`, restart, and look for `ROI: ... -> -12` or similar messages.
Metadata submission still requires decoded-output verification; the driver can accept metadata without
producing the expected spatial quality change.

Use a moving, detailed scene and temporarily reduce the client bitrate when checking the visual effect.
At a high bitrate, both the gaze region and periphery can already look clean. A static desktop can also
retain detail through inter-frame prediction. Strength 25 means a quantizer-range offset of 25%, not 25%
blur, and does not guarantee an obvious peripheral blur boundary.

For an extreme comparison, set strength to **100** and keep the radius scale small (for example, **10**).
The requested normalized offsets become `{-1, -0.5, 0, +0.5, +1}`, four times those at strength 25;
the encoded region geometry is unchanged. On 8-bit HEVC/H.264 these request approximately -51 and +51
QP at the core and periphery, respectively, before encoder limits. Actual offsets and final quantizers
can saturate codec or driver limits, so perceived degradation does not increase linearly with strength.
The existing value 25 retains its previous meaning; choose 100 explicitly and restart Sunshine:

```bash
./cmake-build-gaze-qp/sunshine gaze_qp_enabled=enabled gaze_qp_strength=100 gaze_qp_radius_scale=10
```

These command-line values override the saved configuration for that run. Stop the existing host first.
The CBR bitrate target stays unchanged; the comparison tests the allocation of quality within the frame.

Optional hardware regression tests compare decoded luma error inside the gaze core and in the periphery,
using the production metadata builder and the FFmpeg libraries linked into Sunshine:

```bash
SUNSHINE_TEST_VAAPI_DEVICE=/dev/dri/renderD128 \
  ./cmake-build-gaze-qp/tests/test_sunshine --gtest_filter='Vaapi/GazeQpHardwareTest.*'
```

Use the render node for the streaming GPU. The tests exercise H.264, HEVC, and AV1 with CQP and CBR;
they skip when the environment variable is unset. An unsupported codec/mode on the selected GPU fails
that case. A textured synthetic frame makes compression differences measurable without a gaze sender.
They compare disabled quantization, strength 25, and strength 100, and require increased peripheral
decoded error at strength 100 relative to 25 in addition to preferential preservation of the gaze core.

## Compare quality and network usage

Use the same scene, resolution, frame rate, codec, rate control, and gaze trace for each comparison.
Start with gaze disabled at the usual client bitrate. Repeat with gaze enabled at 100%, 75%, and 50%
of that bitrate, keeping audio and FEC settings constant. Include detailed text, motion, rapid gaze jumps,
and tracking loss. Check corners and mismatched display/stream aspect ratios for coordinate alignment.

Record actual network bytes over equal-duration runs using the host interface counters or packet capture,
as well as client statistics for frame rate, loss, and latency. Avoid unrelated traffic in the measurement.
Compare decoded gaze-region crops against the source and inspect peripheral artifacts and the time needed
for detail to recover after gaze movement. For repeatable source/decoded recordings, crop matching gaze
regions per frame and compare PSNR or SSIM alongside visual inspection.

The configured bitrate target and VBV behavior are preserved. A constant bitrate stream may consume the
same bandwidth even when quality allocation changes. Claim savings only when a lower measured network
rate retains acceptable gaze quality; no fixed reduction percentage is guaranteed.
GPU encoding and comparative measurements require a real render device and streaming client.

## Other backends

The initial implementation submits ROI only to VA-API AV1, HEVC, and H.264 encoders whose capabilities pass
the runtime checks. Sunshine's Wayland capture backend is independent of this encoding feature.

- Native Windows NVENC exposes per-picture QP maps and would need its own map builder and capability handling.
- Linux NVENC uses FFmpeg; support requires verifying or extending the pinned wrapper's ROI handling.
- Intel QSV has FFmpeg ROI support, with codec and hardware restrictions requiring a separate adapter.
- Software x264/x265 accept FFmpeg ROI metadata when their required adaptive quantization is enabled;
  these are possible validation paths, with CPU performance costs.
- AMD AMF, Vulkan Video, VideoToolbox, and software AV1 need separate backend/API investigation.

These backends continue ordinary encoding in this version.
