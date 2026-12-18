
# libfprint-cs9711 (Enhanced Chipsailing CS9711 Driver & Matcher)

An enhanced `libfprint` fork for the **Chipsailing CS9711** (`2541:0236` / `2541:9711`) small-area capacitive fingerprint sensor (`68×118`, 500 DPI), with OpenCV 4 & OpenCV 5 support.

## Upstream Lineage & Credits

This repository is forked from and builds directly upon the community effort around CS9711 and `libfprint`:
- Upstream [`libfprint`](https://gitlab.freedesktop.org/libfprint/libfprint) & [SIGFM MR !530](https://gitlab.freedesktop.org/libfprint/libfprint/-/merge_requests/530) (LGPL-2.1-or-later)
- [`thankarezos/libfprint-CS9711`](https://github.com/thankarezos/libfprint-CS9711) (`cs9711-rebase` base)
- [`archeYR/libfprint-CS9711`](https://github.com/archeYR/libfprint-CS9711) (successor to [`ddlsmurf/libfprint-CS9711`](https://github.com/ddlsmurf/libfprint-CS9711)) and community PRs/issues `#3`, `#13`, `#14`, `#16`
- Press-loop settling and USB re-enumeration findings from [`cwt/libfprint-CS9711`](https://github.com/cwt/libfprint-CS9711) and [`wl2776/libfprint-CS9711`](https://github.com/wl2776/libfprint-CS9711)

## Key Improvements

### 1. Driver Stability & Always-On Lock Screen Support (`cs9711.c`, `fp-print.c`)
- **No spurious overheating timeouts (`temp_hot_seconds = -1`)**: Disables `libfprint`'s default 180 s software timer model so always-on lock screens (Noctalia, greetd, GDM, KDE, etc.) no longer hit `Device disabled to prevent overheating`.
- **Fully asynchronous USB Bulk OUT**: Replaces synchronous bulk OUT calls with async transfers, eliminating `fprintd` deadlocks during mid-operation cancellations.
- **Clean deactivation & zero USB re-enumeration**: Drains stale IN bytes on activation, avoids interrupting in-flight 8-byte `INIT` handshakes, and avoids sending idle `0x02` sleep commands on teardown.
- **Press-loop with Frame Settling & Quality Gate**:
  - `0 ms` delay on initial scan (replaces the `1500 ms` startup wait).
  - Skips blurred/partial first-contact landing frames and selects the steadiest full-contact frame (~180–350 ms), with a quality-checked fallback for quick taps.
  - Rejects blank/partial accidental touches (`FP_DEVICE_RETRY_CENTER_FINGER`) without consuming PAM retry attempts or polluting enrolled templates.
- **`fp_print_equal()` SIGFM guard**: Prevents `g_assert_not_reached()` crashes on `FPI_PRINT_SIGFM` prints.

### 2. Enhanced Recognition Matcher (`sigfm.cpp`, `img-info.hpp`)
Replaces the buggy stock SIGFM matcher (`match::operator<` duplicate-dropping bug + unbounded $O(n^4)$ pair check) with a fast, deterministic 2-stage pipeline (~3 ms extract, ~3.7 ms/pair):
1. **Foreground ROI mask**: Suppresses bright unpressed air areas and 1–2 px sensor border artifacts.
2. **Local contrast normalization + CLAHE + 2× bicubic upscaling**: Normalizes dry, wet, and heavy-pressure captures into a uniform ridge representation.
3. **RootSIFT + Spatial-Exclusion Distinctiveness Ratio**: Prevents SIFT multi-scale duplicates from suppressing genuine minutiae while rejecting repetitive parallel ridge points.
4. **Top-K 2D Rigid Pose + Kabsch Refinement + Dense Ridge NCC + 8-Direction Peak Sharpness**: Stores a compact `int8` bandpass ridge map (~8 KB/frame, `-128` sentinel for background mask) and verifies sub-pixel aligned ridge correlation and peak sharpness to prevent parallel-stripe false accepts.

> **Breaking template format change**: Templates use magic `REV5` (`0x52455635`) and are not compatible with stock SIGFM templates. Run `fprintd-delete "$USER"` and `fprintd-enroll` (20 touches) after upgrading.

## Build & Install

### Arch Linux / CachyOS / Manjaro / EndeavourOS (`PKGBUILD`)

```bash
git clone https://github.com/delbertbeta/libfprint-cs9711.git
cd libfprint-cs9711/packaging/arch
makepkg -si
sudo systemctl restart fprintd
```

### Generic Linux (Meson / Ninja)

```bash
meson setup build \
  -Ddrivers=cs9711 \
  -Dudev_rules=disabled -Dudev_hwdb=disabled \
  -Ddoc=false -Dinstalled-tests=false -Dgtk-examples=false \
  -Dintrospection=false
meson compile -C build
./build/libfprint/sigfm/sigfm-tests
meson test -C build --no-rebuild fpi-device fpi-ssm fpi-assembling
sudo meson install -C build
```

> Supports both `opencv4` and `opencv5` automatically via pkg-config.

**No warranty or security guarantee is provided; evaluate FAR/FRR on your own hardware before relying on biometric authentication for sensitive use cases.**

# Original `README.md` left below
<hr />

<div align="center">

# LibFPrint

*LibFPrint is part of the **[FPrint][Website]** project.*

<br/>

[![Button Website]][Website]
[![Button Documentation]][Documentation]

[![Button Supported]][Supported]
[![Button Unsupported]][Unsupported]

[![Button Contribute]][Contribute]
[![Button Contributors]][Contributors]

</div>

## History

**LibFPrint** was originally developed as part of an
academic project at the **[University Of Manchester]**.

It aimed to hide the differences between consumer
fingerprint scanners and provide a single uniform
API to application developers.

## Goal

The ultimate goal of the **FPrint** project is to make
fingerprint scanners widely and easily usable under
common Linux environments.

## License

`Section 6` of the license states that for compiled works that use
this library, such works must include **LibFPrint** copyright notices
alongside the copyright notices for the other parts of the work.

**LibFPrint** includes code from **NIST's** **[NBIS]** software distribution.

We include **Bozorth3** from the **[US Export Controlled]**
distribution, which we have determined to be fine
being shipped in an open source project.

## Get in *touch*

 - [IRC] - `#fprint` @ `irc.oftc.net`
 - [Matrix] - `#fprint:matrix.org` bridged to the IRC channel
 - [MailingList] - low traffic, not much used these days

<br/>

<div align="right">

[![Badge License]][License]

</div>


<!----------------------------------------------------------------------------->

[Documentation]: https://fprint.freedesktop.org/libfprint-dev/
[Contributors]: https://gitlab.freedesktop.org/libfprint/libfprint/-/graphs/master
[Unsupported]: https://gitlab.freedesktop.org/libfprint/wiki/-/wikis/Unsupported-Devices
[Supported]: https://fprint.freedesktop.org/supported-devices.html
[Website]: https://fprint.freedesktop.org/
[MailingList]: https://lists.freedesktop.org/mailman/listinfo/fprint
[IRC]: ircs://irc.oftc.net:6697/#fprint
[Matrix]: https://matrix.to/#/#fprint:matrix.org

[Contribute]: ./HACKING.md
[License]: ./COPYING

[University Of Manchester]: https://www.manchester.ac.uk/
[US Export Controlled]: https://fprint.freedesktop.org/us-export-control.html
[NBIS]: http://fingerprint.nist.gov/NBIS/index.html


<!---------------------------------[ Badges ]---------------------------------->

[Badge License]: https://img.shields.io/badge/License-LGPL2.1-015d93.svg?style=for-the-badge&labelColor=blue


<!---------------------------------[ Buttons ]--------------------------------->

[Button Documentation]: https://img.shields.io/badge/Documentation-04ACE6?style=for-the-badge&logoColor=white&logo=BookStack
[Button Contributors]: https://img.shields.io/badge/Contributors-FF4F8B?style=for-the-badge&logoColor=white&logo=ActiGraph
[Button Unsupported]: https://img.shields.io/badge/Unsupported_Devices-EF2D5E?style=for-the-badge&logoColor=white&logo=AdBlock
[Button Contribute]: https://img.shields.io/badge/Contribute-66459B?style=for-the-badge&logoColor=white&logo=Git
[Button Supported]: https://img.shields.io/badge/Supported_Devices-428813?style=for-the-badge&logoColor=white&logo=AdGuard
[Button Website]: https://img.shields.io/badge/Homepage-3B80AE?style=for-the-badge&logoColor=white&logo=freedesktopDotOrg
