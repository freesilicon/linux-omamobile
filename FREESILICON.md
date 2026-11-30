# FreeSilicon Linux Kernel (`linux-omamobile`)

Clean-room downstream fork of [Omamobile](https://omamobile.org)'s mainline Linux (`v7.3`) kernel, adding bring-up, PowerVR Volcanic GPU support, memory-fabric DVFS, and zero-copy inter-IP synchronization for **Google Pixel 10 (`laguna`: `mustang` Pro XL & `rango` Pro Fold)** alongside upstream Tensor Pixel devices.

Upstream Linux kernel documentation remains untouched in [`README`](README) so rebases stay clean.

---

## Key FreeSilicon Additions

| Subsystem | Branch / PR | Summary |
| --- | --- | --- |
| **Laguna 3-Bus Memory-Fabric OPP & Dynamic CDM Stride** | [`laguna/cpufreq-dvfs` (`#3`)](https://github.com/freesilicon/linux-omamobile/pull/3) | `google-lga-mem-fabric` voting across `GMC + MEMSS + FABHBW` devfreq rails + `cdm_tasks_stride=0` default (**`3.66x`** Vulkan LLM decode lift at the `3148/800/711` knee, clean idle drop to `198/409/178/172 MHz`, `checkpatch --strict 0/0`, `W=1 -Werror 0/0`). |
| **Event-Driven `iif` DMA-Fence Bridge** | [`omamobile` (`#2`)](https://github.com/freesilicon/linux-omamobile/pull/2) | `soc/google/iif` clean-room DMA-fence bridge enabling zero-copy GPU <-> TPU synchronization across unified RAM. |
| **Laguna GPU PFSM DVFS & Thermal Cooling** | [`laguna/cpufreq-dvfs` (`#1`)](https://github.com/freesilicon/linux-omamobile/pull/1) | PowerVR Volcanic `DXT-48-1536` PFSM clock provider, `devfreq` governor, and thermal cooling hooks. |
| **Laguna Device Bring-Up** | `laguna/phase3-ufs-wifi-battery`, `laguna/phase4-pvr-volcanic`, `laguna/phase5-aoc-audio-bt` | Pixel 10 (`mustang` / `rango` dual-panel Fold `DSI-1` + `DSI-2`) display, touch, UFS, PCIe/Wi-Fi, PowerVR Volcanic DRM (`pvr_laguna`), and AoC audio/BT enablement. |

---

## Related FreeSilicon Stack

- **[freesilicon/mesa](https://github.com/freesilicon/mesa)** — Clean-room Mesa PowerVR Volcanic (`DXT-48-1536`) Vulkan compute (`15.12 t/s` zero-env `llama.cpp`, beating stock Android `14.89 t/s`) & Zink/Hyprland bring-up.
- **[freesilicon/freepvr](https://github.com/freesilicon/freepvr)** — Clean-room Volcanic `FreeUSC` ISA & `FreeCS` command-stream specs and offline validators.
- **[freesilicon/freetpu](https://github.com/freesilicon/freetpu)** — Clean-room bare-metal EdgeTPU (`/dev/edgetpu-soc`) & Cloud TPU C11/C++17 runtime (`zero` vendor `.so`).
- **[freesilicon/freesched](https://github.com/freesilicon/freesched)** — Cross-vendor zero-copy `DMA-BUF`/`AHardwareBuffer` runtime & `ggml` scheduler (Google Tensor + Qualcomm Snapdragon).
- **[freesilicon/omamobile](https://github.com/freesilicon/omamobile)** — Arch Linux ARM + Hyprland + Omarchy device packaging for Pixel 10 (`mustang`/`rango`).

---

## License

Linux kernel GPL-2.0-only (see [`COPYING`](COPYING)).
