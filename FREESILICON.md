# FreeSilicon Linux Kernel (`linux-omamobile`)

Clean-room downstream fork of [Omamobile](https://omamobile.org)'s mainline Linux (`v7.3`) kernel, adding bring-up, PowerVR Volcanic GPU support, memory-fabric DVFS, and zero-copy inter-IP synchronization for **Google Pixel 10 (`laguna`: `mustang` Pro XL & `rango` Pro Fold)**, staged **Google Pixel 11 (`malibu`, Tensor G6)** topology, and upstream Tensor Pixel devices.

Upstream Linux kernel documentation remains untouched in [`README`](README) so rebases stay clean.

---

## Key FreeSilicon Additions

| Subsystem | Branch / PR | Summary |
| --- | --- | --- |
| **Laguna 3-Bus Memory-Fabric OPP & Dynamic CDM Stride** | [`laguna/cpufreq-dvfs` (`#3`)](https://github.com/freesilicon/linux-omamobile/pull/3) | `google-lga-mem-fabric` voting across `GMC + MEMSS + FABHBW` devfreq rails + `cdm_tasks_stride=0` default (**`3.66x`** Vulkan LLM decode lift at the `3148/800/711` knee, clean idle drop to `198/409/178/172 MHz`, `checkpatch --strict 0/0`, `W=1 -Werror 0/0`). |
| **Event-Driven `iif` DMA-Fence Bridge** | [`omamobile` (`#2`)](https://github.com/freesilicon/linux-omamobile/pull/2) | `soc/google/iif` clean-room DMA-fence bridge enabling zero-copy GPU <-> TPU synchronization across unified RAM. |
| **Laguna GPU PFSM DVFS & Thermal Cooling** | [`laguna/cpufreq-dvfs` (`#1`)](https://github.com/freesilicon/linux-omamobile/pull/1) | PowerVR Volcanic `DXT-48-1536` PFSM clock provider, `devfreq` governor, and thermal cooling hooks. |
| **Malibu Topology, Retail GXP Guard & Path C** | `feat/malibu-dt-gxp-mcu-pathc` | Clean-room `mbu.dtsi` Laguna -> Malibu delta (128 KiB SMMUv3 windows + MMU-700 PMCG, `santafe` 5 host SIDs + 3 guest mailboxes, 2-core `gxp-mbu` at `1190.4 MHz`, 3-region GPU, GSA SID `0x8701`), fail-closed retail `work_mode=direct` guard, and the `malibu_path_c.config` RAM-boot fragment. See [Malibu (Pixel 11)](#malibu-pixel-11-tensor-g6). |
| **Laguna Device Bring-Up** | `laguna/phase3-ufs-wifi-battery`, `laguna/phase4-pvr-volcanic`, `laguna/phase5-aoc-audio-bt` | Pixel 10 (`mustang` / `rango` dual-panel Fold `DSI-1` + `DSI-2`) display, touch, UFS, PCIe/Wi-Fi, PowerVR Volcanic DRM (`pvr_laguna`), and AoC audio/BT enablement. |

---

## Malibu (Pixel 11, Tensor G6)

### Laguna -> Malibu delta (`arch/arm64/boot/dts/exynos/google/mbu.dtsi`)

`mbu.dtsi` describes the CPUs, PSCI idle states, GICv3, timer and reserved-memory carveouts, which are live, and one UART and two watchdogs that a board can enable. All other device nodes stay disabled until they have been tried on hardware. `mbu-kodiak.dts` is the first board file: see [Minimal first boot](#minimal-first-boot-mbu-kodiakdts).

| Block | Laguna | Malibu |
| --- | --- | --- |
| SMMUv3 window | `0x40000` (256 KiB) | `0x20000` (128 KiB), plus `6` MMU-700 TCU PMCG nodes (`+0x02000` / `+0x22000`) and `28` TBU PMCG nodes (`TBU +0x02000` / `+0x12000`, `arm,smmu-v3-pmcg`) across all six controllers (`amb`, `disp`, `gpu`, `tpu`, `aurdsp`, `med`; interrupts wired through the SGIA aggregators, power domains as in the stock DT) |
| SMMU bases | `tpu 0x36200000`, `aur 0x385c0000`, `amb 0x5b80000`, `dpu 0xed80000`, `ispfe 0xfd00000`, `inf 0x35100000` | `tpu 0x36100000`, `aurdsp 0x385be000`, `amb 0x4190000`, `disp 0xf190000`, `med 0x3d190000`, `inf` removed (`gpu 0x34c00000` unchanged) |
| EdgeTPU | `buenos`: 2 regions, 10 host SIDs, 20 MiB `tpu_fw` | `santafe`: 5 regions, host SIDs `0x00/0x10/0x40/0x80/0x90`, 3 guest mailboxes (`0x36514000/8000/c000`), 10 MiB host + 3 x 2 MiB guest firmware |
| Preserved | `gcip-dma-window 0x84000000 + 0xf7bf00000`, IIF tables `0xa1360000`/`0xa1380000`, GXP carveouts, `gpu_fw@b9f00000` | unchanged |
| Aurora DSP | `gxp-lga`, 3 cores, top OPP 1065.6 MHz | `gxp-mbu`, 2 cores (`core0`, `core1`), top OPP 1190.4 MHz, `aurdsp_smmu` SID `0x0` |
| GPU / GSA | 8 GPU regions, `gpu_pf_state@34813000`, GSA SID `0x8201` | 3 regions (`rgx`, `mba_glue`, `mba_client`), `gpu_pf_state@34812000`, GSA SID `0x8701`, `gsa-gme` `0x7b8000` |

### Minimal first boot (`mbu-kodiak.dts`)

`mbu-kodiak.dtb` has only what a kernel needs to reach an initramfs: 7 CPUs, PSCI, GICv3, the arch timer, `serial0`, ramoops and the watchdogs. Nothing in it depends on the CPM firmware. **It has not been booted on hardware.**

- **Log:** ramoops at `0x95200000` is the main one (2 MiB console, 2 MiB pmsg). `malibu_path_c.config` builds pstore in for this. The bootloader leaves the UART console off, so the UART may turn out to be unclocked. If the boot stops before anything reaches ramoops, try without `earlycon`.
- **DRAM:** `memory@80000000` is an empty placeholder. The bootloader fills it in and adds the other banks.
- **Watchdogs:** `wdt0` (24 s, the secure firmware saves the CPUs' call stacks) and `wdt1` (30 s, resets the SoC), with `drivers/watchdog/mbu_wdt.c`. If the bootloader leaves one running, the driver takes it over and the kernel pings it until userspace opens `/dev/watchdogN`. If not, it stays off, unlike with the stock driver. The log says `left running by the bootloader, taking over` or `not running` for each. If neither line is in the log, the boot stopped before the driver.
- **Open question:** whether the bootloader accepts this DTB.

### SGIA interrupt aggregators (`drivers/irqchip/irq-google-sgia.c`)

On Malibu the SMMU and PMCG interrupts do not reach the GIC directly. They go through `google,pulse-sgia` and `google,level-sgia` blocks, which merge up to 32 lines each and are chained up to three deep. `CONFIG_GOOGLE_SGIA_IRQ` drives both types.

`mbu.dtsi` has the 41 aggregators between the GIC and the 6 SMMUs and 33 PMCGs. The 34th PMCG (`gpca`) has no interrupt in the stock DT. The aggregators, SMMUs and PMCGs are all disabled: most sit in a power domain that only the CPM firmware can turn on, and an access while it is off is fatal.

### CPM, GSA and GPU performance states

The drivers below are in place, and `mbu.dtsi` has their nodes, all disabled. **None of this has run on hardware.** It was tested against software models of the registers and firmware.

| Piece | Driver | What it does |
| --- | --- | --- |
| MBA mailbox | `drivers/mailbox/google-mba-ctrl.c` | `google,mba-ctrl` in non-queue mode (GSA) and queue mode (CPM, `queue-mode`). No doorbells. |
| CPM firmware | `drivers/soc/google/mbu-cpm.c` | Transactions with a 3 s limit. Service 14 gives the frequency table of each DVFS domain. Service `0x14` is MBFS, the CPM's file system of settings. |
| CPM power domains | `drivers/pmdomain/google/mbu-cpm-pd.c` | The subsystems (`sswrp_*`) that `mbu.dtsi` has devices in: `aurdsp`, `codec_3p`, `dpu`, `g2d`, `gcv`, `gpu`, `hsio_n`, `hsio_s`, `ispbe`, `ispfe`, `pcie`, `tpu`. |
| GSA | `drivers/soc/google/gsa.c` | `google,mbu-gsa` uses the MBA mailbox. gs201 and zumapro keep the Samsung one. `gsa_load_fw_image_pq()` loads images with the `0x5000`-byte v2 header. |
| GPU clock | `drivers/clk/google/clk-mbu-gpu-pf-state.c` | GPU rate and the memory and fabric vote that goes with it. Level 0 is the fastest. |
| GPU core logic | `drivers/pmdomain/google/mbu-gpu-core-logic.c` | The inner one of the GPU's two power domains. |

- **Power domains:** the `cpm` node is the provider, as in `power-domains = <&cpm MBU_CPM_PD_GPU>`. A domain is switched by writing 1 or 0 to its MBFS file under `syspm/clients/vm1`. The write returns `-EAGAIN` when the CPM starts to switch, and the CPM reports the end with a message of its own. The driver then reads the file back, and takes only a 1 as "on". Without that within 3 s it takes its vote back and returns an error, so the devices in the domain do not probe or resume. Nothing panics.
- **Domains that stay on:** `sswrp_hsio_s` (UFS). The driver does not touch the subsystems that have no node with a power domain, such as `lsio_s` with the boot UART.
- **Domains that go off:** once every device that uses the CPM has probed, Linux turns off the domains that the bootloader left on and nobody uses. `pd_ignore_unused` does not prevent that. An enabled consumer without a driver does, such as `gpu0`.
- **First boot:** enable `cpm_mba_syscon`, `cpm_req_mba`, `cpm_resp_mba`, `cpm` and `gpu0`, which has no driver yet, and look at `/sys/kernel/debug/pm_genpd/pm_genpd_summary`. Then add `gpu_core_logic_pd` and `gpu_pf_state`.
- The GSA needs `gsa_mba_syscon`, `gsa_ap_0_mba` and `amb_smmu` with its interrupt aggregator.
- The mailbox alone can authenticate firmware for the TPU, DSP and AoC. Starting them goes through Trusty.

### Retail `work_mode=mcu` vs `direct`

- Retail Malibu runs Aurora in `work_mode=mcu`, which is the `gxp_scratchpad` default. GSA authenticates the MCU firmware from a `0x5000`-byte v2 `_pq` header over the GSA MBA mailbox.
- TZPC keeps the Aurora Core 0 CSR block (`PA 0x38a04004`) secure-only on retail firmware. A non-secure AP access raises an immediate access-control warm reset, so the AP must never touch it on retail firmware.
- For `google,gxp-mbu` devices, `gxp_scratchpad_init()` refuses `work_mode=direct` with `-EPERM` and logs the reason. It only allows direct mode after an explicit opt-in: the `allow_retail_direct_mode=1` module parameter or the `google,allow-retail-direct-mode` DT property (`drivers/soc/google/gxp/dts/gxp-retail-direct-optin.dtso`). Only opt in on firmware that programs the TZPC non-secure, and only with `gxp-direct-scratchpad.dtso` merged into the boot-time DTB.
- Non-retail compatibles (`google,gxp-aurora`) keep their existing direct-mode behaviour.
- Guard scope in this tree: `drivers/soc/google/gxp/` has no platform driver, probe routine or Aurora CSR mapping, and nothing in-tree outside that directory calls its API. The only entrypoint that maps or allocates direct-mode memory is the exported `gxp_scratchpad_init()`. It takes the lifecycle mutex and calls `gxp_scratchpad_init_locked()`, which returns early for `work_mode=mcu`. Otherwise it runs `gxp_check_direct_mode_allowed()` before it parses DT ranges, calls `request_mem_region()` or `memremap()`, or allocates and DMA-maps fallback pages.
- The other exported calls only work on a region that `gxp_scratchpad_init()` has already activated. On an inactive region, `acquire`, `dma_begin`, `sync_for_cpu` and `sync_for_device` return `-ENODEV`. `release` and `dma_end` warn and do nothing, and `exit` only clears the fields. `gxp_parse_work_mode()` and the `work_mode` module parameter only parse and store the mode. KUnit (`gxp_kunit_test_inactive_region_entrypoints`) and `tests/run_host_c11_verify.sh` cover this ordering. `gxp_kunit_test_retail_init_refuses_direct` calls `gxp_scratchpad_init()` on a device whose OF node has the `google,gxp-mbu` compatible: without an opt-in it must return `-EPERM` and leave the region inactive, and with the DT opt-in it must get past the guard. The guard does not cover out-of-tree drivers that program Aurora CSRs directly; they must make the same check.

### Path C RAM boot (NS-EL1 `arm-smmu-v3`, no pKVM)

Path C runs the mainline `arm-smmu-v3` driver and the SMMUv3 PMCG PMU from non-secure EL1, with no pKVM hypervisor taking the SMMUs over for host Stage-2. It does not touch `PA 0x38a04004`.

**Boot DTB prerequisite.** Path C supplies a kernel and a config fragment only. The in-tree `mbu-kodiak.dtb` cannot produce SMMU or PMCG devices: its `arm,smmu-v3` and `arm,smmu-v3-pmcg` nodes, and the interrupt aggregators they need, are `status = "disabled"`. With `fastboot boot`, the kernel uses whatever DTB the bootloader passes, which is normally the stock `vendor_boot` Malibu DTB. You can also supply a complete board DTB. Either way, the SMMU and PMCG checks in step 4 apply only if the active DTB has:

- enabled (`okay`) `arm,smmu-v3` MMU-700 nodes with their interrupt or MSI routing, clocks and power domains; and
- for the PMCG check, enabled `arm,smmu-v3-pmcg` nodes with their own interrupt routing.

The in-tree PMCG nodes place TCU counter page 1 at SMMU base `+0x22000` and TBU counter page 1 at TBU base `+0x12000` (`+0x10000` above page 0), matching the MMU-700 layout used when `SMMU_PMCG_CFGR.RELOC_CTRS` is set. TCU page 1 lies beyond the `0x20000` (128 KiB) TCU window. The stock DT describes the same two pages. A PMCG also needs the CPM and each aggregator between it and the GIC set to `okay`. The PMCGs of `amb`, `disp` and `med` have no power domain in the stock DT, so check that their block is on first.

Stock Malibu DTBs describe the SMMUv3 instances. Whether a given build exposes them through mainline-compatible `arm,smmu-v3` bindings, and whether it includes and enables PMCG nodes, depends on the shipped DTB. If the active DTB lacks these nodes, step 4 tells you nothing about this kernel or its configuration.

1. Build: `make ARCH=arm64 defconfig malibu_path_c.config && make ARCH=arm64 Image.gz`. The fragment sets `ARM_SMMU_V3=y`, `ARM_SMMU_V3_PMU=y`, `GOOGLE_SGIA_IRQ=y`, `GOOGLE_GXP_SCRATCHPAD=y`, pstore's ramoops console and `# CONFIG_KVM is not set`.
2. Package the kernel into a boot image using the same header version as the device's stock boot image. Append `id_aa64mmfr1.vh=0` to the command line so the kernel stays at EL1 under the EL2 hyp stub. For measurement runs, also append `arm64.nomte`.
3. RAM-boot it on an owned, bootloader-unlocked device with `fastboot boot <image>`. Never `fastboot flash`; a reboot returns to the stock slot. The kernel runs on the bootloader-supplied DTB (see the boot DTB prerequisite above).
4. Check the result:
   - Check the active DTB first: `grep -rl --include=compatible -e arm,smmu-v3 -e arm,smmu-v3-pmcg /sys/firmware/devicetree/base` lists the SMMU and PMCG nodes, and each node's `status` file must be absent or read `okay`.
   - Only if enabled `arm,smmu-v3` nodes are present: confirm that each one registered with the IOMMU core. `ls -l /sys/class/iommu/` must list one `smmu3.0x<base>` entry for each enabled node, where `<base>` is the node's first `reg` address as 16 hex digits (for example `smmu3.0x0000000004190000` for `amb_smmu`). `readlink -f /sys/class/iommu/smmu3.0x<base>/device` must resolve to that node's platform device, named `<address>.<node-name>` with no leading zeros (for example `.../4190000.iommu`). arm-smmu-v3 adds this entry only after the probe succeeds, so a missing entry means that controller is not working.
   - If an expected entry is missing, use `dmesg | grep -i smmu` to find out why. This log also contains failed probes (for example an undersized MMIO range), so log output alone does not show that an SMMU works.
   - Only if enabled `arm,smmu-v3-pmcg` nodes are present: `ls /sys/bus/event_source/devices/ | grep smmuv3_pmcg` lists the PMCG PMUs.
   - Regardless of the DTB: `cat /sys/module/gxp_scratchpad/parameters/work_mode` reports `mcu`.

### Hardware MTE & `CONFIG_KASAN_HW_TAGS` bring-up contract (Malibu)

When kernel MTE support and detected CPU MTE capability are both active (`system_supports_mte() == true`, i.e., without `arm64.nomte`), upstream `v7.3` (`7.3.0-rc6` in this fork) arm64 rules and this fork's downstream GXP scratchpad driver establish the following UAPI and DMA invariants across PowerVR DRM, `dma-buf`/heaps, AoC ALSA, and GXP:

1. **No `PROT_MTE` on accelerator or DMA-BUF `mmap`s (`VM_MTE_ALLOWED=0`)**: `arch_calc_vm_flag_bits()` (`arch/arm64/include/asm/mman.h`) grants `VM_MTE_ALLOWED` only to anonymous, hugetlb, and shmem mappings. For an otherwise valid `PROT_MTE` request, `arch_validate_flags()` rejects `mmap(..., PROT_MTE)` with `-EINVAL` before `.mmap()` runs on `dma-buf` (`system_heap`, `cma_heap`, `udmabuf`), PowerVR DRM GEM (`pvr_gem_mmap`), and AoC PCM (`snd_aoc_pcm_mmap`), and `mprotect(..., PROT_MTE)` rejects against the existing VMA without invoking `.mmap()`. Userspace callers must omit `PROT_MTE` and request only the access permissions they need (for example `PROT_READ` on an `O_RDONLY` fd, or `PROT_READ | PROT_WRITE`).
2. **Keep `PR_TAGGED_ADDR_ENABLE` (`TIF_TAGGED_ADDR`) asserted for `ioctl` callers**: `PR_TAGGED_ADDR_ENABLE` opts the thread into the arm64 tagged-address ABI so `access_ok()` (`arch/arm64/include/asm/uaccess.h`) strips the top byte only from its bounds-check copy while kernel user-copy helpers receive the original tagged pointer (under Linux arm64 MTE semantics, kernel accesses to user memory are unchecked in `PR_MTE_TCF_NONE`/`PR_MTE_TCF_ASYNC` and best-effort checked in `PR_MTE_TCF_SYNC`). In-tree `drivers/gpu/drm/imagination/pvr_drv.c` (`pvr_get_uobj`, `pvr_set_uobj`, `pvr_get_uobj_array`, `pvr_set_uobj_array`), `pvr_context.c`, and `pvr_job.c` pass `u64_to_user_ptr()` directly to user-copy helpers and must **not** call `untagged_addr()` before user copies; userspace threads passing tagged heap/stack pointers to `DRM_IOCTL_PVR_*` must not clear `PR_TAGGED_ADDR_ENABLE` via `prctl(PR_SET_TAGGED_ADDR_CTRL, 0L, 0L, 0L, 0L)`.
3. **Use `untagged_addr()` strictly for address-keyed VMA or cache lookups**: `pin_user_pages()` / `get_user_pages()` normalize addresses internally (`mm/gup.c`), so any driver performing a pre-GUP `find_vma()` or address-keyed RB-tree/cache lookup on a CPU user VA must apply `untagged_addr()` only to the lookup key while preserving the original value for ABI validation (`access_ok()`) and user accesses.
4. **GXP direct-mode & `CONFIG_KASAN_HW_TAGS` DMA hygiene**: Independent of `kasan=on`, this fork's `drivers/soc/google/gxp/gxp-scratchpad.c` requires `no-map` `reserved-memory` for WC DT scratchpads (`MEMREMAP_WC`), maps fallback pages via `vmap(..., VM_MAP, PAGE_KERNEL)` (a non-`VM_ALLOC` mapping that hardware KASAN skips tagging), and validates DMA translations against the original pages to reject SWIOTLB bouncing. Any future driver doing linear-map DMA maintenance under `CONFIG_KASAN_HW_TAGS` must preserve `kasan_reset_tag()` / `phys_to_virt()` untagged-kernel semantics.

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
