/* SPDX-License-Identifier: MIT */
#ifndef NTASI_APPLE_MCA_AUDIO_H
#define NTASI_APPLE_MCA_AUDIO_H

/*
 * AppleMcaAudio -- J414s (M2 Pro / T6020) speaker and jack audio adapter.
 *
 * KMDF hardware bring-up driver.  This is deliberately NOT yet a PortCls audio
 * endpoint: see README.md, "What this driver is and is not", for the model
 * decision and for the exact PortCls integration spec that goes on top of it.
 * drivers/AppleMcaAudio/README.md carries every register and constant.
 *
 * SAFETY: this driver never unmutes the internal speaker amplifiers and never
 * starts the render DMA unless ALL of the following hold:
 *   - the ACPI _DSD carries ntasp,mca-allow-render = 1, and
 *   - the service's registry key carries AllowSpeakerRender = 1, and
 *   - the voice-coil thermal supervisor in AppleMcaSpeakerSafety.{c,h} is
 *     armed, untripped, and has been fed a live I/V sense block within the
 *     last NTASI_SPKSAFE_LEASE_MS.
 * The first two default to absent/0 and the third starts closed.
 *
 * A fourth gate decides whether any of that is AUDIBLE:
 * NTASI_SPKSAFE_OUTPUT_AUTHORISED is compiled in as 0, and while it is, the
 * supervisor pins every amplifier's attenuation at the locked value regardless
 * of what any caller asks for.  So the three gates above decide whether the
 * hardware runs, and that one decides whether anyone can hear it.  See
 * AppleSpeakerSafetyCore.h, README.md and SPEAKER_SAFETY.md section 7.
 */

#include <ntddk.h>
#include <wdf.h>
#include <acx.h>

#include "AppleAdmacCore.h"
#include "AppleCs42l84Core.h"
#include "AppleMcaCaptureCore.h"
#include "AppleMcaCore.h"
#include "AppleMcaDmaCore.h"
#include "AppleMcaIoctl.h"
#include "AppleMcaRenderCore.h"
#include "AppleMcaCrossoverCore.h"
#include "AppleMcaSgv2Core.h"
#include "AppleAtspCore.h"
#include "AppleNcoCore.h"
#include "AppleSpeakerSafetyCore.h"
#include "AppleTas2764Core.h"
#include "AppleTas5770Core.h"
#include "../AppleDart/AppleDartRuntimeCore.h"

#define NTASI_MCA_POOL_TAG 'aCMA' /* "AMCa" */

/* Number of _CRS memory resources AppleMcaEvtStartDevice requires, in order. */
#define NTASI_MCA_RES_MCA_CLUSTERS 0u
#define NTASI_MCA_RES_MCA_SWITCH   1u
#define NTASI_MCA_RES_ADMAC        2u
#define NTASI_MCA_RES_NCO          3u
#define NTASI_MCA_RES_PMGR_EAST    4u
#define NTASI_MCA_RES_I2C1         5u
#define NTASI_MCA_RES_I2C3         6u
#define NTASI_MCA_RES_GPIO_AP      7u
#define NTASI_MCA_RES_REQUIRED     8u
/* Ninth window: the ADT /arm-io/mca-switch clock-mux registers.
 * See drivers/AppleMcaAudio/README.md section 3 -- its address is not derivable
 * from the Linux DT, so this driver treats it as optional and fails open. */
#define NTASI_MCA_RES_CLK_MUX      8u
/*
 * Windows 9..11 are what the CAPTURE paths need, and they are all-or-nothing:
 * an SSDT either publishes the whole set or publishes none of them.  Because
 * the resource list is matched positionally, a partial set would silently
 * shift the meaning of every index after the gap, so
 * AppleMcaMapResources() accepts exactly 8, 9 or 12 windows and refuses to
 * guess about anything in between.
 *
 *    9: i2c2, 0x39b048000 + 0x4000     -- the CS42L84 jack codec at 0x4b
 *   10: pinctrl_nub, 0x29e1f0000 + 0x4000 -- the codec's reset line is pin 8
 *   11: sio_dart, 0x39b008000 + 0x4000 -- ADMAC's IOMMU; its stream is SID 2
 */
#define NTASI_MCA_RES_I2C2         9u
#define NTASI_MCA_RES_GPIO_NUB     10u
#define NTASI_MCA_RES_SIO_DART     11u
#define NTASI_MCA_RES_CAPTURE_SET  12u
#define NTASI_MCA_RES_MAX          12u

/* pmgr_east power-state register offsets (docs section 2). */
#define NTASI_MCA_PS_SIO             0x1C0u
#define NTASI_MCA_PS_I2C1            0x208u
#define NTASI_MCA_PS_I2C2            0x210u
#define NTASI_MCA_PS_I2C3            0x218u
#define NTASI_MCA_PS_AUDIO_P         0x270u
#define NTASI_MCA_PS_SIO_ADMA        0x278u
#define NTASI_MCA_PS_MCA0            0x398u
#define NTASI_MCA_PS_MCA1            0x3A0u
#define NTASI_MCA_PS_MCA2            0x3A8u
/*
 * ps_mca3 exists in the PMGR register map but the live ADT instantiates only
 * mca0/mca1/mca2 on this machine: there is no fourth cluster to power.  The
 * offset is recorded so nobody re-derives it, and is deliberately never used.
 */
#define NTASI_MCA_PS_MCA3_UNUSED     0x3B0u
#define NTASI_MCA_PMGR_WINDOW_OFFSET 0u
#define NTASI_MCA_NCO_REF_HZ         NTASI_NCO_J414S_REF_HZ

/* T6030 (J514s) PMGR offsets from 0x350700000 and 900 MHz NCO ref clock. */
#define NTASI_MCA_T6030_PS_SIO             0x1B8u
#define NTASI_MCA_T6030_PS_I2C1            0x1F8u
#define NTASI_MCA_T6030_PS_I2C2            0x200u
#define NTASI_MCA_T6030_PS_I2C3            0x208u
#define NTASI_MCA_T6030_PS_AUDIO_P         0x248u
#define NTASI_MCA_T6030_PS_SIO_ADMA        0x2D8u
#define NTASI_MCA_T6030_PS_MCA0            0x308u
#define NTASI_MCA_T6030_PS_MCA1            0x388u
#define NTASI_MCA_T6030_PS_MCA2            0x390u
#define NTASI_MCA_T6030_PMGR_WINDOW_OFFSET 0x1F8u
#define NTASI_MCA_T6030_NCO_REF_HZ         900000000u

/* T8103 (J313) PMGR offsets from pmgr reg[0] = 0x23b700000 (live IODeviceTree). */
#define NTASI_MCA_T8103_PS_SIO_BUSIF 0x01C0u
#define NTASI_MCA_T8103_PS_SIO       0x01C8u
#define NTASI_MCA_T8103_PS_I2C1      0x01F8u
#define NTASI_MCA_T8103_PS_I2C2      0x0200u
#define NTASI_MCA_T8103_PS_I2C3      0x0208u
#define NTASI_MCA_T8103_PS_AUDIO_P   0x0228u
#define NTASI_MCA_T8103_PS_SIO_ADMA  0x0230u
#define NTASI_MCA_T8103_PS_MCA0      0x02B8u
#define NTASI_MCA_T8103_PS_MCA1      0x02C0u
#define NTASI_MCA_T8103_PS_MCA2      0x02C8u
#define NTASI_MCA_T8103_PS_MCA3      0x02D0u

/* J313 (T8103) speaker amp reset pin on pinctrl_ap (0x23c100000 + 0x2d4). */
#define NTASI_MCA_T8103_GPIO_SPEAKER_RESET  181u
#define NTASI_MCA_T8103_SPEAKER_CLUSTER     1u /* FE: mca1a (SERDES + ADMAC ch 4) */
#define NTASI_MCA_T8103_SPEAKER_PORT_LEFT   0u /* BE: pin0 (mca0 port -> Left TAS5770L) */
#define NTASI_MCA_T8103_SPEAKER_PORT_RIGHT  1u /* BE: pin1 (mca1 port -> Right TAS5770L) */

/*
 * apple,pmgr-pwrstate register model, matching this repo's ApplePmgr driver and
 * m1n1 src/pmgr.c: TARGET_PS in bits [3:0], ACTUAL_PS in bits [7:4].
 * PS_ACTIVE == 0xf, PS_PWRGATE == 0x0.
 */
#define NTASI_MCA_PMGR_TARGET_PS_MASK  0x0000000Fu
#define NTASI_MCA_PMGR_ACTUAL_PS_MASK  0x000000F0u
#define NTASI_MCA_PMGR_ACTUAL_PS_SHIFT 4u
#define NTASI_MCA_PMGR_WAS_PWRGATED    (1u << 8)
#define NTASI_MCA_PMGR_WAS_CLKGATED    (1u << 9)
#define NTASI_MCA_PMGR_AUTO_ENABLE     (1u << 28)
#define NTASI_MCA_PMGR_PS_ACTIVE       0xFu
#define NTASI_MCA_PMGR_PS_PWRGATE      0x0u
/* m1n1 pmgr.c polls for the state change with a generous timeout. */
#define NTASI_MCA_PMGR_TIMEOUT_US      10000u

/* J414s GPIO pins on pinctrl_ap (t602x-j414-j416.dtsi:58-90). */
#define NTASI_MCA_GPIO_SPEAKER_SDZ       57u
#define NTASI_MCA_GPIO_SPEAKER_IRQ       58u
#define NTASI_MCA_GPIO_JACK_IRQ          59u
/*
 * The CS42L84's reset line is on the OTHER pin controller.  J414s overrides
 * the J314 value: `reset-gpios = <&pinctrl_nub 8>` (t602x-j414-j416.dtsi:87-90;
 * J314 used nub 4).  Confirmed first-hand by the live ADT, which resolves
 * function-reset on the codec node to nub GPIO 8.  Driving pin 8 of
 * pinctrl_ap instead would reset something else entirely.
 */
#define NTASI_MCA_GPIO_NUB_JACK_RESET    8u

/* J514s (T6030) GPIO pins from live ADT (i2c1/i2c2 function-reset/interrupts). */
#define NTASI_MCA_T6030_GPIO_SPEAKER_SDZ    171u
#define NTASI_MCA_T6030_GPIO_SPEAKER_IRQ    195u
#define NTASI_MCA_T6030_GPIO_JACK_IRQ       196u
#define NTASI_MCA_T6030_GPIO_NUB_JACK_RESET 21u
/* DT startup-delay-us on the SDZ regulator, plus tas2764.c's own 1-2 ms. */
#define NTASI_MCA_SDZ_SETTLE_US  5000u
#define NTASI_MCA_RESET_SETTLE_US 2000u

/* apple,pinctrl register model, matching this repo's AppleGpio driver. */
#define NTASI_MCA_GPIO_REG_STRIDE   4u
#define NTASI_MCA_GPIO_DATA_MASK    0x00000001u
#define NTASI_MCA_GPIO_MODE_SHIFT   1u
#define NTASI_MCA_GPIO_MODE_MASK    0x0000000Eu
#define NTASI_MCA_GPIO_MODE_OUTPUT  1u
#define NTASI_MCA_GPIO_PERIPH_MASK  0x00000060u

/* Default stream format.  48 kHz / 32-bit / 2 channels for the host-visible
 * endpoint; the six-amp TDM frame is an internal detail. */
#define NTASI_MCA_DEFAULT_RATE      48000u
#define NTASI_MCA_DEFAULT_BITS      32u
#define NTASI_MCA_DEFAULT_CHANNELS  2u

/* ---- capture geometry -------------------------------------------------- */

/*
 * The I/V sense block size is not a tuning knob: AppleSpeakerSafetyCore models
 * one block at a time and ntasi_spksafe_j414s_globals.period is 4096 frames,
 * which is what speakersafetyd reads.  A different DMA period would either
 * split a model block across two DMA periods or run the model on a partial
 * one.
 */
#define NTASI_MCA_SENSE_PERIOD_FRAMES 4096u
/*
 * Ring depth.  Three periods is 256 ms of slack against a 10 ms poll, and the
 * whole ring is one contiguous allocation, so this is also the thing that
 * decides whether the allocation succeeds at all.  Two is the fallback.
 */
#define NTASI_MCA_SENSE_PERIODS       3u
#define NTASI_MCA_SENSE_PERIODS_MIN   2u

/* The microphone endpoint's DMA period.  1024 frames is 21 ms at 48 kHz. */
#define NTASI_MCA_MIC_PERIOD_FRAMES 1024u
#define NTASI_MCA_MIC_PERIODS       4u

/* How often the capture rings are drained.  There is no interrupt: see
 * README.md, "No interrupt by design".  2 ms divides the 10 ms (480-frame)
 * render period evenly, eliminating the 8/12 ms notification beat. */
#define NTASI_MCA_CAPTURE_TIMER_MS 2u

/* ---- render geometry --------------------------------------------------- */

/*
 * The speaker render period, chosen to match the poll cadence rather than to
 * minimise latency.  512 frames is 10.7 ms at 48 kHz, so one period completes
 * per capture-timer tick and the refill never has to catch up by more than a
 * period.  Making it smaller would not reduce latency -- the 10 ms tick would
 * still dominate -- and would only mean the timer usually finds nothing to do.
 *
 * Eight periods is 85 ms of ring, which is the slack a polled path needs when
 * the tick is late.  An underrun is not a glitch here: the amplifiers keep
 * consuming whatever the ring holds, so the ring is pre-zeroed and a late
 * refill plays silence rather than the previous period again.
 */
#define NTASI_MCA_RENDER_PERIOD_FRAMES 480u
#define NTASI_MCA_RENDER_PERIODS       8u
#define NTASI_MCA_HEADPHONE_PERIOD_FRAMES 240u
#define NTASI_MCA_HEADPHONE_PERIODS       8u
#define NTASI_MCA_JACK_POLL_TICKS         50u /* 50 * 2 ms = 100 ms */

/*
 * The snapshot holds exactly one DMA period, so a verifier never has to
 * reason about a capture that started mid-period.  Stated in two headers
 * because one is the driver's geometry and the other is a published ABI;
 * these are what keep them equal.
 */
C_ASSERT(NTASI_MCA_RENDER_SNAPSHOT_FRAMES == NTASI_MCA_RENDER_PERIOD_FRAMES);
C_ASSERT(NTASI_MCA_RENDER_SNAPSHOT_CHANNELS == NTASI_SPKSAFE_SPEAKER_COUNT);

/*
 * The _DSD reply buffer, and how long the render opt-in read may take.
 *
 * 2 KiB is far more than the handful of properties MCA.asl publishes; the
 * point of the size is that a reply which does not fit is refused rather than
 * truncated, and a truncated properties package would parse as malformed and
 * fail the read closed anyway.
 */
#define NTASI_MCA_ACPI_REPLY_BYTES        2048u
#define NTASI_MCA_ACPI_EVAL_TIMEOUT_SECONDS 5u

/* Highest physical address a T8110 DART TTBR can express: 28-bit page frame
 * number shifted left by 14 (16-KiB granule) == 42-bit PA space.  Apple Silicon
 * DRAM starts at 0x100_0000_0000 (above 40 bits), so a 40-bit cap would fail
 * every contiguous allocation on real hardware. */
#define NTASI_MCA_DMA_MAX_PHYSICAL 0x3FFFFFFFFFFull

/* Per-boot telemetry.  Every field is filled during StartDevice and is the
 * evidence the hardware test order in docs section 12 asks for. */
typedef struct _NTASI_MCA_TELEMETRY {
    ULONG  ClusterCount;          /* derived from the _CRS window size */
    ULONG  AdmacImprint;          /* ADMAC REG_IMPRINT */
    ULONG  AdmacTxSramSize;
    ULONG  AdmacRxSramSize;
    ULONG  PmgrBefore[10];        /* pwrstate registers before the raise */
    ULONG  PmgrAfter[10];         /* ... and after */
    ULONG  PmgrFailedOffset;      /* first domain that would not settle, or 0 */
    ULONG  ClusterStatus[NTASI_MCA_MAX_CLUSTERS];   /* REG_STATUS read-back */
    ULONG  SyncgenStatus[NTASI_MCA_MAX_CLUSTERS];   /* REG_SYNCGEN_STATUS */
    ULONG  NcoCtrl[NTASI_MCA_MAX_CLUSTERS];         /* NCO REG_CTRL read-back */
    ULONG  AmpProbeMask;          /* bit N set if amp N answered on I2C */
    UCHAR  AmpTemp[NTASI_TAS2764_J414S_AMP_COUNT];  /* page 0 reg 0x56 raw */
    UCHAR  AmpLatchedFault[NTASI_TAS2764_J414S_AMP_COUNT]; /* reg 0x49 */
    UCHAR  AmpDvcReadback[NTASI_TAS2764_J414S_AMP_COUNT];  /* reg 0x1a */
    UCHAR  AmpGainReadback[NTASI_TAS2764_J414S_AMP_COUNT]; /* reg 0x03 */
    BOOLEAN ClkMuxWindowPresent;
    BOOLEAN RenderPermitted;
    BOOLEAN AmpsInitialised;
    /* SHUTDOWN -> MUTE with I/V sense powered up.  This is what makes the
     * twelve sense channels carry measurements instead of zeros; it makes no
     * sound.  See SPEAKER_SAFETY.md section 3.4. */
    BOOLEAN AmpsSenseArmed;
    /* MUTE -> ACTIVE.  The one state in which the machine can be audible. */
    BOOLEAN AmpsOutputActive;
    NTSTATUS LastError;

    /* ---- capture evidence ---------------------------------------------- */
    ULONG   DartParams[4];        /* PARAMS1..4 as found */
    ULONG   DartProtect;          /* PROTECT as found; bit 0 locks TCR/TTBR */
    ULONG   DartTcrBefore;        /* TCR[SID 2] as found */
    ULONG   DartTtbrBefore;       /* TTBR[SID 2] as found */
    ULONG   DartTcrAfter;
    ULONG   DartTtbrAfter;
    NTSTATUS DartStatus;          /* why the domain was or was not installed */
    NTSTATUS DmaStatus;           /* why the arena was or was not allocated */
    ULONG64 DmaArenaPhysical;
    ULONG   DmaArenaLength;
    ULONG64 SenseIova;
    ULONG64 MicIova;
    ULONG64 SensePeriodsDone;
    ULONG64 MicPeriodsDone;
    ULONG   SenseBlocksSubmitted;
    NTSTATUS SenseStatus;
    NTSTATUS JackStatus;
    ULONG   JackDeviceId;         /* 0x42a84 when the CS42L84 answered */
    UCHAR   JackRevision;
    UCHAR   JackPlugStatus;
    UCHAR   JackHeadsetType;      /* enum ntasi_cs42l84_hs_type */
    /* ---- render evidence ----------------------------------------------- */
    ULONG64 RenderIova;
    ULONG64 RenderPeriodsDone;
    ULONG64 RenderFramesWritten;
    ULONG   RenderUnderruns;      /* refills that found no client packet */
    ULONG   RenderAuthDenied;     /* refills the supervisor refused */
    /* Mapping calls that failed.  Structurally unreachable -- every argument
     * is a compile-time constant the C_ASSERTs above already bound -- and
     * counted anyway, so that if it ever does happen it is a number rather
     * than a period of silence nobody can account for. */
    ULONG   RenderMapFailures;
    NTSTATUS RenderStatus;
    BOOLEAN RenderRunning;        /* TX SERDES live and ADMAC started */
    BOOLEAN RenderCircuitCreated;
    /* PORT_ENABLES_TX_DATA.  Always FALSE in bring-up phase 1: the write that
     * would set it is not in the binary. */
    BOOLEAN RenderPortConnected;
    UCHAR   RenderPhase;          /* NTASI_MCA_RENDER_PHASE, as compiled */

    BOOLEAN CaptureResourcesPresent;
    BOOLEAN DartInstalled;
    BOOLEAN SenseRunning;
    BOOLEAN MicRunning;
    BOOLEAN SafetyArmed;
    BOOLEAN AcxCircuitCreated;
} NTASI_MCA_TELEMETRY, *PNTASI_MCA_TELEMETRY;

/* One polled capture stream: its topology, its ring and its buffer. */
typedef struct _NTASI_MCA_CAPTURE {
    const struct ntasi_mca_capture_desc *Desc;
    struct ntasi_mca_ring Ring;
    PVOID   BufferVa;         /* host view of the ring buffer */
    ULONG64 BufferIova;       /* what ADMAC is given */
    ULONG   BufferLength;
    ULONG   Carveout;         /* ADMAC SRAM carveout register value */
    ULONG   SampleRate;
    BOOLEAN Configured;
    BOOLEAN Running;
} NTASI_MCA_CAPTURE, *PNTASI_MCA_CAPTURE;

/*
 * The transmit stream.  Shaped like NTASI_MCA_CAPTURE on purpose -- the ring
 * accounting is direction-agnostic and reusing it keeps one implementation of
 * the descriptor arithmetic -- with the fields that only a transmit stream can
 * have added at the end.
 */
typedef struct _NTASI_MCA_RENDER {
    const struct ntasi_mca_render_desc *Desc;
    struct ntasi_mca_ring Ring;
    PVOID   BufferVa;
    ULONG64 BufferIova;
    ULONG   BufferLength;
    ULONG   Carveout;         /* ADMAC TX SRAM carveout register value */
    ULONG   SampleRate;
    BOOLEAN Configured;
    BOOLEAN Running;

    /*
     * Scratch for one period of six-channel samples, filled by
     * ntasi_mca_render_map_stereo_to_amps() before it is copied into the ring.
     * Separate from the ring because the mapping reads two channels and writes
     * six, so it cannot be done in place.
     *
     * int32_t, not LONG, because feeding the portable core is the only thing
     * these buffers do.  The two are the same width here but they are distinct
     * types, and typing them as the core's own means the refill has no casts
     * in it at all.
     */
    int32_t *MixBuffer;
    ULONG    MixBufferFrames;

    /*
     * One period of stereo host frames, staged out of the client's packets
     * before the mapping runs.  On the heap rather than on the refill's stack:
     * the refill runs from a timer DPC and a period of stereo int32 is 4 KiB,
     * which is a third of the kernel stack for something that has the same
     * lifetime as the stream.
     */
    int32_t *StereoBuffer;

    /* How many periods have been handed to the controller.  Used to decide
     * how far ahead of the hardware the refill is allowed to get. */
    ULONG64 PeriodsQueued;
    struct ntasi_mca_crossover_state Crossover;
} NTASI_MCA_RENDER, *PNTASI_MCA_RENDER;

#define NTASI_MCA_MAX_PENDING_NOTIFIES 16u

typedef struct _NTASI_MCA_PACKET_NOTIFY {
    PVOID     Stream;     /* ACXSTREAM, referenced while queued */
    ULONG     Packet;
    ULONGLONG Qpc;
} NTASI_MCA_PACKET_NOTIFY;

/* Adapter-wide context, allocated by AddDevice and shared with the miniports. */
typedef struct _NTASI_MCA_ADAPTER {
    WDFDEVICE           Device;
    PVOID               Mapped[NTASI_MCA_RES_MAX];
    ULONG               MappedLength[NTASI_MCA_RES_MAX];
    ULONG               ResourceCount;
    BOOLEAN             HardwareResourcesReady;

    ULONG               ClusterCount;
    ULONG               PmgrWindowBaseOffset;
    BOOLEAN             PmgrWindowBaseFromAcpi;
    ULONG64             NcoRefHz;
    BOOLEAN             IsT8103;
    BOOLEAN             IsT6030;
    ULONG               AcpiSocId;
    ULONG               AdtChipId;
    CHAR                Board[NTASI_SGV2_BOARD_MAX];
    BOOLEAN             BoardValid;
    UCHAR               UnitIdSha256[NTASI_SGV2_UNIT_ID_BYTES];
    BOOLEAN             UnitIdValid;
    ULONG               SpeakerId;
    BOOLEAN             SpeakerIdValid;
    BOOLEAN             AcpiSharedSpeakerResources;
    BOOLEAN             PmgrResourceShared;
    BOOLEAN             GpioResourceShared;
    struct ntasi_nco_tables NcoTables;
    struct ntasi_atsp_state Atsp;
    struct ntasi_sgv2_interlock Sgv2;
    BOOLEAN             SpeakerAudibleOptIn;
    BOOLEAN             SpeakerguardRequired;
    BOOLEAN             AmpGroupOff;
    ULONG64             LastAtspIdle100ns;

    /*
     * Safety gate, part one.  RenderPermitted is the AND of the ACPI _DSD
     * opt-in and the service registry opt-in.  Default FALSE.  It is necessary
     * but NOT sufficient: AppleMcaSafetyRenderPermitted() also requires the
     * thermal supervisor below to be armed and current.
     */
    BOOLEAN             RenderPermitted;
    /* The two halves of it, kept separately so the safety-posture IOCTL can
     * say which one is closed rather than only that the AND is. */
    BOOLEAN             AcpiRenderOptIn;
    BOOLEAN             RegistryRenderOptIn;
    BOOLEAN             HardwareReady;

    /*
     * Safety gate, part two: the voice-coil thermal protection.  This is the
     * Windows stand-in for Asahi's speakersafetyd, moved into the driver
     * because Windows has no daemon to hold a lease.  It starts closed and
     * latches closed on any fault; see AppleMcaSpeakerSafety.h.
     */
    struct ntasi_spksafe_supervisor Safety;
    UCHAR               SafetyProgrammedDvc[NTASI_SPKSAFE_SPEAKER_COUNT];
    WDFTIMER            SafetyTimer;
    volatile LONG       SafetyStopping;
    volatile LONG       CaptureStopping;
    volatile LONG       DisplayOff;
    PVOID               DisplayStateHandle;

    /*
     * ---- capture ------------------------------------------------------
     *
     * LOCK ORDER: JackLock -> DmaResourceLock -> CaptureLock -> HwLock, never
     * the other way round.
     *   - JackLock (WDFWAITLOCK, PASSIVE_LEVEL): jack I2C, headset mic/headphone
     *     start/stop, JackClockRefCount, JackReady, HeadphonePrepared.
     *   - DmaResourceLock (WDFWAITLOCK, PASSIVE_LEVEL): dynamic Adapter->Dart
     *     map/unmap + TLB flush and AdmacRxCarveoutBitmap / AdmacTxCarveoutBitmap.
     *   - CaptureLock (WDFSPINLOCK, DISPATCH_LEVEL): ring state, timer drain/refill,
     *     ADMAC/SERDES stop, JackClusterPowered.
     *   - HwLock (WDFSPINLOCK, DISPATCH_LEVEL): thermal safety / T8103 interlock.
     */
    WDFSPINLOCK         CaptureLock;
    WDFWAITLOCK         DmaResourceLock;
    WDFTIMER            CaptureTimer;

    /* One contiguous, 16-KiB-aligned allocation holding the DART tables and
     * both ring buffers.  `Raw` is what must be freed. */
    PVOID               DmaArenaRaw;
    ULONG               DmaArenaRawLength;
    PVOID               DmaArena;
    ULONG               DmaArenaLength;
    ULONG64             DmaArenaPhysical;

    struct ntasi_dart_runtime Dart;
    UCHAR               DartUsed[NTASI_DART_USED_BYTES];
    BOOLEAN             DartInstalled;
    BOOLEAN             CaptureResourcesPresent;

    uint32_t            AdmacRxCarveoutBitmap;
    uint32_t            AdmacTxCarveoutBitmap;
    ULONG               SensePeriods; /* how many the arena actually holds */

    NTASI_MCA_CAPTURE   Sense;
    NTASI_MCA_CAPTURE   Mic;

    /*
     * ---- render -------------------------------------------------------
     *
     * The transmit half of the same physical link the sense capture receives
     * on: same cluster, same unit, same frame, same bit clock.  That is not a
     * coincidence to be tidied away -- it is why the DMA adapter register has
     * to carry two different pad values at once, and why the render descriptor
     * is validated against the sense descriptor before either runs.
     *
     * Guarded by CaptureLock, like the capture streams, so the refill and the
     * sense drain cannot interleave on the ring bookkeeping.
     */
    NTASI_MCA_RENDER    Render;
    NTASI_MCA_RENDER    HeadphoneRender;
    BOOLEAN             HeadphonePortConnected;
    BOOLEAN             HeadphonePrepared;
    BOOLEAN             HeadphoneUnmuted;
    BOOLEAN             HeadphoneClockHeld;
    BOOLEAN             JackClusterPowered; /* synchronized under CaptureLock */
    ULONG               JackClockRefCount;
    ULONG               JackClockRate;
    ULONG               JackPollTicks;
    WDFWAITLOCK         JackLock;
    WDFWORKITEM         JackPollWork;

    /*
     * Bring-up phase 1's evidence: one period of the six-channel data the
     * driver mapped onto the amplifier slots, captured on request.
     *
     * Allocated once, for the lifetime of the device, because the refill runs
     * at DISPATCH_LEVEL and cannot allocate.  Armed by IOCTL and cleared by
     * the capture, so an idle machine pays nothing for it.
     */
    PNTASI_MCA_RENDER_SNAPSHOT RenderSnapshot;
    BOOLEAN             RenderSnapshotArmed;
    ULONG64             RenderPeriodsMixed;

    /* Staging buffer the thermal model reads.  The model must see one
     * contiguous 4096-frame block; copying out of the ring means a wrap can
     * never split it, and means the DMA buffer is not aliased while the model
     * runs over it. */
    SHORT              *SenseBlock;
    ULONG               SenseBlockFrames;
    ULONG               SenseBlocksSubmitted;
    BOOLEAN             SafetyArmed;

    /* CS42L84 state, owned by AppleMcaJack.c. */
    BOOLEAN             JackReady;
    UCHAR               JackTipState;
    UCHAR               JackRingState;
    UCHAR               JackHeadsetType;

    /* ACX capture endpoint, owned by AppleMcaAcx.c. */
    PVOID               AcxCircuit;      /* ACXCIRCUIT; opaque here */
    PVOID               AcxStreamContext;
    PVOID               AcxHeadsetMicJack;
    BOOLEAN             AcxStreamRunning;

    /* ACX render endpoints, owned by AppleMcaAcxRender.c.  Speaker circuit is
     * only created when RenderPermitted; headphone circuit is independent. */
    PVOID               AcxRenderCircuit;
    PVOID               AcxRenderStreamContext;
    BOOLEAN             AcxRenderStreamRunning;

    PVOID               AcxHeadphoneCircuit;
    PVOID               AcxHeadphoneStreamContext;
    PVOID               AcxHeadphoneJack;
    BOOLEAN             AcxHeadphoneStreamRunning;

    /* Deferred WaveRT packet-complete notifications flushed after CaptureLock release. */
    NTASI_MCA_PACKET_NOTIFY PendingNotifies[NTASI_MCA_MAX_PENDING_NOTIFIES];
    ULONG                   PendingNotifyCount;

    WDFSPINLOCK         HwLock;
    NTASI_MCA_TELEMETRY Telemetry;
} NTASI_MCA_ADAPTER, *PNTASI_MCA_ADAPTER;

/* ---- AppleMcaHw.c: MMIO / PMGR / GPIO / I2C ---------------------------- */

ULONG    AppleMcaRead32(PVOID Base, ULONG Offset);
VOID     AppleMcaWrite32(PVOID Base, ULONG Offset, ULONG Value);
VOID     AppleMcaModify32(PVOID Base, ULONG Offset, ULONG Mask, ULONG Value);

BOOLEAN  AppleMcaPmgrIsActive(PNTASI_MCA_ADAPTER Adapter, ULONG Offset);
NTSTATUS AppleMcaPmgrRaise(PNTASI_MCA_ADAPTER Adapter, ULONG Offset);
NTSTATUS AppleMcaPmgrLower(PNTASI_MCA_ADAPTER Adapter, ULONG Offset);
NTSTATUS AppleMcaPowerUpChain(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaPowerDownChain(PNTASI_MCA_ADAPTER Adapter);

NTSTATUS AppleMcaGpioSetOutput(PNTASI_MCA_ADAPTER Adapter, ULONG Pin, BOOLEAN High);
NTSTATUS AppleMcaGpioSetOutputOn(PNTASI_MCA_ADAPTER Adapter, ULONG ResourceIndex,
                                 ULONG Pin, BOOLEAN High);

NTSTATUS AppleMcaI2cWrite(PVOID I2cBase, UCHAR Address, const UCHAR *Bytes, ULONG Count);
NTSTATUS AppleMcaI2cReadReg(PVOID I2cBase, UCHAR Address, UCHAR Reg, UCHAR *Value);
/* Flat 16-bit register index (the CS42L84), big-endian on the wire. */
NTSTATUS AppleMcaI2cWriteReg16(PVOID I2cBase, UCHAR Address, USHORT Reg, UCHAR Value);
NTSTATUS AppleMcaI2cReadReg16(PVOID I2cBase, UCHAR Address, USHORT Reg, UCHAR *Value,
                              ULONG Count);

/* ---- AppleMcaAmp.c: the six TAS2764/SN012776 amplifiers ---------------- */

NTSTATUS AppleMcaAmpProbeAll(PNTASI_MCA_ADAPTER Adapter);
NTSTATUS AppleMcaAmpInitAll(PNTASI_MCA_ADAPTER Adapter);
/* SHUTDOWN -> MUTE with I/V sense powered up.  Silent; takes no token. */
NTSTATUS AppleMcaAmpSenseArmAll(PNTASI_MCA_ADAPTER Adapter);
/* MUTE -> ACTIVE.  The only call here that can be heard, and the only one
 * that takes a render authorisation token. */
NTSTATUS AppleMcaAmpOutputEnableAll(PNTASI_MCA_ADAPTER Adapter,
                                    struct ntasi_mca_render_auth Auth);
NTSTATUS AppleMcaAmpOutputEnableT8103(PNTASI_MCA_ADAPTER Adapter);
/* ACTIVE -> MUTE.  Takes no token, deliberately. */
NTSTATUS AppleMcaAmpOutputDisableAll(PNTASI_MCA_ADAPTER Adapter);
/* Caller holds HwLock. A failed mute enters the hardware fault path. */
NTSTATUS AppleMcaAmpMuteT8103Locked(PNTASI_MCA_ADAPTER Adapter);
/* Caller holds HwLock and has validated the J313 audible grant. */
NTSTATUS AppleMcaAmpApplyT8103CeilingLocked(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaAmpShutdownAll(PNTASI_MCA_ADAPTER Adapter);

/* ---- AppleMcaMca.c: NCO + MCA cluster bring-up ------------------------- */

NTSTATUS AppleMcaProgramClkMuxes(PNTASI_MCA_ADAPTER Adapter);
NTSTATUS AppleMcaNcoSetRate(PNTASI_MCA_ADAPTER Adapter, ULONG Channel, ULONG64 Rate);
VOID     AppleMcaNcoDisable(PNTASI_MCA_ADAPTER Adapter, ULONG Channel);
NTSTATUS AppleMcaClusterEnableClocks(PNTASI_MCA_ADAPTER Adapter, ULONG Cluster,
                                     ULONG BclkRatio, ULONG SampleRate);
VOID     AppleMcaClusterDisableClocks(PNTASI_MCA_ADAPTER Adapter, ULONG Cluster);
NTSTATUS AppleMcaConfigureSpeakerLink(PNTASI_MCA_ADAPTER Adapter, ULONG SampleRate,
                                      ULONG SampleWidth);

/* ---- AppleMcaDma.c: SIO DART + ADMAC ring plumbing --------------------- */

/*
 * Allocate the contiguous arena and install a TRANSLATING SID-2 domain on the
 * SIO DART.  Fails closed: if the DART cannot be taken (its TCR/TTBR are
 * protected, another owner already has the stream, the geometry is not the
 * T8110 this driver knows, or the arena cannot be allocated), no ring is ever
 * built and no ADMAC channel is ever started.  Bypass is NOT a fallback: a
 * bus master that can reach all of physical memory is precisely what this
 * function exists to avoid.
 */
NTSTATUS AppleMcaDmaStart(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaDmaStop(PNTASI_MCA_ADAPTER Adapter);

/* Carve a ring buffer out of the arena, map it, and initialise the software
 * ring.  `PeriodFrames` and `Periods` come from the caller's policy. */
NTSTATUS AppleMcaDmaSetupCapture(PNTASI_MCA_ADAPTER Adapter, PNTASI_MCA_CAPTURE Cap,
                                 const struct ntasi_mca_capture_desc *Desc,
                                 ULONG PeriodFrames, ULONG Periods, ULONG SampleRate);

/* Program the MCA receive SERDES + the DMA adapter + the ADMAC channel for a
 * configured capture stream.  Does not start anything. */
NTSTATUS AppleMcaDmaConfigureHardware(PNTASI_MCA_ADAPTER Adapter,
                                      PNTASI_MCA_CAPTURE Cap);

/* Run the pre-start SERDES dance, prime the descriptor ring, start the ADMAC
 * channel, then enable the receive SERDES -- in that order.  Refuses outright
 * for anything but an odd (capture) ADMAC channel. */
NTSTATUS AppleMcaDmaStartCapture(PNTASI_MCA_ADAPTER Adapter, PNTASI_MCA_CAPTURE Cap);
VOID     AppleMcaDmaStopCapture(PNTASI_MCA_ADAPTER Adapter, PNTASI_MCA_CAPTURE Cap);

/*
 * Drain the report ring and refill the descriptor ring.  Returns the number of
 * whole periods that completed and, for the first of them, its byte offset in
 * the ring buffer.  Caller holds CaptureLock.
 */
ULONG AppleMcaDmaDrain(PNTASI_MCA_ADAPTER Adapter, PNTASI_MCA_CAPTURE Cap,
                       ULONG64 *OutFirstOffset);

/* ---- AppleMcaSense.c: the I/V sense capture that arms the supervisor --- */

/* ---- render (AppleMcaDma.c) --------------------------------------------- */

NTSTATUS AppleMcaDmaSetupRender(PNTASI_MCA_ADAPTER Adapter,
                                PNTASI_MCA_RENDER Ren,
                                const struct ntasi_mca_render_desc *Desc,
                                ULONG PeriodFrames, ULONG Periods, ULONG SampleRate);
/* Both of these refuse without a live token: the plan builders they call do. */
NTSTATUS AppleMcaDmaConfigureRender(PNTASI_MCA_ADAPTER Adapter,
                                    PNTASI_MCA_RENDER Ren,
                                    struct ntasi_mca_render_auth Auth);
NTSTATUS AppleMcaDmaStartRender(PNTASI_MCA_ADAPTER Adapter,
                                PNTASI_MCA_RENDER Ren,
                                struct ntasi_mca_render_auth Auth);
/*
 * Set PORT_ENABLES_TX_DATA: the one write that connects the transmit SERDES to
 * the physical pins.  For speakers, compiled out in bring-up phase 1; for the
 * cluster-2 CS42L84 headphone jack, permitted whenever the jack route is ready.
 */
NTSTATUS AppleMcaDmaConnectRenderPort(PNTASI_MCA_ADAPTER Adapter,
                                      PNTASI_MCA_RENDER Ren,
                                      struct ntasi_mca_render_auth Auth);
NTSTATUS AppleMcaDmaConnectRenderPortT8103(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaDmaDisconnectRenderPortT8103(PNTASI_MCA_ADAPTER Adapter);
/* Takes no token.  Silencing must never depend on being allowed to drive. */
VOID     AppleMcaDmaStopRender(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaDmaStopRenderStream(PNTASI_MCA_ADAPTER Adapter, PNTASI_MCA_RENDER Ren);
/* Give the IOVA window and the TX SRAM carveout back.  PASSIVE_LEVEL. */
VOID     AppleMcaDmaReleaseRender(PNTASI_MCA_ADAPTER Adapter, PNTASI_MCA_RENDER Ren);
ULONG    AppleMcaDmaReclaimRender(PNTASI_MCA_ADAPTER Adapter, PNTASI_MCA_RENDER Ren,
                                  ULONG64 *OutFirstOffset);
NTSTATUS AppleMcaDmaQueueRenderPeriod(PNTASI_MCA_ADAPTER Adapter, PNTASI_MCA_RENDER Ren);

/* ---- render (AppleMcaRender.c) ------------------------------------------ */

NTSTATUS AppleMcaRenderStart(PNTASI_MCA_ADAPTER Adapter, ULONG SampleRate);
VOID     AppleMcaRenderStop(PNTASI_MCA_ADAPTER Adapter);
NTSTATUS AppleMcaHeadphoneStart(PNTASI_MCA_ADAPTER Adapter, ULONG SampleRate);
VOID     AppleMcaHeadphoneStop(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaWakeCaptureTimer(PNTASI_MCA_ADAPTER Adapter);
/* Sync T8103 hardware pin/amp audible state with the speakerguardd v2 lease (PASSIVE_LEVEL). */
NTSTATUS AppleMcaRenderSyncAudibleT8103(PNTASI_MCA_ADAPTER Adapter);
/* Called from AppleMcaDmaQueueRenderPeriod with CaptureLock held. */
VOID     AppleMcaRenderFillPeriodLocked(PNTASI_MCA_ADAPTER Adapter,
                                        PNTASI_MCA_RENDER Ren, ULONG64 Offset);
/* Called from the capture timer with CaptureLock held, after the sense drain. */
VOID     AppleMcaRenderRefillLocked(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaHeadphoneRefillLocked(PNTASI_MCA_ADAPTER Adapter);

/* ---- render (AppleMcaAcxRender.c) --------------------------------------- */

NTSTATUS AppleMcaAcxCreateRenderCircuit(PNTASI_MCA_ADAPTER Adapter);
NTSTATUS AppleMcaAcxCreateHeadphoneCircuit(PNTASI_MCA_ADAPTER Adapter);
/* Pull up to `Frames` stereo host frames out of the client's packets.  Called
 * with CaptureLock held; returns how many were actually available. */
ULONG    AppleMcaAcxRenderFetchLocked(PNTASI_MCA_ADAPTER Adapter,
                                      BOOLEAN Headphones, int32_t *Out,
                                      ULONG Frames);

NTSTATUS AppleMcaSenseStart(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaSenseStop(PNTASI_MCA_ADAPTER Adapter);
/* Called from the capture timer with CaptureLock held. */
VOID     AppleMcaSenseDrainLocked(PNTASI_MCA_ADAPTER Adapter);

/* ---- AppleMcaJack.c: the CS42L84 headphone jack and headset microphone -- */

BOOLEAN  AppleMcaHeadphoneRouteSafe(PNTASI_MCA_ADAPTER Adapter);
NTSTATUS AppleMcaJackStart(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaJackStop(PNTASI_MCA_ADAPTER Adapter);
/* Poll tip/ring sense and re-run headset detection on a change.  PASSIVE. */
VOID     AppleMcaJackPoll(PNTASI_MCA_ADAPTER Adapter);
/* Start/stop the microphone stream (codec + cluster 2 RXB + ADMAC 11). */
NTSTATUS AppleMcaJackStartCapture(PNTASI_MCA_ADAPTER Adapter, ULONG SampleRate,
                                  ULONG SampleWidth);
VOID     AppleMcaJackStopCapture(PNTASI_MCA_ADAPTER Adapter);
/* Shared cluster-2 clock & CS42L84 DAC helpers (caller holds JackLock). */
NTSTATUS AppleMcaJackAcquireClockLocked(PNTASI_MCA_ADAPTER Adapter, ULONG SampleRate);
VOID     AppleMcaJackReleaseClockLocked(PNTASI_MCA_ADAPTER Adapter);
NTSTATUS AppleMcaJackPrepareHeadphonesLocked(PNTASI_MCA_ADAPTER Adapter);
NTSTATUS AppleMcaJackUpdateHeadphoneMuteLocked(PNTASI_MCA_ADAPTER Adapter);
VOID     AppleMcaJackStopHeadphonesLocked(PNTASI_MCA_ADAPTER Adapter);
/* Called from the capture timer with CaptureLock held. */
VOID     AppleMcaJackDrainLocked(PNTASI_MCA_ADAPTER Adapter);

/* ---- AppleMcaAcx.c: the ACX capture endpoint & jack detection ---------- */

NTSTATUS AppleMcaAcxPrepareDeviceInit(PWDFDEVICE_INIT DeviceInit);
NTSTATUS AppleMcaAcxInitializeDevice(PNTASI_MCA_ADAPTER Adapter);
NTSTATUS AppleMcaAcxCreateCaptureCircuit(PNTASI_MCA_ADAPTER Adapter);
NTSTATUS AppleMcaAcxCreateJack(PNTASI_MCA_ADAPTER Adapter, PVOID Pin,
                               BOOLEAN Headphones, PVOID *OutJack);
VOID     AppleMcaAcxNotifyJackState(PNTASI_MCA_ADAPTER Adapter);
/* Hand one completed microphone period to the ACX stream, if one is running.
 * Called from the capture timer with CaptureLock held. */
VOID     AppleMcaAcxDeliverLocked(PNTASI_MCA_ADAPTER Adapter, const VOID *Frames,
                                  ULONG FrameCount);

/* ---- AppleMcaAudio.c: KMDF plumbing ------------------------------------ */

/* The device context accessor, exported as a function rather than the inline
 * WDF_DECLARE_CONTEXT_TYPE_WITH_NAME helper so that only one translation unit
 * owns the context type's global type-info object. */
PNTASI_MCA_ADAPTER AppleMcaAdapterFromDevice(WDFDEVICE Device);

EVT_WDF_DRIVER_DEVICE_ADD      AppleMcaEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE AppleMcaEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE AppleMcaEvtReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY        AppleMcaEvtD0Entry;
EVT_WDF_DEVICE_D0_EXIT         AppleMcaEvtD0Exit;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL AppleMcaEvtIoDeviceControl;

#endif /* NTASI_APPLE_MCA_AUDIO_H */
