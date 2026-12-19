/* SPDX-License-Identifier: MIT */
/*
 * AppleMcaAudio -- J414s (M2 Pro / T6020) audio driver.
 *
 * KMDF + ACX driver for ACPI\NTAS0080.  It powers, clocks and configures the
 * MCA I2S complex and the six TAS2764/SN012776 speaker amplifiers, reads
 * everything back, runs the two CAPTURE paths this machine has, and exposes the
 * evidence over a private IOCTL surface.
 *
 * The two capture paths are:
 *   - MCA cluster 0 receive unit A / ADMAC 1: the twelve I/V sense channels
 *     that feed the voice-coil thermal supervisor.  This is what makes the
 *     protection in AppleSpeakerSafetyCore able to arm at all.
 *   - MCA cluster 2 receive unit B / ADMAC 11: the mono headset microphone on
 *     the 3.5 mm jack, published as an ACX capture endpoint.
 *
 * SAFETY POSTURE (drivers/AppleMcaAudio/README.md section 8):
 *   - the amplifiers are left in PWR_CTRL = SHUTDOWN, always;
 *   - the digital volume is left at 0xc8 (about -100 dB), Asahi's locked value;
 *   - the analog gain is clamped to 15 (+18.5 dBV), never the chip's 20;
 *   - no MEM_TO_DEV (even) ADMAC channel is ever started, and the ring refuses
 *     to build a descriptor for one;
 *   - no transmit SERDES is ever enabled;
 *   - the ACX circuit is AcxCircuitTypeCapture and there is no render pin;
 *   - there is no IOCTL that can change any of the above.
 *
 * Windows has no speakersafetyd, so the thermal model lives in this driver.
 * It starts closed, and the sense capture above is the only thing that can open
 * it -- see AppleMcaSense.c for what "live sense" does and does not prove while
 * the amplifiers are in shutdown.
 */

#include <initguid.h>

#include "AppleMcaAudio.h"
#include "AppleMcaSpeakerSafety.h"
#include "AppleMcaIoctl.h"

/* After AppleMcaAudio.h: acpiioct.h is written against ntddk.h's typedefs and
 * does not include it itself. */
#include <acpiioct.h>

#include "../AppleAgxGpu/cores/agx-dsd-core/agx_dsd.h"
#include "../../common/adt/AppleAdtCore.h"

/* {6c1f37e0-2c9a-4b3e-9d1a-51a4e0c6a501} -- AppleMcaAudio telemetry interface */
DEFINE_GUID(GUID_DEVINTERFACE_APPLE_MCA_AUDIO, 0x6c1f37e0, 0x2c9a, 0x4b3e, 0x9d, 0x1a,
            0x51, 0xa4, 0xe0, 0xc6, 0xa5, 0x01);

DRIVER_INITIALIZE DriverEntry;

typedef struct _NTASI_MCA_DEVICE_CONTEXT {
    NTASI_MCA_ADAPTER Adapter;
} NTASI_MCA_DEVICE_CONTEXT, *PNTASI_MCA_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(NTASI_MCA_DEVICE_CONTEXT, AppleMcaGetContext)

PNTASI_MCA_ADAPTER AppleMcaAdapterFromDevice(WDFDEVICE Device)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);

    return (ctx != NULL) ? &ctx->Adapter : NULL;
}

/* ---------------------------------------------------------------- helpers */

static VOID AppleMcaFillTelemetryReport(PNTASI_MCA_ADAPTER Adapter,
                                        PNTASI_MCA_TELEMETRY_REPORT Report)
{
    ULONG i;

    RtlZeroMemory(Report, sizeof(*Report));
    Report->Version = NTASI_MCA_TELEMETRY_VERSION;
    Report->Size = sizeof(*Report);

    Report->ClusterCount = Adapter->Telemetry.ClusterCount;
    Report->AdmacImprint = Adapter->Telemetry.AdmacImprint;
    Report->AdmacTxSramSize = Adapter->Telemetry.AdmacTxSramSize;
    Report->AdmacRxSramSize = Adapter->Telemetry.AdmacRxSramSize;

    for (i = 0; i < RTL_NUMBER_OF(Report->PmgrBefore); i++) {
        Report->PmgrBefore[i] = Adapter->Telemetry.PmgrBefore[i];
        Report->PmgrAfter[i] = Adapter->Telemetry.PmgrAfter[i];
    }
    Report->PmgrFailedOffset = Adapter->Telemetry.PmgrFailedOffset;

    for (i = 0; i < NTASI_MCA_MAX_CLUSTERS && i < RTL_NUMBER_OF(Report->ClusterStatus);
         i++) {
        Report->ClusterStatus[i] = Adapter->Telemetry.ClusterStatus[i];
        Report->SyncgenStatus[i] = Adapter->Telemetry.SyncgenStatus[i];
        Report->NcoCtrl[i] = Adapter->Telemetry.NcoCtrl[i];
    }

    Report->AmpProbeMask = Adapter->Telemetry.AmpProbeMask;
    for (i = 0; i < NTASI_MCA_AMP_COUNT && i < NTASI_TAS2764_J414S_AMP_COUNT; i++) {
        Report->AmpTemp[i] = Adapter->Telemetry.AmpTemp[i];
        Report->AmpLatchedFault[i] = Adapter->Telemetry.AmpLatchedFault[i];
        Report->AmpDvcReadback[i] = Adapter->Telemetry.AmpDvcReadback[i];
        Report->AmpGainReadback[i] = Adapter->Telemetry.AmpGainReadback[i];
    }

    Report->ClkMuxWindowPresent = Adapter->Telemetry.ClkMuxWindowPresent ? 1 : 0;
    Report->RenderPermitted = Adapter->Telemetry.RenderPermitted ? 1 : 0;
    Report->AmpsInitialised = Adapter->Telemetry.AmpsInitialised ? 1 : 0;
    Report->HardwareReady = Adapter->HardwareReady ? 1 : 0;
    Report->LastError = (LONG)Adapter->Telemetry.LastError;
}

static VOID AppleMcaFillSafetyPosture(PNTASI_MCA_ADAPTER Adapter,
                                      PNTASI_MCA_SAFETY_POSTURE Posture)
{
    RtlZeroMemory(Posture, sizeof(*Posture));
    Posture->Version = NTASI_MCA_TELEMETRY_VERSION;
    Posture->Size = sizeof(*Posture);

    if (Adapter->IsT8103) {
        Posture->DvcFloor = NTASI_TAS5770_DVC_FLOOR;
        Posture->DvcResting = NTASI_TAS5770_DVC_LOCKED;
        Posture->DvcChipMax = NTASI_TAS5770_DVC_CHIP_MAX;
        Posture->AmpGainCeiling = NTASI_TAS5770_AMP_GAIN_MAX;
        Posture->AmpGainChipMax = NTASI_TAS5770_AMP_GAIN_CHIP_MAX;
    } else {
        Posture->DvcFloor = NTASI_TAS2764_DVC_FLOOR;
        Posture->DvcResting = NTASI_TAS2764_DVC_LOCKED;
        Posture->DvcChipMax = NTASI_TAS2764_DVC_CHIP_MAX;
        Posture->AmpGainCeiling = NTASI_TAS2764_AMP_GAIN_MAX;
        Posture->AmpGainChipMax = NTASI_TAS2764_AMP_GAIN_CHIP_MAX;
    }

    Posture->AcpiRenderOptIn = Adapter->AcpiRenderOptIn ? 1 : 0;
    Posture->RegistryRenderOptIn = Adapter->RegistryRenderOptIn ? 1 : 0;
    Posture->RenderPermitted = Adapter->RenderPermitted ? 1 : 0;
    /*
     * The thermal protection now exists in-driver, and this field reports
     * whether it is actually ARMED rather than whether the code is present.
     * Armed means the supervisor has been fed at least
     * NTASI_SPKSAFE_ARM_MIN_BLOCKS of live I/V sense; a 1 here therefore says
     * the sense transport works, not that the amplifiers are safe to drive.
     */
    Posture->ThermalProtectionPresent =
        Adapter->IsT8103
            ? (UCHAR)((Adapter->Atsp.initialised && !Adapter->Safety.tripped) ? 1 : 0)
            : (UCHAR)((Adapter->Safety.armed && !Adapter->Safety.tripped) ? 1 : 0);
}

static VOID AppleMcaFillCaptureReport(PNTASI_MCA_ADAPTER Adapter,
                                      PNTASI_MCA_CAPTURE_REPORT Report)
{
    ULONG i;

    RtlZeroMemory(Report, sizeof(*Report));
    Report->Version = NTASI_MCA_CAPTURE_VERSION;
    Report->Size = sizeof(*Report);

    for (i = 0; i < RTL_NUMBER_OF(Report->DartParams); i++)
        Report->DartParams[i] = Adapter->Telemetry.DartParams[i];
    Report->DartProtect = Adapter->Telemetry.DartProtect;
    Report->DartTcrBefore = Adapter->Telemetry.DartTcrBefore;
    Report->DartTtbrBefore = Adapter->Telemetry.DartTtbrBefore;
    Report->DartTcrAfter = Adapter->Telemetry.DartTcrAfter;
    Report->DartTtbrAfter = Adapter->Telemetry.DartTtbrAfter;
    Report->DartStatus = (LONG)Adapter->Telemetry.DartStatus;
    Report->DmaStatus = (LONG)Adapter->Telemetry.DmaStatus;
    Report->DmaArenaPhysical = Adapter->Telemetry.DmaArenaPhysical;
    Report->DmaArenaLength = Adapter->Telemetry.DmaArenaLength;

    Report->SenseIova = Adapter->Telemetry.SenseIova;
    Report->SensePeriodsDone = Adapter->Telemetry.SensePeriodsDone;
    Report->SenseBlocksSubmitted = Adapter->Telemetry.SenseBlocksSubmitted;
    Report->SenseStatus = (LONG)Adapter->Telemetry.SenseStatus;

    Report->MicIova = Adapter->Telemetry.MicIova;
    Report->MicPeriodsDone = Adapter->Telemetry.MicPeriodsDone;
    Report->JackStatus = (LONG)Adapter->Telemetry.JackStatus;
    Report->JackDeviceId = Adapter->Telemetry.JackDeviceId;
    Report->JackRevision = Adapter->Telemetry.JackRevision;
    Report->JackPlugStatus = Adapter->Telemetry.JackPlugStatus;
    Report->JackHeadsetType = Adapter->Telemetry.JackHeadsetType;

    Report->CaptureResourcesPresent = Adapter->Telemetry.CaptureResourcesPresent ? 1 : 0;
    Report->DartInstalled = Adapter->Telemetry.DartInstalled ? 1 : 0;
    Report->SenseRunning = Adapter->Telemetry.SenseRunning ? 1 : 0;
    Report->MicRunning = Adapter->Telemetry.MicRunning ? 1 : 0;
    Report->SafetyArmed = Adapter->Telemetry.SafetyArmed ? 1 : 0;
    Report->AcxCircuitCreated = Adapter->Telemetry.AcxCircuitCreated ? 1 : 0;
}

/* --------------------------------------------------------- resource setup */

static NTSTATUS AppleMcaMapResources(PNTASI_MCA_ADAPTER Adapter,
                                     WDFCMRESLIST ResourcesTranslated)
{
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    ULONG memIndex = 0;
    ULONG i;

    Adapter->HardwareResourcesReady = FALSE;
    Adapter->PmgrResourceShared = FALSE;
    Adapter->GpioResourceShared = FALSE;

    for (i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc =
            WdfCmResourceListGetDescriptor(ResourcesTranslated, i);

        if (desc == NULL)
            continue;
        if (desc->Type != CmResourceTypeMemory && desc->Type != CmResourceTypeMemoryLarge)
            continue;
        if (memIndex >= NTASI_MCA_RES_MAX)
            break;

        Adapter->Mapped[memIndex] =
            MmMapIoSpaceEx(desc->u.Memory.Start, desc->u.Memory.Length,
                           PAGE_NOCACHE | PAGE_READWRITE);
        if (Adapter->Mapped[memIndex] == NULL)
            return STATUS_INSUFFICIENT_RESOURCES;

        if (desc->Type == CmResourceTypeMemory &&
            desc->ShareDisposition == CmResourceShareShared) {
            if (memIndex == NTASI_MCA_RES_PMGR_EAST)
                Adapter->PmgrResourceShared = TRUE;
            else if (memIndex == NTASI_MCA_RES_GPIO_AP)
                Adapter->GpioResourceShared = TRUE;
        }
        Adapter->MappedLength[memIndex] = desc->u.Memory.Length;
        memIndex++;
    }

    Adapter->ResourceCount = memIndex;

    if (memIndex < NTASI_MCA_RES_REQUIRED) {
        /*
         * Fail closed and say exactly what was missing.  The _CRS order is a
         * contract with the SSDT (integration/hardware/m2-pro/project-mu/MCA.asl)
         * and a short list means the SSDT and the driver disagree.
         */
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    /*
     * The capture windows (i2c2, pinctrl_nub, sio_dart) are all-or-nothing.
     * Because the list is matched positionally, a partial set would silently
     * shift the meaning of every index after the gap -- window 9 would be read
     * as i2c2 whatever it actually was, and this driver would then reset a GPIO
     * and program a DART through the wrong aperture.  Accept only the two shapes
     * that can be interpreted unambiguously.
     */
    if (memIndex >= NTASI_MCA_RES_CAPTURE_SET) {
        Adapter->CaptureResourcesPresent = TRUE;
    } else if (memIndex <= NTASI_MCA_RES_CLK_MUX + 1u) {
        Adapter->CaptureResourcesPresent = FALSE;
    } else {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    Adapter->Telemetry.CaptureResourcesPresent = Adapter->CaptureResourcesPresent;

    return STATUS_SUCCESS;
}

static VOID AppleMcaUnmapResources(PNTASI_MCA_ADAPTER Adapter)
{
    ULONG i;

    Adapter->HardwareResourcesReady = FALSE;
    for (i = 0; i < NTASI_MCA_RES_MAX; i++) {
        if (Adapter->Mapped[i] != NULL) {
            MmUnmapIoSpace(Adapter->Mapped[i], Adapter->MappedLength[i]);
            Adapter->Mapped[i] = NULL;
            Adapter->MappedLength[i] = 0;
        }
    }
    Adapter->ResourceCount = 0;
    Adapter->PmgrResourceShared = FALSE;
    Adapter->GpioResourceShared = FALSE;
}

/*
 * The ACPI half of the render gate: `ntasp,mca-allow-render` in this device's
 * _DSD.
 *
 * Absence means no, and so does every failure -- a missing property, an ACPI
 * implementation that does not answer, a malformed package, a value that is
 * not exactly 1.  There is no path through this function that opens the gate
 * on anything other than firmware saying so unambiguously, which is why the
 * result is assigned once at the end from a single comparison rather than set
 * progressively.
 *
 * The parse itself is ntasi_agx_dsd_parse_named_u32(), the tree's one ACPI
 * package walker; it validates the whole properties package on every call, so
 * a garbled neighbour property fails this read closed too.
 */
static VOID AppleMcaReadAcpiRenderOptIn(PNTASI_MCA_ADAPTER Adapter)
{
    union {
        ULONG64 Alignment;
        UCHAR Bytes[NTASI_MCA_ACPI_REPLY_BYTES];
    } reply;
    ACPI_EVAL_INPUT_BUFFER input;
    WDF_MEMORY_DESCRIPTOR inputDescriptor;
    WDF_MEMORY_DESCRIPTOR outputDescriptor;
    WDF_REQUEST_SEND_OPTIONS options;
    const ACPI_EVAL_OUTPUT_BUFFER *output;
    ULONG_PTR returned = 0;
    uint32_t allow = 0;
    uint32_t dsd_u32 = 0;
    uint32_t shared = 0;
    size_t arg_bytes;
    NTSTATUS status;

    Adapter->AcpiRenderOptIn = FALSE;
    Adapter->AcpiSharedSpeakerResources = FALSE;
    Adapter->PmgrWindowBaseOffset = NTASI_MCA_PMGR_WINDOW_OFFSET;
    Adapter->PmgrWindowBaseFromAcpi = FALSE;
    Adapter->NcoRefHz = 0u;

    if (Adapter->Device == NULL)
        return;

    RtlZeroMemory(&reply, sizeof(reply));
    RtlZeroMemory(&input, sizeof(input));
    input.Signature = ACPI_EVAL_INPUT_BUFFER_SIGNATURE;
    RtlCopyMemory(input.MethodName, "_DSD", sizeof(input.MethodName));

    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inputDescriptor, &input, (ULONG)sizeof(input));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outputDescriptor, reply.Bytes,
                                      (ULONG)sizeof(reply.Bytes));
    WDF_REQUEST_SEND_OPTIONS_INIT(&options, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(
        &options, WDF_REL_TIMEOUT_IN_SEC(NTASI_MCA_ACPI_EVAL_TIMEOUT_SECONDS));

    /* The ACPI PDO handles IOCTL_ACPI_EVAL_METHOD as IRP_MJ_DEVICE_CONTROL. */
    status = WdfIoTargetSendIoctlSynchronously(
        WdfDeviceGetIoTarget(Adapter->Device), NULL, IOCTL_ACPI_EVAL_METHOD,
        &inputDescriptor, &outputDescriptor, &options, &returned);
    if (!NT_SUCCESS(status))
        return;
    if (returned < FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument))
        return;

    output = (const ACPI_EVAL_OUTPUT_BUFFER *)reply.Bytes;
    if (output->Signature != ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE)
        return;
    if (output->Length > returned || output->Length > sizeof(reply.Bytes))
        return;
    if (output->Length < FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument))
        return;

    arg_bytes = (size_t)(output->Length -
                         FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument));

    if (ntasi_agx_dsd_parse_named_u32(output->Argument, arg_bytes, output->Count,
                                      "ntasp,pmgr-window-offset",
                                      &dsd_u32) == NTASI_AGX_DSD_OK) {
        Adapter->PmgrWindowBaseOffset = dsd_u32;
        Adapter->PmgrWindowBaseFromAcpi = TRUE;
    }

    if (ntasi_agx_dsd_parse_named_u32(output->Argument, arg_bytes, output->Count,
                                      "ntasp,nco-ref-hz",
                                      &dsd_u32) == NTASI_AGX_DSD_OK &&
        dsd_u32 != 0u) {
        Adapter->NcoRefHz = dsd_u32;
    }

    if (ntasi_agx_dsd_parse_named_u32(output->Argument, arg_bytes, output->Count,
                                      "ntasp,mca-soc",
                                      &dsd_u32) == NTASI_AGX_DSD_OK) {
        Adapter->AcpiSocId = dsd_u32;
    }

    if (ntasi_agx_dsd_parse_named_u32(output->Argument, arg_bytes, output->Count,
                                      "ntasp,mca-shared-resources",
                                      &shared) == NTASI_AGX_DSD_OK) {
        Adapter->AcpiSharedSpeakerResources = (shared == 1u) ? TRUE : FALSE;
    }

    if (ntasi_agx_dsd_parse_named_u32(output->Argument, arg_bytes, output->Count,
                                      "ntasp,mca-allow-render",
                                      &allow) != NTASI_AGX_DSD_OK)
        return;

    Adapter->AcpiRenderOptIn = (allow == 1u) ? TRUE : FALSE;
}

static VOID AppleMcaReadRegistryRenderOptIn(PNTASI_MCA_ADAPTER Adapter)
{
    WDFKEY key = NULL;
    ULONG value = 0;
    DECLARE_CONST_UNICODE_STRING(name, L"AllowSpeakerRender");
    DECLARE_CONST_UNICODE_STRING(audibleName, L"SpeakerAudible");
    DECLARE_CONST_UNICODE_STRING(sgRequiredName, L"SpeakerguardRequired");
    NTSTATUS status;

    Adapter->RegistryRenderOptIn = FALSE;
    Adapter->SpeakerAudibleOptIn = FALSE;
    Adapter->SpeakerguardRequired = TRUE;

    status = WdfDeviceOpenRegistryKey(Adapter->Device, PLUGPLAY_REGKEY_DEVICE,
                                      KEY_READ, WDF_NO_OBJECT_ATTRIBUTES, &key);
    if (!NT_SUCCESS(status))
        return;

    status = WdfRegistryQueryULong(key, &name, &value);
    if (NT_SUCCESS(status) && value == 1)
        Adapter->RegistryRenderOptIn = TRUE;

    value = 0;
    if (NT_SUCCESS(WdfRegistryQueryULong(key, &audibleName, &value)) && value == 1)
        Adapter->SpeakerAudibleOptIn = TRUE;

    value = 1;
    if (NT_SUCCESS(WdfRegistryQueryULong(key, &sgRequiredName, &value)))
        Adapter->SpeakerguardRequired = (value != 0u) ? TRUE : FALSE;

    WdfRegistryClose(key);
}

typedef struct _NTASI_MCA_ADT_IDENTITY_CTX {
    PNTASI_MCA_ADAPTER Adapter;
    BOOLEAN            HasAuroraSpeakerId;
} NTASI_MCA_ADT_IDENTITY_CTX;

static int AppleMcaAdtIdentityCallback(const char *const *path,
                                       const uint32_t *pathLen,
                                       uint32_t depth,
                                       const char *propName,
                                       const uint8_t *propVal,
                                       uint32_t propSize,
                                       uint32_t propRawSize,
                                       void *userCtx)
{
    NTASI_MCA_ADT_IDENTITY_CTX *ictx = (NTASI_MCA_ADT_IDENTITY_CTX *)userCtx;
    PNTASI_MCA_ADAPTER adapter = ictx->Adapter;

    UNREFERENCED_PARAMETER(propRawSize);

    if (depth == 0u) {
        if (!adapter->BoardValid && AppleAdtStrEq(propName, 32u, "target-type")) {
            if (ntasi_sgv2_board_from_target_type(propVal, propSize, adapter->Board)) {
                adapter->BoardValid = TRUE;
            }
        } else if (!adapter->UnitIdValid &&
                   AppleAdtStrEq(propName, 32u, "serial-number")) {
            if (ntasi_sgv2_compute_unit_id(propVal, propSize, adapter->UnitIdSha256)) {
                adapter->UnitIdValid = TRUE;
            }
        }
    } else if (depth == 1u && AppleAdtStrEq(path[1], pathLen[1], "chosen")) {
        if (AppleAdtStrEq(propName, 32u, "aurora,speaker-id") && propSize == 4u) {
            adapter->SpeakerId = ((ULONG)propVal[0] << 24) | ((ULONG)propVal[1] << 16) |
                                 ((ULONG)propVal[2] << 8) | (ULONG)propVal[3];
            adapter->SpeakerIdValid = TRUE;
            ictx->HasAuroraSpeakerId = TRUE;
        } else if (!ictx->HasAuroraSpeakerId &&
                   AppleAdtStrEq(propName, 32u, "asahi,speaker-id") && propSize == 4u) {
            adapter->SpeakerId = ((ULONG)propVal[0] << 24) | ((ULONG)propVal[1] << 16) |
                                 ((ULONG)propVal[2] << 8) | (ULONG)propVal[3];
            adapter->SpeakerIdValid = TRUE;
        }
    }
    return 1;
}

static VOID AppleMcaReadAdtIdentity(PNTASI_MCA_ADAPTER Adapter)
{
    PHYSICAL_ADDRESS pa;
    PVOID probeMap;
    uint32_t chipId;
    uint32_t fullSize;
    PVOID fullMap;
    NTASI_MCA_ADT_IDENTITY_CTX ictx;
#if defined(_M_ARM64)
    uint64_t mmfr0 = (uint64_t)_ReadStatusReg(ARM64_SYSREG(3, 0, 0, 7, 0));
    uint64_t adtPa = AppleAdtAuraEl2PaFromMmfr0(mmfr0);
#else
    uint64_t adtPa = APPLE_ADT_AURA_EL2_PA;
#endif

    pa.QuadPart = (LONGLONG)adtPa;
    probeMap = MmMapIoSpaceEx(pa, APPLE_ADT_PROBE_BYTES, PAGE_READONLY);
    if (probeMap == NULL)
        return;

    chipId = AppleAdtDetectChipId((const uint8_t *)probeMap, APPLE_ADT_PROBE_BYTES);
    MmUnmapIoSpace(probeMap, APPLE_ADT_PROBE_BYTES);
    if (chipId == 0u)
        return;

    Adapter->AdtChipId = chipId;
    fullSize = AppleAdtMapBytesForChip(chipId);
    fullMap = MmMapIoSpaceEx(pa, fullSize, PAGE_READONLY);
    if (fullMap == NULL)
        return;

    RtlZeroMemory(&ictx, sizeof(ictx));
    ictx.Adapter = Adapter;
    (VOID)AppleAdtWalkProps((const uint8_t *)fullMap, fullSize,
                            AppleMcaAdtIdentityCallback, &ictx);
    MmUnmapIoSpace(fullMap, fullSize);
}

/*
 * Load owner-provisioned ATSP thermal parameters from the device's registry
 * key.  No Apple tuning numbers are compiled into the driver; if any required
 * parameter is missing, this returns FALSE, ATSP stays uninitialised, and
 * T8103 speaker playback is refused.
 */
static BOOLEAN AppleMcaLoadAtspConfigFromRegistry(PNTASI_MCA_ADAPTER Adapter,
                                                  struct ntasi_atsp_config *OutCfg)
{
    WDFKEY key = NULL;
    ULONG vfs = 0, rdc = 0, rthVc = 0, tauVc = 0, rthMg = 0, tauMg = 0;
    ULONG ambient = 0, tempLimit = 0, hardHeadroom = 0, attack = 0, release = 0;
    ULONG gainLinkAll = 1;
    DECLARE_CONST_UNICODE_STRING(kVfs, L"AtspVfsMv");
    DECLARE_CONST_UNICODE_STRING(kRdc, L"AtspRdcMohm");
    DECLARE_CONST_UNICODE_STRING(kRthVc, L"AtspRthVcMdegPerW");
    DECLARE_CONST_UNICODE_STRING(kTauVc, L"AtspTauVcMs");
    DECLARE_CONST_UNICODE_STRING(kRthMg, L"AtspRthMgMdegPerW");
    DECLARE_CONST_UNICODE_STRING(kTauMg, L"AtspTauMgMs");
    DECLARE_CONST_UNICODE_STRING(kAmbient, L"AtspAmbientMdeg");
    DECLARE_CONST_UNICODE_STRING(kTempLimit, L"AtspTempLimitMdeg");
    DECLARE_CONST_UNICODE_STRING(kHardHeadroom, L"AtspHardHeadroomMdeg");
    DECLARE_CONST_UNICODE_STRING(kAttack, L"AtspAttackMs");
    DECLARE_CONST_UNICODE_STRING(kRelease, L"AtspReleaseMs");
    DECLARE_CONST_UNICODE_STRING(kGainLinkAll, L"AtspGainLinkAll");
    BOOLEAN ok = FALSE;
    ULONG ch;

    if (Adapter == NULL || Adapter->Device == NULL || OutCfg == NULL)
        return FALSE;

    if (!NT_SUCCESS(WdfDeviceOpenRegistryKey(Adapter->Device, PLUGPLAY_REGKEY_DEVICE,
                                             KEY_READ, WDF_NO_OBJECT_ATTRIBUTES, &key)))
        return FALSE;

    if (NT_SUCCESS(WdfRegistryQueryULong(key, &kVfs, &vfs)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kRdc, &rdc)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kRthVc, &rthVc)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kTauVc, &tauVc)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kRthMg, &rthMg)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kTauMg, &tauMg)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kAmbient, &ambient)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kTempLimit, &tempLimit)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kHardHeadroom, &hardHeadroom)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kAttack, &attack)) &&
        NT_SUCCESS(WdfRegistryQueryULong(key, &kRelease, &release))) {
        (VOID)WdfRegistryQueryULong(key, &kGainLinkAll, &gainLinkAll);
        RtlZeroMemory(OutCfg, sizeof(*OutCfg));
        OutCfg->channels = NTASI_TAS5770_J313_AMP_COUNT;
        OutCfg->sample_rate = NTASI_MCA_DEFAULT_RATE;
        OutCfg->gain_link_all = (gainLinkAll != 0u) ? true : false;
        for (ch = 0; ch < NTASI_TAS5770_J313_AMP_COUNT; ch++) {
            OutCfg->slot[ch].v_fs_mv = (int32_t)vfs;
            OutCfg->slot[ch].rdc_mohm = (int32_t)rdc;
            OutCfg->slot[ch].rth_vc_mdeg_per_w = (int32_t)rthVc;
            OutCfg->slot[ch].tau_vc_ms = (int32_t)tauVc;
            OutCfg->slot[ch].rth_mg_mdeg_per_w = (int32_t)rthMg;
            OutCfg->slot[ch].tau_mg_ms = (int32_t)tauMg;
            OutCfg->slot[ch].ambient_mdeg = (int32_t)ambient;
            OutCfg->slot[ch].temp_limit_mdeg = (int32_t)tempLimit;
            OutCfg->slot[ch].hard_headroom_mdeg = (int32_t)hardHeadroom;
            OutCfg->slot[ch].attack_ms = (int32_t)attack;
            OutCfg->slot[ch].release_ms = (int32_t)release;
        }
        ok = TRUE;
    }

    WdfRegistryClose(key);
    return ok;
}

/* ------------------------------------------------------------- bring-up */

static VOID AppleMcaReadAdmacIdentity(PNTASI_MCA_ADAPTER Adapter)
{
    PVOID admac = Adapter->Mapped[NTASI_MCA_RES_ADMAC];

    if (admac == NULL)
        return;

    Adapter->Telemetry.AdmacImprint = AppleMcaRead32(admac, NTASI_ADMAC_REG_IMPRINT);
    Adapter->Telemetry.AdmacTxSramSize =
        AppleMcaRead32(admac, NTASI_ADMAC_REG_TX_SRAM_SIZE);
    Adapter->Telemetry.AdmacRxSramSize =
        AppleMcaRead32(admac, NTASI_ADMAC_REG_RX_SRAM_SIZE);
}

/* ------------------------------------------------------ the capture timer */

/*
 * The whole capture path is polled.  Every AIC line this subsystem owns --
 * MCA clusters 1211-1213, ADMAC 1218, i2c 1220/1222 -- is above 1019 and is
 * therefore illegal as a GSIV under the GIC carrier, so connecting an interrupt
 * would first require CSRT ALI2 translation entries that do not exist yet.  See
 * README.md, "No interrupt by design", and the report accompanying this driver
 * for the exact aliases requested.
 *
 * Ordering: CaptureLock is taken here and the sense drain calls into
 * AppleMcaSpeakerSafety, which takes HwLock.  Nothing that holds HwLock reaches
 * back into the capture path, so the order CaptureLock -> HwLock is total.
 */
static VOID AppleMcaJackPollWorkFunc(WDFWORKITEM WorkItem)
{
    WDFDEVICE device = (WDFDEVICE)WdfWorkItemGetParentObject(WorkItem);
    PNTASI_MCA_ADAPTER adapter = AppleMcaAdapterFromDevice(device);

    if (adapter == NULL || InterlockedCompareExchange(&adapter->CaptureStopping, 0, 0) != 0) {
        return;
    }

    AppleMcaJackPoll(adapter);
}

static VOID AppleMcaCaptureTimerFunc(WDFTIMER Timer)
{
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(Timer);
    PNTASI_MCA_ADAPTER adapter = AppleMcaAdapterFromDevice(device);
    NTASI_MCA_PACKET_NOTIFY notifies[NTASI_MCA_MAX_PENDING_NOTIFIES];
    ULONG notifyCount = 0u;
    ULONG ni;
    BOOLEAN enqueueJackPoll = FALSE;

    if (adapter == NULL) {
        return;
    }

    WdfSpinLockAcquire(adapter->CaptureLock);
    AppleMcaSenseDrainLocked(adapter);
    /*
     * Render refill AFTER the sense drain, not before.  The block just
     * submitted has already updated the supervisor's verdict, so the
     * authorisation the refill mints is at most one tick old; the other order
     * would authorise a period against a verdict computed a tick ago.
     */
    AppleMcaRenderRefillLocked(adapter);
    AppleMcaHeadphoneRefillLocked(adapter);
    AppleMcaJackDrainLocked(adapter);
    if (adapter->JackReady && adapter->JackPollWork != NULL &&
        (InterlockedCompareExchange(&adapter->DisplayOff, 0, 0) == 0 ||
         adapter->HeadphoneRender.Running || adapter->HeadphonePrepared ||
         adapter->Mic.Running) &&
        InterlockedCompareExchange(&adapter->CaptureStopping, 0, 0) == 0) {
        adapter->JackPollTicks++;
        if (adapter->JackPollTicks >= NTASI_MCA_JACK_POLL_TICKS) {
            adapter->JackPollTicks = 0;
            enqueueJackPoll = TRUE;
        }
    }
    notifyCount = adapter->PendingNotifyCount;
    if (notifyCount > NTASI_MCA_MAX_PENDING_NOTIFIES) {
        notifyCount = NTASI_MCA_MAX_PENDING_NOTIFIES;
    }
    if (notifyCount > 0u) {
        RtlCopyMemory(notifies, adapter->PendingNotifies,
                      notifyCount * sizeof(notifies[0]));
        adapter->PendingNotifyCount = 0u;
    }
    WdfSpinLockRelease(adapter->CaptureLock);

    for (ni = 0u; ni < notifyCount; ni++) {
        (VOID)AcxRtStreamNotifyPacketComplete((ACXSTREAM)notifies[ni].Stream,
                                              notifies[ni].Packet,
                                              notifies[ni].Qpc);
        WdfObjectDereference((WDFOBJECT)notifies[ni].Stream);
    }

    if (enqueueJackPoll) {
        WdfWorkItemEnqueue(adapter->JackPollWork);
    }
}

/* {6fe69556-704a-47a0-8f24-c28d936fda47} GUID_CONSOLE_DISPLAY_STATE */
static const GUID kMcaGuidConsoleDisplayState = {
    0x6fe69556u, 0x704au, 0x47a0u,
    { 0x8fu, 0x24u, 0xc2u, 0x8du, 0x93u, 0x6fu, 0xdau, 0x47u }
};

static NTSTATUS
AppleMcaDisplayStateCallback(
    _In_ LPCGUID SettingGuid,
    _In_reads_bytes_(ValueLength) PVOID Value,
    _In_ ULONG ValueLength,
    _Inout_opt_ PVOID Context
    )
{
    PNTASI_MCA_ADAPTER adapter = (PNTASI_MCA_ADAPTER)Context;
    LONG off;
    LONG prev;
    BOOLEAN audioActive;

    if (adapter == NULL || SettingGuid == NULL || Value == NULL ||
        ValueLength < sizeof(ULONG))
        return STATUS_SUCCESS;
    if (!RtlEqualMemory(SettingGuid, &kMcaGuidConsoleDisplayState, sizeof(GUID)))
        return STATUS_SUCCESS;

    off = (*(const ULONG *)Value == 0u) ? 1 : 0;
    prev = InterlockedExchange(&adapter->DisplayOff, off);
    if (off != 0) {
        WdfSpinLockAcquire(adapter->HwLock);
        audioActive = (BOOLEAN)(adapter->AcxRenderStreamRunning ||
                                adapter->Render.Running ||
                                adapter->AcxHeadphoneStreamRunning ||
                                adapter->HeadphoneRender.Running ||
                                adapter->HeadphonePrepared ||
                                adapter->AcxStreamRunning ||
                                adapter->Mic.Running ||
                                adapter->Safety.output_active);
        WdfSpinLockRelease(adapter->HwLock);
        if (!audioActive) {
            if (adapter->SafetyTimer != NULL)
                (VOID)WdfTimerStop(adapter->SafetyTimer, FALSE);
            if (adapter->CaptureTimer != NULL)
                (VOID)WdfTimerStop(adapter->CaptureTimer, FALSE);
        }
    } else if (prev != 0) {
        if (adapter->HardwareReady) {
            AppleMcaWakeCaptureTimer(adapter);
            AppleMcaSafetyKickTimer(adapter);
        }
    }
    return STATUS_SUCCESS;
}

VOID AppleMcaWakeCaptureTimer(PNTASI_MCA_ADAPTER Adapter)
{
    if (Adapter == NULL || Adapter->CaptureTimer == NULL)
        return;
    if (InterlockedCompareExchange(&Adapter->CaptureStopping, 0, 0) != 0)
        return;
    (VOID)WdfTimerStart(Adapter->CaptureTimer,
                        WDF_REL_TIMEOUT_IN_MS(NTASI_MCA_CAPTURE_TIMER_MS));
}

static NTSTATUS AppleMcaStartCaptureTimer(PNTASI_MCA_ADAPTER Adapter)
{
    WDF_TIMER_CONFIG config;
    WDF_OBJECT_ATTRIBUTES attributes;
    NTSTATUS status;

    InterlockedExchange(&Adapter->CaptureStopping, 0);
    if (Adapter->CaptureTimer != NULL) {
        if (InterlockedCompareExchange(&Adapter->DisplayOff, 0, 0) == 0 ||
            Adapter->AcxRenderStreamRunning || Adapter->Render.Running ||
            Adapter->AcxHeadphoneStreamRunning || Adapter->HeadphoneRender.Running ||
            Adapter->AcxStreamRunning || Adapter->Mic.Running) {
            (VOID)WdfTimerStart(Adapter->CaptureTimer,
                                WDF_REL_TIMEOUT_IN_MS(NTASI_MCA_CAPTURE_TIMER_MS));
        }
        return STATUS_SUCCESS;
    }

    WDF_TIMER_CONFIG_INIT_PERIODIC(&config, AppleMcaCaptureTimerFunc,
                                   NTASI_MCA_CAPTURE_TIMER_MS);
    config.AutomaticSerialization = FALSE;
    config.UseHighResolutionTimer = WdfTrue;
    config.TolerableDelay = 0;
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = Adapter->Device;

    status = WdfTimerCreate(&config, &attributes, &Adapter->CaptureTimer);
    if (!NT_SUCCESS(status)) {
        Adapter->CaptureTimer = NULL;
        return status;
    }

    if (InterlockedCompareExchange(&Adapter->DisplayOff, 0, 0) == 0 ||
        Adapter->AcxRenderStreamRunning || Adapter->Render.Running ||
        Adapter->AcxHeadphoneStreamRunning || Adapter->HeadphoneRender.Running ||
        Adapter->AcxStreamRunning || Adapter->Mic.Running) {
        (VOID)WdfTimerStart(Adapter->CaptureTimer,
                            WDF_REL_TIMEOUT_IN_MS(NTASI_MCA_CAPTURE_TIMER_MS));
    }
    return STATUS_SUCCESS;
}

/*
 * Bring up everything the capture paths need, in dependency order, and treat
 * every step as optional: a machine whose SSDT predates the capture windows,
 * or whose SIO DART is already owned, must still complete PrepareHardware with
 * its bring-up telemetry intact.  What is NOT optional is the consequence --
 * without the sense capture the thermal supervisor never arms, and without an
 * armed supervisor no output path can ever open.
 */
static VOID AppleMcaStartCapture(PNTASI_MCA_ADAPTER Adapter)
{
    if (!Adapter->CaptureResourcesPresent) {
        return;
    }

    if (!NT_SUCCESS(AppleMcaDmaStart(Adapter))) {
        return;
    }

    if (!Adapter->IsT8103) {
        /* The sense path first: it is the one that matters on J414s. */
        (VOID)AppleMcaSenseStart(Adapter);

        /* Then the jack.  A codec that does not answer costs the microphone
         * endpoint and nothing else. */
        (VOID)AppleMcaJackStart(Adapter);
    }

    if (!NT_SUCCESS(AppleMcaStartCaptureTimer(Adapter))) {
        AppleMcaSenseStop(Adapter);
        AppleMcaJackStop(Adapter);
        return;
    }

    /* Circuits are device-scoped and survive a power transition; only the
     * streams and the hardware behind them are torn down and rebuilt.  Guarded
     * so a resume does not publish duplicate endpoints. */
    if (Adapter->JackReady && Adapter->AcxCircuit == NULL) {
        (VOID)AppleMcaAcxCreateCaptureCircuit(Adapter);
    }
    if (AppleMcaHeadphoneRouteSafe(Adapter) && Adapter->AcxHeadphoneCircuit == NULL) {
        (VOID)AppleMcaAcxCreateHeadphoneCircuit(Adapter);
    }
    if (Adapter->JackReady) {
        AppleMcaAcxNotifyJackState(Adapter);
    }

    /*
     * Take the amplifiers out of SHUTDOWN into MUTE with I/V sense powered up.
     *
     * This makes no sound and it is what turns the thermal model from
     * something running on zeros into something running on measurements.  Done
     * after the sense capture is started so the first real samples have
     * somewhere to land, and unconditionally -- the measurement is worth
     * having whether or not anybody has opted into output.
     */
    if (Adapter->Telemetry.AmpsInitialised) {
        (VOID)AppleMcaAmpSenseArmAll(Adapter);
    }

    /* Re-read SpeakerAudible / SpeakerguardRequired and sync interlock policy. */
    AppleMcaReadRegistryRenderOptIn(Adapter);
    WdfSpinLockAcquire(Adapter->HwLock);
    ntasi_sgv2_set_audible_opt_in(&Adapter->Sgv2, Adapter->SpeakerAudibleOptIn != FALSE);
    WdfSpinLockRelease(Adapter->HwLock);

    /*
     * The speaker endpoint, last, and only when both opt-ins are present.
     * AppleMcaAcxCreateRenderCircuit() returns success without publishing
     * anything when they are not, which is the shipped configuration.
     */
    if (Adapter->AcxRenderCircuit == NULL) {
        (VOID)AppleMcaAcxCreateRenderCircuit(Adapter);
    }
}

static VOID AppleMcaStopCapture(PNTASI_MCA_ADAPTER Adapter)
{
    InterlockedExchange(&Adapter->CaptureStopping, 1);
    if (Adapter->CaptureTimer != NULL) {
        (VOID)WdfTimerStop(Adapter->CaptureTimer, TRUE);
    }
    if (Adapter->JackPollWork != NULL) {
        WdfWorkItemFlush(Adapter->JackPollWork);
    }
    /* Render first: it is the only thing here that can be driving anything,
     * and the sense capture it depends on is stopped immediately below. */
    AppleMcaHeadphoneStop(Adapter);
    AppleMcaRenderStop(Adapter);
    AppleMcaJackStop(Adapter);
    AppleMcaSenseStop(Adapter);
    AppleMcaDmaStop(Adapter);
}

static NTSTATUS AppleMcaBringUpHardware(PNTASI_MCA_ADAPTER adapter);

static NTSTATUS AppleMcaIdentifyResources(PNTASI_MCA_ADAPTER Adapter)
{
    Adapter->ClusterCount =
        ntasi_mca_cluster_count(Adapter->MappedLength[NTASI_MCA_RES_MCA_CLUSTERS]);
    Adapter->Telemetry.ClusterCount = Adapter->ClusterCount;
    if (Adapter->ClusterCount == 0 || Adapter->ClusterCount > NTASI_MCA_MAX_CLUSTERS)
        return STATUS_DEVICE_CONFIGURATION_ERROR;

    AppleMcaReadAdtIdentity(Adapter);
    Adapter->IsT8103 = (Adapter->AcpiSocId == 0x8103u ||
                         Adapter->AdtChipId == 0x8103u || Adapter->ClusterCount == 6u)
                           ? TRUE : FALSE;
    Adapter->IsT6030 = (!Adapter->IsT8103 &&
                         (Adapter->AcpiSocId == 0x6030u ||
                          Adapter->AdtChipId == 0x6030u))
                           ? TRUE : FALSE;
    if (Adapter->IsT6030) {
        if (!Adapter->PmgrWindowBaseFromAcpi)
            Adapter->PmgrWindowBaseOffset = NTASI_MCA_T6030_PMGR_WINDOW_OFFSET;
        /* Guard against older J514s SSDTs carrying the J414s 1068 MHz value;
         * T6030 NCO reference clock is 900 MHz. */
        if (Adapter->NcoRefHz == 0u ||
            Adapter->NcoRefHz == NTASI_NCO_J414S_REF_HZ) {
            Adapter->NcoRefHz = NTASI_MCA_T6030_NCO_REF_HZ;
        }
    } else if (!Adapter->IsT8103 && Adapter->NcoRefHz == 0u) {
        Adapter->NcoRefHz = NTASI_MCA_NCO_REF_HZ;
    }
    /* The old J313 SSDT supplied adjacent placeholder pages. Require the
     * corrected table and the corresponding shared, translated apertures. */
    if (Adapter->IsT8103) {
        if (!Adapter->AcpiSharedSpeakerResources ||
            !Adapter->PmgrResourceShared || !Adapter->GpioResourceShared ||
            Adapter->MappedLength[NTASI_MCA_RES_PMGR_EAST] <
                NTASI_MCA_T8103_PS_MCA3 + sizeof(ULONG) ||
            Adapter->MappedLength[NTASI_MCA_RES_GPIO_AP] <
                NTASI_MCA_T8103_GPIO_SPEAKER_RESET * NTASI_MCA_GPIO_REG_STRIDE +
                    sizeof(ULONG))
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        if (!Adapter->BoardValid) {
            RtlCopyMemory(Adapter->Board, "j313\0\0\0\0", NTASI_SGV2_BOARD_MAX);
            Adapter->BoardValid = TRUE;
        }
    }
    Adapter->HardwareResourcesReady = TRUE;
    return STATUS_SUCCESS;
}

NTSTATUS AppleMcaEvtPrepareHardware(WDFDEVICE Device, WDFCMRESLIST ResourcesRaw,
                                    WDFCMRESLIST ResourcesTranslated)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;
    NTSTATUS status;

    UNREFERENCED_PARAMETER(ResourcesRaw);

    AppleMcaReadAcpiRenderOptIn(adapter);
    AppleMcaReadRegistryRenderOptIn(adapter);
    status = AppleMcaMapResources(adapter, ResourcesTranslated);
    if (NT_SUCCESS(status))
        status = AppleMcaIdentifyResources(adapter);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        return status;
    }

    /*
     * Start the voice-coil thermal supervisor BEFORE anything is powered.  It
     * comes up closed and latched-closed-on-fault, so from this point on there
     * is no window in which the amplifiers could be driven without protection,
     * not even a failed-part-way-through start.  If the watchdog timer cannot
     * be created, the supervisor panics and render stays impossible.
     */
    WdfSpinLockAcquire(adapter->HwLock);
    adapter->AmpGroupOff = FALSE;
    ntasi_sgv2_on_resume(&adapter->Sgv2);
    WdfSpinLockRelease(adapter->HwLock);

    status = AppleMcaSafetyStart(adapter);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        return status;
    }

    status = AppleMcaBringUpHardware(adapter);
    if (!NT_SUCCESS(status)) {
        /*
         * Stop the watchdog timer before returning failure so no DPC can touch
         * power-gated I2C controllers; keep the windows mapped so the telemetry
         * IOCTL can still be served.  ReleaseHardware unmaps.
         */
        AppleMcaSafetyStop(adapter);
        return status;
    }

    /*
     * The capture paths.  The supervisor is still not armed at this point and
     * cannot be: arming requires NTASI_SPKSAFE_ARM_MIN_BLOCKS of I/V sense
     * blocks, which only start arriving once the ring is running and the poll
     * timer has drained it a few times.  A driver that reaches this line has
     * initialised every amplifier and can make no sound whatsoever, and that
     * stays true whether or not any of the following succeeds.
     */
    AppleMcaStartCapture(adapter);
    if (adapter->DisplayStateHandle == NULL) {
        if (!NT_SUCCESS(PoRegisterPowerSettingCallback(
                WdfDeviceWdmGetDeviceObject(Device),
                &kMcaGuidConsoleDisplayState,
                AppleMcaDisplayStateCallback,
                adapter,
                &adapter->DisplayStateHandle))) {
            adapter->DisplayStateHandle = NULL;
        }
    }
    return STATUS_SUCCESS;
}

/*
 * Everything between "the windows are mapped" and "the amplifiers are
 * initialised and silent".
 *
 * Split out of PrepareHardware because a D0 transition has to do all of it
 * again: leaving D0 drops the shared SDZ line, and a TAS2764 loses every
 * register across that.  Replaying an amplifier register cache would be the
 * other option and is worse -- the cache would be the only record of what the
 * clamps were, and the whole design of AppleTas2764Core is that the clamps are
 * rebuilt from the compiled constants every time.
 */
static NTSTATUS AppleMcaBringUpHardware(PNTASI_MCA_ADAPTER adapter)
{
    NTSTATUS status;

    if (adapter->IsT8103) {
        /*
         * Load optional registry fallback ATSP parameters if present (and keep
         * conservative assume_hot = true).  When speakerguardd is running, it
         * provisions per-channel parameters via IOCTL_NTASI_MCA_SGV2_PROVISION_ATSP
         * from the Mac's own verified tuning bundle.
         */
        {
            struct ntasi_atsp_config atspCfg;
            BOOLEAN loaded = AppleMcaLoadAtspConfigFromRegistry(adapter, &atspCfg);

            WdfSpinLockAcquire(adapter->CaptureLock);
            WdfSpinLockAcquire(adapter->HwLock);
            /* The registry fallback cannot inherit the daemon's profile CRC. */
            ntasi_sgv2_set_provisioned(&adapter->Sgv2, 0u, false);
            RtlZeroMemory(&adapter->Atsp, sizeof(adapter->Atsp));
            if (loaded) {
                (VOID)ntasi_atsp_init(&adapter->Atsp, &atspCfg, true);
            }
            WdfSpinLockRelease(adapter->HwLock);
            WdfSpinLockRelease(adapter->CaptureLock);
        }
    }

    ntasi_nco_compute_tables(&adapter->NcoTables);

    /*
     * Step 2 of the hardware test order: the parent power chain.  ps_mca0..3 are
     * deliberately excluded here; they are raised per-cluster after their NCO is
     * running, because they carry apple,externally-clocked.
     */
    status = AppleMcaPowerUpChain(adapter);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        goto fail;
    }

    /* Step 4: ADMAC identity proves the block is powered and mapped. */
    AppleMcaReadAdmacIdentity(adapter);

    /*
     * Step 3: the clock muxes.  Fail-open by design -- the ADT window address is
     * not derivable, so absence is recorded rather than treated as fatal, and
     * the cluster read-backs below tell us whether it mattered.
     */
    (VOID)AppleMcaProgramClkMuxes(adapter);

    /* Step 7: NCO + cluster configuration for the two speaker clusters. */
    status = AppleMcaConfigureSpeakerLink(adapter, NTASI_MCA_DEFAULT_RATE,
                                          NTASI_MCA_DEFAULT_BITS);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        goto fail_power;
    }

    /* Step 5: raise SDZ and see which amplifiers answer on I2C. */
    status = AppleMcaAmpProbeAll(adapter);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        goto fail_power;
    }

    /* Step 6: full amp init with the clamps, leaving every part in SHUTDOWN. */
    status = AppleMcaAmpInitAll(adapter);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        goto fail_amps;
    }

    WdfSpinLockAcquire(adapter->HwLock);
    adapter->HardwareReady = TRUE;
    AppleMcaSafetyPollAmps(adapter);
    adapter->RenderPermitted = (BOOLEAN)(adapter->AcpiRenderOptIn &&
        adapter->RegistryRenderOptIn && !adapter->Safety.tripped && !adapter->Sgv2.hard_fault);
    adapter->Telemetry.RenderPermitted = adapter->RenderPermitted;
    WdfSpinLockRelease(adapter->HwLock);
    return STATUS_SUCCESS;

fail_amps:
    AppleMcaAmpShutdownAll(adapter);
fail_power:
    if (adapter->IsT8103) {
        AppleMcaClusterDisableClocks(adapter, NTASI_MCA_T8103_SPEAKER_PORT_LEFT);
        AppleMcaClusterDisableClocks(adapter, NTASI_MCA_T8103_SPEAKER_CLUSTER);
    } else {
        AppleMcaClusterDisableClocks(adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_LEFT);
        AppleMcaClusterDisableClocks(adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_RIGHT);
    }
    AppleMcaPowerDownChain(adapter);
fail:
    return status;
}

NTSTATUS AppleMcaEvtReleaseHardware(WDFDEVICE Device, WDFCMRESLIST ResourcesTranslated)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;

    UNREFERENCED_PARAMETER(ResourcesTranslated);

    if (adapter->DisplayStateHandle != NULL) {
        PoUnregisterPowerSettingCallback(adapter->DisplayStateHandle);
        adapter->DisplayStateHandle = NULL;
    }

    /* Capture first: the DART domain must come down before the windows it was
     * programmed through are unmapped, and no ADMAC channel may still be
     * running when the arena is freed. */
    AppleMcaStopCapture(adapter);

    AppleMcaSafetyStop(adapter);

    {
        BOOLEAN was_ready;

        WdfSpinLockAcquire(adapter->HwLock);
        was_ready = adapter->HardwareReady;
        adapter->HardwareReady = FALSE;
        WdfSpinLockRelease(adapter->HwLock);

        if (was_ready) {
            AppleMcaAmpShutdownAll(adapter);
            if (adapter->IsT8103) {
                AppleMcaClusterDisableClocks(adapter, NTASI_MCA_T8103_SPEAKER_PORT_LEFT);
                AppleMcaClusterDisableClocks(adapter, NTASI_MCA_T8103_SPEAKER_CLUSTER);
            } else {
                AppleMcaClusterDisableClocks(adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_LEFT);
                AppleMcaClusterDisableClocks(adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_RIGHT);
            }
            AppleMcaPowerDownChain(adapter);
        }
    }

    AppleMcaUnmapResources(adapter);
    return STATUS_SUCCESS;
}

NTSTATUS AppleMcaEvtD0Entry(WDFDEVICE Device, WDF_POWER_DEVICE_STATE PreviousState)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;
    NTSTATUS status;

    /* The first entry after PrepareHardware has nothing to do: PrepareHardware
     * has just done all of it. */
    if (PreviousState == WdfPowerDeviceD0 || adapter->HardwareReady) {
        return STATUS_SUCCESS;
    }

    /*
     * Coming back from D1/D2/D3.  D0Exit dropped SDZ, so every amplifier has
     * lost every register including its clamps, and the whole bring-up runs
     * again rather than replaying a cache.  Rebuilding the clamps from the
     * compiled constants is the entire design of AppleTas2764Core; a cache
     * would make itself the record of what they were.
     *
     * AppleMcaSafetyStart re-initialises the supervisor, which clears a
     * latched trip.  That is correct here and only here: a D3 transition tore
     * the amplifiers down to no power and built them back up, so a latch from
     * the previous power cycle describes hardware that no longer exists.  The
     * supervisor comes back assuming the voice coils are hot, as it always
     * does.
     */
    WdfSpinLockAcquire(adapter->HwLock);
    adapter->AmpGroupOff = FALSE;
    ntasi_sgv2_on_resume(&adapter->Sgv2);
    WdfSpinLockRelease(adapter->HwLock);

    status = AppleMcaSafetyStart(adapter);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        return status;
    }

    status = AppleMcaBringUpHardware(adapter);
    if (!NT_SUCCESS(status)) {
        AppleMcaSafetyStop(adapter);
        return status;
    }

    AppleMcaStartCapture(adapter);
    if (adapter->DisplayStateHandle == NULL) {
        if (!NT_SUCCESS(PoRegisterPowerSettingCallback(
                WdfDeviceWdmGetDeviceObject(Device),
                &kMcaGuidConsoleDisplayState,
                AppleMcaDisplayStateCallback,
                adapter,
                &adapter->DisplayStateHandle))) {
            adapter->DisplayStateHandle = NULL;
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS AppleMcaEvtD0Exit(WDFDEVICE Device, WDF_POWER_DEVICE_STATE TargetState)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;

    UNREFERENCED_PARAMETER(TargetState);

    /*
     * Leaving D0 with the amplifiers driven would leave a DMA engine writing
     * into a suspending SoC and six amplifiers holding whatever the last frame
     * was.  Everything comes down, in the same order the stop paths use:
     * render (which mutes the amplifiers while the clock is still running),
     * then the capture streams, then the amplifiers to SHUTDOWN and SDZ low.
     */
    AppleMcaStopCapture(adapter);
    AppleMcaSafetyStop(adapter);

    {
        BOOLEAN was_ready;

        WdfSpinLockAcquire(adapter->HwLock);
        was_ready = adapter->HardwareReady;
        adapter->HardwareReady = FALSE;
        WdfSpinLockRelease(adapter->HwLock);

        if (was_ready) {
            AppleMcaAmpShutdownAll(adapter);
            if (adapter->IsT8103) {
                AppleMcaClusterDisableClocks(adapter, NTASI_MCA_T8103_SPEAKER_PORT_LEFT);
                AppleMcaClusterDisableClocks(adapter, NTASI_MCA_T8103_SPEAKER_CLUSTER);
            } else {
                AppleMcaClusterDisableClocks(adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_LEFT);
                AppleMcaClusterDisableClocks(adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_RIGHT);
            }
            AppleMcaPowerDownChain(adapter);
        }
    }

    /*
     * The supervisor has to earn its arming again from live sense blocks after
     * a resume.  Clearing this here rather than in D0Entry means a resume that
     * fails part-way through still cannot leave a stale "armed" behind it.
     */
    adapter->SafetyArmed = FALSE;
    adapter->SenseBlocksSubmitted = 0;
    adapter->Telemetry.SafetyArmed = FALSE;
    adapter->Telemetry.AmpsSenseArmed = FALSE;
    adapter->Telemetry.AmpsOutputActive = FALSE;
    return STATUS_SUCCESS;
}

/* ------------------------------------------- speakerguardd v2 helpers -- */

static NTSTATUS AppleMcaSgv2StatusToNt(int rc)
{
    switch (rc) {
    case NTASI_SGV2_OK:                return STATUS_SUCCESS;
    case NTASI_SGV2_ERR_ARGUMENT:      return STATUS_INVALID_PARAMETER;
    case NTASI_SGV2_ERR_BUSY:          return STATUS_SHARING_VIOLATION;
    case NTASI_SGV2_ERR_NOT_OWNER:     return STATUS_ACCESS_DENIED;
    case NTASI_SGV2_ERR_LAPSED:        return STATUS_IO_TIMEOUT;
    case NTASI_SGV2_ERR_FAULT:         return STATUS_DEVICE_HARDWARE_ERROR;
    case NTASI_SGV2_ERR_NOT_PROVISIONED:
                                       return STATUS_DEVICE_NOT_READY;
    default:                           return STATUS_UNSUCCESSFUL;
    }
}

static VOID AppleMcaFillSgv2InfoLocked(PNTASI_MCA_ADAPTER Adapter,
                                       PNTASI_MCA_SGV2_INFO Info)
{
    ULONG64 now = AppleMcaSafetyNow();
    ULONG ampCount;
    ULONG i;

    RtlZeroMemory(Info, sizeof(*Info));
    Info->Version = NTASI_MCA_SGV2_VERSION;
    Info->Size = sizeof(*Info);

    if (Adapter->BoardValid) {
        RtlCopyMemory(Info->Board, Adapter->Board, NTASI_MCA_SGV2_BOARD_LEN);
        Info->BoardValid = 1u;
    }
    if (Adapter->UnitIdValid) {
        RtlCopyMemory(Info->UnitIdSha256, Adapter->UnitIdSha256,
                      NTASI_MCA_SGV2_UNIT_ID_LEN);
        Info->UnitIdValid = 1u;
    }
    Info->SpeakerId = Adapter->SpeakerId;
    Info->SpeakerIdValid = Adapter->SpeakerIdValid ? 1u : 0u;

    if (Adapter->IsT8103) {
        Info->AmpFamily = NTASI_MCA_SGV2_AMP_TAS2770;
        ampCount = NTASI_TAS5770_J313_AMP_COUNT;
        Info->Channels = NTASI_TAS5770_J313_AMP_COUNT;
        Info->DvcFloorRaw = NTASI_TAS5770_DVC_FLOOR;
        Info->DvcLockedRaw = NTASI_TAS5770_DVC_LOCKED;
        Info->AmpGainCeilingRaw = NTASI_TAS5770_AMP_GAIN_MAX;
    } else {
        Info->AmpFamily = NTASI_MCA_SGV2_AMP_SN012776;
        ampCount = NTASI_TAS2764_J414S_AMP_COUNT;
        Info->Channels = NTASI_TAS2764_J414S_AMP_COUNT;
        Info->DvcFloorRaw = NTASI_TAS2764_DVC_FLOOR;
        Info->DvcLockedRaw = NTASI_TAS2764_DVC_LOCKED;
        Info->AmpGainCeilingRaw = NTASI_TAS2764_AMP_GAIN_MAX;
    }

    Info->AmpCount = ampCount;
    Info->AmpProbeMask = Adapter->Telemetry.AmpProbeMask;
    Info->SampleRate = NTASI_MCA_DEFAULT_RATE;
    Info->HardwareReady = Adapter->HardwareReady ? 1u : 0u;
    Info->AmpsInitialised = Adapter->Telemetry.AmpsInitialised ? 1u : 0u;
    Info->AmpsOutputActive = Adapter->Telemetry.AmpsOutputActive ? 1u : 0u;
    Info->RenderPortConnected = Adapter->Telemetry.RenderPortConnected ? 1u : 0u;
    Info->RenderPermitted = Adapter->RenderPermitted ? 1u : 0u;
    Info->SpeakerAudibleOptIn = Adapter->SpeakerAudibleOptIn ? 1u : 0u;
    Info->StreamDemand = Adapter->AcxRenderStreamRunning ? 1u : 0u;
    Info->OwnerConnected = (Adapter->Sgv2.owner_token != 0u) ? 1u : 0u;
    Info->LeaseActive = ntasi_sgv2_render_lease_valid(&Adapter->Sgv2, now) ? 1u : 0u;
    Info->LeaseAudible = ntasi_sgv2_audible_permitted(&Adapter->Sgv2, now) ? 1u : 0u;
    Info->LeaseLapsed = Adapter->Sgv2.lease_lapsed ? 1u : 0u;
    Info->LeaseRemainingMs = ntasi_sgv2_remaining_ms(&Adapter->Sgv2, now);
    Info->CrossoverDeclared = Adapter->Sgv2.crossover_declared ? 1u : 0u;
    Info->AtspProvisioned =
        (Adapter->Atsp.initialised && Adapter->Sgv2.atsp_provisioned) ? 1u : 0u;
    Info->HardFaultLatched =
        (Adapter->Safety.tripped || Adapter->Sgv2.hard_fault) ? 1u : 0u;
    Info->ProvisionedCrc = Adapter->Sgv2.provisioned_crc;
    Info->GrantedCeilingCdb = Adapter->Sgv2.granted_ceiling_cdb;
    Info->RenewCount = Adapter->Sgv2.renew_count;
    Info->ReleaseCount = Adapter->Sgv2.release_count;
    Info->LapseCount = Adapter->Sgv2.lapse_count;
    Info->RenderFramesWritten = Adapter->Telemetry.RenderFramesWritten;
    Info->RenderAuthDenied = Adapter->Telemetry.RenderAuthDenied;
    Info->RenderUnderruns = Adapter->Telemetry.RenderUnderruns;

    for (i = 0; i < ampCount && i < NTASI_MCA_SGV2_MAX_AMPS; i++) {
        PNTASI_MCA_SGV2_AMP_STATUS a = &Info->Amps[i];
        ULONG gainRaw;
        ULONG dvcRaw;
        ULONG dvcLocked;
        ULONG dvcFloor;

        a->Index = i;
        a->Probed = ((Adapter->Telemetry.AmpProbeMask >> i) & 1u) ? 1u : 0u;
        if (Adapter->IsT8103) {
            gainRaw = Adapter->Telemetry.AmpGainReadback[i] & NTASI_TAS5770_AMP_GAIN_MASK;
            dvcLocked = NTASI_TAS5770_DVC_LOCKED;
            dvcFloor = ntasi_tas5770_dvc_for_ceiling(Adapter->Sgv2.granted_ceiling_cdb);
        } else {
            gainRaw = (Adapter->Telemetry.AmpGainReadback[i] &
                       NTASI_TAS2764_CHNL_0_GAIN_MASK) >>
                      NTASI_TAS2764_CHNL_0_GAIN_SHIFT;
            dvcLocked = NTASI_TAS2764_DVC_LOCKED;
            dvcFloor = NTASI_TAS2764_DVC_FLOOR;
        }
        dvcRaw = Adapter->Telemetry.AmpDvcReadback[i];
        a->GainRaw = gainRaw;
        a->GainCentiDb = 1100 + (LONG)(gainRaw * 50u);
        a->GainStepCentiDb = 50;
        a->DvcRaw = dvcRaw;
        a->DvcCentiDb = (dvcRaw >= dvcLocked) ? NTASI_MCA_SGV2_DVC_MUTED_CDB
                                              : -(LONG)(dvcRaw * 50u);
        a->DvcCeilingCentiDb =
            Info->LeaseAudible ? -(LONG)(dvcFloor * 50u) : NTASI_MCA_SGV2_DVC_MUTED_CDB;
        a->DvcStepCentiDb = 50;
        a->LatchedFaultBits = Adapter->Telemetry.AmpLatchedFault[i];
        a->TempRaw = Adapter->Telemetry.AmpTemp[i];
        a->GroupOff = Adapter->AmpGroupOff ? 1u : 0u;
    }
}

static uintptr_t AppleMcaRequestOwnerToken(WDFREQUEST Request)
{
    PIRP irp = WdfRequestWdmGetIrp(Request);

    if (irp != NULL) {
        PIO_STACK_LOCATION irpSp = IoGetCurrentIrpStackLocation(irp);

        if (irpSp != NULL && irpSp->FileObject != NULL) {
            return (uintptr_t)irpSp->FileObject;
        }
    }
    return (uintptr_t)WdfRequestGetFileObject(Request);
}

static NTSTATUS AppleMcaWdmFileCleanupOrClose(WDFDEVICE Device, PIRP Irp)
{
    PNTASI_MCA_ADAPTER adapter = AppleMcaAdapterFromDevice(Device);
    PIO_STACK_LOCATION irpSp = IoGetCurrentIrpStackLocation(Irp);
    PFILE_OBJECT wdmFile = (irpSp != NULL) ? irpSp->FileObject : NULL;
    BOOLEAN revoked = FALSE;

    if (adapter != NULL && wdmFile != NULL) {
        WdfSpinLockAcquire(adapter->HwLock);
        revoked = (BOOLEAN)ntasi_sgv2_on_owner_close(&adapter->Sgv2, (uintptr_t)wdmFile);
        WdfSpinLockRelease(adapter->HwLock);

        if (revoked) {
            (VOID)AppleMcaRenderSyncAudibleT8103(adapter);
        }
    }
    /*
     * Required by KMDF before WdfDeviceWdmDispatchPreprocessedIrp when no
     * completion routine is installed: without IoSkipCurrentIrpStackLocation,
     * the framework/ACX receives an uninitialised stack location and never
     * tears down closed ACX stream file objects.
     */
    IoSkipCurrentIrpStackLocation(Irp);
    return WdfDeviceWdmDispatchPreprocessedIrp(Device, Irp);
}

/* ---------------------------------------------------------------- IOCTL */

VOID AppleMcaEvtIoDeviceControl(WDFQUEUE Queue, WDFREQUEST Request, size_t OutputLength,
                                size_t InputLength, ULONG IoControlCode)
{
    WDFDEVICE device = WdfIoQueueGetDevice(Queue);
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t written = 0;

    UNREFERENCED_PARAMETER(InputLength);

    switch (IoControlCode) {
    case IOCTL_NTASI_MCA_REFRESH_AMP_STATE:
    case IOCTL_NTASI_MCA_GET_TELEMETRY: {
        PNTASI_MCA_TELEMETRY_REPORT report = NULL;

        if (OutputLength < sizeof(*report)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*report), (PVOID *)&report,
                                                NULL);
        if (!NT_SUCCESS(status))
            break;

        if (IoControlCode == IOCTL_NTASI_MCA_REFRESH_AMP_STATE && adapter->HardwareReady) {
            WdfSpinLockAcquire(adapter->HwLock);
            /*
             * Re-read only the volatile registers.  This is a pure read: no
             * amplifier state is changed, and there is no code path from here
             * to PWR_CTRL or DVC.
             */
            AppleMcaSafetyPollAmps(adapter);
            WdfSpinLockRelease(adapter->HwLock);
        }

        AppleMcaFillTelemetryReport(adapter, report);
        written = sizeof(*report);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_GET_SAFETY_POSTURE: {
        PNTASI_MCA_SAFETY_POSTURE posture = NULL;

        if (OutputLength < sizeof(*posture)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*posture),
                                                (PVOID *)&posture, NULL);
        if (!NT_SUCCESS(status))
            break;

        AppleMcaFillSafetyPosture(adapter, posture);
        written = sizeof(*posture);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_ARM_RENDER_SNAPSHOT: {
        PNTASI_MCA_RENDER_SNAPSHOT snapshot = NULL;

        if (OutputLength < sizeof(*snapshot)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*snapshot),
                                                (PVOID *)&snapshot, NULL);
        if (!NT_SUCCESS(status))
            break;

        if (adapter->RenderSnapshot == NULL) {
            status = STATUS_DEVICE_NOT_READY;
            break;
        }

        /*
         * Arming invalidates the previous capture before it requests the next
         * one, so a caller that arms and reads without waiting cannot mistake
         * a stale period for a fresh one.  Under CaptureLock because the
         * refill is the other writer of these two fields.
         */
        WdfSpinLockAcquire(adapter->CaptureLock);
        adapter->RenderSnapshot->Valid = 0;
        adapter->RenderSnapshotArmed = TRUE;
        RtlCopyMemory(snapshot, adapter->RenderSnapshot, sizeof(*snapshot));
        WdfSpinLockRelease(adapter->CaptureLock);
        written = sizeof(*snapshot);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_GET_RENDER_SNAPSHOT: {
        PNTASI_MCA_RENDER_SNAPSHOT snapshot = NULL;

        if (OutputLength < sizeof(*snapshot)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*snapshot),
                                                (PVOID *)&snapshot, NULL);
        if (!NT_SUCCESS(status))
            break;

        if (adapter->RenderSnapshot == NULL) {
            status = STATUS_DEVICE_NOT_READY;
            break;
        }

        /*
         * Under CaptureLock, which is the other writer.  It costs the refill a
         * 12 KiB copy at DISPATCH_LEVEL -- around two microseconds, against a
         * 10 ms tick -- and it is the difference between a reader that always
         * sees one whole period and one that can catch a capture halfway
         * through and read a frame from each of two.  A lock-free flag would
         * have to be a full seqlock with a retry loop to say as much.
         */
        WdfSpinLockAcquire(adapter->CaptureLock);
        RtlCopyMemory(snapshot, adapter->RenderSnapshot, sizeof(*snapshot));
        WdfSpinLockRelease(adapter->CaptureLock);
        written = sizeof(*snapshot);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_GET_CAPTURE_STATE: {
        PNTASI_MCA_CAPTURE_REPORT report = NULL;

        if (OutputLength < sizeof(*report)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*report),
                                                (PVOID *)&report, NULL);
        if (!NT_SUCCESS(status))
            break;

        WdfSpinLockAcquire(adapter->CaptureLock);
        AppleMcaFillCaptureReport(adapter, report);
        WdfSpinLockRelease(adapter->CaptureLock);
        written = sizeof(*report);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_SGV2_GET_INFO: {
        PNTASI_MCA_SGV2_INFO info = NULL;

        if (OutputLength < sizeof(*info)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*info), (PVOID *)&info,
                                                NULL);
        if (!NT_SUCCESS(status))
            break;

        WdfSpinLockAcquire(adapter->HwLock);
        if (adapter->HardwareReady) {
            AppleMcaSafetyPollAmps(adapter);
        }
        AppleMcaFillSgv2InfoLocked(adapter, info);
        WdfSpinLockRelease(adapter->HwLock);
        written = sizeof(*info);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_SGV2_ACQUIRE: {
        uintptr_t ownerToken = AppleMcaRequestOwnerToken(Request);
        int rc;

        if (ownerToken == 0u) {
            status = STATUS_INVALID_HANDLE;
            break;
        }
        WdfSpinLockAcquire(adapter->HwLock);
        rc = ntasi_sgv2_acquire(&adapter->Sgv2, ownerToken);
        WdfSpinLockRelease(adapter->HwLock);
        status = AppleMcaSgv2StatusToNt(rc);
        break;
    }

    case IOCTL_NTASI_MCA_SGV2_PROVISION_ATSP: {
        PNTASI_MCA_SGV2_ATSP_PROVISION prov = NULL;
        uintptr_t ownerToken = AppleMcaRequestOwnerToken(Request);
        struct ntasi_atsp_config cfg;
        struct ntasi_atsp_state nextAtsp;
        ULONG ch;

        if (InputLength < sizeof(*prov)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*prov), (PVOID *)&prov,
                                               NULL);
        if (!NT_SUCCESS(status))
            break;
        if (prov->Version != NTASI_MCA_SGV2_VERSION || prov->Size != sizeof(*prov) ||
            prov->ParamsCrc == 0u ||
            prov->Channels != NTASI_MCA_RENDER_ENDPOINT_CHANNELS ||
            prov->SampleRate != NTASI_MCA_DEFAULT_RATE) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        if (adapter->BoardValid &&
            RtlCompareMemory(prov->Board, adapter->Board, NTASI_MCA_SGV2_BOARD_LEN) !=
                NTASI_MCA_SGV2_BOARD_LEN) {
            status = STATUS_ACCESS_DENIED;
            break;
        }

        RtlZeroMemory(&cfg, sizeof(cfg));
        cfg.channels = prov->Channels;
        cfg.sample_rate = prov->SampleRate;
        cfg.gain_link_all = (prov->GainLinkAll != 0u) ? true : false;
        for (ch = 0; ch < prov->Channels; ch++) {
            cfg.slot[ch].v_fs_mv = prov->Slots[ch].VfsMv;
            cfg.slot[ch].rdc_mohm = prov->Slots[ch].RdcMohm;
            cfg.slot[ch].rth_vc_mdeg_per_w = prov->Slots[ch].RthVcMdegPerW;
            cfg.slot[ch].tau_vc_ms = prov->Slots[ch].TauVcMs;
            cfg.slot[ch].rth_mg_mdeg_per_w = prov->Slots[ch].RthMgMdegPerW;
            cfg.slot[ch].tau_mg_ms = prov->Slots[ch].TauMgMs;
            cfg.slot[ch].ambient_mdeg = prov->Slots[ch].AmbientMdeg;
            cfg.slot[ch].temp_limit_mdeg = prov->Slots[ch].TempLimitMdeg;
            cfg.slot[ch].hard_headroom_mdeg = prov->Slots[ch].HardHeadroomMdeg;
            cfg.slot[ch].attack_ms = prov->Slots[ch].AttackMs;
            cfg.slot[ch].release_ms = prov->Slots[ch].ReleaseMs;
        }

        /* Validate and initialise conservatively hot before swapping into live state. */
        if (ntasi_atsp_init(&nextAtsp, &cfg, true) != NTASI_ATSP_OK) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        WdfSpinLockAcquire(adapter->CaptureLock);
        WdfSpinLockAcquire(adapter->HwLock);
        if (adapter->Sgv2.owner_token != 0u &&
            !ntasi_sgv2_is_owner(&adapter->Sgv2, ownerToken)) {
            status = STATUS_ACCESS_DENIED;
        } else if (adapter->Sgv2.lease_active ||
                   adapter->Telemetry.RenderPortConnected ||
                   adapter->Telemetry.AmpsOutputActive) {
            /* Wait for revocation and mute even when the new CRC matches. */
            status = STATUS_SHARING_VIOLATION;
        } else {
            adapter->Atsp = nextAtsp;
            ntasi_sgv2_set_provisioned(&adapter->Sgv2, prov->ParamsCrc, true);
            adapter->LastAtspIdle100ns = AppleMcaSafetyNow();
            status = STATUS_SUCCESS;
        }
        WdfSpinLockRelease(adapter->HwLock);
        WdfSpinLockRelease(adapter->CaptureLock);
        break;
    }

    case IOCTL_NTASI_MCA_SGV2_SET_CROSSOVER: {
        PNTASI_MCA_SGV2_CROSSOVER_REQ req = NULL;
        uintptr_t ownerToken = AppleMcaRequestOwnerToken(Request);
        int rc;

        if (ownerToken == 0u) {
            status = STATUS_INVALID_HANDLE;
            break;
        }
        if (InputLength < sizeof(*req)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req,
                                               NULL);
        if (!NT_SUCCESS(status))
            break;
        if (req->Version != NTASI_MCA_SGV2_VERSION || req->Size != sizeof(*req)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        WdfSpinLockAcquire(adapter->HwLock);
        rc = ntasi_sgv2_set_crossover(&adapter->Sgv2, ownerToken,
                                      (req->Declared != 0u) ? true : false);
        WdfSpinLockRelease(adapter->HwLock);
        status = AppleMcaSgv2StatusToNt(rc);
        break;
    }

    case IOCTL_NTASI_MCA_SGV2_RENEW_LEASE: {
        PNTASI_MCA_SGV2_LEASE_REQ req = NULL;
        PNTASI_MCA_SGV2_LEASE_RESP resp = NULL;
        uintptr_t ownerToken = AppleMcaRequestOwnerToken(Request);
        NTASI_MCA_SGV2_LEASE_REQ reqCopy;
        ULONG64 now;
        int rc;
        NTSTATUS syncStatus;

        if (ownerToken == 0u) {
            status = STATUS_INVALID_HANDLE;
            break;
        }
        if (InputLength < sizeof(*req) || OutputLength < sizeof(*resp)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req,
                                               NULL);
        if (!NT_SUCCESS(status))
            break;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*resp), (PVOID *)&resp,
                                                NULL);
        if (!NT_SUCCESS(status))
            break;
        /* METHOD_BUFFERED aliases input and output buffers; copy req first. */
        reqCopy = *req;
        if (reqCopy.Version != NTASI_MCA_SGV2_VERSION ||
            reqCopy.Size != sizeof(reqCopy)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        /* Re-read SpeakerAudible registry opt-in at PASSIVE_LEVEL so a human
         * toggling SpeakerAudible takes effect cleanly without reboot. */
        AppleMcaReadRegistryRenderOptIn(adapter);

        WdfSpinLockAcquire(adapter->HwLock);
        ntasi_sgv2_set_audible_opt_in(&adapter->Sgv2,
                                      adapter->SpeakerAudibleOptIn != FALSE);
        now = AppleMcaSafetyNow();
        rc = ntasi_sgv2_renew(
            &adapter->Sgv2, ownerToken, now, reqCopy.LeaseMs,
            ((reqCopy.Flags & NTASI_MCA_SGV2_LEASE_FLAG_AUDIBLE) != 0u) ? true : false,
            reqCopy.ParamsCrc, reqCopy.CeilingCentiDb);
        status = AppleMcaSgv2StatusToNt(rc);
        if (adapter->IsT8103 && adapter->HardwareReady && adapter->AcxRenderStreamRunning &&
            NT_SUCCESS(status) &&
            ntasi_sgv2_audible_permitted(&adapter->Sgv2, now))
            status = AppleMcaAmpApplyT8103CeilingLocked(adapter);
        if (adapter->IsT8103 && adapter->HardwareReady &&
            (!adapter->AcxRenderStreamRunning ||
             !ntasi_sgv2_audible_permitted(&adapter->Sgv2, AppleMcaSafetyNow()))) {
            NTSTATUS muteStatus = AppleMcaAmpMuteT8103Locked(adapter);

            if (NT_SUCCESS(status))
                status = muteStatus;
            AppleMcaDmaDisconnectRenderPortT8103(adapter);
        }
        WdfSpinLockRelease(adapter->HwLock);

        syncStatus = AppleMcaRenderSyncAudibleT8103(adapter);
        if (!NT_SUCCESS(status))
            break;
        status = syncStatus;
        if (!NT_SUCCESS(status))
            break;

        WdfSpinLockAcquire(adapter->HwLock);
        now = AppleMcaSafetyNow();
        RtlZeroMemory(resp, sizeof(*resp));
        resp->Version = NTASI_MCA_SGV2_VERSION;
        resp->Size = sizeof(*resp);
        resp->LeaseActive = ntasi_sgv2_render_lease_valid(&adapter->Sgv2, now) ? 1u : 0u;
        resp->LeaseAudible = ntasi_sgv2_audible_permitted(&adapter->Sgv2, now) ? 1u : 0u;
        resp->LeaseRemainingMs = ntasi_sgv2_remaining_ms(&adapter->Sgv2, now);
        resp->ActiveCeilingCentiDb = resp->LeaseAudible
            ? -(LONG)(ntasi_tas5770_dvc_for_ceiling(adapter->Sgv2.granted_ceiling_cdb) *
                      NTASI_TAS5770_DVC_STEP_CDB)
            : NTASI_MCA_SGV2_DVC_MUTED_CDB;
        WdfSpinLockRelease(adapter->HwLock);
        written = sizeof(*resp);
        break;
    }

    case IOCTL_NTASI_MCA_SGV2_RELEASE_LEASE: {
        uintptr_t ownerToken = AppleMcaRequestOwnerToken(Request);
        int rc;

        if (ownerToken == 0u) {
            status = STATUS_INVALID_HANDLE;
            break;
        }
        WdfSpinLockAcquire(adapter->HwLock);
        rc = ntasi_sgv2_release(&adapter->Sgv2, ownerToken);
        status = AppleMcaSgv2StatusToNt(rc);
        if (NT_SUCCESS(status) && adapter->IsT8103 && adapter->HardwareReady) {
            status = AppleMcaAmpMuteT8103Locked(adapter);
            AppleMcaDmaDisconnectRenderPortT8103(adapter);
        }
        WdfSpinLockRelease(adapter->HwLock);
        break;
    }

    default:
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, written);
}

/* ---------------------------------------------------------------- PnP */

NTSTATUS AppleMcaEvtDeviceAdd(WDFDRIVER Driver, PWDFDEVICE_INIT DeviceInit)
{
    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_OBJECT_ATTRIBUTES attributes;
    WDF_IO_QUEUE_CONFIG queueConfig;
    WDFDEVICE device = NULL;
    WDFQUEUE queue = NULL;
    PNTASI_MCA_DEVICE_CONTEXT ctx;
    NTSTATUS status;

    UNREFERENCED_PARAMETER(Driver);

    /*
     * ACX must be told about the device init BEFORE WdfDeviceCreate.  Doing it
     * afterwards is the classic ACX mistake and produces a device that
     * enumerates cleanly and has no audio endpoint anywhere.
     */
    status = AppleMcaAcxPrepareDeviceInit(DeviceInit);
    if (!NT_SUCCESS(status))
        return status;

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = AppleMcaEvtPrepareHardware;
    pnp.EvtDeviceReleaseHardware = AppleMcaEvtReleaseHardware;
    pnp.EvtDeviceD0Entry = AppleMcaEvtD0Entry;
    pnp.EvtDeviceD0Exit = AppleMcaEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnp);

    WdfDeviceInitSetIoType(DeviceInit, WdfDeviceIoBuffered);

    /*
     * Hook IRP_MJ_CLEANUP / IRP_MJ_CLOSE via WDM preprocess callbacks rather
     * than WdfDeviceInitSetFileObjectConfig so we never collide with ACX's
     * class-extension file-object management, while guaranteeing immediate
     * owner-token revocation and amp mute whenever speakerguardd closes or
     * crashes.
     */
    status = WdfDeviceInitAssignWdmIrpPreprocessCallback(
        DeviceInit, AppleMcaWdmFileCleanupOrClose, IRP_MJ_CLEANUP, NULL, 0);
    if (!NT_SUCCESS(status))
        return status;
    status = WdfDeviceInitAssignWdmIrpPreprocessCallback(
        DeviceInit, AppleMcaWdmFileCleanupOrClose, IRP_MJ_CLOSE, NULL, 0);
    if (!NT_SUCCESS(status))
        return status;

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes, NTASI_MCA_DEVICE_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attributes, &device);
    if (!NT_SUCCESS(status))
        return status;

    ctx = AppleMcaGetContext(device);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Adapter.Device = device;
    ntasi_sgv2_init(&ctx->Adapter.Sgv2);

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;
    status = WdfSpinLockCreate(&attributes, &ctx->Adapter.HwLock);
    if (!NT_SUCCESS(status))
        return status;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;
    status = WdfSpinLockCreate(&attributes, &ctx->Adapter.CaptureLock);
    if (!NT_SUCCESS(status))
        return status;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;
    status = WdfWaitLockCreate(&attributes, &ctx->Adapter.DmaResourceLock);
    if (!NT_SUCCESS(status))
        return status;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;
    status = WdfWaitLockCreate(&attributes, &ctx->Adapter.JackLock);
    if (!NT_SUCCESS(status))
        return status;

    {
        WDF_WORKITEM_CONFIG workConfig;

        WDF_WORKITEM_CONFIG_INIT(&workConfig, AppleMcaJackPollWorkFunc);
        workConfig.AutomaticSerialization = FALSE;
        WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
        attributes.ParentObject = device;
        status = WdfWorkItemCreate(&workConfig, &attributes, &ctx->Adapter.JackPollWork);
        if (!NT_SUCCESS(status))
            return status;
    }

    status = AppleMcaAcxInitializeDevice(&ctx->Adapter);
    if (!NT_SUCCESS(status))
        return status;

    /*
     * The render snapshot buffer, allocated once here because the refill that
     * fills it runs at DISPATCH_LEVEL and cannot allocate.  Parented to the
     * device so WDF frees it on removal; there is no other owner and no
     * teardown path that would otherwise remember to.
     *
     * Its absence is not fatal: it costs the phase-1 evidence IOCTLs, which
     * then report STATUS_DEVICE_NOT_READY, and nothing else.
     */
    {
        WDFMEMORY snapshotMemory = NULL;
        PVOID snapshot = NULL;

        WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
        attributes.ParentObject = device;
        if (NT_SUCCESS(WdfMemoryCreate(&attributes, NonPagedPoolNx,
                                       NTASI_MCA_POOL_TAG,
                                       sizeof(NTASI_MCA_RENDER_SNAPSHOT),
                                       &snapshotMemory, &snapshot))) {
            RtlZeroMemory(snapshot, sizeof(NTASI_MCA_RENDER_SNAPSHOT));
            ctx->Adapter.RenderSnapshot = (PNTASI_MCA_RENDER_SNAPSHOT)snapshot;
            ctx->Adapter.RenderSnapshot->Version =
                NTASI_MCA_RENDER_SNAPSHOT_VERSION;
            ctx->Adapter.RenderSnapshot->Size =
                sizeof(NTASI_MCA_RENDER_SNAPSHOT);
            ctx->Adapter.RenderSnapshot->Phase = (ULONG)NTASI_MCA_RENDER_PHASE;
            ctx->Adapter.RenderSnapshot->Channels =
                NTASI_MCA_RENDER_SNAPSHOT_CHANNELS;
        }
    }
    ctx->Adapter.Telemetry.RenderPhase = (UCHAR)NTASI_MCA_RENDER_PHASE;

    /*
     * Evaluate both halves of the render gate now, so the safety-posture IOCTL
     * reports the truth even if PrepareHardware later fails.  Both default to
     * FALSE and the AND of them is the only thing that could ever permit output.
     */
    AppleMcaReadAcpiRenderOptIn(&ctx->Adapter);
    AppleMcaReadRegistryRenderOptIn(&ctx->Adapter);
    ctx->Adapter.RenderPermitted =
        (ctx->Adapter.AcpiRenderOptIn && ctx->Adapter.RegistryRenderOptIn)
            ? TRUE
            : FALSE;
    ctx->Adapter.Telemetry.RenderPermitted = ctx->Adapter.RenderPermitted;

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchSequential);
    queueConfig.EvtIoDeviceControl = AppleMcaEvtIoDeviceControl;
    status = WdfIoQueueCreate(device, &queueConfig, WDF_NO_OBJECT_ATTRIBUTES, &queue);
    if (!NT_SUCCESS(status))
        return status;

    status = WdfDeviceCreateDeviceInterface(device, &GUID_DEVINTERFACE_APPLE_MCA_AUDIO,
                                            NULL);
    if (!NT_SUCCESS(status))
        return status;

    return STATUS_SUCCESS;
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath)
{
    WDF_DRIVER_CONFIG config;
    ACX_DRIVER_CONFIG acxConfig;
    WDFDRIVER driver = NULL;
    NTSTATUS status;

    WDF_DRIVER_CONFIG_INIT(&config, AppleMcaEvtDeviceAdd);
    status = WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES,
                             &config, &driver);
    if (!NT_SUCCESS(status))
        return status;

    /* Bind to the audio class extension.  Without this every Acx* call
     * dereferences a null function table. */
    ACX_DRIVER_CONFIG_INIT(&acxConfig);
    return AcxDriverInitialize(driver, &acxConfig);
}
