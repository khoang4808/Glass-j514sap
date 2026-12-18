/* SPDX-License-Identifier: MIT */
/*
 * AppleTypeC.sys - Multi-SoC Apple Silicon USB-C PD (Ace3 over SPMI),
 * ATCPHY (USB 2.0 / USB 3.0 5G / USB 3.1 Gen 2 10G / USB4 40G), and PIPEHANDLER driver.
 *
 * Binds \_SB.TYPC (ACPI\AURA8158, ACPI\AURA6038, etc.) published dynamically by Mu.
 * Zero proprietary tunables are compiled into this driver: every ATCPHY/USB2/DWC3
 * tunable is loaded at runtime from Mu's CRC32-verified 'AUCT' EfiReservedMemoryType
 * handoff table extracted from live iBoot ADT.
 *
 * Strict host-proxy safety: only guest-owned ports listed in Hdr.GuestPortMask are
 * ever touched on SPMI or ATCPHY; Aura's debug proxy port is never accessed.
 */

#include "AppleTypeC.h"
#include "../../common/adt/AppleAdtCore.h"
#include "AppleTypeCDpT8142.h"
#include "../AppleUsb4/AppleUsb4Ioctl.h"

#define TYPEC_LOG(_lvl, _fmt, ...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, (_lvl), "AppleTypeC: " _fmt, ##__VA_ARGS__)

/* Aura hypervisor capability query + proxy USB2 hotplug HVC ABI (hv.h) */
#define AURA_FB_SHADOW_CTL_MAGIC            0x4155524146424354ULL /* "AURAFBCT" */
#define AURA_FB_SHADOW_CTL_QUERY_CAPS       3ULL
#define AURA_CAP_VALID                      (1ULL << 63)
#define AURA_CAP_USB_PROXY_CTL              (1ULL << 3)

#define AURA_USB_PROXY_CTL_MAGIC            0x4155524155534250ULL /* "AURAUSBP" */
#define AURA_USB_PROXY_CTL_REATTACH         1ULL
#define AURA_USB_PROXY_CTL_REATTACH_UNSEEN  2ULL
#define AURA_USB_PROXY_CTL_DETACH           3ULL
#define AURA_USB_PROXY_CTL_PAUSE            4ULL

static BOOLEAN QueryAuraUsbProxyCtlCap(void) {
#if defined(_M_ARM64) || defined(__aarch64__)
    register ULONG64 x0 __asm__("x0") = AURA_FB_SHADOW_CTL_MAGIC;
    register ULONG64 x1 __asm__("x1") = AURA_FB_SHADOW_CTL_QUERY_CAPS;
    __asm__ __volatile__("hvc #0" : "+r"(x0) : "r"(x1) : "memory");
    return ((x0 & (AURA_CAP_VALID | AURA_CAP_USB_PROXY_CTL)) ==
            (AURA_CAP_VALID | AURA_CAP_USB_PROXY_CTL)) ? TRUE : FALSE;
#else
    return FALSE;
#endif
}

static void NotifyAuraUsbProxyCtl(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, ULONG64 Action) {
    if (!Ctx->AuraUsbProxyCtlSupported) {
        return;
    }
#if defined(_M_ARM64) || defined(__aarch64__)
    register ULONG64 x0 __asm__("x0") = AURA_USB_PROXY_CTL_MAGIC;
    register ULONG64 x1 __asm__("x1") = Action;
    __asm__ __volatile__("hvc #0" : "+r"(x0) : "r"(x1) : "memory");
#else
    UNREFERENCED_PARAMETER(Action);
#endif
}

/* {6fe69556-704a-47a0-8f24-c28d936fda47} GUID_CONSOLE_DISPLAY_STATE */
static const GUID kTypecGuidConsoleDisplayState = {
    0x6fe69556, 0x704a, 0x47a0,
    { 0x8f, 0x24, 0xc2, 0x8d, 0x93, 0x6f, 0xda, 0x47 }
};

static NTSTATUS
AppleTypeCDisplayStateCallback(
    _In_ LPCGUID SettingGuid,
    _In_reads_bytes_(ValueLength) PVOID Value,
    _In_ ULONG ValueLength,
    _Inout_opt_ PVOID Context
    )
{
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = (PAPPLE_TYPEC_DEVICE_CONTEXT)Context;
    ULONG state;
    LONG off;
    LONG prev;

    if (ctx == NULL || SettingGuid == NULL || Value == NULL || ValueLength < sizeof(ULONG))
        return STATUS_SUCCESS;
    if (!RtlEqualMemory(SettingGuid, &kTypecGuidConsoleDisplayState, sizeof(GUID)))
        return STATUS_SUCCESS;

    state = *(const ULONG *)Value;
    off = (state == 0u) ? 1 : 0;
    prev = InterlockedExchange(&ctx->DisplayOff, off);
    if (off != 0) {
        if (ctx->PollTimer != NULL)
            WdfTimerStop(ctx->PollTimer, FALSE);
    } else if (prev != 0 && !ctx->Stopping && ctx->PollTimer != NULL) {
        WdfTimerStart(ctx->PollTimer, WDF_REL_TIMEOUT_IN_MS(250));
    }
    return STATUS_SUCCESS;
}

/* Synchronously quiesce AppleUsb4 (\Device\AppleUsb4) before powering off ATCPHY.
 * Matches Linux tipd/core.c:819-822: ACIO must be shut down before ATCPHY power-off
 * or mode teardown to prevent fabric hangs on T8142. Must be called without Ctx->Lock. */
static void NotifyUsb4Quiesce(uint32_t PortIndex)
{
    UNICODE_STRING devName;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE hFile = NULL;

    RtlInitUnicodeString(&devName, APPLE_USB4_DEVICE_NAME);
    InitializeObjectAttributes(&oa, &devName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    NTSTATUS st = ZwCreateFile(&hFile, GENERIC_READ | GENERIC_WRITE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE,
                               FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
    if (!NT_SUCCESS(st)) {
        return;
    }

    APPLE_USB4_PORT_REQUEST req;
    req.PortIndex = PortIndex;
    req.CableInfoOverride = 0;
    (void)ZwDeviceIoControlFile(hFile, NULL, NULL, NULL, &iosb,
                                IOCTL_APPLE_USB4_QUIESCE,
                                &req, sizeof(req), NULL, 0);
    ZwClose(hFile);
}

/* -------------------------------------------------------------------------
 * Hardware register definitions (verified against Linux atc.c & Aura spmi.c)
 * ------------------------------------------------------------------------- */

/* Apple Gen 3 (T6031 nub-spmi-a0/a1) & Gen 4 (T8142 nub-spmi-a0) SPMI */
#define SPMI_GEN3_STATUS            0x000u
#define SPMI_GEN3_CMD               0x004u
#define SPMI_GEN3_REPLY             0x008u
#define SPMI_GEN3_STATUS_RX_EMPTY   (1u << 24)
#define SPMI_GEN3_STATUS_TX_EMPTY   (1u << 8)

#define SPMI_GEN4_STATUS            0x200u
#define SPMI_GEN4_CMD               0x210u
#define SPMI_GEN4_REPLY             0x220u
#define SPMI_STATUS_RX_EMPTY        (1u << 30)
#define SPMI_STATUS_TX_EMPTY        (1u << 14)
#define SPMI_CMD_ACTIVE             (1u << 15)
#define SPMI_REPLY_ACK              (1u << 15)

#define SPMI_OPC_EXT_WRITE          0x00u
#define SPMI_OPC_WAKEUP             0x13u
#define SPMI_OPC_EXT_READ           0x20u
#define SPMI_OPC_ZERO_WRITE         0x80u

/* Ace3 (sn201202x) SPMI indirect register bridge */
#define ACE3_SPMI_REG_SELECT        0x00u
#define ACE3_SPMI_REG_SIZE          0x1Fu
#define ACE3_SPMI_REG_DATA          0x20u
#define ACE3_SPMI_SELECT_TRIG       0x80u

/* Ace3 / TPS6598x registers */
#define ACE3_REG_MODE               0x03u
#define ACE3_REG_CMD1               0x08u
#define ACE3_REG_DATA1              0x09u
#define ACE3_REG_INT_EVENT1         0x14u
#define ACE3_REG_INT_MASK1          0x16u
#define ACE3_REG_INT_CLEAR1         0x18u
#define ACE3_REG_STATUS             0x1Au
#define ACE3_REG_POWER_STATE        0x20u
#define ACE3_REG_ACTIVE_PDO         0x34u
#define ACE3_REG_POWER_STATUS       0x3Fu
#define ACE3_REG_RX_ID_SOP          0x48u
#define ACE3_REG_DATA_STATUS        0x5Fu
#define ACE3_CMD_INVALID            0x444D4321u /* "!CMD" */

/* Ace3 STATUS (0x1A) bits */
#define ACE3_STATUS_PLUG_PRESENT    (1u << 0)
#define ACE3_STATUS_PLUG_FLIPPED    (1u << 4)
#define ACE3_STATUS_PORT_ROLE_SRC   (1u << 5)
#define ACE3_STATUS_DATA_ROLE_DFP   (1u << 6)
#define ACE3_STATUS_USB_HOST_MASK   (3u << 22)

/* Ace3 DATA_STATUS (0x5F) bits (sn201202x / cd321x layout) */
#define ACE3_DS_DATA_CONN           (1u << 0)
#define ACE3_DS_CONN_ORIENTATION    (1u << 1)
#define ACE3_DS_USB2_CONN           (1u << 4)
#define ACE3_DS_USB3_CONN           (1u << 5)
#define ACE3_DS_USB3_SPEED_GEN2     (1u << 6)
#define ACE3_DS_DP_CONN             (1u << 8)
#define ACE3_DS_TBT_CONN            (1u << 16)
#define ACE3_DS_USB4_CONN           (1u << 23)
#define ACE3_DS_CABLE_SPEED_SHIFT   25u
#define ACE3_DS_CABLE_SPEED_MASK    (7u << 25)

/* T8142 (ATCPHY_GENERATION_T8122) core registers (base 0x403000000 + p*0x8000000) */
#define ACIOPHY_CFG0                0x00008u
#define ACIOPHY_CFG0_COMMON_BIG     (1u << 0)
#define ACIOPHY_CFG0_COMMON_BIG_OV  (1u << 1)
#define ACIOPHY_CFG0_COMMON_SMALL   (1u << 2)
#define ACIOPHY_CFG0_COMMON_SMALL_OV (1u << 3)
#define ACIOPHY_CFG0_COMMON_CLAMP   (1u << 4)
#define ACIOPHY_CFG0_COMMON_CLAMP_OV (1u << 5)

#define ACIOPHY_LANE_MODE_T8122     0x00060u
#define ACIOPHY_CROSSBAR_T8122      0x00064u
#define ACIOPHY_CROSSBAR_USB4       0x00u
#define ACIOPHY_CROSSBAR_USB4_SWAP  0x01u
#define ACIOPHY_CROSSBAR_OFF        0x0Au
#define ACIOPHY_CROSSBAR_USB3_DP    (0x10u | (0x008u << 5))
#define ACIOPHY_CROSSBAR_USB3_SWAP  (0x11u | (0x008u << 5))
#define ACIOPHY_CROSSBAR_DP         (0x14u | (0x100u << 5) | (1u << 17))
#define ACIOPHY_CROSSBAR_DP_SWAP    (0x14u | (0x008u << 5))

#define AUS_COMMON_DIG_RCAL1        0x00804u
#define AUS_COMMON_DIG_RCAL1_DONE   (1u << 0)
#define AUS_COMMON_SHIM_BIAS        0x00A00u
#define AUS_COMMON_SHIM_BGBIAS_OV   (1u << 1)

/* T8122/T8142 USB3 host BIST registers (Linux atc.c:1477-1567) */
#define ACIOPHY_BIST_CFG1           0x17000u
#define ACIOPHY_BIST_CFG1_CLK_EN    (1u << 0)
#define ACIOPHY_BIST_CFG1_USB_EN    (1u << 2)
#define ACIOPHY_BIST_CFG2           0x17004u
#define ACIOPHY_BIST_CFG2_STAT_RE   (1u << 2)
#define ACIOPHY_BIST_STATUS2        0x17080u
#define ACIOPHY_BIST_STATUS2_LN0    (1u << 7)
#define ACIOPHY_BIST_OV1            0x17088u
#define ACIOPHY_BIST_OV1_RESET_N    0x00100000u
#define ACIOPHY_BIST_OV1_PD_SHIFT   25u
#define ACIOPHY_BIST_OV1_PD_MASK    (3u << 25)
#define ACIOPHY_BIST_OV2            0x1708Cu
#define ACIOPHY_BIST_OV2_RESET_N    0x200u
#define ACIOPHY_BIST_OV2_PD         0x020u

#define ATCPHY_POWER_CTRL           0x20000u
#define ATCPHY_POWER_SLEEP_SMALL    (1u << 0)
#define ATCPHY_POWER_SLEEP_BIG      (1u << 1)
#define ATCPHY_POWER_CLAMP_EN       (1u << 2)
#define ATCPHY_POWER_APB_RESET_N    (1u << 3)
#define ATCPHY_POWER_PHY_RESET_N    (1u << 4)
#define ATCPHY_POWER_STAT           0x20004u
#define ATCPHY_MISC                 0x20008u
#define ATCPHY_MISC_RESET_N         (1u << 0)

/* T8142 PIPEHANDLER registers (0x402A84000 + p*0x8000000) */
#define PIPE_OVERRIDE               0x00u
#define PIPE_OVERRIDE_RXVALID       (1u << 0)
#define PIPE_OVERRIDE_RXDETECT      (1u << 2)
#define PIPE_OVERRIDE_VALUES        0x04u
#define PIPE_OVERRIDE_VAL_RXDET0    (1u << 1)
#define PIPE_OVERRIDE_VAL_RXDET1    (1u << 2)
#define PIPE_MUX_CTRL               0x0Cu
#define PIPE_MUX_CLK_MASK_T8122     0x38u
#define PIPE_MUX_CLK_SHIFT_T8122    3u
#define PIPE_MUX_DATA_MASK_T8122    0x07u
#define PIPE_MUX_CLK_MASK_T8142     0x70u
#define PIPE_MUX_CLK_SHIFT_T8142    4u
#define PIPE_MUX_DATA_MASK_T8142    0x03u
#define PIPE_MUX_CLK_OFF            0u
#define PIPE_MUX_CLK_USB3           1u
#define PIPE_MUX_CLK_USB4           2u
#define PIPE_MUX_CLK_DUMMY          4u
#define PIPE_MUX_DATA_USB3          0u
#define PIPE_MUX_DATA_USB4          1u
#define PIPE_MUX_DATA_DUMMY         2u
#define PIPE_LOCK_REQ               0x10u
#define PIPE_LOCK_ACK               0x14u
#define PIPE_LOCK_EN                (1u << 0)
#define PIPE_AON_GEN                0x1Cu
#define PIPE_NONSELECTED_OVERRIDE   0x20u
#define PIPE_NSO_NATIVE_PD_MASK     0x0Fu
#define PIPE_NSO_NATIVE_RESET       (1u << 12)
#define PIPE_NSO_DUMMY_PHY_EN       (1u << 15)
#define PIPE_NSO_BOOT_HOLD          (1u << 16)

/* USB2PHY registers (0x402A90000 + p*0x8000000) */
#define USB2PHY_USBCTL              0x00u
#define USB2PHY_USBCTL_RUN          2u
#define USB2PHY_USBCTL_ISOLATION    4u
#define USB2PHY_CTL                 0x04u
#define USB2PHY_CTL_RESET           (1u << 0)
#define USB2PHY_CTL_PORT_RESET      (1u << 1)
#define USB2PHY_CTL_APB_RESET_N     (1u << 2)
#define USB2PHY_CTL_SIDDQ           (1u << 3)
#define USB2PHY_SIG                 0x08u
/* Bits 0-3: VBUSDET_FORCE_VAL, VBUSDET_FORCE_EN, VBUSVLDEXT_FORCE_VAL, VBUSVLDEXT_FORCE_EN
 * (Linux drivers/phy/apple/atc.c). Host mode forces all four unless the SoC profile says
 * otherwise (Usb2HostVbusForce). */
#define USB2PHY_SIG_VBUS            0x0Fu
#define USB2PHY_SIG_HOST            (7u << 12)
#define USB2PHY_MISCTUNE            0x1Cu
#define USB2PHY_MISCTUNE_CLK_GATES  ((1u << 29) | (1u << 30))

/* Declarative SoC profiles (selected at runtime from AUCT handoff ChipId).
 * MagSafe 3 (USID 0x06) and any Aura proxy port are excluded via GuestPortMask. */
static const APPLE_TYPEC_SOC_PROFILE kTypecProfileT8142 = {
    .ChipId              = 0x8142u,
    .Name                = "T8142 (Apple M5)",
    .SpmiStatusOff       = SPMI_GEN4_STATUS,
    .SpmiCmdOff          = SPMI_GEN4_CMD,
    .SpmiReplyOff        = SPMI_GEN4_REPLY,
    .SpmiRxEmptyMask     = SPMI_STATUS_RX_EMPTY,
    .SpmiTxEmptyMask     = SPMI_STATUS_TX_EMPTY,
    .SpmiBusCount        = 1u,
    .PipeMuxClkMask      = PIPE_MUX_CLK_MASK_T8142,
    .PipeMuxClkShift     = PIPE_MUX_CLK_SHIFT_T8142,
    .PipeMuxDataMask     = PIPE_MUX_DATA_MASK_T8142,
    .PipeMuxReadbackMask = 0x73u,
    .PipeMuxUsb3Expected = 0x10u,
    .PipeMuxUsb4Expected = 0x21u,
    .ClearBootHold       = TRUE,
    .ParkPipeUnlocked    = FALSE,
    .WakeAndRcalAllModes = TRUE,
    .HasLioaAperture     = TRUE,
    .Usb2HostVbusForce   = USB2PHY_SIG_VBUS,
    .SupportsDpAltMode   = TRUE,
    .DpXbarKind          = AppleTypeCDpXbarT8142,
    .DpXbarOffset        = ATC_T8142_DPXBAR_OFFSET,
    .DpXbarState         = { 2u,    4u,    0u,    0u    },
    .HpmBus              = { 0u,    0u,    0u,    0u    },
    .HpmUsid             = { 0x0Cu, 0x0Au, 0xFFu, 0xFFu },
};

static const APPLE_TYPEC_SOC_PROFILE kTypecProfileT6031 = {
    .ChipId              = 0x6031u,
    .Name                = "T6031 (Apple M3 Max)",
    .SpmiStatusOff       = SPMI_GEN3_STATUS,
    .SpmiCmdOff          = SPMI_GEN3_CMD,
    .SpmiReplyOff        = SPMI_GEN3_REPLY,
    .SpmiRxEmptyMask     = SPMI_GEN3_STATUS_RX_EMPTY,
    .SpmiTxEmptyMask     = SPMI_GEN3_STATUS_TX_EMPTY,
    .SpmiBusCount        = 2u,
    .PipeMuxClkMask      = PIPE_MUX_CLK_MASK_T8122,
    .PipeMuxClkShift     = PIPE_MUX_CLK_SHIFT_T8122,
    .PipeMuxDataMask     = PIPE_MUX_DATA_MASK_T8122,
    .PipeMuxReadbackMask = 0x3Fu,
    .PipeMuxUsb3Expected = 0x08u,
    .PipeMuxUsb4Expected = 0x11u,
    .ClearBootHold       = FALSE,
    .ParkPipeUnlocked    = TRUE,
    .WakeAndRcalAllModes = FALSE,
    .HasLioaAperture     = FALSE,
    .Usb2HostVbusForce   = USB2PHY_SIG_VBUS,
    .SupportsDpAltMode   = TRUE,
    .DpXbarKind          = AppleTypeCDpXbarT6030,
    .DpXbarOffset        = ATC_T8142_DPXBAR_OFFSET,
    /* T6031/T6034 have dcpext0..3 (states 0, 2, 4, 6). */
    .DpXbarState         = { 0u,    2u,    4u,    6u    },
    .HpmBus              = { 0u,    0u,    1u,    0u    },
    .HpmUsid             = { 0x0Cu, 0x0Au, 0x08u, 0xFFu },
};

static const APPLE_TYPEC_SOC_PROFILE kTypecProfileT6030 = {
    .ChipId              = 0x6030u,
    .Name                = "T6030 (Apple M3 Pro)",
    .SpmiStatusOff       = SPMI_GEN3_STATUS,
    .SpmiCmdOff          = SPMI_GEN3_CMD,
    .SpmiReplyOff        = SPMI_GEN3_REPLY,
    .SpmiRxEmptyMask     = SPMI_GEN3_STATUS_RX_EMPTY,
    .SpmiTxEmptyMask     = SPMI_GEN3_STATUS_TX_EMPTY,
    .SpmiBusCount        = 2u,
    .PipeMuxClkMask      = PIPE_MUX_CLK_MASK_T8122,
    .PipeMuxClkShift     = PIPE_MUX_CLK_SHIFT_T8122,
    .PipeMuxDataMask     = PIPE_MUX_DATA_MASK_T8122,
    .PipeMuxReadbackMask = 0x3Fu,
    .PipeMuxUsb3Expected = 0x08u,
    .PipeMuxUsb4Expected = 0x11u,
    .ClearBootHold       = FALSE,
    .ParkPipeUnlocked    = TRUE,
    .WakeAndRcalAllModes = FALSE,
    .HasLioaAperture     = FALSE,
    /* J514s bring-up: host mode forces VBUS detect only and leaves the VBUSVLDEXT
     * forces (bits 2-3) clear. Only this chip; every other profile forces all four. */
    .Usb2HostVbusForce   = 0x03u,
    .PowerOffUsb2WhenIdle = TRUE,
    .SupportsDpAltMode   = TRUE,
    .DpXbarKind          = AppleTypeCDpXbarT6030,
    .DpXbarOffset        = ATC_T8142_DPXBAR_OFFSET,
    /* T6030 has dcpext0 (state 0) and dcpext1 (state 2); port 2 routes to dcpext0. */
    .DpXbarState         = { 0u,    2u,    0u,    0u    },
    .HpmBus              = { 0u,    0u,    1u,    0u    },
    .HpmUsid             = { 0x0Cu, 0x0Au, 0x08u, 0xFFu },
};

static const APPLE_TYPEC_SOC_PROFILE kTypecProfileT8122 = {
    .ChipId              = 0x8122u,
    .Name                = "T8122 (Apple M3)",
    .SpmiStatusOff       = SPMI_GEN3_STATUS,
    .SpmiCmdOff          = SPMI_GEN3_CMD,
    .SpmiReplyOff        = SPMI_GEN3_REPLY,
    .SpmiRxEmptyMask     = SPMI_GEN3_STATUS_RX_EMPTY,
    .SpmiTxEmptyMask     = SPMI_GEN3_STATUS_TX_EMPTY,
    .SpmiBusCount        = 1u,
    .PipeMuxClkMask      = PIPE_MUX_CLK_MASK_T8122,
    .PipeMuxClkShift     = PIPE_MUX_CLK_SHIFT_T8122,
    .PipeMuxDataMask     = PIPE_MUX_DATA_MASK_T8122,
    .PipeMuxReadbackMask = 0x3Fu,
    .PipeMuxUsb3Expected = 0x08u,
    .PipeMuxUsb4Expected = 0x11u,
    .ClearBootHold       = FALSE,
    .ParkPipeUnlocked    = TRUE,
    .WakeAndRcalAllModes = FALSE,
    .HasLioaAperture     = FALSE,
    .Usb2HostVbusForce   = USB2PHY_SIG_VBUS,
    .SupportsDpAltMode   = TRUE,
    .DpXbarKind          = AppleTypeCDpXbarT6030,
    .DpXbarOffset        = ATC_T8142_DPXBAR_OFFSET,
    /* T8122 (J613/J615) routes dcpext onto both ports with mux index 2. */
    .DpXbarState         = { 2u,    2u,    0u,    0u    },
    .HpmBus              = { 0u,    0u,    0u,    0u    },
    .HpmUsid             = { 0x0Cu, 0x0Au, 0xFFu, 0xFFu },
};

static const APPLE_TYPEC_SOC_PROFILE kTypecProfileT8152 = {
    .ChipId              = 0x8152u,
    .Name                = "T8152 (Apple M6)",
    .SpmiStatusOff       = SPMI_GEN4_STATUS,
    .SpmiCmdOff          = SPMI_GEN4_CMD,
    .SpmiReplyOff        = SPMI_GEN4_REPLY,
    .SpmiRxEmptyMask     = SPMI_STATUS_RX_EMPTY,
    .SpmiTxEmptyMask     = SPMI_STATUS_TX_EMPTY,
    .SpmiBusCount        = 2u,
    .PipeMuxClkMask      = PIPE_MUX_CLK_MASK_T8142,
    .PipeMuxClkShift     = PIPE_MUX_CLK_SHIFT_T8142,
    .PipeMuxDataMask     = PIPE_MUX_DATA_MASK_T8142,
    .PipeMuxReadbackMask = 0x73u,
    .PipeMuxUsb3Expected = 0x10u,
    .PipeMuxUsb4Expected = 0x21u,
    .ClearBootHold       = TRUE,
    .ParkPipeUnlocked    = FALSE,
    .WakeAndRcalAllModes = TRUE,
    .HasLioaAperture     = TRUE,
    .Usb2HostVbusForce   = USB2PHY_SIG_VBUS,
    .SupportsDpAltMode   = FALSE,
    .DpXbarKind          = AppleTypeCDpXbarNone,
    .DpXbarOffset        = 0u,
    .DpXbarState         = { 0u,    0u,    0u,    0u    },
    /* J804 live 27.2 ADT: nub-spmi-a0 hosts hpm0 (port 0, USID 0x0C) and
     * hpm1 (port 1, USID 0x0A); nub-spmi-a1 hosts hpm3 (port 3, USID 0x0C). */
    .HpmBus              = { 0u,    0u,    0u,    1u    },
    .HpmUsid             = { 0x0Cu, 0x0Au, 0xFFu, 0x0Cu },
};

static const APPLE_TYPEC_SOC_PROFILE *
AppleTypeCSelectProfile(uint32_t ChipId, const AURA_USBC_ADT_HW_DESC *HwDesc)
{
    switch (ChipId) {
    case 0x8142u:
    case 0x6050u:
        return &kTypecProfileT8142;
    case 0x8122u:
        return &kTypecProfileT8122;
    case 0x8152u:
        return &kTypecProfileT8152;
    case 0x6030u:
        return &kTypecProfileT6030;
    case 0x6031u:
    case 0x6034u:
    case 0x8132u:
    case 0x6040u:
    case 0x6041u:
        return &kTypecProfileT6031;
    default:
        if (HwDesc != NULL && HwDesc->Version == AURA_USBC_HW_DESC_VERSION) {
            return ((HwDesc->Flags & AURA_USBC_HW_DESC_FLAG_HAS_LIOA) != 0u)
                       ? &kTypecProfileT8142
                       : &kTypecProfileT6031;
        }
        return NULL;
    }
}

static BOOLEAN
FindHandoffHwDesc(
    const uint8_t *HandoffBase,
    const AURA_USBC_HANDOFF_HEADER *Hdr,
    AURA_USBC_ADT_HW_DESC *OutDesc
    )
{
    ULONG secEnd = sizeof(AURA_USBC_HANDOFF_HEADER) +
                   Hdr->SectionCount * sizeof(AURA_USBC_HANDOFF_SECTION);
    if (secEnd > Hdr->UsedBytes) {
        return FALSE;
    }
    const AURA_USBC_HANDOFF_SECTION *secs =
        (const AURA_USBC_HANDOFF_SECTION *)(HandoffBase + sizeof(*Hdr));
    for (uint32_t i = 0; i < Hdr->SectionCount; i++) {
        if (secs[i].SectionId == AURA_USBC_SEC_HW_DESC &&
            (secs[i].Flags & AURA_USBC_SEC_FLAG_RAW) != 0u &&
            secs[i].DataSize >= sizeof(*OutDesc) &&
            secs[i].DataOffset <= Hdr->UsedBytes &&
            secs[i].DataSize <= Hdr->UsedBytes - secs[i].DataOffset) {
            RtlCopyMemory(OutDesc, HandoffBase + secs[i].DataOffset, sizeof(*OutDesc));
            if (OutDesc->Version == AURA_USBC_HW_DESC_VERSION) {
                return TRUE;
            }
        }
    }
    return FALSE;
}

static void
ApplyLiveAdtOverlayTypec(APPLE_TYPEC_SOC_PROFILE *Prof)
{
    PHYSICAL_ADDRESS adtPhys;
    uint64_t mmfr0 = (uint64_t)_ReadStatusReg(ARM64_SYSREG(3, 0, 0, 7, 0));
    uint64_t adtPa = AppleAdtAuraEl2PaFromMmfr0(mmfr0);
    const uint8_t *probe;
    const uint8_t *full;
    uint32_t chipId;
    uint32_t mapBytes;
    APPLE_ADT_USB_TOPOLOGY topo;

    adtPhys.QuadPart = (LONGLONG)adtPa;
    probe = (const uint8_t *)MmMapIoSpaceEx(adtPhys, APPLE_ADT_PROBE_BYTES, PAGE_READONLY);
    if (probe == NULL) {
        return;
    }
    chipId = AppleAdtDetectChipId(probe, APPLE_ADT_PROBE_BYTES);
    MmUnmapIoSpace((PVOID)probe, APPLE_ADT_PROBE_BYTES);
    if (chipId == 0u) {
        return;
    }
    mapBytes = AppleAdtMapBytesForChip(chipId);
    full = (const uint8_t *)MmMapIoSpaceEx(adtPhys, mapBytes, PAGE_READONLY);
    if (full == NULL) {
        return;
    }
    if (AppleAdtQueryUsbTopology(full, mapBytes, &topo)) {
        if (topo.SpmiBusCount == 1u || topo.SpmiBusCount == 2u) {
            Prof->SpmiBusCount = (uint8_t)topo.SpmiBusCount;
        }
        for (uint32_t p = 0; p < APPLE_TYPEC_MAX_PORTS; p++) {
            if ((topo.HpmValidMask & (1u << p)) != 0u) {
                Prof->HpmBus[p]  = topo.HpmBus[p];
                Prof->HpmUsid[p] = topo.HpmUsid[p];
            }
        }
    }
    MmUnmapIoSpace((PVOID)full, mapBytes);
}

static __forceinline volatile uint8_t *
PortDpxbarBase(const APPLE_TYPEC_SOC_PROFILE *Prof, PAPPLE_TYPEC_PORT_STATE Port)
{
    if (Prof == NULL || Prof->DpXbarKind == AppleTypeCDpXbarNone || Port == NULL) {
        return NULL;
    }
    if (Port->DpXbar != NULL && Port->DpXbarLen >= 0x1000u) {
        return Port->DpXbar;
    }
    if (Port->Core == NULL || Port->CoreLen < Prof->DpXbarOffset + 0x1000u) {
        return NULL;
    }
    return Port->Core + Prof->DpXbarOffset;
}

static __forceinline uint32_t
PortDpxbarState(const APPLE_TYPEC_SOC_PROFILE *Prof, PAPPLE_TYPEC_PORT_STATE Port)
{
    if (Prof == NULL || Port == NULL || Port->PortIndex >= APPLE_TYPEC_MAX_PORTS) {
        return 0u;
    }
    return Prof->DpXbarState[Port->PortIndex];
}

static void
TypecDpxbarRoute(APPLE_TYPEC_DPXBAR_KIND Kind, volatile uint8_t *Xbar, uint32_t State)
{
    if (Kind == AppleTypeCDpXbarT8142) {
        AtcT8142DpxbarRoute(Xbar, State);
    } else if (Kind == AppleTypeCDpXbarT6030) {
        AtcT6030DpxbarRoute(Xbar, State);
    }
}

static BOOLEAN
TypecDpxbarLinkUp(APPLE_TYPEC_DPXBAR_KIND Kind, volatile uint8_t *Xbar, uint32_t State)
{
    if (Kind == AppleTypeCDpXbarT8142) {
        return AtcT8142DpxbarLinkUp(Xbar, State, 1u, FALSE);
    }
    if (Kind == AppleTypeCDpXbarT6030) {
        return AtcT6030DpxbarLinkUp(Xbar, State);
    }
    return FALSE;
}

static BOOLEAN
TypecDpxbarLinkDown(APPLE_TYPEC_DPXBAR_KIND Kind, volatile uint8_t *Xbar, uint32_t State)
{
    if (Kind == AppleTypeCDpXbarT8142) {
        return AtcT8142DpxbarLinkDown(Xbar, State, 1u);
    }
    if (Kind == AppleTypeCDpXbarT6030) {
        return AtcT6030DpxbarLinkDown(Xbar, State);
    }
    return FALSE;
}

/* -------------------------------------------------------------------------
 * MMIO & delay helpers
 * ------------------------------------------------------------------------- */

static __forceinline uint32_t RegRead32(volatile uint8_t *Base, uint32_t Off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(Base + Off));
}

static __forceinline void RegWrite32(volatile uint8_t *Base, uint32_t Off, uint32_t Val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(Base + Off), Val);
}

static __forceinline void RegSet32(volatile uint8_t *Base, uint32_t Off, uint32_t Bits) {
    RegWrite32(Base, Off, RegRead32(Base, Off) | Bits);
}

static __forceinline void RegClear32(volatile uint8_t *Base, uint32_t Off, uint32_t Bits) {
    RegWrite32(Base, Off, RegRead32(Base, Off) & ~Bits);
}

static __forceinline void RegMask32(volatile uint8_t *Base, uint32_t Off, uint32_t Mask, uint32_t Val) {
    uint32_t cur = RegRead32(Base, Off);
    RegWrite32(Base, Off, (cur & ~Mask) | (Val & Mask));
}

static void DelayUs(ULONG Us) {
    if (Us <= 500 || KeGetCurrentIrql() > PASSIVE_LEVEL) {
        KeStallExecutionProcessor(Us);
    } else {
        LARGE_INTEGER interval;
        interval.QuadPart = -((LONGLONG)Us * 10LL);
        KeDelayExecutionThread(KernelMode, FALSE, &interval);
    }
}

static BOOLEAN PollReg32(volatile uint8_t *Base, uint32_t Off, uint32_t Mask, uint32_t Target, ULONG TimeoutUs) {
    ULONG elapsed = 0;
    while (elapsed <= TimeoutUs) {
        if ((RegRead32(Base, Off) & Mask) == Target) {
            return TRUE;
        }
        DelayUs(10);
        elapsed += 10;
    }
    return ((RegRead32(Base, Off) & Mask) == Target);
}

static uint32_t CalcCrc32(const uint8_t *Data, size_t Len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < Len; i++) {
        crc ^= Data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return ~crc;
}

/* -------------------------------------------------------------------------
 * Zero-blob 'AUCT' tunable handoff loader
 * ------------------------------------------------------------------------- */

static void ValidateHandoff(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx) {
    Ctx->HandoffValid = FALSE;
    Ctx->GuestPortMask = 0;
    Ctx->HandoffSections = 0;

    if (Ctx->HandoffBase == NULL || Ctx->HandoffLen < sizeof(AURA_USBC_HANDOFF_HEADER)) {
        return;
    }

    const AURA_USBC_HANDOFF_HEADER *hdr = (const AURA_USBC_HANDOFF_HEADER *)Ctx->HandoffBase;
    if (hdr->Magic != AURA_USBC_HANDOFF_MAGIC ||
        hdr->Version != AURA_USBC_HANDOFF_VERSION ||
        hdr->UsedBytes < sizeof(*hdr) ||
        hdr->UsedBytes > Ctx->HandoffLen ||
        hdr->SectionCount > 128u) {
        TYPEC_LOG(DPFLTR_ERROR_LEVEL, "invalid AUCT handoff header magic=0x%08x ver=%u used=%u\n",
                  hdr->Magic, hdr->Version, hdr->UsedBytes);
        return;
    }

    /* Verify CRC32 with Crc32 field zeroed. */
    uint32_t savedCrc = hdr->Crc32;
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < hdr->UsedBytes; i++) {
        uint8_t byte = (i >= FIELD_OFFSET(AURA_USBC_HANDOFF_HEADER, Crc32) &&
                        i < FIELD_OFFSET(AURA_USBC_HANDOFF_HEADER, Crc32) + 4)
                           ? 0
                           : Ctx->HandoffBase[i];
        crc ^= byte;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    crc = ~crc;
    if (crc != savedCrc) {
        TYPEC_LOG(DPFLTR_ERROR_LEVEL, "AUCT CRC mismatch calc=0x%08x expected=0x%08x\n", crc, savedCrc);
        return;
    }

    AURA_USBC_ADT_HW_DESC hwDesc;
    BOOLEAN hasHwDesc = FindHandoffHwDesc(Ctx->HandoffBase, hdr, &hwDesc);
    const APPLE_TYPEC_SOC_PROFILE *baseProf =
        AppleTypeCSelectProfile(hdr->ChipId, hasHwDesc ? &hwDesc : NULL);
    if (baseProf == NULL) {
        TYPEC_LOG(DPFLTR_ERROR_LEVEL, "AUCT handoff has unsupported chip=0x%x\n", hdr->ChipId);
        return;
    }

    Ctx->RuntimeProfile = *baseProf;
    Ctx->RuntimeProfile.ChipId = hdr->ChipId;
    if (hasHwDesc) {
        if (hwDesc.SpmiBusCount == 1u || hwDesc.SpmiBusCount == 2u) {
            Ctx->RuntimeProfile.SpmiBusCount = hwDesc.SpmiBusCount;
        }
        Ctx->RuntimeProfile.HasLioaAperture =
            ((hwDesc.Flags & AURA_USBC_HW_DESC_FLAG_HAS_LIOA) != 0u) ? TRUE : FALSE;
        for (uint32_t p = 0; p < APPLE_TYPEC_MAX_PORTS; p++) {
            if (hwDesc.HpmUsid[p] != 0xFFu && hwDesc.HpmUsid[p] != 0u) {
                Ctx->RuntimeProfile.HpmBus[p]  = hwDesc.HpmBus[p];
                Ctx->RuntimeProfile.HpmUsid[p] = hwDesc.HpmUsid[p];
            }
        }
        if ((hwDesc.Flags & AURA_USBC_HW_DESC_FLAG_DP_ALT_MODE) != 0u &&
            (hwDesc.DpXbarKind == (uint8_t)AppleTypeCDpXbarT6030 ||
             hwDesc.DpXbarKind == (uint8_t)AppleTypeCDpXbarT8142)) {
            Ctx->RuntimeProfile.SupportsDpAltMode = TRUE;
            Ctx->RuntimeProfile.DpXbarKind = (APPLE_TYPEC_DPXBAR_KIND)hwDesc.DpXbarKind;
            if (hwDesc.DpXbarOffset != 0u) {
                Ctx->RuntimeProfile.DpXbarOffset = hwDesc.DpXbarOffset;
            }
            for (uint32_t p = 0; p < APPLE_TYPEC_MAX_PORTS; p++) {
                Ctx->RuntimeProfile.DpXbarState[p] = hwDesc.DpXbarState[p];
            }
        }
    } else {
        ApplyLiveAdtOverlayTypec(&Ctx->RuntimeProfile);
    }
    Ctx->Profile = &Ctx->RuntimeProfile;

    Ctx->HandoffValid = TRUE;
    Ctx->ChipId = hdr->ChipId;
    Ctx->BoardId = hdr->BoardId;
    Ctx->GuestPortMask = hdr->GuestPortMask;
    Ctx->ProxyUsb4PortMask = hdr->ProxyUsb4PortMask & hdr->GuestPortMask;
    Ctx->HandoffSections = hdr->SectionCount;
    TYPEC_LOG(DPFLTR_INFO_LEVEL, "AUCT handoff valid: %s (chip=0x%x board=0x%x guest_mask=0x%x proxy_usb4=0x%x sections=%u)\n",
              Ctx->Profile->Name, Ctx->ChipId, Ctx->BoardId, Ctx->GuestPortMask, Ctx->ProxyUsb4PortMask, Ctx->HandoffSections);
}

static ULONG ApplyHandoffSection(
    PAPPLE_TYPEC_DEVICE_CONTEXT Ctx,
    uint16_t SectionId,
    uint16_t PortIndex,
    volatile uint8_t *TargetBase,
    ULONG TargetSpan
    )
{
    if (!Ctx->HandoffValid || TargetBase == NULL || TargetSpan < 4) {
        return 0;
    }
    const AURA_USBC_HANDOFF_HEADER *hdr = (const AURA_USBC_HANDOFF_HEADER *)Ctx->HandoffBase;
    const AURA_USBC_HANDOFF_SECTION *secs =
        (const AURA_USBC_HANDOFF_SECTION *)(Ctx->HandoffBase + sizeof(*hdr));
    ULONG applied = 0;

    for (uint32_t i = 0; i < hdr->SectionCount; i++) {
        if (secs[i].SectionId != SectionId || secs[i].PortIndex != PortIndex ||
            (secs[i].Flags & AURA_USBC_SEC_FLAG_RAW) != 0) {
            continue;
        }
        if (secs[i].DataOffset + secs[i].DataSize > hdr->UsedBytes) {
            continue;
        }
        uint32_t count = secs[i].DataSize / sizeof(AURA_USBC_TUNABLE_TRIPLE);
        const AURA_USBC_TUNABLE_TRIPLE *triples =
            (const AURA_USBC_TUNABLE_TRIPLE *)(Ctx->HandoffBase + secs[i].DataOffset);
        for (uint32_t j = 0; j < count; j++) {
            uint32_t off = triples[j].Offset;
            if ((off & 3u) != 0 || off + 4u > TargetSpan) {
                continue;
            }
            RegMask32(TargetBase, off, triples[j].Mask, triples[j].Value);
            applied++;
        }
    }
    return applied;
}

/* -------------------------------------------------------------------------
 * Gen 3 (T6031) & Gen 4 (T8142) SPMI + Ace3 (sn201202x) client (polled)
 * ------------------------------------------------------------------------- */

static void SpmiDrainRx(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, uint8_t Bus) {
    if (Bus >= 2u || Ctx->SpmiBase[Bus] == NULL || Ctx->Profile == NULL) {
        return;
    }
    const APPLE_TYPEC_SOC_PROFILE *prof = Ctx->Profile;
    volatile uint8_t *base = Ctx->SpmiBase[Bus];
    for (int i = 0; i < 64; i++) {
        if (RegRead32(base, prof->SpmiStatusOff) & prof->SpmiRxEmptyMask) {
            break;
        }
        (void)RegRead32(base, prof->SpmiReplyOff);
    }
}

static NTSTATUS SpmiRawCommand(
    PAPPLE_TYPEC_DEVICE_CONTEXT Ctx,
    uint8_t Bus,
    uint8_t Usid,
    uint8_t Opc,
    uint16_t Extra,
    const uint8_t *DataIn,
    size_t LenIn,
    uint8_t *DataOut,
    size_t LenOut
    )
{
    if (Bus >= 2u || Ctx->SpmiBase[Bus] == NULL || Ctx->Profile == NULL || Usid > 15 || LenOut > 16 || LenIn > 16) {
        return STATUS_INVALID_PARAMETER;
    }

    const APPLE_TYPEC_SOC_PROFILE *prof = Ctx->Profile;
    volatile uint8_t *base = Ctx->SpmiBase[Bus];
    uint32_t statusOff = prof->SpmiStatusOff;
    uint32_t cmdOff    = prof->SpmiCmdOff;
    uint32_t replyOff  = prof->SpmiReplyOff;
    uint32_t rxEmpty   = prof->SpmiRxEmptyMask;
    uint32_t txEmpty   = prof->SpmiTxEmptyMask;

    SpmiDrainRx(Ctx, Bus);
    if (!PollReg32(base, statusOff, txEmpty, txEmpty, 5000)) {
        return STATUS_IO_TIMEOUT;
    }

    uint32_t cmd = ((uint32_t)Extra << 16) | SPMI_CMD_ACTIVE | ((uint32_t)Usid << 8) | Opc;
    RegWrite32(base, cmdOff, cmd);

    for (size_t i = 0; i < LenIn; ) {
        uint32_t word = 0;
        for (size_t j = 0; j < 4 && i < LenIn; j++, i++) {
            word |= ((uint32_t)DataIn[i]) << (j * 8);
        }
        RegWrite32(base, cmdOff, word);
    }

    if (!PollReg32(base, statusOff, rxEmpty, 0, 10000)) {
        return STATUS_IO_TIMEOUT;
    }

    uint32_t reply = RegRead32(base, replyOff);
    if ((reply & 0xFFu) != Opc || ((reply >> 8) & 0x0Fu) != Usid) {
        SpmiDrainRx(Ctx, Bus);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }

    for (size_t i = 0; i < LenOut; ) {
        if (!PollReg32(base, statusOff, rxEmpty, 0, 2000)) {
            return STATUS_IO_TIMEOUT;
        }
        uint32_t word = RegRead32(base, replyOff);
        for (size_t j = 0; j < 4 && i < LenOut; j++, i++) {
            DataOut[i] = (uint8_t)(word >> (j * 8));
        }
    }

    uint32_t expectedMask = (LenOut == 16) ? 0xFFFFu : ((1u << LenOut) - 1u);
    if ((reply >> 16) != expectedMask) {
        return STATUS_IO_DEVICE_ERROR;
    }
    if (LenOut == 0 && (reply & SPMI_REPLY_ACK) == 0) {
        return STATUS_IO_DEVICE_ERROR;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS SpmiWakeup(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, uint8_t Bus, uint8_t Usid) {
    NTSTATUS st = SpmiRawCommand(Ctx, Bus, Usid, SPMI_OPC_WAKEUP, 0, NULL, 0, NULL, 0);
    if (NT_SUCCESS(st)) {
        DelayUs(10000);
    }
    return st;
}

static NTSTATUS SpmiExtRead(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, uint8_t Bus, uint8_t Usid, uint8_t Addr, uint8_t *Buf, size_t Len) {
    size_t off = 0;
    while (off < Len) {
        size_t chunk = (Len - off > 16) ? 16 : (Len - off);
        NTSTATUS st = SpmiRawCommand(Ctx, Bus, Usid, (uint8_t)(SPMI_OPC_EXT_READ | (chunk - 1)),
                                     (uint16_t)(Addr + off), NULL, 0, Buf + off, chunk);
        if (!NT_SUCCESS(st)) {
            return st;
        }
        off += chunk;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS SpmiExtWrite(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, uint8_t Bus, uint8_t Usid, uint8_t Addr, const uint8_t *Buf, size_t Len) {
    size_t off = 0;
    while (off < Len) {
        size_t chunk = (Len - off > 16) ? 16 : (Len - off);
        NTSTATUS st = SpmiRawCommand(Ctx, Bus, Usid, (uint8_t)(SPMI_OPC_EXT_WRITE | (chunk - 1)),
                                     (uint16_t)(Addr + off), Buf + off, chunk, NULL, 0);
        if (!NT_SUCCESS(st)) {
            return st;
        }
        off += chunk;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS Ace3SelectReg(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, uint8_t Bus, uint8_t Usid, uint8_t Reg) {
    uint8_t r7 = Reg & 0x7Fu;
    NTSTATUS st = SpmiRawCommand(Ctx, Bus, Usid, (uint8_t)(SPMI_OPC_ZERO_WRITE | r7),
                                 (uint16_t)((uint16_t)r7 << 8), NULL, 0, NULL, 0);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    for (int attempt = 0; attempt < 50; attempt++) {
        uint8_t sel = 0xFF;
        st = SpmiExtRead(Ctx, Bus, Usid, ACE3_SPMI_REG_SELECT, &sel, 1);
        if (!NT_SUCCESS(st)) {
            return st;
        }
        if (sel == r7) {
            return STATUS_SUCCESS;
        }
        if (sel != (r7 | ACE3_SPMI_SELECT_TRIG)) {
            return STATUS_DEVICE_PROTOCOL_ERROR;
        }
        DelayUs(100);
    }
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS Ace3ReadReg(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, PAPPLE_TYPEC_PORT_STATE Port, uint8_t Reg, uint8_t *Buf, size_t Len) {
    if (!Port->HpmAwake) {
        if (NT_SUCCESS(SpmiWakeup(Ctx, Port->SpmiBus, Port->HpmUsid))) {
            Port->HpmAwake = TRUE;
        }
    }
    NTSTATUS st = Ace3SelectReg(Ctx, Port->SpmiBus, Port->HpmUsid, Reg);
    if (!NT_SUCCESS(st)) {
        /* Retry once after wakeup in case HPM went to low-power state. */
        if (NT_SUCCESS(SpmiWakeup(Ctx, Port->SpmiBus, Port->HpmUsid))) {
            Port->HpmAwake = TRUE;
            st = Ace3SelectReg(Ctx, Port->SpmiBus, Port->HpmUsid, Reg);
        }
        if (!NT_SUCCESS(st)) {
            return st;
        }
    }
    return SpmiExtRead(Ctx, Port->SpmiBus, Port->HpmUsid, ACE3_SPMI_REG_DATA, Buf, Len);
}

static NTSTATUS Ace3WriteReg(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, PAPPLE_TYPEC_PORT_STATE Port, uint8_t Reg, const uint8_t *Buf, size_t Len) {
    if (!Port->HpmAwake) {
        if (NT_SUCCESS(SpmiWakeup(Ctx, Port->SpmiBus, Port->HpmUsid))) {
            Port->HpmAwake = TRUE;
        }
    }
    NTSTATUS st = Ace3SelectReg(Ctx, Port->SpmiBus, Port->HpmUsid, Reg);
    if (!NT_SUCCESS(st)) {
        if (NT_SUCCESS(SpmiWakeup(Ctx, Port->SpmiBus, Port->HpmUsid))) {
            Port->HpmAwake = TRUE;
            st = Ace3SelectReg(Ctx, Port->SpmiBus, Port->HpmUsid, Reg);
        }
        if (!NT_SUCCESS(st)) {
            return st;
        }
    }
    return SpmiExtWrite(Ctx, Port->SpmiBus, Port->HpmUsid, ACE3_SPMI_REG_DATA, Buf, Len);
}

static NTSTATUS Ace3Exec4cc(
    PAPPLE_TYPEC_DEVICE_CONTEXT Ctx,
    PAPPLE_TYPEC_PORT_STATE Port,
    const char FourCc[4],
    const uint8_t *DataIn,
    size_t LenIn,
    uint8_t *DataOut,
    size_t LenOut
    )
{
    NTSTATUS st;
    if (DataIn != NULL && LenIn > 0) {
        st = Ace3WriteReg(Ctx, Port, ACE3_REG_DATA1, DataIn, LenIn);
        if (!NT_SUCCESS(st)) {
            return st;
        }
    }
    st = Ace3WriteReg(Ctx, Port, ACE3_REG_CMD1, (const uint8_t *)FourCc, 4);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    for (int i = 0; i < 100; i++) {
        uint32_t cmd = 0;
        st = Ace3ReadReg(Ctx, Port, ACE3_REG_CMD1, (uint8_t *)&cmd, 4);
        if (!NT_SUCCESS(st)) {
            return st;
        }
        if (cmd == 0) {
            if (DataOut != NULL && LenOut > 0) {
                return Ace3ReadReg(Ctx, Port, ACE3_REG_DATA1, DataOut, LenOut);
            }
            return STATUS_SUCCESS;
        }
        if (cmd == ACE3_CMD_INVALID) {
            return STATUS_NOT_SUPPORTED;
        }
        DelayUs(5000);
    }
    return STATUS_IO_TIMEOUT;
}

/* -------------------------------------------------------------------------
 * T8142 (ATCPHY_GENERATION_T8122) PIPEHANDLER & ATCPHY Engine
 * ------------------------------------------------------------------------- */

static BOOLEAN PipeClearStaleLock(PAPPLE_TYPEC_PORT_STATE Port, ULONG TimeoutUs) {
    if (RegRead32(Port->Pipe, PIPE_LOCK_ACK) & PIPE_LOCK_EN) {
        RegClear32(Port->Pipe, PIPE_LOCK_REQ, PIPE_LOCK_EN);
        return PollReg32(Port->Pipe, PIPE_LOCK_ACK, PIPE_LOCK_EN, 0, TimeoutUs);
    }
    return TRUE;
}

static void PipeSetMux(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, PAPPLE_TYPEC_PORT_STATE Port, uint32_t DataSel, uint32_t ClkSel) {
    const APPLE_TYPEC_SOC_PROFILE *prof = Ctx->Profile;
    uint32_t clkMask  = prof->PipeMuxClkMask;
    uint32_t clkShift = prof->PipeMuxClkShift;
    uint32_t dataMask = prof->PipeMuxDataMask;

    RegMask32(Port->Pipe, PIPE_MUX_CTRL, clkMask, PIPE_MUX_CLK_OFF << clkShift);
    DelayUs(10);
    RegMask32(Port->Pipe, PIPE_MUX_CTRL, dataMask, DataSel);
    DelayUs(10);
    RegMask32(Port->Pipe, PIPE_MUX_CTRL, clkMask, ClkSel << clkShift);
    DelayUs(10);
}

static void PipeEnableDummyPhy(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, PAPPLE_TYPEC_PORT_STATE Port) {
    if (Ctx->Profile->ClearBootHold) {
        RegClear32(Port->Pipe, PIPE_NONSELECTED_OVERRIDE, PIPE_NSO_BOOT_HOLD);
    }
    RegSet32(Port->Pipe, PIPE_NONSELECTED_OVERRIDE, PIPE_NSO_DUMMY_PHY_EN);
}

static NTSTATUS PipeSwitchToDummy(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, PAPPLE_TYPEC_PORT_STATE Port, BOOLEAN Lock) {
    if (Port->Pipe == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    BOOLEAN doLock = Lock && !Ctx->Profile->ParkPipeUnlocked;
    if (!PipeClearStaleLock(Port, 2000)) {
        TYPEC_LOG(DPFLTR_WARNING_LEVEL, "port%u: stale pipehandler lock before DUMMY\n", Port->PortIndex);
    }

    RegClear32(Port->Pipe, PIPE_OVERRIDE_VALUES, PIPE_OVERRIDE_VAL_RXDET0 | PIPE_OVERRIDE_VAL_RXDET1);
    RegSet32(Port->Pipe, PIPE_OVERRIDE, PIPE_OVERRIDE_RXVALID | PIPE_OVERRIDE_RXDETECT);

    if (doLock) {
        RegSet32(Port->Pipe, PIPE_LOCK_REQ, PIPE_LOCK_EN);
        if (!PollReg32(Port->Pipe, PIPE_LOCK_ACK, PIPE_LOCK_EN, PIPE_LOCK_EN, 2000)) {
            TYPEC_LOG(DPFLTR_WARNING_LEVEL, "port%u: pipe lock timeout before DUMMY\n", Port->PortIndex);
        }
    }

    PipeSetMux(Ctx, Port, PIPE_MUX_DATA_DUMMY, PIPE_MUX_CLK_DUMMY);

    if (doLock) {
        RegClear32(Port->Pipe, PIPE_LOCK_REQ, PIPE_LOCK_EN);
        (void)PollReg32(Port->Pipe, PIPE_LOCK_ACK, PIPE_LOCK_EN, 0, 2000);
    }

    RegMask32(Port->Pipe, PIPE_NONSELECTED_OVERRIDE, PIPE_NSO_NATIVE_PD_MASK, 2u);
    RegSet32(Port->Pipe, PIPE_NONSELECTED_OVERRIDE, PIPE_NSO_NATIVE_RESET);
    PipeEnableDummyPhy(Ctx, Port);

    Port->PipeState = APPLE_TYPEC_PIPE_DUMMY;
    return STATUS_SUCCESS;
}

/* Exact T8122/T8142 USB3 host BIST dance (Linux atc.c:1477-1567) */
static NTSTATUS AtcPhyHostBistT8122(PAPPLE_TYPEC_PORT_STATE Port) {
    NTSTATUS err = STATUS_SUCCESS;

    RegSet32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLK_EN);
    RegWrite32(Port->Core, ACIOPHY_BIST_OV1,
               ACIOPHY_BIST_OV1_RESET_N | (2u << ACIOPHY_BIST_OV1_PD_SHIFT));
    RegWrite32(Port->Core, ACIOPHY_BIST_OV2,
               ACIOPHY_BIST_OV2_RESET_N | ACIOPHY_BIST_OV2_PD);

    /* Phase 1 */
    RegSet32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
    if (!PollReg32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN, ACIOPHY_BIST_CFG1_USB_EN, 10000)) {
        err = (NTSTATUS)0xE0000011u;
    }
    RegClear32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
    if (!PollReg32(Port->Core, ACIOPHY_BIST_STATUS2, ACIOPHY_BIST_STATUS2_LN0, 0, 10000)) {
        TYPEC_LOG(DPFLTR_WARNING_LEVEL, "port%u: BIST STATUS2 phase 1 timeout (0x%x)\n",
                  Port->PortIndex, RegRead32(Port->Core, ACIOPHY_BIST_STATUS2));
        if (NT_SUCCESS(err)) err = (NTSTATUS)0xE0000012u;
    }

    RegSet32(Port->Core, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_STAT_RE);
    DelayUs(10);
    RegClear32(Port->Core, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_STAT_RE);

    RegMask32(Port->Core, ACIOPHY_BIST_OV1, ACIOPHY_BIST_OV1_PD_MASK, 3u << ACIOPHY_BIST_OV1_PD_SHIFT);
    DelayUs(10);

    /* Phase 2 */
    RegSet32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
    if (!PollReg32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN, ACIOPHY_BIST_CFG1_USB_EN, 10000)) {
        if (NT_SUCCESS(err)) err = (NTSTATUS)0xE0000021u;
    }
    RegClear32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
    if (!PollReg32(Port->Core, ACIOPHY_BIST_STATUS2, ACIOPHY_BIST_STATUS2_LN0, 0, 10000)) {
        TYPEC_LOG(DPFLTR_WARNING_LEVEL, "port%u: BIST STATUS2 phase 2 timeout (0x%x)\n",
                  Port->PortIndex, RegRead32(Port->Core, ACIOPHY_BIST_STATUS2));
        if (NT_SUCCESS(err)) err = (NTSTATUS)0xE0000022u;
    }

    RegSet32(Port->Core, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_STAT_RE);
    DelayUs(10);
    RegClear32(Port->Core, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_STAT_RE);

    /* atcphy_clear_nonselected_phy_reset */
    RegMask32(Port->Pipe, PIPE_NONSELECTED_OVERRIDE, PIPE_NSO_NATIVE_PD_MASK, 3u);
    RegClear32(Port->Pipe, PIPE_NONSELECTED_OVERRIDE, PIPE_NSO_NATIVE_RESET);

    /* Phase 3 */
    RegClear32(Port->Core, ACIOPHY_BIST_OV2, ACIOPHY_BIST_OV2_RESET_N | ACIOPHY_BIST_OV2_PD);
    RegSet32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
    if (!PollReg32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN, ACIOPHY_BIST_CFG1_USB_EN, 10000)) {
        if (NT_SUCCESS(err)) err = (NTSTATUS)0xE0000031u;
    }
    RegClear32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
    RegClear32(Port->Core, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLK_EN);
    return err;
}

static NTSTATUS PipeSwitchToUsb3Host(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, PAPPLE_TYPEC_PORT_STATE Port) {
    if (Port->Pipe == NULL || Port->Core == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    if (!PipeClearStaleLock(Port, 2000)) {
        return (NTSTATUS)0xE0000001u;
    }

    /* Ensure dummy PHY is enabled so the lock handshake ACKs */
    PipeEnableDummyPhy(Ctx, Port);

    RegClear32(Port->Pipe, PIPE_OVERRIDE_VALUES, PIPE_OVERRIDE_VAL_RXDET0 | PIPE_OVERRIDE_VAL_RXDET1);
    RegSet32(Port->Pipe, PIPE_OVERRIDE, PIPE_OVERRIDE_RXVALID | PIPE_OVERRIDE_RXDETECT);

    RegSet32(Port->Pipe, PIPE_LOCK_REQ, PIPE_LOCK_EN);
    if (!PollReg32(Port->Pipe, PIPE_LOCK_ACK, PIPE_LOCK_EN, PIPE_LOCK_EN, 6000)) {
        /* Matches AppleT8142USBXHCI / apple_t6050_usb3_pipe.h:61-66: when transitioning
         * from parked DUMMY, LOCK_ACK may not assert within 6 ms; proceed with BIST & mux. */
        TYPEC_LOG(DPFLTR_WARNING_LEVEL, "port%u: pipehandler lock timeout for USB3 (proceeding)\n",
                  Port->PortIndex);
    }

    NTSTATUS st = AtcPhyHostBistT8122(Port);
    if (!NT_SUCCESS(st)) {
        RegClear32(Port->Pipe, PIPE_OVERRIDE, PIPE_OVERRIDE_RXVALID | PIPE_OVERRIDE_RXDETECT);
        RegClear32(Port->Pipe, PIPE_LOCK_REQ, PIPE_LOCK_EN);
        (void)PollReg32(Port->Pipe, PIPE_LOCK_ACK, PIPE_LOCK_EN, 0, 2000);
        return st;
    }

    PipeSetMux(Ctx, Port, PIPE_MUX_DATA_USB3, PIPE_MUX_CLK_USB3);
    RegClear32(Port->Pipe, PIPE_OVERRIDE, PIPE_OVERRIDE_RXVALID | PIPE_OVERRIDE_RXDETECT);
    RegClear32(Port->Pipe, PIPE_LOCK_REQ, PIPE_LOCK_EN);
    if (!PollReg32(Port->Pipe, PIPE_LOCK_ACK, PIPE_LOCK_EN, 0, 5000)) {
        TYPEC_LOG(DPFLTR_WARNING_LEVEL, "port%u: pipehandler unlock timeout after USB3\n", Port->PortIndex);
    }

    uint32_t muxMask = Ctx->Profile->PipeMuxReadbackMask;
    uint32_t muxExp  = Ctx->Profile->PipeMuxUsb3Expected;
    uint32_t mux = RegRead32(Port->Pipe, PIPE_MUX_CTRL) & muxMask;
    if (mux != muxExp) {
        TYPEC_LOG(DPFLTR_ERROR_LEVEL, "port%u: USB3 mux readback 0x%x != 0x%x\n", Port->PortIndex, mux, muxExp);
        return STATUS_DEVICE_HARDWARE_ERROR;
    }
    Port->PipeState = APPLE_TYPEC_PIPE_USB3;
    return STATUS_SUCCESS;
}

static NTSTATUS PipeSwitchToUsb4Routed(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, PAPPLE_TYPEC_PORT_STATE Port) {
    if (Port->Pipe == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    if (!PipeClearStaleLock(Port, 6000)) {
        return STATUS_IO_TIMEOUT;
    }

    RegClear32(Port->Pipe, PIPE_OVERRIDE_VALUES, PIPE_OVERRIDE_VAL_RXDET0 | PIPE_OVERRIDE_VAL_RXDET1);
    RegSet32(Port->Pipe, PIPE_OVERRIDE, PIPE_OVERRIDE_RXVALID | PIPE_OVERRIDE_RXDETECT);

    RegSet32(Port->Pipe, PIPE_LOCK_REQ, PIPE_LOCK_EN);
    if (!PollReg32(Port->Pipe, PIPE_LOCK_ACK, PIPE_LOCK_EN, PIPE_LOCK_EN, 6000)) {
        TYPEC_LOG(DPFLTR_WARNING_LEVEL, "port%u: pipehandler lock timeout for USB4 (proceeding per atc.c)\n",
                  Port->PortIndex);
    }

    PipeSetMux(Ctx, Port, PIPE_MUX_DATA_USB4, PIPE_MUX_CLK_USB4);
    RegClear32(Port->Pipe, PIPE_OVERRIDE, PIPE_OVERRIDE_RXVALID | PIPE_OVERRIDE_RXDETECT);

    RegClear32(Port->Pipe, PIPE_LOCK_REQ, PIPE_LOCK_EN);
    (void)PollReg32(Port->Pipe, PIPE_LOCK_ACK, PIPE_LOCK_EN, 0, 6000);

    uint32_t muxMask = Ctx->Profile->PipeMuxReadbackMask;
    uint32_t muxExp  = Ctx->Profile->PipeMuxUsb4Expected;
    uint32_t mux = RegRead32(Port->Pipe, PIPE_MUX_CTRL) & muxMask;
    if (mux != muxExp) {
        TYPEC_LOG(DPFLTR_ERROR_LEVEL, "port%u: USB4 mux readback 0x%x != 0x%x\n", Port->PortIndex, mux, muxExp);
        return STATUS_DEVICE_HARDWARE_ERROR;
    }
    Port->PipeState = APPLE_TYPEC_PIPE_USB4;
    return STATUS_SUCCESS;
}

static void AtcPhyUsb2PowerOff(PAPPLE_TYPEC_PORT_STATE Port) {
    if (Port->Usb2Phy == NULL) {
        return;
    }
    RegSet32(Port->Usb2Phy, USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
    DelayUs(10);
    RegSet32(Port->Usb2Phy, USB2PHY_CTL, USB2PHY_CTL_RESET);
    DelayUs(10);
    RegClear32(Port->Usb2Phy, USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
    DelayUs(10);
    RegSet32(Port->Usb2Phy, USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
    DelayUs(10);
    RegSet32(Port->Usb2Phy, USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_CLK_GATES);
    DelayUs(10);
    RegClear32(Port->Usb2Phy, USB2PHY_SIG, USB2PHY_SIG_VBUS);
    DelayUs(10);
    RegMask32(Port->Usb2Phy, USB2PHY_USBCTL, 0x7u, USB2PHY_USBCTL_ISOLATION);
    DelayUs(10);
}

static void AtcPhyEnsureUsb2HostOn(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, PAPPLE_TYPEC_PORT_STATE Port) {
    if (Port->Usb2Phy == NULL) {
        return;
    }
    uint32_t usbctl = RegRead32(Port->Usb2Phy, USB2PHY_USBCTL) & 0x7u;
    uint32_t sig = RegRead32(Port->Usb2Phy, USB2PHY_SIG);
    uint32_t vbusForce = Ctx->Profile->Usb2HostVbusForce;
    /* A profile that forces all four VBUS bits accepts any host-mode port as before; one that
     * leaves some clear also needs those bits clear, or the port is reprogrammed. */
    BOOLEAN vbusOk = (vbusForce == USB2PHY_SIG_VBUS) || ((sig & USB2PHY_SIG_VBUS) == vbusForce);
    if (usbctl == USB2PHY_USBCTL_RUN && (sig & USB2PHY_SIG_HOST) == USB2PHY_SIG_HOST && vbusOk) {
        return;
    }

    ApplyHandoffSection(Ctx, AURA_USBC_SEC_ATCPHY_USB2_DFLT, (uint16_t)Port->PortIndex,
                        Port->Usb2Phy, Port->Usb2PhyLen);
    ApplyHandoffSection(Ctx, AURA_USBC_SEC_ATCPHY_USB2_HOST, (uint16_t)Port->PortIndex,
                        Port->Usb2Phy, Port->Usb2PhyLen);
    RegMask32(Port->Usb2Phy, USB2PHY_SIG,
              USB2PHY_SIG_HOST | USB2PHY_SIG_VBUS,
              USB2PHY_SIG_HOST | vbusForce);
    DelayUs(10);
    RegClear32(Port->Usb2Phy, USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
    DelayUs(10);
    RegClear32(Port->Usb2Phy, USB2PHY_CTL, USB2PHY_CTL_RESET);
    DelayUs(10);
    RegClear32(Port->Usb2Phy, USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
    DelayUs(10);
    if (Port->Usb2Evt != NULL) {
        RegSet32(Port->Usb2Evt, 0x0, (1u << 0) | (1u << 3));
        DelayUs(10);
    }
    RegSet32(Port->Usb2Phy, USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
    DelayUs(10);
    RegClear32(Port->Usb2Phy, USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_CLK_GATES);
    DelayUs(5000);
    RegMask32(Port->Usb2Phy, USB2PHY_USBCTL, 0x7u, USB2PHY_USBCTL_RUN);
}

static NTSTATUS AtcPhyPowerOff(PAPPLE_TYPEC_PORT_STATE Port) {
    if (Port->Core == NULL) {
        return STATUS_SUCCESS;
    }
    uint32_t pwr = RegRead32(Port->Core, ATCPHY_POWER_CTRL);
    if ((pwr & (ATCPHY_POWER_SLEEP_SMALL | ATCPHY_POWER_SLEEP_BIG | ATCPHY_POWER_APB_RESET_N)) == 0) {
        return STATUS_SUCCESS;
    }

    RegClear32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
    RegClear32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);
    RegSet32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);

    RegClear32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
    (void)PollReg32(Port->Core, ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_BIG, 0, 5000);

    RegClear32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
    (void)PollReg32(Port->Core, ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_SMALL, 0, 5000);

    return STATUS_SUCCESS;
}

static NTSTATUS AtcPhyPowerOn(PAPPLE_TYPEC_PORT_STATE Port) {
    if (Port->Core == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    RegSet32(Port->Core, ATCPHY_MISC, ATCPHY_MISC_RESET_N);

    RegSet32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
    if (!PollReg32(Port->Core, ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_SMALL, ATCPHY_POWER_SLEEP_SMALL, 100000)) {
        TYPEC_LOG(DPFLTR_ERROR_LEVEL, "port%u: ATCPHY SLEEP_SMALL timeout\n", Port->PortIndex);
        return STATUS_IO_TIMEOUT;
    }

    RegSet32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
    if (!PollReg32(Port->Core, ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_BIG, ATCPHY_POWER_SLEEP_BIG, 100000)) {
        TYPEC_LOG(DPFLTR_ERROR_LEVEL, "port%u: ATCPHY SLEEP_BIG timeout\n", Port->PortIndex);
        return STATUS_IO_TIMEOUT;
    }

    RegClear32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
    RegSet32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);
    return STATUS_SUCCESS;
}

static void AtcPhyWakeCommonT8122(PAPPLE_TYPEC_PORT_STATE Port) {
    RegSet32(Port->Core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
    DelayUs(10);
    RegSet32(Port->Core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
    DelayUs(10);
    RegSet32(Port->Core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
    DelayUs(10);
    RegSet32(Port->Core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
    DelayUs(10);
    RegClear32(Port->Core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
    DelayUs(10);
    RegSet32(Port->Core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
    DelayUs(10);
    RegSet32(Port->Core, AUS_COMMON_SHIM_BIAS, AUS_COMMON_SHIM_BGBIAS_OV);
    DelayUs(10);
}

static NTSTATUS AtcPhyConfigureMode(
    PAPPLE_TYPEC_DEVICE_CONTEXT Ctx,
    PAPPLE_TYPEC_PORT_STATE Port,
    uint32_t Mode,
    BOOLEAN Flipped
    )
{
    NTSTATUS st;
    uint16_t p = (uint16_t)Port->PortIndex;

    /* On a proxy-shared USB4-only port, Aura owns USB2PHY, DWC3, and PIPEHANDLER.
     * Never touch USB2 or PIPE; only power/configure the high-speed ACIOPHY core for USB4/TBT. */
    if (Port->ProxyUsb4Only) {
        if (Mode != APPLE_TYPEC_MODE_USB4) {
            if (Port->ActivePhyMode == APPLE_TYPEC_MODE_USB4) {
                (void)AtcPhyPowerOff(Port);
            }
            Port->ActivePhyMode = APPLE_TYPEC_MODE_OFF;
            Port->ActiveFlipped = Flipped;
            Port->ReconfigCount++;
            TYPEC_LOG(DPFLTR_INFO_LEVEL, "port%u (proxy-usb4): configured mode=OFF (USB2 proxy untouched)\n",
                      Port->PortIndex);
            return STATUS_SUCCESS;
        }
    } else {
        /* Always park PIPE on DUMMY before changing high-speed lane mode. */
        if (Port->PipeState != APPLE_TYPEC_PIPE_DUMMY) {
            (void)PipeSwitchToDummy(Ctx, Port, TRUE);
        }

        if (Ctx->Profile->PowerOffUsb2WhenIdle) {
            if (Mode == APPLE_TYPEC_MODE_OFF) {
                AtcPhyUsb2PowerOff(Port);
            } else {
                if (Port->ActivePhyMode == APPLE_TYPEC_MODE_OFF || Port->ReconfigCount == 0u) {
                    AtcPhyUsb2PowerOff(Port);
                    DelayUs(1000);
                }
                AtcPhyEnsureUsb2HostOn(Ctx, Port);
            }
        } else {
            AtcPhyEnsureUsb2HostOn(Ctx, Port);
        }

        /* Stop any active DP link/AUX before power cycling ATCPHY core */
        if (Ctx->Profile != NULL && Ctx->Profile->SupportsDpAltMode && Port->Core != NULL) {
            volatile uint8_t *xbar = PortDpxbarBase(Ctx->Profile, Port);
            if (Port->DpXbarLinkUp && xbar != NULL) {
                (void)TypecDpxbarLinkDown(Ctx->Profile->DpXbarKind, xbar, Port->DpXbarState);
                Port->DpXbarLinkUp = FALSE;
            }
            if (Port->DpLinkRateMbps != 0u || Port->DpActivePairs != 0u) {
                (void)AtcT8122DpLinkStop(Port->Core, Port->DpActivePairs);
                Port->DpLinkRateMbps = 0u;
                Port->DpActivePairs = 0u;
            }
            if (Port->DpAuxOn) {
                AtcT8122DpAuxOff(Port->Core);
                Port->DpAuxOn = FALSE;
            }
            Port->DpXbarRouted = FALSE;
        }

        if (Mode == APPLE_TYPEC_MODE_OFF || Mode == APPLE_TYPEC_MODE_USB2) {
            (void)AtcPhyPowerOff(Port);
            PipeEnableDummyPhy(Ctx, Port);
            Port->ActivePhyMode = Mode;
            Port->ActiveFlipped = Flipped;
            Port->ReconfigCount++;
            TYPEC_LOG(DPFLTR_INFO_LEVEL, "port%u: configured mode=%u (USB2/OFF) mux=0x%x\n",
                      Port->PortIndex, Mode, RegRead32(Port->Pipe, PIPE_MUX_CTRL));
            return STATUS_SUCCESS;
        }
    }

    /* Clean power cycle of ATCPHY core before programming new lanes */
    (void)AtcPhyPowerOff(Port);
    DelayUs(100);
    st = AtcPhyPowerOn(Port);
    if (!NT_SUCCESS(st)) {
        Port->LastError = (uint32_t)st;
        return st;
    }

    /* Apply live iBoot ADT tunables from 'AUCT' reserved handoff */
    ULONG nAxi = ApplyHandoffSection(Ctx, AURA_USBC_SEC_ATCPHY_AXI2AF, p, Port->Axi2af, Port->Axi2afLen);
    ULONG nCmn = ApplyHandoffSection(Ctx, AURA_USBC_SEC_ATCPHY_COMMON_B, p, Port->Core, Port->CoreLen);
    ULONG nLn = 0;

    if (Mode == APPLE_TYPEC_MODE_USB3) {
        uint16_t laneSec = Flipped ? AURA_USBC_SEC_ATCPHY_LANE1_USB : AURA_USBC_SEC_ATCPHY_LANE0_USB;
        nLn = ApplyHandoffSection(Ctx, laneSec, p, Port->Core, Port->CoreLen);
    } else if (Mode == APPLE_TYPEC_MODE_USB4) {
        nLn += ApplyHandoffSection(Ctx, AURA_USBC_SEC_ATCPHY_LANE0_CIO, p, Port->Core, Port->CoreLen);
        nLn += ApplyHandoffSection(Ctx, AURA_USBC_SEC_ATCPHY_LANE1_CIO, p, Port->Core, Port->CoreLen);
    }
    if (Port->Lioa != NULL && (Mode == APPLE_TYPEC_MODE_DP || Mode == APPLE_TYPEC_MODE_USB3)) {
        nAxi += ApplyHandoffSection(Ctx, AURA_USBC_SEC_ATCPHY_LIOA, p, Port->Lioa, Port->LioaLen);
    }

    BOOLEAN wakeAndRcal = (Ctx->Profile->WakeAndRcalAllModes || Mode == APPLE_TYPEC_MODE_USB3);
    if (wakeAndRcal) {
        AtcPhyWakeCommonT8122(Port);
    }

    /* Configure T8122/T8142 LANE_MODE (0x60) & CROSSBAR (0x64) */
    uint32_t laneMode = 0;
    uint32_t crossbar = ACIOPHY_CROSSBAR_OFF;
    if (Mode == APPLE_TYPEC_MODE_USB3) {
        /* 3-bit fields: RX0[2:0], TX0[5:3], RX1[8:6], TX1[11:9] (USB4=0, USB3=1, DP=2, OFF=3) */
        laneMode = Flipped ? ((2u << 0) | (2u << 3) | (1u << 6) | (1u << 9))
                           : ((1u << 0) | (1u << 3) | (2u << 6) | (2u << 9));
        crossbar = Flipped ? ACIOPHY_CROSSBAR_USB3_SWAP : ACIOPHY_CROSSBAR_USB3_DP;
    } else if (Mode == APPLE_TYPEC_MODE_USB4) {
        laneMode = 0u; /* all 4 sublanes = USB4 (0) */
        crossbar = Flipped ? ACIOPHY_CROSSBAR_USB4_SWAP : ACIOPHY_CROSSBAR_USB4;
    } else if (Mode == APPLE_TYPEC_MODE_DP) {
        /* All 4 sublanes = DP (2) */
        laneMode = (2u << 0) | (2u << 3) | (2u << 6) | (2u << 9);
        crossbar = Flipped ? ACIOPHY_CROSSBAR_DP_SWAP : ACIOPHY_CROSSBAR_DP;
    }

    RegMask32(Port->Core, ACIOPHY_LANE_MODE_T8122, 0xFFFu, laneMode);
    RegMask32(Port->Core, ACIOPHY_CROSSBAR_T8122, 0x3FFFFu, crossbar);
    /* ATCPHY_MISC_LANE_SWAP (BIT2): set only for flipped USB3; intentionally clear for USB4 (Linux atc.c:1156) */
    if (Mode == APPLE_TYPEC_MODE_USB3 && Flipped) {
        RegSet32(Port->Core, ATCPHY_MISC, (1u << 2));
    } else {
        RegClear32(Port->Core, ATCPHY_MISC, (1u << 2));
    }

    /* Release PHY reset and wait for RCAL1 calibration done (Linux atc.c:4287-4308) */
    RegSet32(Port->Core, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
    if (wakeAndRcal &&
        !PollReg32(Port->Core, AUS_COMMON_DIG_RCAL1, AUS_COMMON_DIG_RCAL1_DONE,
                   AUS_COMMON_DIG_RCAL1_DONE, 100000)) {
        TYPEC_LOG(DPFLTR_ERROR_LEVEL, "port%u: RCAL1 calibration timeout (mode=%u, RCAL1=0x%x)\n",
                  Port->PortIndex, Mode, RegRead32(Port->Core, AUS_COMMON_DIG_RCAL1));
        Port->LastError = (uint32_t)STATUS_IO_TIMEOUT;
        return STATUS_IO_TIMEOUT;
    }

    if (Mode == APPLE_TYPEC_MODE_USB3) {
        st = PipeSwitchToUsb3Host(Ctx, Port);
        if (!NT_SUCCESS(st)) {
            TYPEC_LOG(DPFLTR_ERROR_LEVEL, "port%u: USB3 PIPE switch failed 0x%08x; parking DUMMY\n",
                      Port->PortIndex, st);
            (void)PipeSwitchToDummy(Ctx, Port, FALSE);
            Port->LastError = (uint32_t)st;
            return st;
        }
    }

    Port->ActivePhyMode = Mode;
    Port->ActiveFlipped = Flipped;
    Port->ReconfigCount++;
    Port->LastError = 0;

    TYPEC_LOG(DPFLTR_INFO_LEVEL,
              "port%u: configured mode=%u flip=%u tunables=(%lu,%lu,%lu) RCAL1=0x%x MUX=0x%x\n",
              Port->PortIndex, Mode, Flipped ? 1 : 0, nAxi, nCmn, nLn,
              RegRead32(Port->Core, AUS_COMMON_DIG_RCAL1),
              Port->Pipe ? RegRead32(Port->Pipe, PIPE_MUX_CTRL) : 0u);
    return STATUS_SUCCESS;
}

/* -------------------------------------------------------------------------
 * Port state polling & hotplug state machine
 * ------------------------------------------------------------------------- */

static void UpdatePortSnapshot(PAPPLE_TYPEC_PORT_STATE Port, uint32_t ModeCc,
                               uint32_t Status, uint32_t DataStatus,
                               uint32_t PwrStatus, uint32_t ActivePdo,
                               uint32_t Vid, uint32_t Pid)
{
    APPLE_TYPEC_PORT_STATUS *s = &Port->Snapshot;
    RtlZeroMemory(s, sizeof(*s));
    s->Present         = Port->Present ? (Port->ProxyUsb4Only ? 2u : 1u) : 0u;
    s->PortIndex       = Port->PortIndex;
    s->HpmUsid         = Port->HpmUsid;
    s->ModeFourCc      = ModeCc;
    s->AceStatus       = Status;
    s->AceDataStatus   = DataStatus;
    s->AcePowerStatus  = PwrStatus;
    s->ActivePdo       = ActivePdo;
    s->PartnerVid      = Vid;
    s->PartnerPid      = Pid;
    s->PlugPresent     = (Status & ACE3_STATUS_PLUG_PRESENT) ? 1u : 0u;
    s->Flipped         = (Status & ACE3_STATUS_PLUG_FLIPPED) ? 1u : 0u;
    s->PowerRoleSource = (Status & ACE3_STATUS_PORT_ROLE_SRC) ? 1u : 0u;
    s->DataRoleHost    = (Status & ACE3_STATUS_DATA_ROLE_DFP) ? 1u : 0u;
    s->Usb2Conn        = (DataStatus & ACE3_DS_USB2_CONN) ? 1u : 0u;
    s->Usb3Conn        = (DataStatus & ACE3_DS_USB3_CONN) ? 1u : 0u;
    s->Usb3Gen2        = (DataStatus & ACE3_DS_USB3_SPEED_GEN2) ? 1u : 0u;
    s->Usb4Conn        = (DataStatus & ACE3_DS_USB4_CONN) ? 1u : 0u;
    s->TbtConn         = (DataStatus & ACE3_DS_TBT_CONN) ? 1u : 0u;
    s->DpConn          = (DataStatus & ACE3_DS_DP_CONN) ? 1u : 0u;
    s->CableSpeed      = (DataStatus & ACE3_DS_CABLE_SPEED_MASK) >> ACE3_DS_CABLE_SPEED_SHIFT;
    s->OverrideMode    = Port->OverrideMode;
    s->ActivePhyMode   = Port->ActivePhyMode;
    s->PipeState       = Port->PipeState;
    if (Port->Core != NULL) {
        s->RegPowerCtrl = RegRead32(Port->Core, ATCPHY_POWER_CTRL);
        s->RegLaneMode  = RegRead32(Port->Core, ACIOPHY_LANE_MODE_T8122);
        s->RegCrossbar  = RegRead32(Port->Core, ACIOPHY_CROSSBAR_T8122);
        s->RegRcal1     = RegRead32(Port->Core, AUS_COMMON_DIG_RCAL1);
    }
    if (Port->Pipe != NULL) {
        s->RegPipeMux = RegRead32(Port->Pipe, PIPE_MUX_CTRL);
        s->RegPipeAon = RegRead32(Port->Pipe, PIPE_AON_GEN);
        s->RegPipeNso = RegRead32(Port->Pipe, PIPE_NONSELECTED_OVERRIDE);
    }
    if (Port->Usb2Phy != NULL) {
        s->RegUsb2UsbCtl = RegRead32(Port->Usb2Phy, USB2PHY_USBCTL);
        s->RegUsb2Ctl    = RegRead32(Port->Usb2Phy, USB2PHY_CTL);
        s->RegUsb2Sig    = RegRead32(Port->Usb2Phy, USB2PHY_SIG);
    }
    s->ReconfigCount = Port->ReconfigCount;
    s->LastError     = Port->LastError;
}

static void PollOnePortLocked(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx, PAPPLE_TYPEC_PORT_STATE Port, BOOLEAN ForceApply) {
    if (!Port->Present) {
        return;
    }

    /*
     * After a bounded HPM cold reset ("Gaid") on a proxy-shared port, pause SPMI
     * polling while Ace3 reloads APP firmware in S5/Rd-only sink state so the peer
     * host attaches as SRC/DFP, then wake HPM0 back to S0 ("SSPS 0").
     */
    if (Port->ProxyUsb4Only && Port->ProxyGaidNeedsWake) {
        if (Port->ProxyGaidWaitTicks > 0u) {
            Port->ProxyGaidWaitTicks--;
            return;
        }
        if (NT_SUCCESS(SpmiWakeup(Ctx, Port->SpmiBus, Port->HpmUsid))) {
            Port->HpmAwake = TRUE;
        }
        uint32_t wakeMode = 0;
        NTSTATUS modeSt = Ace3ReadReg(Ctx, Port, ACE3_REG_MODE, (uint8_t *)&wakeMode, 4);
        if (NT_SUCCESS(modeSt) && wakeMode == 0x20505041u /* 'APP ' */) {
            uint8_t pstate = 0xFF;
            if (NT_SUCCESS(Ace3ReadReg(Ctx, Port, ACE3_REG_POWER_STATE, &pstate, 1)) && pstate != 0u) {
                uint8_t s0 = 0u;
                NTSTATUS sspsSt = Ace3Exec4cc(Ctx, Port, "SSPS", &s0, 1, NULL, 0);
                TYPEC_LOG(DPFLTR_INFO_LEVEL,
                          "port%u (proxy-usb4): post-Gaid SSPS 0 wake (prev pstate=0x%02x) st=0x%08x\n",
                          Port->PortIndex, pstate, sspsSt);
            }
            Port->ProxyGaidNeedsWake   = FALSE;
            Port->ProxyGaidWakeRetries = 0u;
            /* Force proxy state re-evaluation so Aura receives REATTACH on the new link. */
            Port->ProxyUsb2State       = 0u;
        } else if (Port->ProxyGaidWakeRetries < 12u) {
            Port->ProxyGaidWakeRetries++;
            return;
        } else {
            TYPEC_LOG(DPFLTR_WARNING_LEVEL,
                      "port%u (proxy-usb4): post-Gaid APP wait timed out (st=0x%08x mode=0x%08x)\n",
                      Port->PortIndex, modeSt, wakeMode);
            Port->ProxyGaidNeedsWake   = FALSE;
            Port->ProxyGaidWakeRetries = 0u;
            Port->ProxyUsb2State       = 0u;
        }
    }

    uint32_t modeCc = 0, status = 0, dataStatus = 0, pwrStatus = 0, activePdo = 0;
    uint32_t vid = 0, pid = 0;
    uint8_t  evBuf[11] = { 0 };
    uint8_t  rxId[24]  = { 0 };

    /* Acknowledge any pending Ace3 interrupt event bits */
    if (NT_SUCCESS(Ace3ReadReg(Ctx, Port, ACE3_REG_INT_EVENT1, evBuf, 11))) {
        BOOLEAN any = FALSE;
        for (int i = 0; i < 11; i++) {
            if (evBuf[i] != 0) any = TRUE;
        }
        if (any) {
            (void)Ace3WriteReg(Ctx, Port, ACE3_REG_INT_CLEAR1, evBuf, 11);
        }
    }

    (void)Ace3ReadReg(Ctx, Port, ACE3_REG_MODE, (uint8_t *)&modeCc, 4);
    if (!NT_SUCCESS(Ace3ReadReg(Ctx, Port, ACE3_REG_STATUS, (uint8_t *)&status, 4))) {
        return;
    }
    (void)Ace3ReadReg(Ctx, Port, ACE3_REG_DATA_STATUS, (uint8_t *)&dataStatus, 4);
    (void)Ace3ReadReg(Ctx, Port, ACE3_REG_POWER_STATUS, (uint8_t *)&pwrStatus, 2);
    (void)Ace3ReadReg(Ctx, Port, ACE3_REG_ACTIVE_PDO, (uint8_t *)&activePdo, 4);

    if ((status & ACE3_STATUS_PLUG_PRESENT) != 0 &&
        NT_SUCCESS(Ace3ReadReg(Ctx, Port, ACE3_REG_RX_ID_SOP, rxId, sizeof(rxId)))) {
        /* Byte 0 = count, bytes 1..4 = ID Header VDO (VID in [15:0]), bytes 9..12 = Product VDO (PID in [31:16]) */
        uint32_t idHdr = 0, prodVdo = 0;
        RtlCopyMemory(&idHdr, rxId + 1, 4);
        RtlCopyMemory(&prodVdo, rxId + 9, 4);
        vid = idHdr & 0xFFFFu;
        pid = (prodVdo >> 16) & 0xFFFFu;
    }

    BOOLEAN plugPresent = (status & ACE3_STATUS_PLUG_PRESENT) != 0;
    BOOLEAN flipped     = (status & ACE3_STATUS_PLUG_FLIPPED) != 0;

    /*
     * On a proxy-shared port, Aura runs a USB2 DWC3 device gadget (CDC serial)
     * rather than a guest xHCI host. When two awake DRP hosts connect after an
     * untethered boot or cable replug, Ace3 may negotiate DFP (host) data role,
     * leaving the attached host in UFP so it never enumerates Aura's CDC device.
     * Request a bounded USB-PD data-role swap to UFP ("SWUF") -- and if rejected
     * while sourcing power, a power-role swap to sink ("SWSk") -- only when an
     * actual USB2 connection is active (never on charge-only or USB4/TBT links).
     * If a sinking peer (SNK/DFP, e.g. an awake macOS host) rejects SWUF, fall
     * back once per physical attach to a bounded HPM cold reset ("Gaid") so the
     * peer re-attaches as SRC/DFP while Ace3 reloads in Rd-only sink state, then
     * wake HPM0 back to S0 ("SSPS 0").
     */
    if (Port->ProxyUsb4Only) {
        if (!plugPresent) {
            Port->ProxyPlugSettleTicks = 0u;
            Port->ProxyUfpSwapAttempts = 0u;
            Port->ProxyUfpSwapCooldown = 0u;
            if (Port->ProxyUnplugStreakTicks < 100u) {
                Port->ProxyUnplugStreakTicks++;
            }
            if (Port->ProxyUnplugStreakTicks >= 2u) {
                Port->ProxyGaidAttempted = FALSE;
            }
        } else {
            Port->ProxyUnplugStreakTicks = 0u;
            BOOLEAN usb4OrTbt = ((dataStatus & (ACE3_DS_USB4_CONN | ACE3_DS_TBT_CONN)) != 0u);
            BOOLEAN isDfp     = ((status & ACE3_STATUS_DATA_ROLE_DFP) != 0u);
            BOOLEAN isSrc     = ((status & ACE3_STATUS_PORT_ROLE_SRC) != 0u);
            BOOLEAN usb2Conn  = ((dataStatus & ACE3_DS_USB2_CONN) != 0u);
            if (!isDfp || !usb2Conn) {
                Port->ProxyUfpSwapAttempts = 0u;
                Port->ProxyUfpSwapCooldown = 0u;
            } else if (!usb4OrTbt) {
                if (Port->ProxyPlugSettleTicks < 2u) {
                    Port->ProxyPlugSettleTicks++;
                } else if (Port->ProxyUfpSwapCooldown > 0u) {
                    Port->ProxyUfpSwapCooldown--;
                } else if (Port->ProxyUfpSwapAttempts < 3u) {
                    BOOLEAN swappedToSinkThisTick = FALSE;
                    uint8_t swOut[16] = { 0 };
                    NTSTATUS swSt = Ace3Exec4cc(Ctx, Port, "SWUF", NULL, 0, swOut, sizeof(swOut));
                    Port->ProxyUfpSwapAttempts++;
                    Port->ProxyUfpSwapCooldown = 4u; /* ~1 s between bounded retries */
                    TYPEC_LOG(DPFLTR_INFO_LEVEL,
                              "port%u (proxy-usb4): DFP negotiated (STATUS=0x%08x DS=0x%08x); issued SWUF attempt=%u st=0x%08x rc=0x%02x\n",
                              Port->PortIndex, status, dataStatus, Port->ProxyUfpSwapAttempts, swSt, swOut[0] & 0x0Fu);
                    /* Refresh STATUS/DATA_STATUS so snapshot reflects any immediate swap. */
                    (void)Ace3ReadReg(Ctx, Port, ACE3_REG_STATUS, (uint8_t *)&status, 4);
                    (void)Ace3ReadReg(Ctx, Port, ACE3_REG_DATA_STATUS, (uint8_t *)&dataStatus, 4);
                    plugPresent = (status & ACE3_STATUS_PLUG_PRESENT) != 0;
                    flipped     = (status & ACE3_STATUS_PLUG_FLIPPED) != 0;
                    isDfp       = (status & ACE3_STATUS_DATA_ROLE_DFP) != 0;
                    isSrc       = (status & ACE3_STATUS_PORT_ROLE_SRC) != 0;
                    usb2Conn    = (dataStatus & ACE3_DS_USB2_CONN) != 0u;
                    usb4OrTbt   = (dataStatus & (ACE3_DS_USB4_CONN | ACE3_DS_TBT_CONN)) != 0u;

                    if (plugPresent && isDfp && isSrc &&
                        (!NT_SUCCESS(swSt) || (swOut[0] & 0x0Fu) != 0u)) {
                        uint8_t prOut[16] = { 0 };
                        NTSTATUS prSt = Ace3Exec4cc(Ctx, Port, "SWSk", NULL, 0, prOut, sizeof(prOut));
                        TYPEC_LOG(DPFLTR_INFO_LEVEL,
                                  "port%u (proxy-usb4): SWUF did not flip SRC/DFP; issued SWSk st=0x%08x rc=0x%02x\n",
                                  Port->PortIndex, prSt, prOut[0] & 0x0Fu);
                        if (NT_SUCCESS(prSt) && (prOut[0] & 0x0Fu) == 0u) {
                            swappedToSinkThisTick = TRUE;
                            Port->ProxyUfpSwapCooldown = 1u; /* follow up with SWUF on next tick */
                        }
                        (void)Ace3ReadReg(Ctx, Port, ACE3_REG_STATUS, (uint8_t *)&status, 4);
                        (void)Ace3ReadReg(Ctx, Port, ACE3_REG_DATA_STATUS, (uint8_t *)&dataStatus, 4);
                        plugPresent = (status & ACE3_STATUS_PLUG_PRESENT) != 0;
                        flipped     = (status & ACE3_STATUS_PLUG_FLIPPED) != 0;
                        isDfp       = (status & ACE3_STATUS_DATA_ROLE_DFP) != 0;
                        isSrc       = (status & ACE3_STATUS_PORT_ROLE_SRC) != 0;
                        usb2Conn    = (dataStatus & ACE3_DS_USB2_CONN) != 0u;
                        usb4OrTbt   = (dataStatus & (ACE3_DS_USB4_CONN | ACE3_DS_TBT_CONN)) != 0u;
                    }

                    /*
                     * If SWUF was rejected in SNK/DFP (partner is sourcing VBUS, such as
                     * an awake peer Mac) after at least two SWUF attempts without a fresh
                     * SWSk transition on this tick, issue one bounded HPM cold reset
                     * ("Gaid") for this physical attach. Bus-powered peripherals (SRC/DFP)
                     * never enter this path.
                     */
                    if (!swappedToSinkThisTick && Port->ProxyUfpSwapAttempts >= 2u &&
                        plugPresent && isDfp && !isSrc && usb2Conn && !usb4OrTbt &&
                        !Port->ProxyGaidAttempted && Ctx->AuraUsbProxyCtlSupported) {
                        NTSTATUS gaidSt = Ace3WriteReg(Ctx, Port, ACE3_REG_CMD1, (const uint8_t *)"Gaid", 4);
                        TYPEC_LOG(DPFLTR_INFO_LEVEL,
                                  "port%u (proxy-usb4): SWUF rejected in SNK/DFP; issued bounded HPM cold reset (Gaid) st=0x%08x\n",
                                  Port->PortIndex, gaidSt);
                        if (NT_SUCCESS(gaidSt)) {
                            Port->HpmAwake             = FALSE;
                            Port->ProxyGaidAttempted   = TRUE;
                            Port->ProxyGaidNeedsWake   = TRUE;
                            Port->ProxyGaidWaitTicks   = 6u; /* ~1.5 s settle before SSPS 0 */
                            Port->ProxyGaidWakeRetries = 0u;
                            Port->ProxyUfpSwapAttempts = 3u;
                            Port->ProxyUfpSwapCooldown = 0u;
                            if (Port->ProxyUsb2State != 0u) {
                                Port->ProxyUsb2State = 0u;
                                NotifyAuraUsbProxyCtl(Ctx, AURA_USB_PROXY_CTL_DETACH);
                            }
                            return;
                        }
                    }
                }
            }
        }

        /*
         * Synchronize Aura's USB2 DWC3 proxy and eUSB2 PHY with Port 0 attach,
         * unplug, charge-only, UFP data-role swap, and USB4/TBT transitions.
         */
        uint8_t proxyState = 0u; /* 0=UNPLUGGED, 1=USB2_UFP, 2=USB4, 3=PLUGGED_OTHER */
        if (plugPresent) {
            BOOLEAN usb4OrTbt = ((dataStatus & (ACE3_DS_USB4_CONN | ACE3_DS_TBT_CONN)) != 0u);
            BOOLEAN isDfp     = ((status & ACE3_STATUS_DATA_ROLE_DFP) != 0u);
            BOOLEAN usb2Conn  = ((dataStatus & ACE3_DS_USB2_CONN) != 0u);
            if (usb4OrTbt) {
                proxyState = 2u;
            } else if (!isDfp && usb2Conn) {
                proxyState = 1u;
            } else {
                proxyState = 3u;
            }
        }
        if (ForceApply || proxyState != Port->ProxyUsb2State) {
            uint8_t prevState = Port->ProxyUsb2State;
            Port->ProxyUsb2State = proxyState;
            if (proxyState == 1u) {
                ULONG64 act = ForceApply ? AURA_USB_PROXY_CTL_REATTACH_UNSEEN
                                         : AURA_USB_PROXY_CTL_REATTACH;
                TYPEC_LOG(DPFLTR_INFO_LEVEL,
                          "port%u (proxy-usb4): USB2 UFP ready (%u->%u force=%u); notifying Aura act=%llu\n",
                          Port->PortIndex, prevState, proxyState, ForceApply ? 1u : 0u, act);
                NotifyAuraUsbProxyCtl(Ctx, act);
            } else if (proxyState == 2u) {
                TYPEC_LOG(DPFLTR_INFO_LEVEL,
                          "port%u (proxy-usb4): USB4/TBT active (%u->%u); pausing Aura USB2 proxy\n",
                          Port->PortIndex, prevState, proxyState);
                NotifyAuraUsbProxyCtl(Ctx, AURA_USB_PROXY_CTL_PAUSE);
            } else {
                TYPEC_LOG(DPFLTR_INFO_LEVEL,
                          "port%u (proxy-usb4): non-USB2-UFP state (%u->%u force=%u); detaching Aura USB2 proxy\n",
                          Port->PortIndex, prevState, proxyState, ForceApply ? 1u : 0u);
                NotifyAuraUsbProxyCtl(Ctx, AURA_USB_PROXY_CTL_DETACH);
            }
        }
    }

    uint32_t desiredMode = APPLE_TYPEC_MODE_OFF;
    if (Port->OverrideMode != APPLE_TYPEC_MODE_AUTO) {
        desiredMode = Port->OverrideMode;
        if (Port->ForceFlip) {
            flipped = Port->ForcedFlipped;
        }
    } else if (plugPresent) {
        if ((dataStatus & (ACE3_DS_USB4_CONN | ACE3_DS_TBT_CONN)) != 0) {
            desiredMode = APPLE_TYPEC_MODE_USB4;
        } else if (Port->ProxyUsb4Only) {
            desiredMode = APPLE_TYPEC_MODE_OFF;
        } else if ((dataStatus & ACE3_DS_USB3_CONN) != 0) {
            desiredMode = APPLE_TYPEC_MODE_USB3;
        } else if ((dataStatus & ACE3_DS_DP_CONN) != 0) {
            desiredMode = APPLE_TYPEC_MODE_DP;
        } else {
            desiredMode = APPLE_TYPEC_MODE_USB2;
        }
    }

    if (ForceApply ||
        desiredMode != Port->ActivePhyMode ||
        (desiredMode >= APPLE_TYPEC_MODE_USB3 && flipped != Port->ActiveFlipped)) {
        BOOLEAN allowAttempt = TRUE;
        if (!ForceApply && Port->ModeRetryCooldown > 0u && desiredMode == Port->LastFailedDesiredMode) {
            Port->ModeRetryCooldown--;
            allowAttempt = FALSE;
        }
        if (allowAttempt) {
            TYPEC_LOG(DPFLTR_INFO_LEVEL,
                      "port%u: state transition STATUS=0x%08x DS=0x%08x -> mode %u->%u flip=%u\n",
                      Port->PortIndex, status, dataStatus, Port->ActivePhyMode, desiredMode, flipped ? 1 : 0);
            if (Port->ActivePhyMode == APPLE_TYPEC_MODE_USB4) {
                /* Tell AppleUsb4 to stop ACIO BEFORE we touch ATCPHY power/clocks (unlock around IPC). */
                Port->ActivePhyMode = APPLE_TYPEC_MODE_OFF;
                Port->Snapshot.ActivePhyMode = APPLE_TYPEC_MODE_OFF;
                WdfWaitLockRelease(Ctx->Lock);
                NotifyUsb4Quiesce(Port->PortIndex);
                WdfWaitLockAcquire(Ctx->Lock, NULL);
                if (Ctx->Stopping) {
                    return;
                }
            }
            WdfWaitLockAcquire(Ctx->DpLock, NULL);
            NTSTATUS cfgSt = AtcPhyConfigureMode(Ctx, Port, desiredMode, flipped);
            WdfWaitLockRelease(Ctx->DpLock);
            if (!NT_SUCCESS(cfgSt)) {
                Port->ModeRetryCooldown = 20u; /* ~2s backoff so failed PHY transitions cannot starve IOCTLs */
                Port->LastFailedDesiredMode = desiredMode;
            } else {
                Port->ModeRetryCooldown = 0u;
                Port->LastFailedDesiredMode = APPLE_TYPEC_MODE_AUTO;
            }
        }
    } else {
        Port->ModeRetryCooldown = 0u;
        Port->LastFailedDesiredMode = APPLE_TYPEC_MODE_AUTO;
    }

    /* DP Alt Mode: ensure DP AUX is powered and dpxbar routed whenever DP is connected */
    if (Ctx->Profile != NULL && Ctx->Profile->SupportsDpAltMode && Port->Core != NULL) {
        BOOLEAN dpConn = plugPresent && ((dataStatus & ACE3_DS_DP_CONN) != 0u) &&
                         (Port->ActivePhyMode == APPLE_TYPEC_MODE_USB3 ||
                          Port->ActivePhyMode == APPLE_TYPEC_MODE_DP);
        if ((dpConn && !Port->DpAuxOn) || (!dpConn && Port->DpAuxOn)) {
            volatile uint8_t *xbar = PortDpxbarBase(Ctx->Profile, Port);
            WdfWaitLockAcquire(Ctx->DpLock, NULL);
            if (dpConn && !Port->DpAuxOn) {
                Port->DpAuxOn = AtcT8122DpAuxOn(Port->Core);
                Port->DpXbarState = PortDpxbarState(Ctx->Profile, Port);
                if (xbar != NULL) {
                    TypecDpxbarRoute(Ctx->Profile->DpXbarKind, xbar, Port->DpXbarState);
                    Port->DpXbarRouted = TRUE;
                }
                TYPEC_LOG(DPFLTR_INFO_LEVEL,
                          "port%u: DP Alt Mode ready (aux=%u xbar_state=%u mode=%u flip=%u)\n",
                          Port->PortIndex, Port->DpAuxOn ? 1u : 0u, Port->DpXbarState,
                          Port->ActivePhyMode, Port->ActiveFlipped ? 1u : 0u);
            } else if (!dpConn && Port->DpAuxOn) {
                if (Port->DpXbarLinkUp && xbar != NULL) {
                    (void)TypecDpxbarLinkDown(Ctx->Profile->DpXbarKind, xbar, Port->DpXbarState);
                    Port->DpXbarLinkUp = FALSE;
                }
                if (Port->DpLinkRateMbps != 0u || Port->DpActivePairs != 0u) {
                    (void)AtcT8122DpLinkStop(Port->Core, Port->DpActivePairs);
                    Port->DpLinkRateMbps = 0u;
                    Port->DpActivePairs = 0u;
                }
                AtcT8122DpAuxOff(Port->Core);
                Port->DpAuxOn = FALSE;
            }
            WdfWaitLockRelease(Ctx->DpLock);
        }
        Port->DpRegPclkStatus = DpRegRd(Port->Core, ATC_T8122_DP_PCLK_STATUS);
        Port->DpRegAuxPwr     = DpRegRd(Port->Core, ATC_T8122_AUX_PWR);
        Port->DpRegAuxCtrl    = DpRegRd(Port->Core, ATC_T8122_AUX_CTRL);
    }

    Port->LastAceStatus     = status;
    Port->LastAceDataStatus = dataStatus;
    UpdatePortSnapshot(Port, modeCc, status, dataStatus, pwrStatus, activePdo, vid, pid);
}

VOID AppleTypeCEvtPollWorkItem(WDFWORKITEM WorkItem) {
    WDFDEVICE device = (WDFDEVICE)WdfWorkItemGetParentObject(WorkItem);
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = AppleTypeCGetContext(device);

    WdfWaitLockAcquire(ctx->Lock, NULL);
    if (!ctx->Stopping) {
        ctx->PollTicks++;
        for (uint32_t i = 0; i < APPLE_TYPEC_MAX_PORTS; i++) {
            PollOnePortLocked(ctx, &ctx->Ports[i], FALSE);
        }
    }
    WdfWaitLockRelease(ctx->Lock);
}

VOID AppleTypeCEvtPollTimer(WDFTIMER Timer) {
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(Timer);
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = AppleTypeCGetContext(device);
    if (!ctx->Stopping &&
        InterlockedCompareExchange(&ctx->DisplayOff, 0, 0) == 0 &&
        ctx->PollWorkItem != NULL) {
        WdfWorkItemEnqueue(ctx->PollWorkItem);
    }
}

/* -------------------------------------------------------------------------
 * IOCTL Interface (for typec-status.exe AND AppleUsb4.sys)
 * ------------------------------------------------------------------------- */

VOID AppleTypeCEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
    )
{
    WDFDEVICE device = WdfIoQueueGetDevice(Queue);
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = AppleTypeCGetContext(device);
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t bytesReturned = 0;

    UNREFERENCED_PARAMETER(OutputBufferLength);
    UNREFERENCED_PARAMETER(InputBufferLength);

    /* Handle read-only telemetry IOCTLs lock-free so polling/PHY work never stalls callers. */
    if (IoControlCode == IOCTL_APPLE_TYPEC_GET_STATUS) {
        APPLE_TYPEC_STATUS_RESPONSE *out = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*out), (PVOID *)&out, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(out, sizeof(*out));
            out->Version         = 1u;
            out->ChipId          = ctx->ChipId;
            out->BoardId         = ctx->BoardId;
            out->GuestPortMask   = ctx->GuestPortMask;
            out->HandoffValid    = ctx->HandoffValid ? 1u : 0u;
            out->HandoffSections = ctx->HandoffSections;
            out->InterruptCount  = (uint32_t)ctx->InterruptCount;
            out->PollTicks       = ctx->PollTicks;
            for (uint32_t i = 0; i < APPLE_TYPEC_MAX_PORTS; i++) {
                out->Ports[i] = ctx->Ports[i].Snapshot;
            }
            bytesReturned = sizeof(*out);
        }
        WdfRequestCompleteWithInformation(Request, status, bytesReturned);
        return;
    }
    if (IoControlCode == IOCTL_APPLE_TYPEC_DP_GET_STATE) {
        APPLE_TYPEC_DP_STATE_REQUEST *in = NULL;
        APPLE_TYPEC_DP_STATE_RESPONSE *out = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*in), (PVOID *)&in, NULL);
        if (NT_SUCCESS(status)) {
            status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*out), (PVOID *)&out, NULL);
        }
        if (NT_SUCCESS(status)) {
            if (in->PortIndex >= APPLE_TYPEC_MAX_PORTS || !ctx->Ports[in->PortIndex].Present) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                PAPPLE_TYPEC_PORT_STATE port = &ctx->Ports[in->PortIndex];
                RtlZeroMemory(out, sizeof(*out));
                out->PortIndex    = port->PortIndex;
                out->DpConn       = port->Snapshot.DpConn;
                out->Flipped      = port->ActiveFlipped ? 1u : 0u;
                out->AuxOn        = port->DpAuxOn ? 1u : 0u;
                if (port->ActivePhyMode == APPLE_TYPEC_MODE_DP) {
                    out->ActivePairs = 0x3u;
                    out->MaxLanes    = 4u;
                } else if (port->ActivePhyMode == APPLE_TYPEC_MODE_USB3 && port->Snapshot.DpConn) {
                    out->ActivePairs = port->ActiveFlipped ? 0x1u : 0x2u;
                    out->MaxLanes    = 2u;
                }
                out->LinkRateMbps  = port->DpLinkRateMbps;
                out->XbarState     = port->DpXbarState;
                out->XbarLinkUp    = port->DpXbarLinkUp ? 1u : 0u;
                out->RegPclkStatus = port->DpRegPclkStatus;
                out->RegAuxPwr     = port->DpRegAuxPwr;
                out->RegAuxCtrl    = port->DpRegAuxCtrl;
                bytesReturned = sizeof(*out);
                status = STATUS_SUCCESS;
            }
        }
        WdfRequestCompleteWithInformation(Request, status, bytesReturned);
        return;
    }

    /*
     * DP PHY / crossbar training IOCTLs only touch ATCPHY DP MMIO + DPXBAR
     * and must complete within microseconds during DP link training without
     * waiting behind periodic Ace3 SPMI polling on ctx->Lock.
     */
    if (IoControlCode == IOCTL_APPLE_TYPEC_DP_SET_RATE ||
        IoControlCode == IOCTL_APPLE_TYPEC_DP_SET_DRIVE ||
        IoControlCode == IOCTL_APPLE_TYPEC_DP_XBAR_LINK) {
        WdfWaitLockAcquire(ctx->DpLock, NULL);
        if (ctx->Stopping) {
            /* Out of D0: the queue is not power-managed (README Q3). */
            status = STATUS_DEVICE_NOT_READY;
        } else if (IoControlCode == IOCTL_APPLE_TYPEC_DP_SET_RATE) {
            APPLE_TYPEC_DP_RATE_REQUEST *in = NULL;
            status = WdfRequestRetrieveInputBuffer(Request, sizeof(*in), (PVOID *)&in, NULL);
            if (NT_SUCCESS(status)) {
                if (ctx->Profile == NULL || !ctx->Profile->SupportsDpAltMode ||
                    in->PortIndex >= APPLE_TYPEC_MAX_PORTS ||
                    !ctx->Ports[in->PortIndex].Present || ctx->Ports[in->PortIndex].Core == NULL) {
                    status = STATUS_INVALID_PARAMETER;
                } else {
                    PAPPLE_TYPEC_PORT_STATE port = &ctx->Ports[in->PortIndex];
                    volatile uint8_t *xbar = PortDpxbarBase(ctx->Profile, port);
                    if (in->BringXbarUp && port->DpXbarLinkUp && xbar != NULL) {
                        (void)TypecDpxbarLinkDown(ctx->Profile->DpXbarKind, xbar, port->DpXbarState);
                        port->DpXbarLinkUp = FALSE;
                    }
                    if (port->DpLinkRateMbps != 0u || port->DpActivePairs != 0u) {
                        (void)AtcT8122DpLinkStop(port->Core, port->DpActivePairs);
                        port->DpLinkRateMbps = 0u;
                        port->DpActivePairs = 0u;
                    }
                    if (in->LinkRateMbps == 0u) {
                        status = STATUS_SUCCESS;
                    } else {
                        if (!port->DpAuxOn) {
                            port->DpAuxOn = AtcT8122DpAuxOn(port->Core);
                        }
                        uint8_t pairs = (port->ActivePhyMode == APPLE_TYPEC_MODE_DP)
                                            ? 0x3u
                                            : (port->ActiveFlipped ? 0x1u : 0x2u);
                        if (!AtcT8122DpLinkStart(port->Core, in->LinkRateMbps, pairs)) {
                            (void)AtcT8122DpLinkStop(port->Core, pairs);
                            status = STATUS_IO_DEVICE_ERROR;
                        } else {
                            port->DpLinkRateMbps = in->LinkRateMbps;
                            port->DpActivePairs  = pairs;
                            if (in->BringXbarUp && xbar != NULL) {
                                port->DpXbarState = PortDpxbarState(ctx->Profile, port);
                                TypecDpxbarRoute(ctx->Profile->DpXbarKind, xbar, port->DpXbarState);
                                port->DpXbarRouted = TRUE;
                                port->DpXbarLinkUp = TypecDpxbarLinkUp(ctx->Profile->DpXbarKind, xbar, port->DpXbarState);
                            }
                            port->DpRegPclkStatus = DpRegRd(port->Core, ATC_T8122_DP_PCLK_STATUS);
                            port->DpRegAuxPwr     = DpRegRd(port->Core, ATC_T8122_AUX_PWR);
                            port->DpRegAuxCtrl    = DpRegRd(port->Core, ATC_T8122_AUX_CTRL);
                            TYPEC_LOG(DPFLTR_INFO_LEVEL,
                                      "port%u: DP rate=%u Mbps pairs=0x%x PCLK_STAT=0x%x xbar_up=%u\n",
                                      port->PortIndex, port->DpLinkRateMbps, port->DpActivePairs,
                                      port->DpRegPclkStatus,
                                      port->DpXbarLinkUp ? 1u : 0u);
                            status = STATUS_SUCCESS;
                        }
                    }
                }
            }
        } else if (IoControlCode == IOCTL_APPLE_TYPEC_DP_SET_DRIVE) {
            APPLE_TYPEC_DP_DRIVE_REQUEST *in = NULL;
            status = WdfRequestRetrieveInputBuffer(Request, sizeof(*in), (PVOID *)&in, NULL);
            if (NT_SUCCESS(status)) {
                if (ctx->Profile == NULL || !ctx->Profile->SupportsDpAltMode ||
                    in->PortIndex >= APPLE_TYPEC_MAX_PORTS ||
                    !ctx->Ports[in->PortIndex].Present || ctx->Ports[in->PortIndex].Core == NULL ||
                    in->LaneCount == 0u || in->LaneCount > 4u) {
                    status = STATUS_INVALID_PARAMETER;
                } else {
                    PAPPLE_TYPEC_PORT_STATE port = &ctx->Ports[in->PortIndex];
                    uint8_t pairs = port->DpActivePairs;
                    if (pairs == 0u) {
                        pairs = (port->ActivePhyMode == APPLE_TYPEC_MODE_DP)
                                    ? 0x3u
                                    : (port->ActiveFlipped ? 0x1u : 0x2u);
                    }
                    status = STATUS_SUCCESS;
                    for (uint32_t lane = 0; lane < in->LaneCount; lane++) {
                        uint8_t v = in->Voltage[lane];
                        uint8_t pre = in->PreEmph[lane];
                        if (v > 3u || pre > 3u || (v + pre) > 3u) {
                            status = STATUS_INVALID_PARAMETER;
                            break;
                        }
                        uint32_t preset = kAtcT8122DpPresets[v][pre];
                        uint32_t n = lane / 2u;
                        uint32_t pair = (pairs == 2u || (pairs == 3u && n != 0u)) ? 1u : 0u;
                        BOOLEAN isTx = ((lane & 1u) != 0u) ? TRUE : FALSE;
                        AtcT8122DpLaneDrive(port->Core, pair, isTx, preset);
                    }
                }
            }
        } else {
            APPLE_TYPEC_DP_XBAR_REQUEST *in = NULL;
            status = WdfRequestRetrieveInputBuffer(Request, sizeof(*in), (PVOID *)&in, NULL);
            if (NT_SUCCESS(status)) {
                volatile uint8_t *xbar = (ctx->Profile != NULL && ctx->Profile->SupportsDpAltMode &&
                                          in->PortIndex < APPLE_TYPEC_MAX_PORTS &&
                                          ctx->Ports[in->PortIndex].Present)
                                             ? PortDpxbarBase(ctx->Profile, &ctx->Ports[in->PortIndex])
                                             : NULL;
                if (xbar == NULL) {
                    status = STATUS_INVALID_PARAMETER;
                } else {
                    PAPPLE_TYPEC_PORT_STATE port = &ctx->Ports[in->PortIndex];
                    port->DpXbarState = PortDpxbarState(ctx->Profile, port);
                    if (in->Up) {
                        if (port->DpXbarLinkUp) {
                            status = STATUS_SUCCESS;
                        } else {
                            TypecDpxbarRoute(ctx->Profile->DpXbarKind, xbar, port->DpXbarState);
                            port->DpXbarRouted = TRUE;
                            port->DpXbarLinkUp = TypecDpxbarLinkUp(ctx->Profile->DpXbarKind, xbar, port->DpXbarState);
                            if (!port->DpXbarLinkUp) {
                                TYPEC_LOG(DPFLTR_WARNING_LEVEL,
                                          "port%u: dpxbar link up settle failed (804=0x%x 818=0x%x 82c=0x%x)\n",
                                          port->PortIndex,
                                          DpRegRd(xbar, 0x804u),
                                          DpRegRd(xbar, 0x818u),
                                          DpRegRd(xbar, 0x82Cu));
                            }
                            status = port->DpXbarLinkUp ? STATUS_SUCCESS : STATUS_IO_DEVICE_ERROR;
                        }
                    } else {
                        if (port->DpXbarLinkUp) {
                            (void)TypecDpxbarLinkDown(ctx->Profile->DpXbarKind, xbar, port->DpXbarState);
                            port->DpXbarLinkUp = FALSE;
                        }
                        status = STATUS_SUCCESS;
                    }
                }
            }
        }
        WdfWaitLockRelease(ctx->DpLock);
        WdfRequestCompleteWithInformation(Request, status, bytesReturned);
        return;
    }

    WdfWaitLockAcquire(ctx->Lock, NULL);
    if (ctx->Stopping) {
        /* Out of D0: the queue is not power-managed (README Q3). */
        WdfWaitLockRelease(ctx->Lock);
        WdfRequestCompleteWithInformation(Request, STATUS_DEVICE_NOT_READY, 0);
        return;
    }

    switch (IoControlCode) {

    case IOCTL_APPLE_TYPEC_SET_MODE: {
        APPLE_TYPEC_MODE_REQUEST *in = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*in), (PVOID *)&in, NULL);
        if (NT_SUCCESS(status)) {
            if (in->PortIndex >= APPLE_TYPEC_MAX_PORTS || !ctx->Ports[in->PortIndex].Present ||
                in->Mode > APPLE_TYPEC_MODE_USB4) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                PAPPLE_TYPEC_PORT_STATE port = &ctx->Ports[in->PortIndex];
                port->OverrideMode  = in->Mode;
                port->ForceFlip     = in->ForceFlip ? TRUE : FALSE;
                port->ForcedFlipped = in->Flipped ? TRUE : FALSE;
                PollOnePortLocked(ctx, port, TRUE);
                status = (port->LastError == 0) ? STATUS_SUCCESS : (NTSTATUS)port->LastError;
            }
        }
        break;
    }

    case IOCTL_APPLE_TYPEC_SET_PIPE: {
        APPLE_TYPEC_PIPE_REQUEST *in = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*in), (PVOID *)&in, NULL);
        if (NT_SUCCESS(status)) {
            if (in->PortIndex >= APPLE_TYPEC_MAX_PORTS || !ctx->Ports[in->PortIndex].Present) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                PAPPLE_TYPEC_PORT_STATE port = &ctx->Ports[in->PortIndex];
                if (port->ProxyUsb4Only) {
                    status = STATUS_SUCCESS;
                } else if (in->PipeTarget == APPLE_TYPEC_PIPE_DUMMY) {
                    status = PipeSwitchToDummy(ctx, port, TRUE);
                } else if (in->PipeTarget == APPLE_TYPEC_PIPE_USB3) {
                    status = PipeSwitchToUsb3Host(ctx, port);
                } else if (in->PipeTarget == APPLE_TYPEC_PIPE_USB4) {
                    status = PipeSwitchToUsb4Routed(ctx, port);
                } else {
                    status = STATUS_INVALID_PARAMETER;
                }
            }
        }
        break;
    }

    case IOCTL_APPLE_TYPEC_SEND_CMD: {
        APPLE_TYPEC_CMD_REQUEST *in = NULL;
        APPLE_TYPEC_CMD_RESPONSE *out = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*in), (PVOID *)&in, NULL);
        if (NT_SUCCESS(status)) {
            status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*out), (PVOID *)&out, NULL);
        }
        if (NT_SUCCESS(status)) {
            if (in->PortIndex >= APPLE_TYPEC_MAX_PORTS || !ctx->Ports[in->PortIndex].Present ||
                in->DataInLen > sizeof(in->DataIn)) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                /* METHOD_BUFFERED aliases input and output SystemBuffer; snapshot request first. */
                APPLE_TYPEC_CMD_REQUEST req = *in;
                RtlZeroMemory(out, sizeof(*out));
                NTSTATUS cmdSt = Ace3Exec4cc(ctx, &ctx->Ports[req.PortIndex], req.FourCc,
                                             req.DataInLen ? req.DataIn : NULL, req.DataInLen,
                                             out->DataOut, sizeof(out->DataOut));
                out->Status = (uint32_t)cmdSt;
                out->DataOutLen = NT_SUCCESS(cmdSt) ? sizeof(out->DataOut) : 0;
                bytesReturned = sizeof(*out);
                status = STATUS_SUCCESS;
            }
        }
        break;
    }

    case IOCTL_APPLE_TYPEC_FORCE_POLL: {
        for (uint32_t i = 0; i < APPLE_TYPEC_MAX_PORTS; i++) {
            PollOnePortLocked(ctx, &ctx->Ports[i], TRUE);
        }
        status = STATUS_SUCCESS;
        break;
    }

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfWaitLockRelease(ctx->Lock);
    WdfRequestCompleteWithInformation(Request, status, bytesReturned);
}

/* -------------------------------------------------------------------------
 * KMDF PnP / Power / Interrupt Callbacks
 * ------------------------------------------------------------------------- */

static volatile uint8_t *MapMmio(PHYSICAL_ADDRESS Pa, ULONG Len, BOOLEAN Cached) {
    return (volatile uint8_t *)MmMapIoSpaceEx(
        Pa, Len,
        Cached ? (PAGE_READONLY) : (PAGE_READWRITE | PAGE_NOCACHE));
}

NTSTATUS AppleTypeCEvtDevicePrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
    )
{
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = AppleTypeCGetContext(Device);
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    CM_PARTIAL_RESOURCE_DESCRIPTOR mems[48];
    ULONG memCount = 0;

    UNREFERENCED_PARAMETER(ResourcesRaw);

    for (ULONG i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR d = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (d != NULL && d->Type == CmResourceTypeMemory && memCount < ARRAYSIZE(mems)) {
            mems[memCount++] = *d;
        }
    }

    TYPEC_LOG(DPFLTR_INFO_LEVEL, "PrepareHardware: %lu memory resources\n", memCount);
    if (memCount < 4) {
        TYPEC_LOG(DPFLTR_ERROR_LEVEL, "expected >= 4 memory resources, got %lu\n", memCount);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    ctx->SpmiBase[0] = MapMmio(mems[0].u.Memory.Start, mems[0].u.Memory.Length, FALSE);
    ctx->SpmiLen[0]  = mems[0].u.Memory.Length;
    ctx->PmgrNubBase = MapMmio(mems[1].u.Memory.Start, mems[1].u.Memory.Length, FALSE);
    ctx->PmgrNubLen  = mems[1].u.Memory.Length;
    ctx->PmgrAtcBase = MapMmio(mems[2].u.Memory.Start, mems[2].u.Memory.Length, FALSE);
    ctx->PmgrAtcLen  = mems[2].u.Memory.Length;
    ctx->HandoffBase = (uint8_t *)MapMmio(mems[3].u.Memory.Start, mems[3].u.Memory.Length, TRUE);
    ctx->HandoffLen  = mems[3].u.Memory.Length;

    if (!ctx->SpmiBase[0] || !ctx->PmgrNubBase || !ctx->PmgrAtcBase || !ctx->HandoffBase) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ValidateHandoff(ctx);
    if (!ctx->HandoffValid) {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    const APPLE_TYPEC_SOC_PROFILE *prof = ctx->Profile;
    ULONG idx = 4;
    if (prof->SpmiBusCount > 1u) {
        if (memCount < 5) {
            TYPEC_LOG(DPFLTR_ERROR_LEVEL, "%s expected >= 5 shared memory resources, got %lu\n",
                      prof->Name, memCount);
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        ctx->SpmiBase[1] = MapMmio(mems[4].u.Memory.Start, mems[4].u.Memory.Length, FALSE);
        ctx->SpmiLen[1]  = mems[4].u.Memory.Length;
        if (!ctx->SpmiBase[1]) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        idx = 5;
    }
    ULONG perPortMems = prof->HasLioaAperture ? 7u : 6u;

    for (uint32_t p = 0; p < APPLE_TYPEC_MAX_PORTS; p++) {
        if ((ctx->GuestPortMask & (1u << p)) == 0) {
            continue;
        }
        if (idx + perPortMems > memCount) {
            TYPEC_LOG(DPFLTR_ERROR_LEVEL, "port%u missing MMIO resources (idx=%lu count=%lu)\n",
                      p, idx, memCount);
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        PAPPLE_TYPEC_PORT_STATE port = &ctx->Ports[p];
        RtlZeroMemory(port, sizeof(*port));
        port->Present       = TRUE;
        port->ProxyUsb4Only = ((ctx->ProxyUsb4PortMask & (1u << p)) != 0) ? TRUE : FALSE;
        port->PortIndex     = p;
        port->SpmiBus       = prof->HpmBus[p];
        port->HpmUsid       = prof->HpmUsid[p];
        port->CorePa        = mems[idx].u.Memory.Start;
        port->Core          = MapMmio(mems[idx].u.Memory.Start, mems[idx].u.Memory.Length, FALSE);
        port->CoreLen       = mems[idx].u.Memory.Length;
        if (prof->SupportsDpAltMode && prof->DpXbarKind != AppleTypeCDpXbarNone &&
            port->CoreLen < prof->DpXbarOffset + 0x1000u && port->CorePa.QuadPart != 0) {
            PHYSICAL_ADDRESS xbarPa;
            xbarPa.QuadPart = port->CorePa.QuadPart + (LONGLONG)prof->DpXbarOffset;
            port->DpXbar    = MapMmio(xbarPa, 0x4000u, FALSE);
            port->DpXbarLen = (port->DpXbar != NULL) ? 0x4000u : 0u;
        }
        idx++;
        port->Axi2af        = MapMmio(mems[idx].u.Memory.Start, mems[idx].u.Memory.Length, FALSE);
        port->Axi2afLen     = mems[idx].u.Memory.Length;
        idx++;
        if (prof->HasLioaAperture) {
            port->Lioa    = MapMmio(mems[idx].u.Memory.Start, mems[idx].u.Memory.Length, FALSE);
            port->LioaLen = mems[idx].u.Memory.Length;
            idx++;
        }
        if (port->ProxyUsb4Only) {
            /* Leave USB2PHY, USB2EVT, PIPEHANDLER, and DRD unmapped so Aura's USB2 proxy is untouchable. */
            idx += 4;
            if (!port->Core || !port->Axi2af || (prof->HasLioaAperture && !port->Lioa)) {
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            TYPEC_LOG(DPFLTR_INFO_LEVEL, "port%u: proxy-shared USB4-only mode enabled (USB2/PIPE unmapped)\n", p);
        } else {
            port->Usb2Phy    = MapMmio(mems[idx].u.Memory.Start, mems[idx].u.Memory.Length, FALSE);
            port->Usb2PhyLen = mems[idx].u.Memory.Length;
            idx++;
            port->Usb2Evt    = MapMmio(mems[idx].u.Memory.Start, mems[idx].u.Memory.Length, FALSE);
            port->Usb2EvtLen = mems[idx].u.Memory.Length;
            idx++;
            port->Pipe       = MapMmio(mems[idx].u.Memory.Start, mems[idx].u.Memory.Length, FALSE);
            port->PipeLen    = mems[idx].u.Memory.Length;
            idx++;
            port->DrdCfg     = MapMmio(mems[idx].u.Memory.Start, mems[idx].u.Memory.Length, FALSE);
            port->DrdCfgLen  = mems[idx].u.Memory.Length;
            idx++;

            if (!port->Core || !port->Axi2af || (prof->HasLioaAperture && !port->Lioa) ||
                !port->Usb2Phy || !port->Usb2Evt || !port->Pipe || !port->DrdCfg) {
                return STATUS_INSUFFICIENT_RESOURCES;
            }
        }
        port->ActivePhyMode = APPLE_TYPEC_MODE_OFF;
        port->PipeState     = APPLE_TYPEC_PIPE_DUMMY;
    }

    if (ctx->DisplayStateHandle == NULL) {
        NTSTATUS pwrSt = PoRegisterPowerSettingCallback(
            WdfDeviceWdmGetDeviceObject(Device),
            &kTypecGuidConsoleDisplayState,
            AppleTypeCDisplayStateCallback,
            ctx,
            &ctx->DisplayStateHandle);
        if (!NT_SUCCESS(pwrSt))
            ctx->DisplayStateHandle = NULL;
    }

    return STATUS_SUCCESS;
}

static void UnmapIf(volatile uint8_t **Ptr, ULONG *Len) {
    if (*Ptr != NULL && *Len != 0) {
        MmUnmapIoSpace((PVOID)*Ptr, *Len);
        *Ptr = NULL;
        *Len = 0;
    }
}

NTSTATUS AppleTypeCEvtDeviceReleaseHardware(WDFDEVICE Device, WDFCMRESLIST ResourcesTranslated) {
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = AppleTypeCGetContext(Device);
    UNREFERENCED_PARAMETER(ResourcesTranslated);

    ctx->Stopping = TRUE;
    if (ctx->DisplayStateHandle != NULL) {
        PoUnregisterPowerSettingCallback(ctx->DisplayStateHandle);
        ctx->DisplayStateHandle = NULL;
    }
    if (ctx->PollTimer != NULL) {
        WdfTimerStop(ctx->PollTimer, TRUE);
    }
    if (ctx->PollWorkItem != NULL) {
        WdfWorkItemFlush(ctx->PollWorkItem);
    }

    for (uint32_t p = 0; p < APPLE_TYPEC_MAX_PORTS; p++) {
        UnmapIf(&ctx->Ports[p].DpXbar,  &ctx->Ports[p].DpXbarLen);
        UnmapIf(&ctx->Ports[p].Core,    &ctx->Ports[p].CoreLen);
        UnmapIf(&ctx->Ports[p].Axi2af,  &ctx->Ports[p].Axi2afLen);
        UnmapIf(&ctx->Ports[p].Lioa,    &ctx->Ports[p].LioaLen);
        UnmapIf(&ctx->Ports[p].Usb2Phy, &ctx->Ports[p].Usb2PhyLen);
        UnmapIf(&ctx->Ports[p].Usb2Evt, &ctx->Ports[p].Usb2EvtLen);
        UnmapIf(&ctx->Ports[p].Pipe,    &ctx->Ports[p].PipeLen);
        UnmapIf(&ctx->Ports[p].DrdCfg,  &ctx->Ports[p].DrdCfgLen);
        ctx->Ports[p].Present = FALSE;
    }
    UnmapIf(&ctx->SpmiBase[0], &ctx->SpmiLen[0]);
    UnmapIf(&ctx->SpmiBase[1], &ctx->SpmiLen[1]);
    UnmapIf(&ctx->PmgrNubBase, &ctx->PmgrNubLen);
    UnmapIf(&ctx->PmgrAtcBase, &ctx->PmgrAtcLen);
    if (ctx->HandoffBase != NULL && ctx->HandoffLen != 0) {
        MmUnmapIoSpace(ctx->HandoffBase, ctx->HandoffLen);
        ctx->HandoffBase = NULL;
        ctx->HandoffLen = 0;
    }
    return STATUS_SUCCESS;
}

/* After S4 the SoC was cold-booted: put each port back to what PrepareHardware
 * leaves (README "Hibernation", H1-H6). Soft state only; no MMIO. */
static void ResetPortsAfterColdBootLocked(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx) {
    for (uint32_t p = 0; p < APPLE_TYPEC_MAX_PORTS; p++) {
        PAPPLE_TYPEC_PORT_STATE port = &Ctx->Ports[p];
        if (!port->Present) {
            continue;
        }
        port->HpmAwake              = FALSE;
        port->ActivePhyMode         = APPLE_TYPEC_MODE_OFF;
        port->ActiveFlipped         = FALSE;
        port->PipeState             = APPLE_TYPEC_PIPE_DUMMY;
        port->ReconfigCount         = 0u;
        port->ModeRetryCooldown     = 0u;
        port->LastFailedDesiredMode = APPLE_TYPEC_MODE_AUTO;
        port->ProxyPlugSettleTicks   = 0u;
        port->ProxyUfpSwapAttempts   = 0u;
        port->ProxyUfpSwapCooldown   = 0u;
        port->ProxyUnplugStreakTicks = 0u;
        port->ProxyGaidWaitTicks     = 0u;
        port->ProxyGaidWakeRetries   = 0u;
        port->ProxyGaidAttempted     = FALSE;
        port->ProxyGaidNeedsWake     = FALSE;
        port->ProxyUsb2State         = 0u;
        port->DpAuxOn               = FALSE;
        port->DpXbarRouted          = FALSE;
        port->DpXbarLinkUp          = FALSE;
        port->DpActivePairs         = 0u;
        port->DpLinkRateMbps        = 0u;
        port->DpXbarState           = 0u;
        port->Snapshot.ActivePhyMode = APPLE_TYPEC_MODE_OFF;
    }
}

/* Detect cold SoC power loss via ATCPHY hardware state (covers hybrid sleep as
 * well as S4 hibernate when PowerActionHibernate was not signaled). */
static BOOLEAN DetectHardwareColdResetLocked(PAPPLE_TYPEC_DEVICE_CONTEXT Ctx) {
    for (uint32_t p = 0; p < APPLE_TYPEC_MAX_PORTS; p++) {
        PAPPLE_TYPEC_PORT_STATE port = &Ctx->Ports[p];
        if (!port->Present || port->ActivePhyMode == APPLE_TYPEC_MODE_OFF || port->Core == NULL) {
            continue;
        }
        if ((RegRead32(port->Core, ATCPHY_MISC) & ATCPHY_MISC_RESET_N) == 0u ||
            (RegRead32(port->Core, ATCPHY_POWER_STAT) & ATCPHY_POWER_SLEEP_SMALL) == 0u) {
            return TRUE;
        }
    }
    return FALSE;
}

NTSTATUS AppleTypeCEvtDeviceD0Entry(WDFDEVICE Device, WDF_POWER_DEVICE_STATE PreviousState) {
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = AppleTypeCGetContext(Device);

    WdfWaitLockAcquire(ctx->Lock, NULL);
    ctx->Stopping = FALSE;
    if (PreviousState == WdfPowerDeviceD3 &&
        (ctx->HibernateExit || DetectHardwareColdResetLocked(ctx))) {
        TYPEC_LOG(DPFLTR_INFO_LEVEL, "resume from S4/cold-D3: resetting port state to first-start values\n");
        WdfWaitLockAcquire(ctx->DpLock, NULL);
        ResetPortsAfterColdBootLocked(ctx);
        WdfWaitLockRelease(ctx->DpLock);
    }
    ctx->HibernateExit = FALSE;
    ctx->AuraUsbProxyCtlSupported = QueryAuraUsbProxyCtlCap();
    TYPEC_LOG(DPFLTR_INFO_LEVEL, "D0Entry: AuraUsbProxyCtlSupported=%u\n",
              ctx->AuraUsbProxyCtlSupported ? 1u : 0u);

    for (uint32_t p = 0; p < APPLE_TYPEC_MAX_PORTS; p++) {
        PAPPLE_TYPEC_PORT_STATE port = &ctx->Ports[p];
        if (!port->Present) {
            continue;
        }
        /* Wake guest Ace3 HPM, ensure S0 power state (SSPS 0), and bring up ATCPHY! */
        if (NT_SUCCESS(SpmiWakeup(ctx, port->SpmiBus, port->HpmUsid))) {
            port->HpmAwake = TRUE;
            uint32_t modeCc = 0;
            uint8_t pstate = 0xFF;
            (void)Ace3ReadReg(ctx, port, ACE3_REG_MODE, (uint8_t *)&modeCc, 4);
            if (modeCc != 0x614D4244u /* 'DBMa' */ &&
                NT_SUCCESS(Ace3ReadReg(ctx, port, ACE3_REG_POWER_STATE, &pstate, 1)) && pstate != 0) {
                uint8_t s0 = 0;
                (void)Ace3Exec4cc(ctx, port, "SSPS", &s0, 1, NULL, 0);
            }
            port->ProxyGaidNeedsWake   = FALSE;
            port->ProxyGaidWaitTicks   = 0u;
            port->ProxyGaidWakeRetries = 0u;
        }
        PollOnePortLocked(ctx, port, TRUE);
    }

    WdfWaitLockRelease(ctx->Lock);

    if (ctx->PollTimer != NULL && InterlockedCompareExchange(&ctx->DisplayOff, 0, 0) == 0) {
        WdfTimerStart(ctx->PollTimer, WDF_REL_TIMEOUT_IN_MS(100));
    }
    return STATUS_SUCCESS;
}

NTSTATUS AppleTypeCEvtDeviceD0Exit(WDFDEVICE Device, WDF_POWER_DEVICE_STATE TargetState) {
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = AppleTypeCGetContext(Device);

    ctx->Stopping = TRUE;
    if (ctx->PollTimer != NULL) {
        WdfTimerStop(ctx->PollTimer, TRUE);
    }
    if (ctx->PollWorkItem != NULL) {
        WdfWorkItemFlush(ctx->PollWorkItem);
    }
    /* Fence: a hardware IOCTL already past its Stopping check finishes here (README Q4). */
    WdfWaitLockAcquire(ctx->Lock, NULL);
    WdfWaitLockAcquire(ctx->DpLock, NULL);
    WdfWaitLockRelease(ctx->DpLock);
    WdfWaitLockRelease(ctx->Lock);
    ctx->HibernateExit =
        (TargetState == WdfPowerDeviceD3 &&
         WdfDeviceGetSystemPowerAction(Device) == PowerActionHibernate) ? TRUE : FALSE;
    return STATUS_SUCCESS;
}

BOOLEAN AppleTypeCEvtInterruptIsr(WDFINTERRUPT Interrupt, ULONG MessageID) {
    WDFDEVICE device = WdfInterruptGetDevice(Interrupt);
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = AppleTypeCGetContext(device);
    UNREFERENCED_PARAMETER(MessageID);

    InterlockedIncrement(&ctx->InterruptCount);
    WdfInterruptQueueDpcForIsr(Interrupt);
    return TRUE;
}

VOID AppleTypeCEvtInterruptDpc(WDFINTERRUPT Interrupt, WDFOBJECT AssociatedObject) {
    WDFDEVICE device = WdfInterruptGetDevice(Interrupt);
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx = AppleTypeCGetContext(device);
    UNREFERENCED_PARAMETER(AssociatedObject);

    if (!ctx->Stopping && ctx->PollWorkItem != NULL) {
        WdfWorkItemEnqueue(ctx->PollWorkItem);
    }
}

NTSTATUS AppleTypeCEvtDeviceAdd(WDFDRIVER Driver, PWDFDEVICE_INIT DeviceInit) {
    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_INTERRUPT_CONFIG irqCfg;
    WDF_TIMER_CONFIG timerCfg;
    WDF_WORKITEM_CONFIG workCfg;
    WDF_IO_QUEUE_CONFIG queueCfg;
    UNICODE_STRING ntName;
    UNICODE_STRING dosName;
    WDFDEVICE device;
    PAPPLE_TYPEC_DEVICE_CONTEXT ctx;
    NTSTATUS status;

    UNREFERENCED_PARAMETER(Driver);

    RtlInitUnicodeString(&ntName, APPLE_TYPEC_NT_DEVICE_NAME);
    status = WdfDeviceInitAssignName(DeviceInit, &ntName);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    /* Determine how many SPMI interrupts this hardware ID publishes (AURA6038 = 2, AURA8158 = 1). */
    ULONG wantIrqs = 1u;
    {
        WCHAR hwIdBuf[128];
        ULONG reqLen = 0;
        RtlZeroMemory(hwIdBuf, sizeof(hwIdBuf));
        if (NT_SUCCESS(WdfFdoInitQueryProperty(DeviceInit, DevicePropertyHardwareID,
                                               sizeof(hwIdBuf) - sizeof(WCHAR), hwIdBuf, &reqLen))) {
            ULONG chars = reqLen / sizeof(WCHAR);
            for (ULONG i = 0; i + 8 <= chars; i++) {
                if (hwIdBuf[i + 0] == L'A' && hwIdBuf[i + 1] == L'U' &&
                    hwIdBuf[i + 2] == L'R' && hwIdBuf[i + 3] == L'A' &&
                    hwIdBuf[i + 4] == L'6' && hwIdBuf[i + 5] == L'0' &&
                    hwIdBuf[i + 6] == L'3' && hwIdBuf[i + 7] == L'8') {
                    wantIrqs = 2u;
                    break;
                }
            }
        }
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = AppleTypeCEvtDevicePrepareHardware;
    pnp.EvtDeviceReleaseHardware = AppleTypeCEvtDeviceReleaseHardware;
    pnp.EvtDeviceD0Entry         = AppleTypeCEvtDeviceD0Entry;
    pnp.EvtDeviceD0Exit          = AppleTypeCEvtDeviceD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnp);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, APPLE_TYPEC_DEVICE_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = AppleTypeCGetContext(device);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Device = device;
    ctx->Stopping = TRUE; /* no hardware IOCTLs before the first D0Entry (README Q3) */

    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    status = WdfWaitLockCreate(&attrs, &ctx->Lock);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    status = WdfWaitLockCreate(&attrs, &ctx->DpLock);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_WORKITEM_CONFIG_INIT(&workCfg, AppleTypeCEvtPollWorkItem);
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    status = WdfWorkItemCreate(&workCfg, &attrs, &ctx->PollWorkItem);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_TIMER_CONFIG_INIT_PERIODIC(&timerCfg, AppleTypeCEvtPollTimer, 250);
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    status = WdfTimerCreate(&timerCfg, &attrs, &ctx->PollTimer);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx->InterruptObjCount = 0;
    for (ULONG i = 0; i < wantIrqs && i < ARRAYSIZE(ctx->Interrupts); i++) {
        WDF_INTERRUPT_CONFIG_INIT(&irqCfg, AppleTypeCEvtInterruptIsr, AppleTypeCEvtInterruptDpc);
        status = WdfInterruptCreate(device, &irqCfg, WDF_NO_OBJECT_ATTRIBUTES, &ctx->Interrupts[i]);
        if (NT_SUCCESS(status)) {
            ctx->InterruptObjCount++;
        } else {
            TYPEC_LOG(DPFLTR_WARNING_LEVEL, "WdfInterruptCreate[%lu] failed 0x%08x (continuing polled)\n", i, status);
            ctx->Interrupts[i] = NULL;
        }
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueCfg, WdfIoQueueDispatchParallel);
    queueCfg.EvtIoDeviceControl = AppleTypeCEvtIoDeviceControl;
    /* Not power-managed: AppleUsb4 calls in synchronously from its own D0Exit
     * path, and a held request would hang sleep (README Q1/Q2). */
    queueCfg.PowerManaged = WdfFalse;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfIoQueueCreate(device, &queueCfg, &attrs, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlInitUnicodeString(&dosName, APPLE_TYPEC_DOS_DEVICE_NAME);
    status = WdfDeviceCreateSymbolicLink(device, &dosName);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    return STATUS_SUCCESS;
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, AppleTypeCEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
