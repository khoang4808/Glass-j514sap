/* SPDX-License-Identifier: MIT */
#pragma once

#include <ntddk.h>
#include <wdf.h>
#include <stdint.h>

#include "AppleTypeCCore.h"
#include "AppleTypeCIoctl.h"

#define APPLE_TYPEC_TAG 'CTpA'

typedef struct _APPLE_TYPEC_PORT_STATE {
    BOOLEAN         Present;
    BOOLEAN         ProxyUsb4Only; /* Aura owns USB2PHY/DWC3/PIPE; driver touches ACIOPHY core + HPM only */
    uint32_t        PortIndex;
    uint8_t         SpmiBus;      /* 0 = nub-spmi-a0, 1 = nub-spmi-a1 (J516c Port 2) */
    uint8_t         HpmUsid;
    BOOLEAN         HpmAwake;

    PHYSICAL_ADDRESS  CorePa;
    volatile uint8_t *Core;       /* 0x403000000 + p*0x8000000 (0x4c000/0x58000) */
    ULONG             CoreLen;
    volatile uint8_t *DpXbar;     /* Separate 0x4000 map at CorePa + DpXbarOffset when CoreLen < 0x4d000 */
    ULONG             DpXbarLen;
    volatile uint8_t *Axi2af;     /* 0x400000000 + p*0x8000000 (0x8000) */
    ULONG             Axi2afLen;
    volatile uint8_t *Lioa;       /* 0x400020000 + p*0x8000000 (0x4000) */
    ULONG             LioaLen;
    volatile uint8_t *Usb2Phy;    /* 0x402A90000 + p*0x8000000 (0x4000) */
    ULONG             Usb2PhyLen;
    volatile uint8_t *Usb2Evt;    /* 0x402800000 + p*0x8000000 (0x4000) */
    ULONG             Usb2EvtLen;
    volatile uint8_t *Pipe;       /* 0x402A84000 + p*0x8000000 (0x4000) */
    ULONG             PipeLen;
    volatile uint8_t *DrdCfg;     /* 0x402200000 + p*0x8000000 (0x4000) */
    ULONG             DrdCfgLen;

    uint32_t        OverrideMode; /* APPLE_TYPEC_MODE_AUTO..USB4 */
    BOOLEAN         ForceFlip;
    BOOLEAN         ForcedFlipped;

    uint32_t        ActivePhyMode;
    BOOLEAN         ActiveFlipped;
    uint32_t        PipeState;
    uint32_t        LastAceStatus;
    uint32_t        LastAceDataStatus;
    uint32_t        ReconfigCount;
    uint32_t        LastError;
    uint32_t        ModeRetryCooldown;
    uint32_t        LastFailedDesiredMode;

    /* Proxy-port USB2 UFP role enforcement (Aura owns DWC3 device gadget) */
    uint32_t        ProxyPlugSettleTicks;
    uint32_t        ProxyUfpSwapAttempts;
    uint32_t        ProxyUfpSwapCooldown;
    uint32_t        ProxyUnplugStreakTicks;
    uint32_t        ProxyGaidWaitTicks;
    uint32_t        ProxyGaidWakeRetries;
    BOOLEAN         ProxyGaidAttempted;
    BOOLEAN         ProxyGaidNeedsWake;
    uint8_t         ProxyUsb2State;

    /* DisplayPort Alt Mode state */
    BOOLEAN         DpAuxOn;
    BOOLEAN         DpXbarRouted;
    BOOLEAN         DpXbarLinkUp;
    uint8_t         DpActivePairs;
    uint32_t        DpLinkRateMbps;
    uint32_t        DpXbarState;
    uint32_t        DpRegPclkStatus;
    uint32_t        DpRegAuxPwr;
    uint32_t        DpRegAuxCtrl;

    APPLE_TYPEC_PORT_STATUS Snapshot;
} APPLE_TYPEC_PORT_STATE, *PAPPLE_TYPEC_PORT_STATE;

typedef enum _APPLE_TYPEC_DPXBAR_KIND {
    AppleTypeCDpXbarNone  = 0,
    AppleTypeCDpXbarT6030 = 1, /* T602X compact register map + T6030 flow (T6030, T6031/T6034, T8132) */
    AppleTypeCDpXbarT8142 = 2, /* T8142/T6050 display crossbar register map */
} APPLE_TYPEC_DPXBAR_KIND;

typedef struct _APPLE_TYPEC_SOC_PROFILE {
    uint32_t    ChipId;
    const char *Name;
    /* SPMI controller register layout */
    uint32_t    SpmiStatusOff;
    uint32_t    SpmiCmdOff;
    uint32_t    SpmiReplyOff;
    uint32_t    SpmiRxEmptyMask;
    uint32_t    SpmiTxEmptyMask;
    uint8_t     SpmiBusCount;        /* 1 = nub-spmi-a0, 2 = nub-spmi-a0 + a1 */
    /* PIPEHANDLER mux register layout & quirks */
    uint32_t    PipeMuxClkMask;
    uint32_t    PipeMuxClkShift;
    uint32_t    PipeMuxDataMask;
    uint32_t    PipeMuxReadbackMask;
    uint32_t    PipeMuxUsb3Expected;
    uint32_t    PipeMuxUsb4Expected;
    BOOLEAN     ClearBootHold;
    BOOLEAN     ParkPipeUnlocked;
    BOOLEAN     WakeAndRcalAllModes;
    BOOLEAN     HasLioaAperture;     /* TRUE: 7 mem/port, FALSE: 6 mem/port */
    uint32_t    Usb2HostVbusForce;   /* USB2PHY_SIG bits 0-3 to force in host mode */
    BOOLEAN     PowerOffUsb2WhenIdle; /* TRUE: isolate/reset USB2PHY on OFF and cycle on attach */
    /* DisplayPort Alt Mode PHY + crossbar configuration */
    BOOLEAN                 SupportsDpAltMode;
    APPLE_TYPEC_DPXBAR_KIND DpXbarKind;
    uint32_t                DpXbarOffset;
    uint8_t                 DpXbarState[APPLE_TYPEC_MAX_PORTS];
    /* Per-port Ace3 HPM SPMI bus and USID mapping */
    uint8_t     HpmBus[APPLE_TYPEC_MAX_PORTS];
    uint8_t     HpmUsid[APPLE_TYPEC_MAX_PORTS];
} APPLE_TYPEC_SOC_PROFILE, *PAPPLE_TYPEC_SOC_PROFILE;

typedef struct _APPLE_TYPEC_DEVICE_CONTEXT {
    WDFDEVICE       Device;
    WDFINTERRUPT    Interrupts[2];
    ULONG           InterruptObjCount;
    WDFWAITLOCK     Lock;
    WDFWAITLOCK     DpLock;
    WDFTIMER        PollTimer;
    WDFWORKITEM     PollWorkItem;
    BOOLEAN         Stopping;
    PVOID           DisplayStateHandle;
    volatile LONG   DisplayOff;
    BOOLEAN         HibernateExit; /* last D0Exit was for S4: hardware is cold on the next D0Entry */

    /* Shared MMIO windows from ACPI (\_SB.TYPC) */
    volatile uint8_t *SpmiBase[2];   /* [0]=nub-spmi-a0, [1]=nub-spmi-a1 (dual-bus SoCs) */
    ULONG             SpmiLen[2];
    volatile uint8_t *PmgrNubBase;
    ULONG             PmgrNubLen;
    volatile uint8_t *PmgrAtcBase;
    ULONG             PmgrAtcLen;
    uint8_t          *HandoffBase;   /* 0x10000 reserved memory ('AUCT') */
    ULONG             HandoffLen;

    BOOLEAN         HandoffValid;
    BOOLEAN         AuraUsbProxyCtlSupported;
    APPLE_TYPEC_SOC_PROFILE        RuntimeProfile;
    const APPLE_TYPEC_SOC_PROFILE *Profile;
    uint32_t        ChipId;
    uint32_t        BoardId;
    uint32_t        GuestPortMask;
    uint32_t        ProxyUsb4PortMask;
    uint32_t        HandoffSections;

    APPLE_TYPEC_PORT_STATE Ports[APPLE_TYPEC_MAX_PORTS];

    volatile LONG   InterruptCount;
    uint32_t        PollTicks;
} APPLE_TYPEC_DEVICE_CONTEXT, *PAPPLE_TYPEC_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(APPLE_TYPEC_DEVICE_CONTEXT,
                                    AppleTypeCGetContext);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD AppleTypeCEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE AppleTypeCEvtDevicePrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE AppleTypeCEvtDeviceReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY AppleTypeCEvtDeviceD0Entry;
EVT_WDF_DEVICE_D0_EXIT AppleTypeCEvtDeviceD0Exit;
EVT_WDF_INTERRUPT_ISR AppleTypeCEvtInterruptIsr;
EVT_WDF_INTERRUPT_DPC AppleTypeCEvtInterruptDpc;
EVT_WDF_TIMER AppleTypeCEvtPollTimer;
EVT_WDF_WORKITEM AppleTypeCEvtPollWorkItem;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL AppleTypeCEvtIoDeviceControl;
