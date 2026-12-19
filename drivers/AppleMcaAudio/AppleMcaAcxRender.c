/* SPDX-License-Identifier: MIT */
/*
 * AppleMcaAudio ACX layer, render half: one RENDER circuit for the six
 * internal speakers.  One host pin, one bridge pin, one format.
 *
 * Split from AppleMcaAcx.c on purpose.  That file opens with "NOTHING HERE CAN
 * RENDER" and leaves EvtAcxStreamSetRenderPacket NULL so a mistaken render
 * request fails instead of being serviced; that statement is worth keeping
 * true, and it stays true by this being a different translation unit rather
 * than by a comment asking the reader to be careful.
 *
 * ==========================================================================
 * THE ENDPOINT IS STEREO.  THE LINK CARRIES SIX CHANNELS.
 * ==========================================================================
 * Windows has no notion of "left woofer 1".  The six amplifiers are two
 * woofers and one tweeter per side, and mapping two host channels onto them is
 * the driver's job, not the audio engine's.  The mapping itself lives in
 * ntasi_mca_render_map_stereo_to_amps(), where it is host-tested against the
 * amplifier order the live ADT pins.
 *
 * ==========================================================================
 * ONE RATE, AND WHY IT IS NOT A LIMITATION TO BE FIXED
 * ==========================================================================
 * The I/V sense capture shares this link's bit clock, and the thermal model's
 * block size (4096 frames) is tied to the sample rate.  A render endpoint that
 * could negotiate 44100 would silently change the model's time base, so the
 * format list has exactly one entry and the stream-create callback refuses
 * anything else rather than substituting.
 *
 * ==========================================================================
 * PUBLISHING THIS ENDPOINT DOES NOT MAKE THE MACHINE AUDIBLE
 * ==========================================================================
 * The circuit is only created when the ACPI _DSD and registry opt-ins are both
 * present, and even then NTASI_SPKSAFE_OUTPUT_AUTHORISED is compiled in as 0,
 * which pins every amplifier at about -100 dB inside the supervisor.  An
 * endpoint that appears in Sound Settings and plays inaudibly is the correct
 * state for this build: it is measurable, and SPEAKER_SAFETY.md section 7 says
 * what has to be true before it should be anything else.
 */

#include "AppleMcaAudio.h"
#include "AppleMcaSpeakerSafety.h"

#include <initguid.h>

#include "AppleMcaKsCompat.h"

#include <ks.h>
#include <mmreg.h>
#include <ksmedia.h>

/* {2f6c9d18-47ab-4e05-9c73-8a1d2b5e6f40} -- AppleMcaAudio render circuit */
DEFINE_GUID(GUID_APPLE_MCA_SPEAKER_COMPONENT, 0x2f6c9d18, 0x47ab, 0x4e05, 0x9c, 0x73,
            0x8a, 0x1d, 0x2b, 0x5e, 0x6f, 0x40);
/* {07dcfabf-8715-4a6f-9ccf-27637948af19} -- AppleMcaAudio headphone circuit */
DEFINE_GUID(GUID_APPLE_MCA_HEADPHONE_COMPONENT, 0x07dcfabf, 0x8715, 0x4a6f, 0x9c, 0xcf,
            0x27, 0x63, 0x79, 0x48, 0xaf, 0x19);

#define NTASI_MCA_RPIN_HOST_RENDER 0u
#define NTASI_MCA_RPIN_BRIDGE      1u
#define NTASI_MCA_RPIN_COUNT       2u

#define NTASI_MCA_MAX_RT_PACKETS 64u

typedef struct _NTASI_MCA_RENDER_STREAM_CONTEXT {
    PNTASI_MCA_ADAPTER Adapter;
    ACXSTREAM          Stream;
    PACX_RTPACKET      Packets;
    PUCHAR             PacketBuffers[NTASI_MCA_MAX_RT_PACKETS];
    PMDL               PacketMdls[NTASI_MCA_MAX_RT_PACKETS];
    ULONG              PacketOffsets[NTASI_MCA_MAX_RT_PACKETS];
    ULONG              PacketCount;
    ULONG              PacketSize;
    /*
     * Byte cursor into Buffer for the next frame the hardware will consume.
     * The client writes ahead of it and reports how far with
     * EvtAcxStreamSetRenderPacket; the difference between the two is the only
     * thing that distinguishes "the client is keeping up" from "the client has
     * stopped", and an underrun is decided on exactly that.
     */
    ULONG              ReadOffset;

    /*
     * ACX packet indices are MONOTONIC and 0-based, not modulo the packet
     * count.  EvtAcxStreamSetRenderPacket's documentation is explicit: "The
     * driver should continue to increase the CurrentRenderPacket as packets
     * are rendered instead of changing its CurrentRenderPacket to match this
     * value", and EvtAcxStreamGetCurrentPacket wants that same counter back.
     * The OS derives both the buffer offset and the stream position from the
     * index, so reducing it modulo the packet count reports a stream that
     * restarts every few milliseconds.
     */
    ULONG              CurrentPacket;   /* the packet being rendered now */
    ULONGLONG          ReadyMask;       /* bit 0 is CurrentPacket */

    /*
     * End of stream.  The OS may set it once; a second call after it must be
     * refused with STATUS_INVALID_DEVICE_STATE.  EosLength is the valid byte
     * count within EosPacket -- everything after it in that packet is not part
     * of the stream and is not played.
     */
    BOOLEAN            EosSeen;
    BOOLEAN            PacketMode;      /* latched on first accepted release */
    BOOLEAN            IsHeadphone;
    ULONG              EosPacket;
    ULONG              EosLength;

    ULONGLONG          FramesRendered;
    ULONGLONG          LastPacketQpc;
    ULONG              SampleRate;
    BOOLEAN            Running;
} NTASI_MCA_RENDER_STREAM_CONTEXT, *PNTASI_MCA_RENDER_STREAM_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(NTASI_MCA_RENDER_STREAM_CONTEXT,
                                   AppleMcaGetRenderStreamContext)

#define NTASI_MCA_RENDER_FRAME_BYTES                                                     \
    (NTASI_MCA_RENDER_ENDPOINT_CHANNELS * (NTASI_MCA_RENDER_ENDPOINT_CONTAINER / 8u))

/* --------------------------------------------------------- the format -- */

static VOID AppleMcaFillRenderFormat(PKSDATAFORMAT_WAVEFORMATEXTENSIBLE Format)
{
    const WORD block_align = (WORD)NTASI_MCA_RENDER_FRAME_BYTES;

    RtlZeroMemory(Format, sizeof(*Format));

    Format->DataFormat.FormatSize = sizeof(KSDATAFORMAT_WAVEFORMATEXTENSIBLE);
    Format->DataFormat.SampleSize = block_align;
    Format->DataFormat.MajorFormat = KSDATAFORMAT_TYPE_AUDIO;
    Format->DataFormat.SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
    Format->DataFormat.Specifier = KSDATAFORMAT_SPECIFIER_WAVEFORMATEX;

    Format->WaveFormatExt.Format.wFormatTag = WAVE_FORMAT_EXTENSIBLE;
    Format->WaveFormatExt.Format.nChannels =
        (WORD)NTASI_MCA_RENDER_ENDPOINT_CHANNELS;
    Format->WaveFormatExt.Format.nSamplesPerSec = NTASI_MCA_RENDER_ENDPOINT_RATE;
    Format->WaveFormatExt.Format.wBitsPerSample =
        (WORD)NTASI_MCA_RENDER_ENDPOINT_CONTAINER;
    Format->WaveFormatExt.Format.nBlockAlign = block_align;
    Format->WaveFormatExt.Format.nAvgBytesPerSec =
        NTASI_MCA_RENDER_ENDPOINT_RATE * block_align;
    Format->WaveFormatExt.Format.cbSize =
        sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX);

    /*
     * 24 valid bits in a 32-bit container, matching the link's TX sample
     * width, so nothing on the way down has to requantise.  Declaring 32 would
     * be a lie the DMA adapter's TX_LSB_PAD would quietly correct by dropping
     * the low byte.
     */
    Format->WaveFormatExt.Samples.wValidBitsPerSample =
        (WORD)NTASI_MCA_RENDER_ENDPOINT_VALID;
    Format->WaveFormatExt.dwChannelMask = SPEAKER_FRONT_LEFT | SPEAKER_FRONT_RIGHT;
    Format->WaveFormatExt.SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
}

static NTSTATUS AppleMcaCreateRenderFormatList(WDFDEVICE Device,
                                               ACXDATAFORMATLIST *OutList)
{
    KSDATAFORMAT_WAVEFORMATEXTENSIBLE format;
    ACX_DATAFORMAT_CONFIG formatConfig;
    ACX_DATAFORMAT_LIST_CONFIG listConfig;
    WDF_OBJECT_ATTRIBUTES attributes;
    ACXDATAFORMAT dataFormat = NULL;
    ACXDATAFORMATLIST list = NULL;
    NTSTATUS status;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = Device;
    ACX_DATAFORMAT_LIST_CONFIG_INIT(&listConfig);
    status = AcxDataFormatListCreate(Device, &attributes, &listConfig, &list);
    if (!NT_SUCCESS(status))
        return status;

    AppleMcaFillRenderFormat(&format);

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = list;
    ACX_DATAFORMAT_CONFIG_INIT_KS(&formatConfig, &format);
    status = AcxDataFormatCreate(Device, &attributes, &formatConfig, &dataFormat);
    if (!NT_SUCCESS(status))
        return status;

    status = AcxDataFormatListAddDataFormat(list, dataFormat);
    if (!NT_SUCCESS(status))
        return status;

    status = AcxDataFormatListAssignDefaultDataFormat(list, dataFormat);
    if (!NT_SUCCESS(status))
        return status;

    *OutList = list;
    return STATUS_SUCCESS;
}

/* -------------------------------------------------------- packet fetch -- */

/*
 * Take up to `Frames` stereo frames out of the client's packets, from the
 * render refill, with CaptureLock held.  Returns how many were available.
 *
 * The cursor is bytes, not packets, because ACX packet sizes and DMA periods
 * are unrelated: the OS picks one and the ring geometry fixes the other.
 *
 * A frame is only handed over if the client has said the packet holding it is
 * ready.  Reading ahead of that would play whatever the client had not
 * finished writing, which on a speaker is worse than the silence an underrun
 * produces.
 */
ULONG AppleMcaAcxRenderFetchLocked(PNTASI_MCA_ADAPTER Adapter, BOOLEAN Headphones,
                                   int32_t *Out, ULONG Frames)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = (PNTASI_MCA_RENDER_STREAM_CONTEXT)(
        Headphones ? Adapter->AcxHeadphoneStreamContext
                   : Adapter->AcxRenderStreamContext);
    PUCHAR out = (PUCHAR)Out;
    ULONG remaining;
    ULONG real_frames = 0;

    if (ctx == NULL || !ctx->Running || ctx->PacketSize == 0u ||
        ctx->PacketCount == 0u ||
        ctx->PacketCount > NTASI_MCA_MAX_RT_PACKETS ||
        ctx->PacketBuffers[0] == NULL) {
        return 0;
    }

    remaining = Frames * NTASI_MCA_RENDER_FRAME_BYTES;

    /*
     * Every chunk below is a whole number of frames, and that is an invariant
     * rather than a coincidence: ReadOffset starts at 0, PacketSize is
     * validated as a multiple of the frame size when the packets are
     * allocated, and `remaining` starts as one.
     *
     * The hardware packet clock (ReadOffset, CurrentPacket, FramesRendered,
     * and AcxRtStreamNotifyPacketComplete) MUST keep advancing on every DMA
     * period even during client underruns or after EOS.  Stopping the packet
     * clock on an underrun deadlocks ACX/audiosrv, which waits for the next
     * NotifyPacketComplete before submitting another SetRenderPacket.
     */
    while (remaining != 0u) {
        ULONG packet_index = ctx->ReadOffset / ctx->PacketSize;
        ULONG in_packet = ctx->ReadOffset % ctx->PacketSize;
        ULONG available = ctx->PacketSize - in_packet;
        ULONG chunk = (remaining < available) ? remaining : available;
        BOOLEAN have_client_data = FALSE;
        ULONG copy_bytes = 0u;
        PUCHAR pkt_base;

        if (packet_index >= ctx->PacketCount) {
            ctx->ReadOffset = 0;
            packet_index = 0;
            in_packet = 0;
            available = ctx->PacketSize;
            chunk = (remaining < available) ? remaining : available;
        }
        if (ctx->PacketBuffers[packet_index] == NULL) {
            ctx->ReadOffset = 0;
            break;
        }

        /*
         * If the OS is driving packet handshakes via EvtAcxStreamSetRenderPacket
         * (PacketMode == TRUE), only read packets it has released within
         * the active ring window.  In standard WaveRT notification mode
         * (BUFFER_WITH_NOTIFICATION), audiosrv writes directly into the mapped
         * circular packet buffers on each NotifyPacketComplete without calling
         * SetRenderPacket; zero consumed bytes after copy so a stalled client
         * cannot replay stale audio.
         */
        if (!ctx->PacketMode || (ctx->ReadyMask & 1ULL) != 0ULL) {
            have_client_data = TRUE;
        }

        if (have_client_data) {
            copy_bytes = chunk;

            if (ctx->EosSeen) {
                ULONG past_eos = ctx->CurrentPacket - ctx->EosPacket;

                if (ctx->CurrentPacket == ctx->EosPacket) {
                    if (in_packet >= ctx->EosLength) {
                        copy_bytes = 0u;
                    } else if (in_packet + copy_bytes > ctx->EosLength) {
                        copy_bytes = ctx->EosLength - in_packet;
                        copy_bytes -= copy_bytes % NTASI_MCA_RENDER_FRAME_BYTES;
                    }
                } else if (past_eos < 0x80000000u) {
                    copy_bytes = 0u;
                }
            }
        }

        pkt_base = ctx->PacketBuffers[packet_index] + ctx->PacketOffsets[packet_index];
        if (copy_bytes > 0u) {
            RtlCopyMemory(out, pkt_base + in_packet, copy_bytes);
            if (!ctx->PacketMode) {
                RtlZeroMemory(pkt_base + in_packet, copy_bytes);
            }
            real_frames += copy_bytes / NTASI_MCA_RENDER_FRAME_BYTES;
        }
        if (copy_bytes < chunk) {
            RtlZeroMemory(out + copy_bytes, chunk - copy_bytes);
        }
        out += chunk;
        remaining -= chunk;
        ctx->ReadOffset += chunk;
        ctx->FramesRendered += chunk / NTASI_MCA_RENDER_FRAME_BYTES;

        if (chunk == available) {
            LARGE_INTEGER qpc = KeQueryPerformanceCounter(NULL);
            ULONG completed = ctx->CurrentPacket;

            ctx->LastPacketQpc = (ULONGLONG)qpc.QuadPart;
            ctx->ReadyMask >>= 1;
            ctx->CurrentPacket++;
            if (ctx->ReadOffset >= ctx->PacketSize * ctx->PacketCount) {
                ctx->ReadOffset = 0;
            }
            /* The 0-based index of the packet that just finished, which is the
             * one before the new current packet.  Defer the notification until
             * CaptureLock is released so audiosrv does not spin on CaptureLock
             * while the FIR crossover finishes. */
            if (Adapter->PendingNotifyCount < NTASI_MCA_MAX_PENDING_NOTIFIES) {
                NTASI_MCA_PACKET_NOTIFY *pn =
                    &Adapter->PendingNotifies[Adapter->PendingNotifyCount++];
                WdfObjectReference(ctx->Stream);
                pn->Stream = ctx->Stream;
                pn->Packet = completed;
                pn->Qpc = ctx->LastPacketQpc;
            } else {
                (VOID)AcxRtStreamNotifyPacketComplete(ctx->Stream, completed,
                                                      ctx->LastPacketQpc);
            }
        }
    }

    /*
     * When any real client frames were copied, Out is already completely
     * populated (real audio + zeroed gaps), so return Frames to avoid
     * AppleMcaRenderFillPeriodLocked overwriting the tail of Out.  Return 0
     * only when the entire period had no client data so RenderUnderruns counts
     * empty periods accurately.
     */
    return (real_frames > 0u) ? Frames : 0u;
}

/* ----------------------------------------------------- stream callbacks - */

static NTSTATUS AppleMcaEvtRenderStreamPrepareHardware(ACXSTREAM Stream)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);

    if (ctx == NULL || ctx->Adapter == NULL)
        return STATUS_INVALID_DEVICE_STATE;
    /* Deliberately empty, like the capture circuit's: the cluster, the DART
     * domain and the amplifiers are brought up in the device's
     * PrepareHardware, and an ACX stream transition must not re-run hardware
     * bring-up. */
    return STATUS_SUCCESS;
}

static NTSTATUS AppleMcaEvtRenderStreamReleaseHardware(ACXSTREAM Stream)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);

    if (ctx == NULL || ctx->Adapter == NULL)
        return STATUS_SUCCESS;

    if (ctx->IsHeadphone) {
        AppleMcaHeadphoneStop(ctx->Adapter);
    } else {
        AppleMcaRenderStop(ctx->Adapter);
    }
    WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
    ctx->ReadOffset = 0;
    ctx->CurrentPacket = 0;
    ctx->FramesRendered = 0;
    ctx->ReadyMask = 0;
    ctx->PacketMode = FALSE;
    ctx->EosSeen = FALSE;
    ctx->EosPacket = 0;
    ctx->EosLength = 0;
    WdfSpinLockRelease(ctx->Adapter->CaptureLock);
    return STATUS_SUCCESS;
}

/* Caller holds CaptureLock. Publish demand against amplifier activation. */
static VOID AppleMcaSetRenderDemandLocked(PNTASI_MCA_ADAPTER Adapter,
                                          BOOLEAN Headphones, BOOLEAN Running)
{
    WdfSpinLockAcquire(Adapter->HwLock);
    if (Headphones) {
        Adapter->AcxHeadphoneStreamRunning = Running;
    } else {
        Adapter->AcxRenderStreamRunning = Running;
    }
    WdfSpinLockRelease(Adapter->HwLock);
}

static NTSTATUS AppleMcaEvtRenderStreamRun(ACXSTREAM Stream)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);
    NTSTATUS status;

    if (ctx == NULL || ctx->Adapter == NULL)
        return STATUS_INVALID_DEVICE_STATE;

    /*
     * Mark speaker streams live BEFORE hardware starts so pre-roll is consumed
     * immediately.  For headphones, cluster-2 clock and ADMAC start before
     * CS42L84 PLL lock + unmute, so hold ctx->Running FALSE until Start succeeds
     * to avoid draining pre-roll into a muted DAC.
     */
    WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
    ctx->Running = !ctx->IsHeadphone;
    AppleMcaSetRenderDemandLocked(ctx->Adapter, ctx->IsHeadphone, TRUE);
    WdfSpinLockRelease(ctx->Adapter->CaptureLock);

    status = ctx->IsHeadphone
                 ? AppleMcaHeadphoneStart(ctx->Adapter, ctx->SampleRate)
                 : AppleMcaRenderStart(ctx->Adapter, ctx->SampleRate);
    WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
    if (NT_SUCCESS(status)) {
        ctx->Running = TRUE;
    } else {
        ctx->Running = FALSE;
        AppleMcaSetRenderDemandLocked(ctx->Adapter, ctx->IsHeadphone, FALSE);
    }
    WdfSpinLockRelease(ctx->Adapter->CaptureLock);
    return status;
}

static NTSTATUS AppleMcaEvtRenderStreamPause(ACXSTREAM Stream)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);
    ULONG index;

    if (ctx == NULL || ctx->Adapter == NULL)
        return STATUS_INVALID_DEVICE_STATE;

    WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
    ctx->Running = FALSE;
    AppleMcaSetRenderDemandLocked(ctx->Adapter, ctx->IsHeadphone, FALSE);
    if (!ctx->PacketMode && ctx->PacketSize != 0u) {
        for (index = 0; index < ctx->PacketCount && index < NTASI_MCA_MAX_RT_PACKETS;
             index++) {
            if (ctx->PacketBuffers[index] != NULL) {
                RtlZeroMemory(ctx->PacketBuffers[index] + ctx->PacketOffsets[index],
                              ctx->PacketSize);
            }
        }
    }
    WdfSpinLockRelease(ctx->Adapter->CaptureLock);

    if (ctx->IsHeadphone) {
        AppleMcaHeadphoneStop(ctx->Adapter);
    } else {
        AppleMcaRenderStop(ctx->Adapter);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS AppleMcaEvtRenderStreamGetHwLatency(ACXSTREAM Stream, ULONG *FifoSize,
                                                    ULONG *Delay)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);

    /*
     * ADMAC's per-channel FIFO threshold in bytes.  Speakers report Delay = 0
     * because reporting the full speaker ring depth causes
     * AUDCLNT_E_BUFFER_SIZE_ERROR (0x88890016).  The shorter headphone queue
     * reports its polling + DMA queue latency.
     */
    *FifoSize = 0x18u * (NTASI_MCA_RENDER_ENDPOINT_CONTAINER / 8u);
    *Delay = 0u;
    if (ctx != NULL && ctx->IsHeadphone) {
        *Delay = (NTASI_MCA_CAPTURE_TIMER_MS +
                  (NTASI_MCA_HEADPHONE_PERIOD_FRAMES * NTASI_MCA_DMA_MAX_QUEUED * 1000u) /
                      NTASI_MCA_RENDER_ENDPOINT_RATE) * 10000u;
    }
    return STATUS_SUCCESS;
}

static VOID AppleMcaFreeRenderPacketArray(PNTASI_MCA_RENDER_STREAM_CONTEXT Context)
{
    ULONG index;

    if (Context->Packets != NULL) {
        ExFreePoolWithTag(Context->Packets, NTASI_MCA_POOL_TAG);
        Context->Packets = NULL;
    }
    for (index = 0; index < NTASI_MCA_MAX_RT_PACKETS; index++) {
        if (Context->PacketMdls[index] != NULL) {
            IoFreeMdl(Context->PacketMdls[index]);
            Context->PacketMdls[index] = NULL;
        }
        if (Context->PacketBuffers[index] != NULL) {
            ExFreePoolWithTag(Context->PacketBuffers[index], NTASI_MCA_POOL_TAG);
            Context->PacketBuffers[index] = NULL;
        }
        Context->PacketOffsets[index] = 0;
    }
    Context->PacketCount = 0;
    Context->PacketSize = 0;
    Context->ReadOffset = 0;
    Context->CurrentPacket = 0;
    Context->FramesRendered = 0;
    Context->ReadyMask = 0;
    Context->PacketMode = FALSE;
    Context->EosSeen = FALSE;
    Context->EosPacket = 0;
    Context->EosLength = 0;
}

static NTSTATUS AppleMcaEvtRenderStreamAllocateRtPackets(ACXSTREAM Stream,
                                                         ULONG PacketCount,
                                                         ULONG PacketSize,
                                                         PACX_RTPACKET *Packets)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);
    PACX_RTPACKET packets = NULL;
    PUCHAR buffers[NTASI_MCA_MAX_RT_PACKETS];
    PMDL mdls[NTASI_MCA_MAX_RT_PACKETS];
    ULONG offsets[NTASI_MCA_MAX_RT_PACKETS];
    ULONG packetAllocBytes;
    ULONG firstPacketOffset;
    NTSTATUS status;
    ULONG index;

    if (ctx == NULL || ctx->Adapter == NULL)
        return STATUS_INVALID_DEVICE_STATE;
    if (Packets == NULL || PacketCount == 0u || PacketSize == 0u)
        return STATUS_INVALID_PARAMETER;
    /* A packet that is not a whole number of frames would put a sample across
     * a packet boundary, which the read cursor cannot express. */
    if ((PacketSize % NTASI_MCA_RENDER_FRAME_BYTES) != 0u)
        return STATUS_INVALID_PARAMETER;
    if (PacketCount > NTASI_MCA_MAX_RT_PACKETS || PacketSize > (1u << 20))
        return STATUS_INVALID_PARAMETER;

    if (ctx->Packets != NULL || ctx->Running)
        return STATUS_INVALID_DEVICE_STATE;
    *Packets = NULL;

    RtlZeroMemory(buffers, sizeof(buffers));
    RtlZeroMemory(mdls, sizeof(mdls));
    RtlZeroMemory(offsets, sizeof(offsets));

    /*
     * Follow Microsoft's ACX RT-packet allocation layout: each packet gets a
     * page-aligned NonPagedPool allocation rounded up to PAGE_SIZE with an MDL
     * built via MmBuildMdlForNonPagedPool.  Packet 0 is placed at
     * (packetAllocBytes - PacketSize) so packet 0 ends on a page boundary and
     * packet 1 starts at offset 0 of the next page.
     */
    packetAllocBytes = ((PacketSize + PAGE_SIZE - 1u) / PAGE_SIZE) * PAGE_SIZE;
    firstPacketOffset = packetAllocBytes - PacketSize;

    packets = (PACX_RTPACKET)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                             sizeof(ACX_RTPACKET) * PacketCount,
                                             NTASI_MCA_POOL_TAG);
    if (packets == NULL) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto fail;
    }

    for (index = 0; index < PacketCount; index++) {
        PUCHAR buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, packetAllocBytes,
                                             NTASI_MCA_POOL_TAG);
        PMDL mdl;

        if (buf == NULL) {
            status = STATUS_INSUFFICIENT_RESOURCES;
            goto fail;
        }
        buffers[index] = buf;

        mdl = IoAllocateMdl(buf, packetAllocBytes, FALSE, FALSE, NULL);
        if (mdl == NULL) {
            status = STATUS_INSUFFICIENT_RESOURCES;
            goto fail;
        }
        MmBuildMdlForNonPagedPool(mdl);
        mdls[index] = mdl;

        offsets[index] = (index == 0u) ? firstPacketOffset : 0u;

        ACX_RTPACKET_INIT(&packets[index]);
        WDF_MEMORY_DESCRIPTOR_INIT_MDL(&packets[index].RtPacketBuffer, mdl,
                                       packetAllocBytes);
        packets[index].RtPacketOffset = offsets[index];
        packets[index].RtPacketSize = PacketSize;
    }

    WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
    ctx->Packets = packets;
    for (index = 0; index < PacketCount; index++) {
        ctx->PacketBuffers[index] = buffers[index];
        ctx->PacketMdls[index] = mdls[index];
        ctx->PacketOffsets[index] = offsets[index];
    }
    ctx->PacketCount = PacketCount;
    ctx->PacketSize = PacketSize;
    ctx->PacketMode = FALSE;
    ctx->ReadOffset = 0;
    ctx->CurrentPacket = 0;
    ctx->FramesRendered = 0;
    ctx->ReadyMask = 0;
    ctx->EosSeen = FALSE;
    ctx->EosPacket = 0;
    ctx->EosLength = 0;
    ctx->LastPacketQpc = 0;
    WdfSpinLockRelease(ctx->Adapter->CaptureLock);

    *Packets = packets;
    return STATUS_SUCCESS;

fail:
    for (index = 0; index < PacketCount; index++) {
        if (mdls[index] != NULL)
            IoFreeMdl(mdls[index]);
        if (buffers[index] != NULL)
            ExFreePoolWithTag(buffers[index], NTASI_MCA_POOL_TAG);
    }
    if (packets != NULL)
        ExFreePoolWithTag(packets, NTASI_MCA_POOL_TAG);
    return status;
}

static VOID AppleMcaEvtRenderStreamFreeRtPackets(ACXSTREAM Stream,
                                                 PACX_RTPACKET Packets,
                                                 ULONG PacketCount)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);

    UNREFERENCED_PARAMETER(Packets);
    UNREFERENCED_PARAMETER(PacketCount);

    if (ctx == NULL)
        return;

    if (ctx->Adapter != NULL) {
        WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
        ctx->Running = FALSE;
        WdfSpinLockRelease(ctx->Adapter->CaptureLock);
    }
    AppleMcaFreeRenderPacketArray(ctx);
}

/*
 * This is the one translation unit that can see both spellings of the
 * end-of-stream flag: ks.h's, and the copy AppleMcaRenderCore carries because
 * it has no WDK.  File scope, not function scope -- a C_ASSERT inside a
 * function is a local typedef, which /W4 /WX rejects as unused.
 */
C_ASSERT(NTASI_MCA_RENDER_PACKET_FLAG_EOS ==
         KSSTREAM_HEADER_OPTIONSF_ENDOFSTREAM);

/*
 * The OS has released packet `Packet` -- it has finished writing it and the
 * driver may render it.  This is the whole of the flow control on the render
 * side: the refill will not read past it.
 *
 * The status this returns is how the OS learns it glitched, so the four
 * documented codes are not optional decoration:
 *
 *   STATUS_DATA_LATE_ERROR      the packet has already been rendered, or is
 *                               being rendered right now -- the OS was late
 *   STATUS_DATA_OVERRUN         the packet is further ahead than the buffer
 *                               can hold, so it would overwrite unplayed audio
 *   STATUS_INVALID_DEVICE_STATE the stream already ended
 *   STATUS_INVALID_PARAMETER    a flag this driver does not implement
 *
 * The rules themselves are ntasi_mca_render_packet_verdict()'s, so that index
 * arithmetic that has to stay right across a 32-bit wrap is host-tested rather
 * than argued about in a WDF callback.  This function is the translation from
 * its verdict to an NTSTATUS, and the recording of what was accepted.
 */
static NTSTATUS AppleMcaEvtRenderStreamSetRenderPacket(ACXSTREAM Stream, ULONG Packet,
                                                       ULONG Flags,
                                                       ULONG EosPacketLength)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);
    NTSTATUS status = STATUS_SUCCESS;

    if (ctx == NULL || ctx->Adapter == NULL || ctx->PacketCount == 0u)
        return STATUS_INVALID_DEVICE_STATE;

    WdfSpinLockAcquire(ctx->Adapter->CaptureLock);

    switch (ntasi_mca_render_packet_verdict(
        ctx->CurrentPacket, ctx->PacketCount, ctx->EosSeen != FALSE, Packet, Flags,
        ctx->PacketSize == 0u || (ctx->ReadOffset % ctx->PacketSize) != 0u)) {
    case NTASI_MCA_RENDER_PACKET_OK:
        if ((ctx->ReadyMask & (1ULL << (ULONG)(Packet - ctx->CurrentPacket))) != 0ULL) {
            status = STATUS_DATA_LATE_ERROR;
            break;
        }
        ctx->ReadyMask |= 1ULL << (ULONG)(Packet - ctx->CurrentPacket);
        ctx->PacketMode = TRUE;

        if ((Flags & (ULONG)KSSTREAM_HEADER_OPTIONSF_ENDOFSTREAM) != 0u) {
            ctx->EosSeen = TRUE;
            ctx->EosPacket = Packet;
            ctx->EosLength = (EosPacketLength < ctx->PacketSize)
                                 ? EosPacketLength
                                 : ctx->PacketSize;
        }
        break;

    case NTASI_MCA_RENDER_PACKET_LATE:
        status = STATUS_DATA_LATE_ERROR;
        break;
    case NTASI_MCA_RENDER_PACKET_OVERRUN:
        status = STATUS_DATA_OVERRUN;
        break;
    case NTASI_MCA_RENDER_PACKET_AFTER_EOS:
        status = STATUS_INVALID_DEVICE_STATE;
        break;
    default:
        status = STATUS_INVALID_PARAMETER;
        break;
    }

    WdfSpinLockRelease(ctx->Adapter->CaptureLock);
    return status;
}

static NTSTATUS AppleMcaEvtRenderStreamGetCurrentPacket(ACXSTREAM Stream,
                                                        PULONG CurrentPacket)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);

    if (ctx == NULL || ctx->Adapter == NULL || ctx->PacketCount == 0u)
        return STATUS_INVALID_DEVICE_STATE;

    /* The monotonic index, NOT reduced modulo PacketCount: the OS derives both
     * the buffer offset and the stream position from it. */
    WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
    *CurrentPacket = ctx->CurrentPacket;
    WdfSpinLockRelease(ctx->Adapter->CaptureLock);
    return STATUS_SUCCESS;
}

static NTSTATUS AppleMcaEvtRenderStreamGetPresentationPosition(
    ACXSTREAM Stream, PULONGLONG PositionInBlocks, PULONGLONG QPCPosition)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx = AppleMcaGetRenderStreamContext(Stream);
    LARGE_INTEGER qpc;

    if (ctx == NULL || ctx->Adapter == NULL)
        return STATUS_INVALID_DEVICE_STATE;

    qpc = KeQueryPerformanceCounter(NULL);

    WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
    *PositionInBlocks = ctx->FramesRendered;
    WdfSpinLockRelease(ctx->Adapter->CaptureLock);

    *QPCPosition = (ULONGLONG)qpc.QuadPart;
    return STATUS_SUCCESS;
}

static VOID AppleMcaEvtRenderStreamCleanup(WDFOBJECT Object)
{
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx =
        AppleMcaGetRenderStreamContext((ACXSTREAM)Object);
    PVOID *slot;
    KIRQL irql;

    if (ctx == NULL || ctx->Adapter == NULL)
        return;

    /* Capture entry IRQL before taking CaptureLock (which raises to DISPATCH_LEVEL)
     * so PASSIVE_LEVEL cleanup runs the stop path in its documented order.
     * Keep stream ownership across stop so cleanup of an old stream can never
     * stop a newly opened replacement stream. */
    irql = KeGetCurrentIrql();
    slot = ctx->IsHeadphone ? &ctx->Adapter->AcxHeadphoneStreamContext
                            : &ctx->Adapter->AcxRenderStreamContext;

    WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
    ctx->Running = FALSE;
    if (*slot == ctx) {
        AppleMcaSetRenderDemandLocked(ctx->Adapter, ctx->IsHeadphone, FALSE);
        if (irql == PASSIVE_LEVEL) {
            WdfSpinLockRelease(ctx->Adapter->CaptureLock);
            if (ctx->IsHeadphone) {
                AppleMcaHeadphoneStop(ctx->Adapter);
            } else {
                AppleMcaRenderStop(ctx->Adapter);
            }
            WdfSpinLockAcquire(ctx->Adapter->CaptureLock);
            if (*slot == ctx) {
                *slot = NULL;
            }
        } else {
            *slot = NULL;
            if (ctx->IsHeadphone) {
                AppleMcaDmaStopRenderStream(ctx->Adapter, &ctx->Adapter->HeadphoneRender);
            } else {
                AppleMcaDmaStopRender(ctx->Adapter);
            }
        }
    }
    WdfSpinLockRelease(ctx->Adapter->CaptureLock);
    AppleMcaFreeRenderPacketArray(ctx);
}

static NTSTATUS AppleMcaEvtRenderCircuitCreateStream(WDFDEVICE Device,
                                                     ACXCIRCUIT Circuit, ACXPIN Pin,
                                                     PACXSTREAM_INIT StreamInit,
                                                     ACXDATAFORMAT StreamFormat,
                                                     const GUID *SignalProcessingMode,
                                                     ACXOBJECTBAG VarArguments)
{
    PNTASI_MCA_ADAPTER adapter = AppleMcaAdapterFromDevice(Device);
    ACX_STREAM_CALLBACKS streamCallbacks;
    ACX_RT_STREAM_CALLBACKS rtCallbacks;
    WDF_OBJECT_ATTRIBUTES attributes;
    PNTASI_MCA_RENDER_STREAM_CONTEXT ctx;
    ACXSTREAM stream = NULL;
    BOOLEAN isHeadphone;
    PVOID *slot;
    NTSTATUS status;

    UNREFERENCED_PARAMETER(SignalProcessingMode);
    UNREFERENCED_PARAMETER(VarArguments);

    if (adapter == NULL || !adapter->DartInstalled)
        return STATUS_DEVICE_NOT_READY;
    if (AcxPinGetId(Pin) != NTASI_MCA_RPIN_HOST_RENDER)
        return STATUS_NOT_SUPPORTED;

    isHeadphone = (BOOLEAN)(Circuit == adapter->AcxHeadphoneCircuit);

    /*
     * Refuse the stream outright when output is not permitted, rather than
     * accepting it and producing silence.  An application that gets
     * STATUS_ACCESS_DENIED at open has something to report; one that gets a
     * stream which plays nothing has a mystery.
     */
    if (isHeadphone ? !AppleMcaHeadphoneRouteSafe(adapter) : !adapter->RenderPermitted)
        return STATUS_ACCESS_DENIED;

    /* One rate, one channel count, one container.  Substituting would change
     * the thermal model's time base; see the header comment. */
    if (AcxDataFormatGetSampleRate(StreamFormat) != NTASI_MCA_RENDER_ENDPOINT_RATE ||
        AcxDataFormatGetChannelsCount(StreamFormat) !=
            NTASI_MCA_RENDER_ENDPOINT_CHANNELS ||
        AcxDataFormatGetBitsPerSample(StreamFormat) !=
            NTASI_MCA_RENDER_ENDPOINT_CONTAINER)
        return STATUS_NOT_SUPPORTED;

    ACX_STREAM_CALLBACKS_INIT(&streamCallbacks);
    streamCallbacks.EvtAcxStreamPrepareHardware =
        AppleMcaEvtRenderStreamPrepareHardware;
    streamCallbacks.EvtAcxStreamReleaseHardware =
        AppleMcaEvtRenderStreamReleaseHardware;
    streamCallbacks.EvtAcxStreamRun = AppleMcaEvtRenderStreamRun;
    streamCallbacks.EvtAcxStreamPause = AppleMcaEvtRenderStreamPause;
    status = AcxStreamInitAssignAcxStreamCallbacks(StreamInit, &streamCallbacks);
    if (!NT_SUCCESS(status))
        return status;

    ACX_RT_STREAM_CALLBACKS_INIT(&rtCallbacks);
    rtCallbacks.EvtAcxStreamGetHwLatency = AppleMcaEvtRenderStreamGetHwLatency;
    rtCallbacks.EvtAcxStreamAllocateRtPackets =
        AppleMcaEvtRenderStreamAllocateRtPackets;
    rtCallbacks.EvtAcxStreamFreeRtPackets = AppleMcaEvtRenderStreamFreeRtPackets;
    rtCallbacks.EvtAcxStreamSetRenderPacket = AppleMcaEvtRenderStreamSetRenderPacket;
    rtCallbacks.EvtAcxStreamGetCurrentPacket = AppleMcaEvtRenderStreamGetCurrentPacket;
    rtCallbacks.EvtAcxStreamGetPresentationPosition =
        AppleMcaEvtRenderStreamGetPresentationPosition;
    /* EvtAcxStreamGetCapturePacket stays NULL.  This circuit cannot capture. */
    status = AcxStreamInitAssignAcxRtStreamCallbacks(StreamInit, &rtCallbacks);
    if (!NT_SUCCESS(status))
        return status;

    AcxStreamInitSetAcxRtStreamSupportsNotifications(StreamInit);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes,
                                            NTASI_MCA_RENDER_STREAM_CONTEXT);
    /* The refill reaches into this context every tick; without a cleanup
     * callback the adapter would keep a pointer to it after ACX deleted the
     * stream, and the next tick would read freed pool. */
    attributes.EvtCleanupCallback = AppleMcaEvtRenderStreamCleanup;
    status = AcxRtStreamCreate(Device, Circuit, &attributes, &StreamInit, &stream);
    if (!NT_SUCCESS(status))
        return status;

    ctx = AppleMcaGetRenderStreamContext(stream);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Adapter = adapter;
    ctx->Stream = stream;
    ctx->SampleRate = NTASI_MCA_RENDER_ENDPOINT_RATE;
    ctx->IsHeadphone = isHeadphone;

    /*
     * One stream at a time per render circuit (speakers and headphones are
     * independent hardware rings on cluster 0 and cluster 2).
     */
    slot = isHeadphone ? &adapter->AcxHeadphoneStreamContext
                       : &adapter->AcxRenderStreamContext;
    WdfSpinLockAcquire(adapter->CaptureLock);
    if (*slot != NULL) {
        WdfSpinLockRelease(adapter->CaptureLock);
        ctx->Adapter = NULL;
        return STATUS_DEVICE_BUSY;
    }
    *slot = ctx;
    WdfSpinLockRelease(adapter->CaptureLock);
    return STATUS_SUCCESS;
}

/* ---------------------------------------------------------- the circuit -- */

NTSTATUS AppleMcaAcxCreateRenderCircuit(PNTASI_MCA_ADAPTER Adapter)
{
    WDFDEVICE device = Adapter->Device;
    PACXCIRCUIT_INIT circuitInit = NULL;
    ACX_PIN_CONFIG pinConfig;
    ACXDATAFORMATLIST formatList = NULL;
    ACXPIN pins[NTASI_MCA_RPIN_COUNT];
    WDF_OBJECT_ATTRIBUTES attributes;
    ACXCIRCUIT circuit = NULL;
    NTSTATUS status;
    DECLARE_CONST_UNICODE_STRING(circuitName, L"Apple Internal Speakers");

    /*
     * Only publish the endpoint when a human has already said the machine may
     * be audible.  Without the opt-ins the speakers would become the default
     * playback device and everything on the machine would silently play into
     * a supervisor that refuses to let it out -- which looks exactly like
     * broken audio and is worse than having no speaker endpoint at all.
     */
    if (!Adapter->RenderPermitted) {
        return STATUS_SUCCESS;
    }
    if (!Adapter->DartInstalled || !Adapter->Telemetry.AmpsInitialised) {
        return STATUS_DEVICE_NOT_READY;
    }

    circuitInit = AcxCircuitInitAllocate(device);
    if (circuitInit == NULL)
        return STATUS_INSUFFICIENT_RESOURCES;

    AcxCircuitInitSetComponentId(circuitInit, &GUID_APPLE_MCA_SPEAKER_COMPONENT);
    status = AcxCircuitInitAssignName(circuitInit, &circuitName);
    if (!NT_SUCCESS(status))
        goto fail;

    AcxCircuitInitSetCircuitType(circuitInit, AcxCircuitTypeRender);

    status = AcxCircuitInitAssignAcxCreateStreamCallback(
        circuitInit, AppleMcaEvtRenderCircuitCreateStream);
    if (!NT_SUCCESS(status))
        goto fail;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;
    status = AcxCircuitCreate(device, &attributes, &circuitInit, &circuit);
    if (!NT_SUCCESS(status))
        goto fail;
    circuitInit = NULL; /* AcxCircuitCreate consumed it. */

    status = AppleMcaCreateRenderFormatList(device, &formatList);
    if (!NT_SUCCESS(status))
        return status;

    /* Pin 0: the host-facing render pin.  Data enters the circuit here. */
    ACX_PIN_CONFIG_INIT_ID(&pinConfig, NTASI_MCA_RPIN_HOST_RENDER);
    pinConfig.Type = AcxPinTypeSink;
    pinConfig.Communication = AcxPinCommunicationSink;
    pinConfig.Category = &KSCATEGORY_AUDIO;
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = circuit;
    status = AcxPinCreate(circuit, &attributes, &pinConfig, &pins[0]);
    if (!NT_SUCCESS(status))
        return status;

    status = AcxPinAssignModeDataFormatList(pins[0], &AUDIO_SIGNALPROCESSINGMODE_DEFAULT,
                                            formatList);
    if (!NT_SUCCESS(status))
        return status;

    /* Pin 1: the bridge to the amplifier array. */
    ACX_PIN_CONFIG_INIT_ID(&pinConfig, NTASI_MCA_RPIN_BRIDGE);
    pinConfig.Type = AcxPinTypeSource;
    pinConfig.Communication = AcxPinCommunicationNone;
    pinConfig.Category = &KSNODETYPE_SPEAKER;
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = circuit;
    status = AcxPinCreate(circuit, &attributes, &pinConfig, &pins[1]);
    if (!NT_SUCCESS(status))
        return status;

    status = AcxCircuitAddPins(circuit, pins, NTASI_MCA_RPIN_COUNT);
    if (!NT_SUCCESS(status))
        return status;

    status = AcxDeviceAddCircuit(device, circuit);
    if (!NT_SUCCESS(status))
        return status;

    Adapter->AcxRenderCircuit = circuit;
    Adapter->Telemetry.RenderCircuitCreated = TRUE;
    return STATUS_SUCCESS;

fail:
    if (circuitInit != NULL)
        AcxCircuitInitFree(circuitInit);
    return status;
}

NTSTATUS AppleMcaAcxCreateHeadphoneCircuit(PNTASI_MCA_ADAPTER Adapter)
{
    WDFDEVICE device = Adapter->Device;
    PACXCIRCUIT_INIT circuitInit = NULL;
    ACX_PIN_CONFIG pinConfig;
    ACXDATAFORMATLIST formatList = NULL;
    ACXPIN pins[NTASI_MCA_RPIN_COUNT];
    WDF_OBJECT_ATTRIBUTES attributes;
    ACXCIRCUIT circuit = NULL;
    NTSTATUS status;
    DECLARE_CONST_UNICODE_STRING(circuitName, L"Apple Headphones");

    if (!AppleMcaHeadphoneRouteSafe(Adapter)) {
        return STATUS_DEVICE_NOT_READY;
    }

    circuitInit = AcxCircuitInitAllocate(device);
    if (circuitInit == NULL)
        return STATUS_INSUFFICIENT_RESOURCES;

    AcxCircuitInitSetComponentId(circuitInit, &GUID_APPLE_MCA_HEADPHONE_COMPONENT);
    status = AcxCircuitInitAssignName(circuitInit, &circuitName);
    if (!NT_SUCCESS(status))
        goto fail;

    AcxCircuitInitSetCircuitType(circuitInit, AcxCircuitTypeRender);

    status = AcxCircuitInitAssignAcxCreateStreamCallback(
        circuitInit, AppleMcaEvtRenderCircuitCreateStream);
    if (!NT_SUCCESS(status))
        goto fail;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;
    status = AcxCircuitCreate(device, &attributes, &circuitInit, &circuit);
    if (!NT_SUCCESS(status))
        goto fail;
    circuitInit = NULL;

    status = AppleMcaCreateRenderFormatList(device, &formatList);
    if (!NT_SUCCESS(status))
        return status;

    /* Pin 0: host-facing render pin. */
    ACX_PIN_CONFIG_INIT_ID(&pinConfig, NTASI_MCA_RPIN_HOST_RENDER);
    pinConfig.Type = AcxPinTypeSink;
    pinConfig.Communication = AcxPinCommunicationSink;
    pinConfig.Category = &KSCATEGORY_AUDIO;
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = circuit;
    status = AcxPinCreate(circuit, &attributes, &pinConfig, &pins[0]);
    if (!NT_SUCCESS(status))
        return status;

    status = AcxPinAssignModeDataFormatList(pins[0], &AUDIO_SIGNALPROCESSINGMODE_DEFAULT,
                                            formatList);
    if (!NT_SUCCESS(status))
        return status;

    /* Pin 1: bridge to the physical 3.5 mm headphone jack with dynamic presence. */
    ACX_PIN_CONFIG_INIT_ID(&pinConfig, NTASI_MCA_RPIN_BRIDGE);
    pinConfig.Type = AcxPinTypeSource;
    pinConfig.Communication = AcxPinCommunicationNone;
    pinConfig.Category = &KSNODETYPE_HEADPHONES;
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = circuit;
    status = AcxPinCreate(circuit, &attributes, &pinConfig, &pins[1]);
    if (!NT_SUCCESS(status))
        return status;

    status = AppleMcaAcxCreateJack(Adapter, pins[1], TRUE, &Adapter->AcxHeadphoneJack);
    if (!NT_SUCCESS(status))
        return status;

    status = AcxCircuitAddPins(circuit, pins, NTASI_MCA_RPIN_COUNT);
    if (!NT_SUCCESS(status))
        return status;

    status = AcxDeviceAddCircuit(device, circuit);
    if (!NT_SUCCESS(status))
        return status;

    Adapter->AcxHeadphoneCircuit = circuit;
    return STATUS_SUCCESS;

fail:
    if (circuitInit != NULL)
        AcxCircuitInitFree(circuitInit);
    return status;
}
