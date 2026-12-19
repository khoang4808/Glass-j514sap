/* SPDX-License-Identifier: MIT */
/*
 * AppleMcaAudio speaker render: the transmit half of MCA cluster 0 unit A.
 *
 * ==========================================================================
 *                     WHAT THIS FILE IS ALLOWED TO DO
 * ==========================================================================
 * Everything else in this driver is either incapable of producing sound or is
 * the machinery that decides whether sound is allowed.  This file is the one
 * that acts on that decision, so it holds no policy of its own: every gate it
 * consults lives somewhere else and it can only ever be more restrictive than
 * the sum of them.
 *
 * The runtime gates, in the order they are checked:
 *
 *   1. Adapter->RenderPermitted -- the ACPI _DSD opt-in AND the service
 *      registry opt-in.  Both default absent/0.  This is a human saying the
 *      machine may be audible at all.
 *   2. Adapter->SafetyArmed -- the thermal supervisor has been fed
 *      NTASI_SPKSAFE_ARM_MIN_BLOCKS of live I/V sense.
 *   3. ntasi_mca_render_authorise() -- mints a token from the supervisor's own
 *      answer at this instant.  Every plan builder in AppleMcaRenderCore
 *      refuses without a live one, and the token expires after 100 ms, so a
 *      permission cannot be cached across a lease gap.  Re-minted for every
 *      period, because the contract in AppleMcaSpeakerSafety.h says there is
 *      no cached permission and a period is the smallest unit that can be
 *      refused.
 *
 * And two that are compiled in, neither of which anything here reads, tests or
 * can work around:
 *
 *   4. NTASI_MCA_RENDER_PHASE -- DRY_RUN in every shipped build.  Below
 *      AUDIBLE, the port connect and the amplifier ACTIVE transition are not
 *      in the binary, so the whole path below runs into disconnected pins and
 *      muted amplifiers.  That is the point: it is what lets the data be
 *      verified before anything can be driven.
 *   5. NTASI_SPKSAFE_OUTPUT_AUTHORISED -- 0 in every shipped build.  While it
 *      is 0 the supervisor pins every amplifier's DVC at the locked value
 *      (about -100 dB), inside the supervisor, below this file.
 *
 * Gate 4 decides whether the pins are connected; gate 5 decides whether the
 * volume is unpinned.  They are separate edits on purpose, so that reviewing
 * one does not silently approve the other.  See SPEAKER_SAFETY.md section 7.
 *
 * ==========================================================================
 *                          THE -20 dB FLOOR
 * ==========================================================================
 * ntasi_mca_render_map_stereo_to_amps() sends the same wideband signal to the
 * tweeters as to the woofers, because this driver has no crossover and Apple's
 * is an 800 Hz high-pass the ADT does not describe.  Wideband content into a
 * tweeter is an EXCURSION risk, and excursion is not what the thermal model
 * models.  That mapping is only safe underneath NTASI_TAS2764_DVC_FLOOR.
 *
 * So: do not raise the floor while the crossover is missing.  The two are one
 * decision.
 */

#include "AppleMcaAudio.h"
#include "AppleMcaSpeakerSafety.h"

/*
 * Mint a token if every gate is open.  The single place in the driver that
 * calls ntasi_mca_render_authorise(), so the ACPI/registry opt-in and the
 * supervisor's verdict can never be checked in one place and acted on in
 * another.
 */
static BOOLEAN AppleMcaRenderAuthorise(PNTASI_MCA_ADAPTER Adapter,
                                       struct ntasi_mca_render_auth *Auth)
{
    /*
     * Every refusal goes THROUGH the authoriser rather than around it.
     *
     * ntasi_mca_render_authorise() is the only function in the tree that
     * writes a token, and it clears `out` unconditionally before it decides
     * anything -- so passing NULL for a supervisor that is not permitting
     * output produces a cleared token and a refusal in one step.  Returning
     * early instead would leave the caller's `auth` as whatever was on the
     * stack, and a stack that happened to contain the live magic would
     * authorise the amplifiers.
     *
     * This is also what keeps the invariant checkable from outside: no file
     * other than AppleMcaRenderCore.c assigns to a struct
     * ntasi_mca_render_auth, and tests/test_j414s_av_memory_contract.py
     * asserts exactly that over the whole driver.
     */
    BOOLEAN gates = (BOOLEAN)(Adapter->RenderPermitted && Adapter->SafetyArmed &&
                              AppleMcaSafetyRenderPermitted(Adapter));

    if (ntasi_mca_render_authorise(gates ? &Adapter->Safety : NULL,
                                   AppleMcaSafetyNow(),
                                   Auth) != NTASI_MCA_RENDER_OK) {
        return FALSE;
    }
    return TRUE;
}

static const struct ntasi_mca_render_desc ntasi_mca_j313_render = {
    "j313-speakers",
    NTASI_MCA_T8103_SPEAKER_CLUSTER, /* 1 */
    false,                           /* TXA */
    4u,                              /* ADMAC chan 4 (mca1a TX) */
    NTASI_MCA_RENDER_ENDPOINT_CHANNELS,
    0x03u,                           /* slots 0, 1 */
    32u,                             /* 32-bit MSB-aligned (TX_LSB_PAD = 0 for Windows PCM) */
    32u,                             /* 32-bit slot */
    64u,                             /* bclk_ratio */
    48000u,
    false,
};

NTSTATUS AppleMcaRenderStart(PNTASI_MCA_ADAPTER Adapter, ULONG SampleRate)
{
    const struct ntasi_mca_render_desc *desc =
        Adapter->IsT8103 ? &ntasi_mca_j313_render : &ntasi_mca_j414s_render;
    PNTASI_MCA_RENDER ren = &Adapter->Render;
    struct ntasi_mca_render_auth auth;
    ULONG mix_bytes;
    NTSTATUS status;

    if (ren->Running) {
        return STATUS_SUCCESS;
    }
    /* Ensure both the 4 ms capture/refill timer and 50 ms safety watchdog are
     * active before playback starts (they may have been paused while silent during DisplayOff). */
    AppleMcaWakeCaptureTimer(Adapter);
    AppleMcaSafetyKickTimer(Adapter);
    if (!Adapter->DartInstalled) {
        Adapter->Telemetry.RenderStatus = STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }
    /*
     * One rate, and the stream-create callback has already refused anything
     * else.  Re-checked here because the sense stream shares this link's bit
     * clock and the thermal model's block size is tied to the rate: a render
     * stream at 44100 would silently change the model's time base.
     */
    if (SampleRate != NTASI_MCA_RENDER_ENDPOINT_RATE) {
        Adapter->Telemetry.RenderStatus = STATUS_NOT_SUPPORTED;
        return STATUS_NOT_SUPPORTED;
    }
    if (Adapter->IsT8103) {
        if (!Adapter->RenderPermitted || Adapter->Safety.tripped) {
            Adapter->Telemetry.RenderStatus = STATUS_ACCESS_DENIED;
            return STATUS_ACCESS_DENIED;
        }
        if (!Adapter->SpeakerguardRequired && !Adapter->Atsp.initialised) {
            Adapter->Telemetry.RenderStatus = STATUS_ACCESS_DENIED;
            return STATUS_ACCESS_DENIED;
        }
        /* Initialise auth via single wrapper (cleared token; T8103 uses speakerguardd + ATSP gate). */
        (VOID)AppleMcaRenderAuthorise(Adapter, &auth);
    } else {
        /*
         * The sense capture must already be running.  Not because the code needs
         * it, but because starting the transmit side of a link whose receive side
         * is dead means driving six speakers with no measurement at all -- and the
         * supervisor would arm on the resulting silence rather than trip.
         */
        if (!Adapter->Sense.Running || !Adapter->SafetyArmed) {
            Adapter->Telemetry.RenderStatus = STATUS_DEVICE_NOT_READY;
            return STATUS_DEVICE_NOT_READY;
        }
        if (!AppleMcaRenderAuthorise(Adapter, &auth)) {
            Adapter->Telemetry.RenderStatus = STATUS_ACCESS_DENIED;
            return STATUS_ACCESS_DENIED;
        }
    }

    status = AppleMcaDmaSetupRender(Adapter, ren, desc, NTASI_MCA_RENDER_PERIOD_FRAMES,
                                    NTASI_MCA_RENDER_PERIODS, SampleRate);
    if (!NT_SUCCESS(status)) {
        Adapter->Telemetry.RenderStatus = status;
        return status;
    }

    /* One allocation for both staging buffers: the six-channel mix the DMA
     * ring is filled from, followed by the stereo period it is mapped from. */
    mix_bytes = NTASI_MCA_RENDER_PERIOD_FRAMES *
                (ntasi_mca_render_frame_bytes(desc) +
                 NTASI_MCA_RENDER_ENDPOINT_CHANNELS * (ULONG)sizeof(int32_t));
    ren->MixBuffer = (int32_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, mix_bytes,
                                                NTASI_MCA_POOL_TAG);
    if (ren->MixBuffer == NULL) {
        Adapter->Telemetry.RenderStatus = STATUS_INSUFFICIENT_RESOURCES;
        goto fail;
    }
    ren->MixBufferFrames = NTASI_MCA_RENDER_PERIOD_FRAMES;
    ren->StereoBuffer = ren->MixBuffer + (SIZE_T)NTASI_MCA_RENDER_PERIOD_FRAMES *
                                             desc->channels;
    ntasi_mca_crossover_reset(&ren->Crossover);

    status = AppleMcaDmaConfigureRender(Adapter, ren, auth);
    if (!NT_SUCCESS(status)) {
        Adapter->Telemetry.RenderStatus = status;
        goto fail;
    }

    /*
     * Tell the supervisor before anything can be driven, not after.  From this
     * moment the sense-plausibility and lease checks are live, and a gap
     * between "driving" and "the supervisor knows we are driving" is exactly
     * the window in which a dead sense path would go unnoticed.
     */
    AppleMcaSafetySetOutputActive(Adapter, TRUE);

    /*
     * THE BIT STREAM BEFORE THE AMPLIFIERS.
     *
     * Clocks before unmute is what the reference does -- tas2764's mute and
     * unmute are driven from DAPM, which ALSA runs after the DAI's clocks are
     * up -- and INT_LTCH0 bit 2 is "bad TDM clock", a fault the 50 ms watchdog
     * treats as a real amplifier fault and trips on.
     *
     * Whether an amplifier in ACTIVE with no clock actually latches that bit
     * is inference, not measurement: what is known is that the fault exists
     * and that the watchdog trips on it.  The ordering costs nothing and the
     * inference is only about how badly getting it wrong would go.
     *
     * Starting the transmit side first is safe because the ring was zeroed at
     * setup: what leaves the SERDES between here and the next line is silence,
     * into amplifiers that are still muted.
     *
     * No lock, either.  The start spends 150 us in KeStallExecutionProcessor
     * over the SERDES reset dance, and holding a spin lock across that would
     * raise the machine to DISPATCH_LEVEL for the duration to exclude a refill
     * that cannot run anyway: the refill does nothing until Running is set,
     * and that is the last thing the start does, behind a barrier.
     */
    status = AppleMcaDmaStartRender(Adapter, ren, auth);
    if (!NT_SUCCESS(status)) {
        AppleMcaSafetySetOutputActive(Adapter, FALSE);
        Adapter->Telemetry.RenderStatus = status;
        goto fail;
    }

#if defined(NTASI_J313_ATSP_AUDIBLE)
    if (Adapter->IsT8103) {
        status = AppleMcaRenderSyncAudibleT8103(Adapter);
        if (!NT_SUCCESS(status)) {
            AppleMcaSafetySetOutputActive(Adapter, FALSE);
            Adapter->Telemetry.RenderStatus = status;
            goto fail;
        }
    }
#endif
#if NTASI_MCA_RENDER_PHASE >= NTASI_MCA_RENDER_PHASE_AUDIBLE
    /*
     * Phase 2 only, and compiled out below that.  The port connect comes
     * first so the amplifiers are already receiving a valid frame when they
     * are unmuted, and unmuting comes last so nothing is audible until every
     * other step has succeeded.
     */
    if (!Adapter->IsT8103) {
        status = AppleMcaDmaConnectRenderPort(Adapter, ren, auth);
        if (!NT_SUCCESS(status)) {
            AppleMcaSafetySetOutputActive(Adapter, FALSE);
            Adapter->Telemetry.RenderStatus = status;
            goto fail;
        }

        status = AppleMcaAmpOutputEnableAll(Adapter, auth);
        if (!NT_SUCCESS(status)) {
            AppleMcaSafetySetOutputActive(Adapter, FALSE);
            Adapter->Telemetry.RenderStatus = status;
            goto fail;
        }
    }
#else
    /*
     * Phase 1 ends here, and this is the whole difference between the phases.
     *
     * The transmit SERDES is live and consuming the ring, periods are
     * completing, and the six-channel data the driver would have sent is
     * captured by the snapshot.  PORT_ENABLES_TX_DATA was never set -- the
     * write is not in this binary -- and the amplifiers are still in MUTE, so
     * two independent things would both have to change before a voice coil
     * sees any current.
     */
#endif

    Adapter->Telemetry.RenderStatus = STATUS_SUCCESS;
    return STATUS_SUCCESS;

fail:
    /* AppleMcaDmaStopRender requires CaptureLock; the release takes it
     * itself and must not be called with it held. */
    WdfSpinLockAcquire(Adapter->CaptureLock);
    AppleMcaDmaStopRender(Adapter);
    WdfSpinLockRelease(Adapter->CaptureLock);
    AppleMcaDmaReleaseRender(Adapter, ren);
    if (ren->MixBuffer != NULL) {
        ExFreePoolWithTag(ren->MixBuffer, NTASI_MCA_POOL_TAG);
        ren->MixBuffer = NULL;
        ren->StereoBuffer = NULL;
        ren->MixBufferFrames = 0;
    }
    return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
}

/*
 * PASSIVE_LEVEL only.  Callers: the ACX stream's pause, release and cleanup
 * callbacks, and the device's own stop path.  NOT the refill -- that runs at
 * DISPATCH_LEVEL with CaptureLock held and uses the MMIO-only stop instead;
 * see the fault path in AppleMcaRenderRefillLocked().
 *
 * The split into three phases is what makes that safe.  Stopping the transmit
 * DMA and taking the staging buffers away from the refill has to happen under
 * CaptureLock, or the refill can be halfway through a period when the buffer
 * it is writing into is freed.  Muting the amplifiers cannot happen under it:
 * it is I2C plus a 7 ms output ramp, and spinning at DISPATCH_LEVEL for 7 ms
 * is a clock watchdog waiting to fire.
 */
VOID AppleMcaRenderStop(PNTASI_MCA_ADAPTER Adapter)
{
    PNTASI_MCA_RENDER ren = &Adapter->Render;
    int32_t *mix;

    /*
     * 1. Mute the amplifiers WHILE THE CLOCK IS STILL RUNNING.  A no-op in
     *    bring-up phase 1, where they were never unmuted.  The mirror of
     *    the start order and for the same reason: an amplifier left in ACTIVE
     *    after the SERDES stops latches "bad TDM clock", and the watchdog
     *    would then trip on a fault caused by an orderly shutdown.  This is
     *    also the 7 ms output ramp, which is why it is out here at
     *    PASSIVE_LEVEL and not under the spin lock below.
     *
     *    Takes no token: silencing must never depend on being allowed to
     *    drive, or a trip could not be enforced.
     */
    AppleMcaAmpOutputDisableAll(Adapter);

    /*
     * 2. Under the lock: pins, SERDES and controller off, staging buffers
     *    detached from the refill.  All MMIO and pointer writes; nothing that
     *    can block.  The refill may have run once more during step 1 -- into
     *    amplifiers that are already muted, which is why that is harmless.
     */
    WdfSpinLockAcquire(Adapter->CaptureLock);
    AppleMcaDmaStopRender(Adapter);
    mix = ren->MixBuffer;
    ren->MixBuffer = NULL;
    ren->StereoBuffer = NULL;
    ren->MixBufferFrames = 0;
    WdfSpinLockRelease(Adapter->CaptureLock);

    /* 3. And only now the frees, when nothing can still be holding them. */
    AppleMcaSafetySetOutputActive(Adapter, FALSE);
    AppleMcaDmaReleaseRender(Adapter, ren);
    if (mix != NULL) {
        ExFreePoolWithTag(mix, NTASI_MCA_POOL_TAG);
    }
}

/* Caller holds JackLock (or JackLock is NULL during teardown). */
static VOID AppleMcaHeadphoneStopLocked(PNTASI_MCA_ADAPTER Adapter)
{
    PNTASI_MCA_RENDER ren = &Adapter->HeadphoneRender;
    int32_t *stereo;

    AppleMcaJackStopHeadphonesLocked(Adapter);

    WdfSpinLockAcquire(Adapter->CaptureLock);
    AppleMcaDmaStopRenderStream(Adapter, ren);
    stereo = ren->StereoBuffer;
    ren->StereoBuffer = NULL;
    ren->MixBuffer = NULL;
    ren->MixBufferFrames = 0;
    WdfSpinLockRelease(Adapter->CaptureLock);

    /* Clear Ren->Configured and release DART/carveout BEFORE lowering ps_mca2
     * clocks so DISPATCH_LEVEL stream cleanup cannot race cluster-2 power-off. */
    AppleMcaDmaReleaseRender(Adapter, ren);

    if (Adapter->HeadphoneClockHeld) {
        Adapter->HeadphoneClockHeld = FALSE;
        AppleMcaJackReleaseClockLocked(Adapter);
    }
    if (stereo != NULL) {
        ExFreePoolWithTag(stereo, NTASI_MCA_POOL_TAG);
    }
}

NTSTATUS AppleMcaHeadphoneStart(PNTASI_MCA_ADAPTER Adapter, ULONG SampleRate)
{
    PNTASI_MCA_RENDER ren;
    struct ntasi_mca_render_auth auth;
    ULONG stereo_bytes;
    NTSTATUS status;

    if (Adapter == NULL || Adapter->JackLock == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    ren = &Adapter->HeadphoneRender;
    WdfWaitLockAcquire(Adapter->JackLock, NULL);

    if (ren->Running) {
        WdfWaitLockRelease(Adapter->JackLock);
        return STATUS_SUCCESS;
    }
    if (ren->Configured || Adapter->HeadphonePrepared ||
        Adapter->HeadphoneClockHeld || ren->StereoBuffer != NULL) {
        AppleMcaHeadphoneStopLocked(Adapter);
    }

    AppleMcaWakeCaptureTimer(Adapter);
    if (!Adapter->DartInstalled) {
        WdfWaitLockRelease(Adapter->JackLock);
        return STATUS_DEVICE_NOT_READY;
    }
    if (SampleRate != NTASI_MCA_RENDER_ENDPOINT_RATE) {
        WdfWaitLockRelease(Adapter->JackLock);
        return STATUS_NOT_SUPPORTED;
    }
    if (ntasi_mca_render_authorise_headphones(
            AppleMcaHeadphoneRouteSafe(Adapter) != FALSE, &auth) !=
        NTASI_MCA_RENDER_OK) {
        WdfWaitLockRelease(Adapter->JackLock);
        return STATUS_ACCESS_DENIED;
    }

    status = AppleMcaDmaSetupRender(Adapter, ren, &ntasi_mca_headphone_render,
                                    NTASI_MCA_HEADPHONE_PERIOD_FRAMES,
                                    NTASI_MCA_HEADPHONE_PERIODS, SampleRate);
    if (!NT_SUCCESS(status)) {
        WdfWaitLockRelease(Adapter->JackLock);
        return status;
    }

    stereo_bytes = NTASI_MCA_HEADPHONE_PERIOD_FRAMES *
                   NTASI_MCA_RENDER_ENDPOINT_CHANNELS * (ULONG)sizeof(int32_t);
    ren->StereoBuffer = (int32_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, stereo_bytes,
                                                   NTASI_MCA_POOL_TAG);
    if (ren->StereoBuffer == NULL) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto fail;
    }
    ren->MixBuffer = NULL;
    ren->MixBufferFrames = NTASI_MCA_HEADPHONE_PERIOD_FRAMES;

    status = AppleMcaJackAcquireClockLocked(Adapter, SampleRate);
    if (!NT_SUCCESS(status)) {
        goto fail;
    }
    Adapter->HeadphoneClockHeld = TRUE;

    status = AppleMcaDmaConfigureRender(Adapter, ren, auth);
    if (!NT_SUCCESS(status)) {
        goto fail;
    }
    status = AppleMcaDmaStartRender(Adapter, ren, auth);
    if (!NT_SUCCESS(status)) {
        goto fail;
    }
    status = AppleMcaDmaConnectRenderPort(Adapter, ren, auth);
    if (!NT_SUCCESS(status)) {
        goto fail;
    }
    status = AppleMcaJackPrepareHeadphonesLocked(Adapter);
    if (!NT_SUCCESS(status)) {
        goto fail;
    }
    status = AppleMcaJackUpdateHeadphoneMuteLocked(Adapter);
    if (!NT_SUCCESS(status)) {
        goto fail;
    }

    WdfWaitLockRelease(Adapter->JackLock);
    return STATUS_SUCCESS;

fail:
    AppleMcaHeadphoneStopLocked(Adapter);
    WdfWaitLockRelease(Adapter->JackLock);
    return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
}

VOID AppleMcaHeadphoneStop(PNTASI_MCA_ADAPTER Adapter)
{
    if (Adapter == NULL) {
        return;
    }
    if (Adapter->JackLock != NULL) {
        WdfWaitLockAcquire(Adapter->JackLock, NULL);
    }
    AppleMcaHeadphoneStopLocked(Adapter);
    if (Adapter->JackLock != NULL) {
        WdfWaitLockRelease(Adapter->JackLock);
    }
}

/*
 * PASSIVE_LEVEL only.  Reconcile T8103 hardware pin connect + amplifier ACTIVE
 * state against the live speakerguardd v2 lease and SpeakerAudible opt-in.
 * When any audible gate is closed, amplifiers stay muted at DVC_LOCKED and
 * pins stay disconnected, returning STATUS_SUCCESS (muted dry-run).
 */
NTSTATUS AppleMcaRenderSyncAudibleT8103(PNTASI_MCA_ADAPTER Adapter)
{
    BOOLEAN want_audible = FALSE;
    NTSTATUS mute_status = STATUS_SUCCESS;

    if (Adapter == NULL || !Adapter->IsT8103 || !Adapter->HardwareReady) {
        return STATUS_SUCCESS;
    }

    WdfSpinLockAcquire(Adapter->CaptureLock);
    WdfSpinLockAcquire(Adapter->HwLock);
    if (Adapter->Render.Running && Adapter->AcxRenderStreamRunning && Adapter->RenderPermitted &&
        Adapter->Atsp.initialised && !Adapter->Safety.tripped &&
        Adapter->Telemetry.AmpsSenseArmed) {
        want_audible = (BOOLEAN)ntasi_sgv2_audible_permitted(
            &Adapter->Sgv2, AppleMcaSafetyNow());
    }
    if (!want_audible) {
        mute_status = AppleMcaAmpMuteT8103Locked(Adapter);
        AppleMcaDmaDisconnectRenderPortT8103(Adapter);
    }
    WdfSpinLockRelease(Adapter->HwLock);
    WdfSpinLockRelease(Adapter->CaptureLock);

    if (!want_audible) {
        return mute_status;
    }

#if defined(NTASI_J313_ATSP_AUDIBLE)
    {
        NTSTATUS status;

        if (!Adapter->Telemetry.RenderPortConnected) {
            status = AppleMcaDmaConnectRenderPortT8103(Adapter);
            if (!NT_SUCCESS(status)) {
                return status;
            }
        }
        if (!Adapter->Telemetry.AmpsOutputActive) {
            status = AppleMcaAmpOutputEnableT8103(Adapter);
            if (!NT_SUCCESS(status)) {
                WdfSpinLockAcquire(Adapter->CaptureLock);
                WdfSpinLockAcquire(Adapter->HwLock);
                AppleMcaDmaDisconnectRenderPortT8103(Adapter);
                WdfSpinLockRelease(Adapter->HwLock);
                WdfSpinLockRelease(Adapter->CaptureLock);
                return status;
            }
        }
    }
#endif
    return STATUS_SUCCESS;
}

/*
 * Copy the period the mixer just produced into the snapshot, with per-slot
 * peak and summed magnitude alongside it.
 *
 * This is what bring-up phase 1 exists to produce.  The samples are taken from
 * the mix buffer rather than read back out of the DMA ring on purpose: the
 * ring is a DMA target and reading it back would race the controller, and the
 * two are the same bytes anyway -- the copy into the ring is the very next
 * statement in the caller.
 *
 * One-shot.  Arming is an IOCTL, capturing clears it, and an unarmed refill
 * does none of this work.
 */
static VOID AppleMcaRenderCaptureLocked(PNTASI_MCA_ADAPTER Adapter)
{
    PNTASI_MCA_RENDER_SNAPSHOT snap = Adapter->RenderSnapshot;
    const int32_t *mix = Adapter->Render.MixBuffer;
    /*
     * uint32_t and uint64_t, not ULONG and ULONG64.  On this target ULONG is
     * `unsigned long` and ULONG64 is `unsigned __int64`, while the portable
     * core takes `unsigned int` and `unsigned long long` -- distinct types at
     * identical widths, which the compiler rejects and which would otherwise
     * be papered over with a cast that hid a real ABI question.
     */
    uint32_t peak[NTASI_MCA_RENDER_SNAPSHOT_CHANNELS];
    uint64_t energy[NTASI_MCA_RENDER_SNAPSHOT_CHANNELS];
    ULONG channel;

    if (snap == NULL || mix == NULL || !Adapter->RenderSnapshotArmed) {
        return;
    }

    snap->Valid = 0;
    RtlCopyMemory(snap->Samples, mix, sizeof(snap->Samples));

    /* The levels are computed from the copy, not from the mix buffer, so what
     * a reader sees in Samples[] is exactly what produced the numbers next to
     * it even though nothing here holds the mix buffer still. */
    if (ntasi_mca_render_slot_levels((const int32_t *)snap->Samples,
                                     NTASI_MCA_RENDER_SNAPSHOT_FRAMES,
                                     NTASI_MCA_RENDER_SNAPSHOT_CHANNELS, peak,
                                     energy) != NTASI_MCA_RENDER_OK) {
        return;
    }

    for (channel = 0; channel < NTASI_MCA_RENDER_SNAPSHOT_CHANNELS; channel++) {
        snap->ChannelPeak[channel] = (ULONG)peak[channel];
        snap->ChannelEnergy[channel] = (ULONG64)energy[channel];
    }

    snap->Phase = (ULONG)NTASI_MCA_RENDER_PHASE;
    snap->PortConnected = Adapter->Telemetry.RenderPortConnected ? 1u : 0u;
    snap->AmpsOutputActive = Adapter->Telemetry.AmpsOutputActive ? 1u : 0u;
    snap->FrameCount = NTASI_MCA_RENDER_SNAPSHOT_FRAMES;
    snap->Channels = NTASI_MCA_RENDER_SNAPSHOT_CHANNELS;
    snap->SampleRate = Adapter->Render.SampleRate;
    snap->ValidBitsPerSample = NTASI_MCA_RENDER_ENDPOINT_VALID;
    snap->SequenceNumber = Adapter->RenderPeriodsMixed;
    snap->FramesWritten = Adapter->Telemetry.RenderFramesWritten;
    snap->Underruns = Adapter->Telemetry.RenderUnderruns;
    snap->AuthDenied = Adapter->Telemetry.RenderAuthDenied;

    /* Valid last, so a reader that sees 1 sees a complete record.  Both this
     * function and the IOCTL that reads it hold CaptureLock, so the flag is an
     * ordering statement for the reader's benefit rather than the whole of the
     * synchronisation. */
    snap->Valid = 1;

    Adapter->RenderSnapshotArmed = FALSE;
}

/*
 * Fill one period of the ring at `Offset`.
 *
 * Writes silence -- not the previous period, and not whatever bytes happen to
 * be there -- whenever the client has nothing ready or the supervisor is not
 * permitting output.  Repeating a period would be an audible buzz at exactly
 * the moment the driver is least sure of itself.
 */
VOID AppleMcaRenderFillPeriodLocked(PNTASI_MCA_ADAPTER Adapter,
                                    PNTASI_MCA_RENDER Ren, ULONG64 Offset)
{
    ULONG frame_bytes;
    ULONG period_bytes;
    struct ntasi_mca_render_auth auth;
    int32_t *stereo;
    ULONG frames;

    if (Ren == NULL || Ren->Desc == NULL || Ren->BufferVa == NULL) {
        return;
    }

    if (Ren == &Adapter->HeadphoneRender) {
        frame_bytes = ntasi_mca_render_frame_bytes(Ren->Desc);
        period_bytes = NTASI_MCA_HEADPHONE_PERIOD_FRAMES * frame_bytes;
        stereo = Ren->StereoBuffer;

        if (Offset + period_bytes > Ren->BufferLength || stereo == NULL) {
            ntasi_mca_ring_fault(&Ren->Ring);
            return;
        }
        if (!AppleMcaHeadphoneRouteSafe(Adapter)) {
            RtlZeroMemory((PUCHAR)Ren->BufferVa + Offset, period_bytes);
            return;
        }

        frames = AppleMcaAcxRenderFetchLocked(Adapter, TRUE, stereo,
                                              NTASI_MCA_HEADPHONE_PERIOD_FRAMES);
        if (frames > NTASI_MCA_HEADPHONE_PERIOD_FRAMES) {
            frames = NTASI_MCA_HEADPHONE_PERIOD_FRAMES;
        }
        if (frames < NTASI_MCA_HEADPHONE_PERIOD_FRAMES) {
            RtlZeroMemory(&stereo[frames * NTASI_MCA_RENDER_ENDPOINT_CHANNELS],
                          (NTASI_MCA_HEADPHONE_PERIOD_FRAMES - frames) *
                              NTASI_MCA_RENDER_ENDPOINT_CHANNELS * sizeof(int32_t));
        }

        /* Cluster 2 TXA uses sample_bits=32 (TX_LSB_PAD=0) matching Windows
         * left-justified 24-in-32 PCM directly into CS42L84 32-bit I2S slots. */
        RtlCopyMemory((PUCHAR)Ren->BufferVa + Offset, stereo, period_bytes);
        return;
    }

    frame_bytes = ntasi_mca_render_frame_bytes(Ren->Desc);
    period_bytes = NTASI_MCA_RENDER_PERIOD_FRAMES * frame_bytes;
    stereo = Ren->StereoBuffer;

    if (Offset + period_bytes > Ren->BufferLength) {
        ntasi_mca_ring_fault(&Ren->Ring);
        return;
    }

    /*
     * Re-authorise for every period.  The contract in AppleMcaSpeakerSafety.h
     * is explicit that there is no cached permission, and a period is the
     * smallest unit this path can refuse at.
     */
    if (Adapter->IsT8103) {
        BOOLEAN permitted = FALSE;
        ULONG64 now = AppleMcaSafetyNow();

        WdfSpinLockAcquire(Adapter->HwLock);
        if (ntasi_sgv2_tick(&Adapter->Sgv2, now)) {
            /* Cut TX data without changing the clocks. The watchdog mutes the amps. */
            AppleMcaDmaDisconnectRenderPortT8103(Adapter);
        }
        if (Adapter->RenderPermitted && Adapter->Atsp.initialised &&
            Adapter->Atsp.channels == Ren->Desc->channels && !Adapter->Safety.tripped) {
#if defined(NTASI_J313_ATSP_AUDIBLE)
            permitted = (BOOLEAN)ntasi_sgv2_render_lease_valid(&Adapter->Sgv2, now);
#else
            permitted = Adapter->SpeakerguardRequired
                            ? (BOOLEAN)ntasi_sgv2_render_lease_valid(&Adapter->Sgv2, now)
                            : TRUE;
#endif
        }
        WdfSpinLockRelease(Adapter->HwLock);

        if (!permitted) {
            RtlZeroMemory((PUCHAR)Ren->BufferVa + Offset, period_bytes);
            Adapter->Telemetry.RenderAuthDenied++;
            return;
        }
    } else if (!AppleMcaRenderAuthorise(Adapter, &auth)) {
        RtlZeroMemory((PUCHAR)Ren->BufferVa + Offset, period_bytes);
        Adapter->Telemetry.RenderAuthDenied++;
        return;
    }

    frames = AppleMcaAcxRenderFetchLocked(Adapter, FALSE, stereo,
                                          NTASI_MCA_RENDER_PERIOD_FRAMES);
    /*
     * The fetch never returns more than it was asked for, and this clamps it
     * anyway -- because the subtraction below is unsigned, and one that
     * underflowed would hand RtlZeroMemory a length near 2^32 rather than
     * producing a slightly wrong number of frames.
     */
    if (frames > NTASI_MCA_RENDER_PERIOD_FRAMES) {
        frames = NTASI_MCA_RENDER_PERIOD_FRAMES;
    }
    if (frames < NTASI_MCA_RENDER_PERIOD_FRAMES) {
        /* Zero the tail rather than leaving the previous period's samples in
         * it.  An underrun that repeats audio is a buzz; one that plays
         * silence is a gap, and a gap is the honest thing to hear. */
        RtlZeroMemory(&stereo[frames * NTASI_MCA_RENDER_ENDPOINT_CHANNELS],
                      (NTASI_MCA_RENDER_PERIOD_FRAMES - frames) *
                          NTASI_MCA_RENDER_ENDPOINT_CHANNELS * sizeof(int32_t));
        Adapter->Telemetry.RenderUnderruns++;
    }

    if (Adapter->IsT8103) {
        int atsp_status = NTASI_ATSP_ERR_ARGUMENT;

        /* CaptureLock excludes replacement. HwLock also excludes idle updates
         * and a grant change between the lease check and the thermal model. */
        WdfSpinLockAcquire(Adapter->HwLock);
#if defined(NTASI_J313_ATSP_AUDIBLE)
        if (ntasi_sgv2_render_lease_valid(&Adapter->Sgv2, AppleMcaSafetyNow()))
#endif
        {
            atsp_status = ntasi_atsp_process_i32(&Adapter->Atsp, stereo, stereo,
                                                 NTASI_MCA_RENDER_PERIOD_FRAMES);
        }
        WdfSpinLockRelease(Adapter->HwLock);
        if (atsp_status != NTASI_ATSP_OK) {
            RtlZeroMemory((PUCHAR)Ren->BufferVa + Offset, period_bytes);
            Adapter->Telemetry.RenderAuthDenied++;
            return;
        }

        Adapter->RenderPeriodsMixed++;
        Adapter->Telemetry.RenderFramesWritten += NTASI_MCA_RENDER_PERIOD_FRAMES;
        if (Adapter->RenderSnapshot != NULL) {
            PNTASI_MCA_RENDER_SNAPSHOT snap = Adapter->RenderSnapshot;
            uint32_t peak[2] = {0, 0};
            uint64_t energy[2] = {0, 0};
            (VOID)ntasi_mca_render_slot_levels(stereo, NTASI_MCA_RENDER_PERIOD_FRAMES,
                                               2u, peak, energy);
            snap->Phase = (Adapter->Telemetry.RenderPortConnected &&
                           Adapter->Telemetry.AmpsOutputActive)
                              ? 2u
                              : 1u;
            snap->PortConnected = Adapter->Telemetry.RenderPortConnected ? 1u : 0u;
            snap->AmpsOutputActive = Adapter->Telemetry.AmpsOutputActive ? 1u : 0u;
            snap->FrameCount = NTASI_MCA_RENDER_PERIOD_FRAMES;
            snap->Channels = 2u;
            snap->SampleRate = Adapter->Render.SampleRate;
            snap->ValidBitsPerSample = NTASI_MCA_RENDER_ENDPOINT_VALID;
            snap->SequenceNumber = Adapter->RenderPeriodsMixed;
            snap->FramesWritten = Adapter->Telemetry.RenderFramesWritten;
            snap->Underruns = Adapter->Telemetry.RenderUnderruns;
            snap->AuthDenied = Adapter->Telemetry.RenderAuthDenied;
            snap->ChannelPeak[0] = (ULONG)peak[0];
            snap->ChannelPeak[1] = (ULONG)peak[1];
            snap->ChannelEnergy[0] = (ULONG64)energy[0];
            snap->ChannelEnergy[1] = (ULONG64)energy[1];
            snap->Valid = 1u;
        }
        RtlCopyMemory((PUCHAR)Ren->BufferVa + Offset, stereo, period_bytes);
        return;
    }

#if defined(NTASI_MCA_CROSSOVER_ENABLED) && NTASI_MCA_CROSSOVER_ENABLED
    if (ntasi_mca_crossover_map_stereo_to_amps(
            &Ren->Crossover, stereo, NTASI_MCA_RENDER_PERIOD_FRAMES, Ren->MixBuffer,
            (size_t)Ren->MixBufferFrames * Ren->Desc->channels) !=
        NTASI_MCA_RENDER_OK) {
#else
    if (ntasi_mca_render_map_stereo_to_amps(
            stereo, NTASI_MCA_RENDER_PERIOD_FRAMES, Ren->MixBuffer,
            (size_t)Ren->MixBufferFrames * Ren->Desc->channels) !=
        NTASI_MCA_RENDER_OK) {
#endif
        RtlZeroMemory((PUCHAR)Ren->BufferVa + Offset, period_bytes);
        Adapter->Telemetry.RenderMapFailures++;
        return;
    }

    Adapter->RenderPeriodsMixed++;
    Adapter->Telemetry.RenderFramesWritten += NTASI_MCA_RENDER_PERIOD_FRAMES;
    AppleMcaRenderCaptureLocked(Adapter);

    /*
     * Windows 24-in-32 WAVEFORMATEXTENSIBLE samples arrive left-justified in
     * bits [31:8], whereas Apple MCA's DMA_ADAPTER_TX_LSB_PAD=8 (matching ALSA
     * S24_LE, right-justified in bits [23:0]) shifts each 32-bit DMA word left
     * by 8 bits onto the TDM wire.  Arithmetic right-shift by 8 when copying
     * into the DMA ring so TX_LSB_PAD=8 restores the exact 24-bit signed sample
     * in bits [31:8] without overflowing/wrapping the top 8 bits.
     */
    {
        int32_t *dst = (int32_t *)((PUCHAR)Ren->BufferVa + Offset);
        ULONG samples = NTASI_MCA_RENDER_PERIOD_FRAMES * Ren->Desc->channels;
        ULONG s;

        for (s = 0; s < samples; s++) {
            dst[s] = Ren->MixBuffer[s] >> 8;
        }
    }
}

/*
 * Called from the capture timer with CaptureLock held, once per tick.
 *
 * Deliberately on the same timer as the sense drain and deliberately after it:
 * the sense block that was just submitted has already updated the supervisor's
 * verdict, so the authorisation minted below is at most one tick old rather
 * than one tick stale.
 */
VOID AppleMcaRenderRefillLocked(PNTASI_MCA_ADAPTER Adapter)
{
    PNTASI_MCA_RENDER ren = &Adapter->Render;
    ULONG periods;
    ULONG k;

    if (!ren->Running || ren->MixBuffer == NULL) {
        return;
    }

    periods = AppleMcaDmaReclaimRender(Adapter, ren, NULL);
    if (periods == 0u) {
        if (ren->Ring.faulted) {
            /*
             * The ring can no longer say which bytes the controller has
             * played.  Stop rather than keep feeding it: a transmit ring whose
             * accounting is wrong writes a period the hardware is reading.
             *
             * MMIO only -- this runs at DISPATCH_LEVEL with CaptureLock held,
             * so the amplifier ramp is not available and is not needed:
             * AppleMcaDmaStopRender() has already dropped
             * PORT_ENABLES_TX_DATA, which disconnects the amplifiers from the
             * data line in one register write.  AppleMcaSafetyPanic() then
             * clamps every DVC and drops the shared shutdown GPIO, which is
             * strictly more decisive than muting would have been.
             */
            AppleMcaDmaStopRender(Adapter);
            AppleMcaSafetySetOutputActive(Adapter, FALSE);
            AppleMcaSafetyPanic(Adapter, NTASI_SPKSAFE_TRIP_INTERNAL);
        }
        return;
    }

    for (k = 0; k < periods; k++) {
        if (!NT_SUCCESS(AppleMcaDmaQueueRenderPeriod(Adapter, ren))) {
            break;
        }
    }
    if (ren->Ring.faulted) {
        AppleMcaDmaStopRender(Adapter);
        AppleMcaSafetySetOutputActive(Adapter, FALSE);
        AppleMcaSafetyPanic(Adapter, NTASI_SPKSAFE_TRIP_INTERNAL);
    }
}

VOID AppleMcaHeadphoneRefillLocked(PNTASI_MCA_ADAPTER Adapter)
{
    PNTASI_MCA_RENDER ren = &Adapter->HeadphoneRender;
    ULONG periods;
    ULONG k;

    if (!ren->Running || ren->StereoBuffer == NULL) {
        return;
    }
    if (!AppleMcaHeadphoneRouteSafe(Adapter)) {
        AppleMcaDmaStopRenderStream(Adapter, ren);
        return;
    }

    periods = AppleMcaDmaReclaimRender(Adapter, ren, NULL);
    if (periods == 0u) {
        if (ren->Ring.faulted) {
            AppleMcaDmaStopRenderStream(Adapter, ren);
        }
        return;
    }

    for (k = 0; k < periods; k++) {
        if (!NT_SUCCESS(AppleMcaDmaQueueRenderPeriod(Adapter, ren))) {
            break;
        }
    }
    if (ren->Ring.faulted) {
        AppleMcaDmaStopRenderStream(Adapter, ren);
    }
}
