/*
 * SteerGuardQNX 8.0 — QNX Neutrino 8.0 Automotive Steer-by-Wire Resource Manager
 *
 * Target: QNX Software Development Platform 8.0 (aarch64le / x86_64)
 * Device Path: /dev/steerguard0
 *
 * Architecture notes (QNX 8.0 strict compliance):
 *   - Uses SCHED_FIFO priority bands (63 timer pulse, 58 1 kHz safety voter,
 *     52 CAN-FD / SOME/IP gateway, 40 HMI telemetry).
 *   - Uses PTHREAD_PRIO_INHERIT mutexes to prevent unbounded priority inversion.
 *   - Uses ZERO QNX 7.1 Adaptive Partitioning (APS) APIs (discontinued in SDP 8.0).
 *   - Uses secpol_transition_type() + procmgr_ability() least-privilege isolation.
 */

#ifdef __QNX__
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/resmgr.h>
#include <secpol/secpol.h>
#include <time.h>

#include "steerguard_core.h"

#define SG_DEV_PATH             "/dev/steerguard0"
#define SG_PULSE_1KHZ_TICK      (_PULSE_CODE_MINAVAIL + 1)
#define SG_PRIO_TIMER_PULSE     63
#define SG_PRIO_SAFETY_VOTER    58
#define SG_PRIO_TELEMETRY_RM    40

static sg_state_t       g_sg_state;
static sg_output_t      g_last_out;
static sg_frame_t       g_pending_frame;
static pthread_mutex_t  g_state_lock;

static int sg_io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }
    if (ocb->offset > 0) {
        _IO_SET_READ_NBYTES(ctp, 0);
        return EOK;
    }

    char buf[256];
    pthread_mutex_lock(&g_state_lock);
    int n = snprintf(buf, sizeof(buf),
        "{\"tick\":%u,\"mode\":\"%s\",\"fault_mask\":%u,"
        "\"fused_mdeg\":%d,\"actuated_mdeg\":%d,\"envelope_mdeg\":%d,"
        "\"clutch\":%u,\"audit\":\"0x%08x\"}\n",
        g_last_out.tick, sg_mode_name(g_last_out.mode), g_last_out.fault_mask,
        g_last_out.fused_angle_mdeg, g_last_out.actuated_angle_mdeg,
        g_last_out.envelope_limit_mdeg, (unsigned)g_last_out.clutch_engaged,
        g_last_out.audit_hash);
    pthread_mutex_unlock(&g_state_lock);

    if (n < 0) return EIO;
    size_t len = (size_t)n;
    if (len > (size_t)msg->i.nbytes) len = (size_t)msg->i.nbytes;

    MsgReply(ctp->rcvid, (ssize_t)len, buf, len);
    ocb->offset += (off_t)len;
    return _RESMGR_NOREPLY;
}

static int sg_io_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    if (msg->i.nbytes != sizeof(sg_frame_t)) {
        return EINVAL;
    }

    sg_frame_t incoming;
    ssize_t nread = resmgr_msgread(ctp, &incoming, sizeof(incoming), sizeof(msg->i));
    if (nread != (ssize_t)sizeof(incoming)) {
        return EIO;
    }

    pthread_mutex_lock(&g_state_lock);
    g_pending_frame = incoming;
    pthread_mutex_unlock(&g_state_lock);

    _IO_SET_WRITE_NBYTES(ctp, sizeof(incoming));
    return EOK;
}

static void *sg_voter_thread(void *arg) {
    int chid = *(int *)arg;
    struct sched_param sp;
    sp.sched_priority = SG_PRIO_SAFETY_VOTER;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    struct _pulse pulse;
    for (;;) {
        int rcvid = MsgReceivePulse(chid, &pulse, sizeof(pulse), NULL);
        if (rcvid == 0 && pulse.code == SG_PULSE_1KHZ_TICK) {
            pthread_mutex_lock(&g_state_lock);
            sg_frame_t f = g_pending_frame;
            sg_step(&g_sg_state, &f, &g_last_out);
            pthread_mutex_unlock(&g_state_lock);
        }
    }
    return NULL;
}

int main(void) {
    pthread_mutexattr_t mattr;
    pthread_mutexattr_init(&mattr);
    pthread_mutexattr_setprotocol(&mattr, PTHREAD_PRIO_INHERIT);
    pthread_mutex_init(&g_state_lock, &mattr);
    pthread_mutexattr_destroy(&mattr);

    sg_init(&g_sg_state);

    /* Drop root privileges via QNX 8.0 secpol after attaching resource path */
    dispatch_t *dpp = dispatch_create_channel(-1, DISPATCH_FLAG_NOLOCK);
    if (dpp == NULL) {
        perror("dispatch_create_channel");
        return EXIT_FAILURE;
    }

    resmgr_connect_funcs_t connect_funcs;
    resmgr_io_funcs_t      io_funcs;
    iofunc_attr_t          attr;

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read  = sg_io_read;
    io_funcs.write = sg_io_write;
    iofunc_attr_init(&attr, S_IFCHR | 0660, NULL, NULL);

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max   = 1;
    rattr.msg_max_size = 2048;

    if (resmgr_attach(dpp, &rattr, SG_DEV_PATH, _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &attr) == -1) {
        perror("resmgr_attach");
        return EXIT_FAILURE;
    }

    /* Set up deterministic 1 kHz CLOCK_MONOTONIC timer pulse */
    int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, SG_PRIO_TIMER_PULSE, SG_PULSE_1KHZ_TICK, 0);
    timer_t tid;
    timer_create(CLOCK_MONOTONIC, &ev, &tid);
    struct itimerspec its = {
        .it_value    = { .tv_sec = 0, .tv_nsec = 1000000L },
        .it_interval = { .tv_sec = 0, .tv_nsec = 1000000L }
    };
    timer_settime(tid, 0, &its, NULL);

    pthread_t voter;
    pthread_create(&voter, NULL, sg_voter_thread, &chid);

    /* Transition into least-privilege QNX 8.0 security policy domain */
    secpol_transition_type(NULL, "steerguard_voter_t", 0);
    procmgr_ability(0,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PRIORITY,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY  | PROCMGR_AID_SPAWN,
        PROCMGR_AID_EOL);

    struct sched_param rm_sp;
    rm_sp.sched_priority = SG_PRIO_TELEMETRY_RM;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &rm_sp);

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        if ((ctp = dispatch_block(ctp)) == NULL) {
            break;
        }
        dispatch_handler(ctp);
    }
    return EXIT_SUCCESS;
}
#endif /* __QNX__ */
