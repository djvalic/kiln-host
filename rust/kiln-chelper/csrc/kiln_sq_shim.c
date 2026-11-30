// Kiln OS: stand-in for the serialqueue.c functions steppersync.c calls
// (serialqueue_alloc_commandqueue, serialqueue_free_commandqueue,
// serialqueue_send_batch) and trdispatch.c calls
// (serialqueue_add_fastreader, serialqueue_rm_fastreader,
// serialqueue_get_clock_est, serialqueue_send_one). The Rust host has its
// own serialqueue (rust/kiln-serial), so instead of queueing on a serial
// port each batch of step messages is handed to a Rust callback, in
// steppersync's order, with min_clock/req_clock as steppersync set them
// (send_batch's 31-bit clamp is left to the receiving serialqueue); a
// trdispatch_mcu's serialqueue is a table of Rust callbacks (kiln_sq_trd).
//
// Built in the same LTO partial link as the chelper sources; only the
// kiln_sq_* functions stay visible.

#include <stddef.h> // offsetof
#include <stdlib.h> // malloc
#include <string.h> // memcpy
#include "compiler.h" // __visible
#include "list.h" // list_for_each_entry
#include "msgblock.h" // struct queue_message
#include "serialqueue.h" // struct fastreader

struct kiln_sq_msg {
    uint64_t min_clock, req_clock;
    int32_t len;
    uint8_t msg[MESSAGE_MAX];
};

typedef void (*kiln_sq_cb)(void *ctx, const struct kiln_sq_msg *msgs, int count);

// The serial side of a trdispatch_mcu (one MCU's serialqueue and the
// trsync's command queue, on the Rust side)
struct kiln_sq_trd {
    void (*add_fastreader)(void *ctx, struct fastreader *fr);
    void (*rm_fastreader)(void *ctx, struct fastreader *fr);
    void (*get_clock_est)(void *ctx, struct clock_estimate *ce);
    void (*send_one)(void *ctx, const struct kiln_sq_msg *msg);
};

struct serialqueue {
    kiln_sq_cb cb;
    void *ctx;
    struct kiln_sq_msg *buf;
    int buf_size;
    const struct kiln_sq_trd *trd;
};

struct command_queue {
    int unused;
};

struct serialqueue * __visible
kiln_sq_alloc(kiln_sq_cb cb, void *ctx)
{
    struct serialqueue *sq = malloc(sizeof(*sq));
    memset(sq, 0, sizeof(*sq));
    sq->cb = cb;
    sq->ctx = ctx;
    return sq;
}

// A serialqueue for trdispatch_mcu_alloc
struct serialqueue * __visible
kiln_sq_alloc_trd(const struct kiln_sq_trd *trd, void *ctx)
{
    struct serialqueue *sq = malloc(sizeof(*sq));
    memset(sq, 0, sizeof(*sq));
    sq->trd = trd;
    sq->ctx = ctx;
    return sq;
}

void __visible
kiln_sq_free(struct serialqueue *sq)
{
    if (!sq)
        return;
    free(sq->buf);
    free(sq);
}

struct command_queue *
serialqueue_alloc_commandqueue(void)
{
    struct command_queue *cq = malloc(sizeof(*cq));
    memset(cq, 0, sizeof(*cq));
    return cq;
}

void
serialqueue_free_commandqueue(struct command_queue *cq)
{
    free(cq);
}

void
serialqueue_send_batch(struct serialqueue *sq, struct command_queue *cq
                       , struct list_head *msgs)
{
    int count = 0;
    struct queue_message *qm;
    list_for_each_entry(qm, msgs, node) {
        count++;
    }
    if (count > sq->buf_size) {
        free(sq->buf);
        sq->buf = malloc(sizeof(*sq->buf) * count);
        sq->buf_size = count;
    }
    int i = 0;
    list_for_each_entry(qm, msgs, node) {
        struct kiln_sq_msg *m = &sq->buf[i++];
        m->min_clock = qm->min_clock;
        m->req_clock = qm->req_clock;
        m->len = qm->len;
        memcpy(m->msg, qm->msg, qm->len);
    }
    sq->cb(sq->ctx, sq->buf, count);
    message_queue_free(msgs);
}

void
serialqueue_add_fastreader(struct serialqueue *sq, struct fastreader *fr)
{
    sq->trd->add_fastreader(sq->ctx, fr);
}

void
serialqueue_rm_fastreader(struct serialqueue *sq, struct fastreader *fr)
{
    sq->trd->rm_fastreader(sq->ctx, fr);
}

void
serialqueue_get_clock_est(struct serialqueue *sq, struct clock_estimate *ce)
{
    sq->trd->get_clock_est(sq->ctx, ce);
}

void
serialqueue_send_one(struct serialqueue *sq, struct command_queue *cq
                     , struct queue_message *qm)
{
    struct kiln_sq_msg m;
    m.min_clock = qm->min_clock;
    m.req_clock = qm->req_clock;
    m.len = qm->len;
    memcpy(m.msg, qm->msg, qm->len);
    message_free(qm);
    sq->trd->send_one(sq->ctx, &m);
}

// A registered fastreader: its prefix (for the Rust serialqueue's match)
int __visible
kiln_fr_prefix(struct fastreader *fr, uint8_t *prefix)
{
    memcpy(prefix, fr->prefix, fr->prefix_len);
    return fr->prefix_len;
}

// ... and its callback, with the received block
void __visible
kiln_fr_call(struct fastreader *fr, double eventtime, uint8_t *data, int len)
{
    fr->func(fr, eventtime, data, len);
}
