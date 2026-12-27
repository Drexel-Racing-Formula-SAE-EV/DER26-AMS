/* can_tx_scheduler_unit_test.c. Author: Mahad Faisal* (2026) */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "drivers/can/can_tx_scheduler.h"

#define CHECK(x) do { if(!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); \
} } while(0)

static ams_can_tx_frame_t frame(uint32_t id, ams_can_tx_class_t cls)
{
    ams_can_tx_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = id;
    f.ide = 0u;
    f.dlc = 8u;
    f.tx_class = cls;
    f.data[0] = (uint8_t)id;
    return f;
}

static void complete_all(ams_can_tx_scheduler_t *s)
{
    ams_can_tx_token_t tok;
    ams_can_tx_frame_t f;
    unsigned guard = 0u;
    while(ams_can_tx_reserve_next(s, &tok, &f))
    {
        ams_can_tx_mark_loaded(s, &tok);
        ams_can_tx_mark_complete(s, &tok, true, 0u);
        CHECK(++guard < 1000u);
    }
}

static void test_generation_wrap(void)
{
    CHECK(ams_can_generation_is_newer(2u, 1u));
    CHECK(!ams_can_generation_is_newer(1u, 1u));
    CHECK(ams_can_generation_is_newer(1u, UINT32_MAX));
    CHECK(ams_can_generation_is_newer(0u, UINT32_MAX));
    CHECK(!ams_can_generation_is_newer(0x80000000u, 0u));
    CHECK(!ams_can_generation_is_newer(0u, 0x80000000u));
}

static void test_priority_order(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);

    ams_can_tx_frame_t crit[1] = {frame(0x100u, AMS_CAN_TX_CLASS_CRITICAL)};
    ams_can_tx_frame_t prot[3] = {
        frame(0x689u, AMS_CAN_TX_CLASS_PROTECTED_ADVISORY),
        frame(0x680u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED),
        frame(0x681u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED),
    };
    ams_can_tx_frame_t det[1] = {frame(0x690u, AMS_CAN_TX_CLASS_DETAIL)};
    CHECK(ams_can_tx_publish_detail(&s, 10u, 0u, det, 1u));
    CHECK(ams_can_tx_publish_protected(&s, 11u, 0u, prot, 3u, 2u, NULL));
    CHECK(ams_can_tx_publish_critical(&s, 12u, 0u, crit, 1u));

    ams_can_tx_token_t tok;
    ams_can_tx_frame_t out;
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out)); CHECK(out.tx_class == AMS_CAN_TX_CLASS_CRITICAL);
    ams_can_tx_mark_loaded(&s, &tok); ams_can_tx_mark_complete(&s, &tok, true, 0u);
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out)); CHECK(out.tx_class == AMS_CAN_TX_CLASS_PROTECTED_REQUIRED);
    ams_can_tx_mark_loaded(&s, &tok); ams_can_tx_mark_complete(&s, &tok, true, 0u);
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out)); CHECK(out.tx_class == AMS_CAN_TX_CLASS_PROTECTED_REQUIRED);
    ams_can_tx_mark_loaded(&s, &tok); ams_can_tx_mark_complete(&s, &tok, true, 0u);
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out)); CHECK(out.tx_class == AMS_CAN_TX_CLASS_PROTECTED_ADVISORY);
    ams_can_tx_mark_loaded(&s, &tok); ams_can_tx_mark_complete(&s, &tok, true, 0u);
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out)); CHECK(out.tx_class == AMS_CAN_TX_CLASS_DETAIL);
}

static void test_load_failure_restores_pending(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t p[1] = {frame(0x680u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED)};
    CHECK(ams_can_tx_publish_protected(&s, 1u, 0u, p, 1u, 1u, NULL));
    ams_can_tx_token_t a, b;
    ams_can_tx_frame_t out;
    CHECK(ams_can_tx_reserve_next(&s, &a, &out));
    ams_can_tx_load_failed(&s, &a);
    CHECK(ams_can_tx_reserve_next(&s, &b, &out));
    CHECK(b.generation == a.generation && b.frame_index == a.frame_index);
}

static void test_protected_normal_pending_no_abort(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t p[2] = {
        frame(0x680u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED),
        frame(0x681u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED)
    };
    uint32_t stale = 0u;
    CHECK(ams_can_tx_publish_protected(&s, 1u, 0u, p, 2u, 2u, &stale));
    ams_can_tx_token_t tok;
    ams_can_tx_frame_t out;
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out));
    ams_can_tx_mark_loaded(&s, &tok);
    CHECK(ams_can_tx_publish_protected(&s, 2u, 99u, p, 2u, 2u, &stale));
    CHECK(stale == 0u);
    CHECK(s.protected_deadline_miss == 0u);
    CHECK(!ams_can_tx_token_requires_abort(&s, &tok));
    ams_can_tx_mark_complete(&s, &tok, true, 0u);
    complete_all(&s);
}

static void test_protected_boundary_abort_is_pathological(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t p[3] = {
        frame(0x680u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED),
        frame(0x681u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED),
        frame(0x689u, AMS_CAN_TX_CLASS_PROTECTED_ADVISORY)
    };
    uint32_t stale = 0u;
    CHECK(ams_can_tx_publish_protected(&s, 10u, 0u, p, 3u, 2u, &stale));
    ams_can_tx_token_t tok;
    ams_can_tx_frame_t out;
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out));
    ams_can_tx_mark_loaded(&s, &tok);
    CHECK(ams_can_tx_publish_protected(&s, 11u, 100u, p, 3u, 2u, &stale));
    CHECK(stale == 10u);
    CHECK(s.protected_deadline_miss == 1u);
    CHECK(ams_can_tx_token_requires_abort(&s, &tok));
    ams_can_tx_mark_abort_requested(&s, &tok);
    ams_can_tx_mark_complete(&s, &tok, false, 0u);
    CHECK(s.protected_active.valid);
    CHECK(s.protected_active.generation == 11u);
}

static void test_advisory_supersession_not_deadline_miss(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t p[2] = {
        frame(0x680u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED),
        frame(0x689u, AMS_CAN_TX_CLASS_PROTECTED_ADVISORY)
    };
    uint32_t stale = 0u;
    CHECK(ams_can_tx_publish_protected(&s, 1u, 0u, p, 2u, 1u, &stale));
    ams_can_tx_token_t req, adv;
    ams_can_tx_frame_t out;
    CHECK(ams_can_tx_reserve_next(&s, &req, &out));
    ams_can_tx_mark_loaded(&s, &req); ams_can_tx_mark_complete(&s, &req, true, 0u);
    CHECK(ams_can_tx_reserve_next(&s, &adv, &out));
    ams_can_tx_mark_loaded(&s, &adv);
    CHECK(ams_can_tx_publish_protected(&s, 2u, 100u, p, 2u, 1u, &stale));
    CHECK(stale == 1u);
    CHECK(s.protected_deadline_miss == 0u);
    CHECK(ams_can_tx_token_requires_abort(&s, &adv));
    ams_can_tx_mark_abort_requested(&s, &adv);
    ams_can_tx_mark_complete(&s, &adv, false, 0u);
    CHECK(s.protected_active.generation == 2u);
}


static void test_protected_required_latency_metrics(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t p[2] = {
        frame(0x680u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED),
        frame(0x681u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED)
    };
    ams_can_tx_token_t tok;
    ams_can_tx_frame_t out;

    CHECK(ams_can_tx_publish_protected(&s, 1u, 100u, p, 2u, 2u, NULL));
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out));
    ams_can_tx_mark_loaded(&s, &tok);
    ams_can_tx_mark_complete(&s, &tok, true, 105u);
    CHECK(s.protected_required_complete_count == 0u);
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out));
    ams_can_tx_mark_loaded(&s, &tok);
    ams_can_tx_mark_complete(&s, &tok, true, 120u);
    CHECK(s.protected_required_complete_count == 1u);
    CHECK(s.protected_required_last_complete_generation == 1u);
    CHECK(s.protected_required_last_complete_tick == 120u);
    CHECK(s.protected_required_latency_last_ms == 20u);
    CHECK(s.protected_required_latency_max_ms == 20u);
    CHECK(s.protected_required_latency_over_50ms == 0u);

    CHECK(ams_can_tx_publish_protected(&s, 2u, 200u, p, 2u, 2u, NULL));
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out));
    ams_can_tx_mark_loaded(&s, &tok);
    ams_can_tx_mark_complete(&s, &tok, true, 205u);
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out));
    ams_can_tx_mark_loaded(&s, &tok);
    ams_can_tx_mark_complete(&s, &tok, true, 260u);
    CHECK(s.protected_required_complete_count == 2u);
    CHECK(s.protected_required_last_complete_generation == 2u);
    CHECK(s.protected_required_last_complete_tick == 260u);
    CHECK(s.protected_required_latency_last_ms == 60u);
    CHECK(s.protected_required_latency_max_ms == 60u);
    CHECK(s.protected_required_latency_over_50ms == 1u);
}

static void test_abort_completion_races(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t p[1] = {frame(0x680u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED)};
    ams_can_tx_token_t tok;
    ams_can_tx_frame_t out;
    CHECK(ams_can_tx_publish_protected(&s, 1u, 0u, p, 1u, 1u, NULL));
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out));
    ams_can_tx_mark_loaded(&s, &tok);
    ams_can_tx_mark_abort_requested(&s, &tok);
    ams_can_tx_mark_complete(&s, &tok, true, 0u); /* completion won race */
    CHECK(!s.protected_active.valid);

    CHECK(ams_can_tx_publish_protected(&s, 2u, 0u, p, 1u, 1u, NULL));
    CHECK(ams_can_tx_reserve_next(&s, &tok, &out));
    ams_can_tx_mark_loaded(&s, &tok);
    ams_can_tx_mark_abort_requested(&s, &tok);
    ams_can_tx_mark_complete(&s, &tok, false, 0u); /* abort won */
    CHECK(!s.protected_active.valid);
}

static void test_detail_active_runs_to_completion(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t d[3] = {
        frame(0x690u, AMS_CAN_TX_CLASS_DETAIL),
        frame(0x691u, AMS_CAN_TX_CLASS_DETAIL),
        frame(0x692u, AMS_CAN_TX_CLASS_DETAIL)
    };
    CHECK(ams_can_tx_publish_detail(&s, 100u, 0u, d, 3u));
    ams_can_tx_token_t first;
    ams_can_tx_frame_t out;
    CHECK(ams_can_tx_reserve_next(&s, &first, &out));
    ams_can_tx_mark_loaded(&s, &first);
    CHECK(ams_can_tx_publish_detail(&s, 101u, 10u, d, 3u));
    CHECK(ams_can_tx_publish_detail(&s, 102u, 20u, d, 3u));
    CHECK(s.detail[s.active_slot].generation == 100u);
    CHECK(s.detail[s.pending_slot].generation == 102u);
    CHECK(s.detail_superseded == 1u);
    ams_can_tx_mark_complete(&s, &first, true, 0u);
    complete_all(&s);
    CHECK(s.detail_completed == 2u); /* 100 and newest 102; 101 superseded */
}

static void test_epoch_reset_preserves_newest_authority_discards_detail(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t p[1] = {frame(0x680u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED)};
    ams_can_tx_frame_t d[1] = {frame(0x690u, AMS_CAN_TX_CLASS_DETAIL)};
    CHECK(ams_can_tx_publish_protected(&s, 1u, 0u, p, 1u, 1u, NULL));
    ams_can_tx_token_t oldtok;
    ams_can_tx_frame_t out;
    CHECK(ams_can_tx_reserve_next(&s, &oldtok, &out));
    ams_can_tx_mark_loaded(&s, &oldtok);
    CHECK(ams_can_tx_publish_protected(&s, 2u, 20u, p, 1u, 1u, NULL));
    CHECK(ams_can_tx_publish_detail(&s, 3u, 20u, d, 1u));
    uint32_t old_epoch = s.controller_epoch;
    ams_can_tx_controller_epoch_reset(&s);
    CHECK(s.controller_epoch != old_epoch);
    CHECK(s.protected_active.valid && s.protected_active.generation == 2u);
    CHECK(!s.protected_pending.valid);
    CHECK(!s.detail[s.active_slot].valid && !s.detail[s.pending_slot].valid);
    CHECK(s.detail_discarded_on_recovery == 1u);
    uint32_t unexpected = s.unexpected_completions;
    ams_can_tx_mark_complete(&s, &oldtok, true, 0u); /* stale callback token */
    CHECK(s.unexpected_completions == unexpected + 1u);
}

static void test_capacity_rejection(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t d[AMS_CAN_TX_DETAIL_MAX_FRAMES + 1u];
    memset(d, 0, sizeof(d));
    CHECK(!ams_can_tx_publish_detail(&s, 1u, 0u, d,
                                     AMS_CAN_TX_DETAIL_MAX_FRAMES + 1u));
}

static uint32_t lcg(uint32_t *x)
{
    *x = (*x * 1664525u) + 1013904223u;
    return *x;
}

static void test_detail_retry_and_pending_visibility(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t frames[2] = {
        frame(0x690u, AMS_CAN_TX_CLASS_DETAIL),
        frame(0x691u, AMS_CAN_TX_CLASS_DETAIL)
    };
    ams_can_tx_frame_t out;
    ams_can_tx_token_t first, second;
    CHECK(ams_can_tx_publish_detail(&s, 1u, 0u, frames, 2u));
    CHECK(ams_can_tx_publish_detail(&s, 2u, 1u, frames, 2u));
    CHECK(ams_can_tx_pending_count(&s, AMS_CAN_TX_CLASS_DETAIL) == 4u);
    CHECK(ams_can_tx_reserve_next(&s, &first, &out));
    CHECK(ams_can_tx_reserve_next(&s, &second, &out));
    ams_can_tx_mark_loaded(&s, &second);
    ams_can_tx_load_failed(&s, &first);
    CHECK(ams_can_tx_reserve_next(&s, &first, &out));
    CHECK(first.frame_index == 0u);
    ams_can_tx_mark_loaded(&s, &first);
    ams_can_tx_mark_complete(&s, &second, false, 3u);
    ams_can_tx_mark_complete(&s, &first, true, 4u);
    CHECK(s.detail_failed == 1u && s.detail_completed == 0u);
    CHECK(ams_can_tx_pending_count(&s, AMS_CAN_TX_CLASS_DETAIL) == 2u);
    CHECK(ams_can_tx_reserve_next(&s, &first, &out));
    CHECK(first.generation == 2u && first.frame_index == 0u);
}

static void test_randomized_transition_stress(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_scheduler_init(&s);
    ams_can_tx_frame_t p[3] = {
        frame(0x680u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED),
        frame(0x681u, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED),
        frame(0x689u, AMS_CAN_TX_CLASS_PROTECTED_ADVISORY)
    };
    ams_can_tx_frame_t d[4] = {
        frame(0x690u, AMS_CAN_TX_CLASS_DETAIL), frame(0x691u, AMS_CAN_TX_CLASS_DETAIL),
        frame(0x692u, AMS_CAN_TX_CLASS_DETAIL), frame(0x693u, AMS_CAN_TX_CLASS_DETAIL)
    };
    uint32_t rnd = 0x26C0FFEEu;
    uint32_t gen = 1u;
    uint32_t tick = 0u;
    ams_can_tx_token_t outstanding[3];
    bool used[3] = {false,false,false};

    for(unsigned step = 0u; step < 100000u; step++)
    {
        uint32_t r = lcg(&rnd);
        tick += (r & 3u);
        switch((r >> 4u) % 7u)
        {
        case 0:
            (void)ams_can_tx_publish_protected(&s, ++gen, tick, p, 3u, 2u, NULL);
            break;
        case 1:
            (void)ams_can_tx_publish_detail(&s, ++gen, tick, d, 4u);
            break;
        case 2:
            for(unsigned i=0;i<3u;i++) if(!used[i]) {
                ams_can_tx_frame_t out;
                if(ams_can_tx_reserve_next(&s,&outstanding[i],&out)) {
                    ams_can_tx_mark_loaded(&s,&outstanding[i]); used[i]=true;
                }
                break;
            }
            break;
        case 3:
            for(unsigned i=0;i<3u;i++) if(used[i]) {
                ams_can_tx_mark_complete(&s,&outstanding[i], true, 0u); used[i]=false; break;
            }
            break;
        case 4:
            for(unsigned i=0;i<3u;i++) if(used[i] && ams_can_tx_token_requires_abort(&s,&outstanding[i])) {
                ams_can_tx_mark_abort_requested(&s,&outstanding[i]);
                ams_can_tx_mark_complete(&s,&outstanding[i], false, 0u); used[i]=false; break;
            }
            break;
        case 5:
            if((r & 0x3FFu)==0u) {
                ams_can_tx_controller_epoch_reset(&s);
                memset(used,0,sizeof(used));
            }
            break;
        default:
            break;
        }
        CHECK(s.critical_active.frame_count <= AMS_CAN_TX_CRITICAL_MAX_FRAMES);
        CHECK(s.protected_active.frame_count <= AMS_CAN_TX_PROTECTED_MAX_FRAMES);
        CHECK(s.active_slot != s.pending_slot && s.active_slot != s.staging_slot);
        CHECK(s.pending_slot != s.staging_slot && !s.detail[s.staging_slot].valid);
        const ams_can_tx_detail_generation_t *active = &s.detail[s.active_slot];
        CHECK(active->frame_count <= AMS_CAN_TX_DETAIL_MAX_FRAMES);
        if(active->valid)
        {
            unsigned queued = 0u, remaining = 0u;
            for(unsigned i = 0u; i < active->frame_count; ++i)
            {
                queued += active->state[i] == AMS_CAN_TX_FRAME_PENDING ||
                          active->state[i] == AMS_CAN_TX_FRAME_RESERVED;
                remaining += active->state[i] != AMS_CAN_TX_FRAME_COMPLETE &&
                             active->state[i] != AMS_CAN_TX_FRAME_DISCARDED;
            }
            CHECK(active->queued == queued && active->remaining == remaining);
        }
    }
}

static void test_fast_newest_wins(void)
{
    ams_can_tx_scheduler_t s;
    ams_can_tx_token_t tok, tok2;
    ams_can_tx_frame_t f;
    ams_can_tx_scheduler_init(&s);
    uint8_t d[8] = {1u};
    ams_can_tx_frame_t prot[8];
    for(unsigned i = 0u; i < 8u; i++)
        prot[i] = frame(0x680u + i, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED);
    CHECK(ams_can_tx_publish_protected(&s, 1u, 100u, prot, 8u, 8u, NULL));

    /* Two values before a mailbox frees: only the newest goes, ahead of 0x680. */
    CHECK(ams_can_tx_push_fast(&s, 0x68Cu, d));
    d[0] = 2u;
    CHECK(ams_can_tx_push_fast(&s, 0x68Cu, d));
    CHECK(ams_can_tx_reserve_next(&s, &tok, &f));
    CHECK(f.id == 0x68Cu && f.data[0] == 2u && f.dlc == 8u);

    /* A failed mailbox load puts it back. */
    ams_can_tx_load_failed(&s, &tok);
    CHECK(ams_can_tx_reserve_next(&s, &tok, &f) && f.id == 0x68Cu);
    ams_can_tx_mark_loaded(&s, &tok);

    /* One in flight: the next value waits and the 100 ms set carries on. */
    d[0] = 3u;
    CHECK(ams_can_tx_push_fast(&s, 0x68Cu, d));
    CHECK(ams_can_tx_reserve_next(&s, &tok2, &f) && f.id == 0x680u);
    ams_can_tx_mark_loaded(&s, &tok2);
    ams_can_tx_mark_complete(&s, &tok, true, 101u);
    CHECK(ams_can_tx_reserve_next(&s, &tok, &f) && f.id == 0x68Cu && f.data[0] == 3u);
    ams_can_tx_mark_loaded(&s, &tok);

    /* Bus recovery drops it and an old completion cannot confuse the next. */
    d[0] = 4u;
    CHECK(ams_can_tx_push_fast(&s, 0x68Cu, d));
    ams_can_tx_controller_epoch_reset(&s);
    ams_can_tx_mark_complete(&s, &tok, true, 102u);
    CHECK(ams_can_tx_reserve_next(&s, &tok, &f) && f.id == 0x680u);
    d[0] = 5u;
    CHECK(ams_can_tx_push_fast(&s, 0x68Cu, d));
    CHECK(ams_can_tx_reserve_next(&s, &tok, &f) && f.id == 0x68Cu && f.data[0] == 5u);
}

int main(void)
{
    test_fast_newest_wins();
    test_detail_retry_and_pending_visibility();
    test_generation_wrap();
    test_priority_order();
    test_load_failure_restores_pending();
    test_protected_normal_pending_no_abort();
    test_protected_boundary_abort_is_pathological();
    test_advisory_supersession_not_deadline_miss();
    test_protected_required_latency_metrics();
    test_abort_completion_races();
    test_detail_active_runs_to_completion();
    test_epoch_reset_preserves_newest_authority_discards_detail();
    test_capacity_rejection();
    test_randomized_transition_stress();
    puts("PASS DER26 CAN V4 TX scheduler unit/stress tests");
    return 0;
}
