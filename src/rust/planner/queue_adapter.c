// SPDX-License-Identifier: GPL-2.0-only
// Keep TC_STRUCT opaque to Rust in both the offline and tpmod builds.
#include <stddef.h>
#include "tcq.h"

extern int planner_put(TC_QUEUE_STRUCT *, const TC_STRUCT *, size_t);
extern TC_STRUCT *planner_item(const TC_QUEUE_STRUCT *, int, size_t);
extern TC_STRUCT *planner_last(const TC_QUEUE_STRUCT *, size_t);

int tcqPut(TC_QUEUE_STRUCT *q, const TC_STRUCT *t) {
    return planner_put(q, t, sizeof(*t));
}
TC_STRUCT *tcqItem(const TC_QUEUE_STRUCT *q, int n) {
    return planner_item(q, n, sizeof(TC_STRUCT));
}
TC_STRUCT *tcqLast(const TC_QUEUE_STRUCT *q) {
    return planner_last(q, sizeof(TC_STRUCT));
}
