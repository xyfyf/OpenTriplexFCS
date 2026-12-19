/* SPDX-License-Identifier: GPL-3.0-or-later
 * Console indications only. No cockpit display or crew procedures. */
#include "triplex10.h"
A10Panel a10_status(const T10Record *r)
{
    static const char *const channel[5]={"P1","P2","P3","B1","B2"};
    A10Panel panel={"NONE","STOP_SIM",0,0};
    if(!r)return panel;
    panel.diagnostic=r->status;
    if(r->status||r->endpoint_mask!=63u||r->selected>=5||
       !(r->authority&(1u<<r->selected)))return panel;
    panel.source=channel[r->selected];
    panel.constrained_axes=r->unmet;
    if(r->unmet)panel.action="REVIEW_LIMITS";
    else if(r->authority==24u)panel.action="BACKUP_HOVER";
    else if(r->transition_denied)panel.action="HOVER_ONLY";
    else if(r->isolated)panel.action="REVIEW_STATION";
    else if(r->pad_lock)panel.action=r->pad_conflict?"PAD_CONFLICT":"PAD_SHARED";
    else if(r->conditioned_down)panel.action="SHARED_HEIGHT";
    else if(r->height_substituted)panel.action="REVIEW_HEIGHT";
    else if(r->authority!=7u||r->backup_ok!=3u)panel.action="REVIEW_LANES";
    else panel.action="TRACK";
    return panel;
}
