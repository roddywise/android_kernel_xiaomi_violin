/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2023-2023 XRing Technologies Co., Ltd.
 */
#ifndef __DOZE_H__
#define __DOZE_H__

#include <dt-bindings/xring/common/pm/include/sys_doze.h>

/* vote interface */
#if IS_ENABLED(CONFIG_XRING_DOZE)
int sys_state_doz2nor_unvote(unsigned int voter);
int sys_state_doz2nor_vote(unsigned int voter);
#else
static inline int sys_state_doz2nor_unvote(unsigned int voter) { return 0; }
static inline int sys_state_doz2nor_vote(unsigned int voter) { return 0; }
#endif

bool doze_voter_check(unsigned int voter_id);
bool is_valid_voter(unsigned int voter);
bool is_doze_soft_vote(unsigned int voter_bit);

#endif /* __DOZE_H__ */
