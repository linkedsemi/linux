// SPDX-License-Identifier: GPL-2.0
#include <linux/atomic.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/linkedsemi/jtagms-mux.h>
#include <linux/module.h>

static atomic_t jtagms_holder = ATOMIC_INIT(JTAGMS_OWNER_NONE);

int jtagms_bank_acquire(enum jtagms_owner owner)
{
	enum jtagms_owner old;

	old = atomic_cmpxchg(&jtagms_holder, JTAGMS_OWNER_NONE, owner);
	return old == JTAGMS_OWNER_NONE ? 0 : -EBUSY;
}
EXPORT_SYMBOL_GPL(jtagms_bank_acquire);

int jtagms_bank_release(enum jtagms_owner owner)
{
	enum jtagms_owner old;

	old = atomic_cmpxchg(&jtagms_holder, owner, JTAGMS_OWNER_NONE);
	return old == owner ? 0 : -EBUSY;
}
EXPORT_SYMBOL_GPL(jtagms_bank_release);

enum jtagms_owner jtagms_bank_owner(void)
{
	return (enum jtagms_owner)atomic_read(&jtagms_holder);
}
EXPORT_SYMBOL_GPL(jtagms_bank_owner);

MODULE_LICENSE("GPL");
