

#ifndef _LINUX_JTAGMS_MUX_H
#define _LINUX_JTAGMS_MUX_H

enum jtagms_owner {
	JTAGMS_OWNER_NONE = 0,
	JTAGMS_OWNER_MJTAG1,
	JTAGMS_OWNER_GPIO_JTAG,
};

int jtagms_bank_acquire(enum jtagms_owner owner);
int jtagms_bank_release(enum jtagms_owner owner);
enum jtagms_owner jtagms_bank_owner(void);

#endif
