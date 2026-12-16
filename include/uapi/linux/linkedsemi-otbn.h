/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Linkedsemi OTBN userspace ABI.
 *
 * The engine is a single, exclusive resource.  Userspace supplies the
 * firmware (IMEM) and data (DMEM) because the algorithm choice lives there;
 * the driver only serializes commands and moves bytes.
 *
 * The IMEM and DMEM windows are sub-ranges of the device's register mapping;
 * offsets in struct otbn_xfer are relative to the start of the corresponding
 * window and must be 4-byte aligned.
 */
#ifndef _UAPI_LINUX_LINKEDSEMI_OTBN_H
#define _UAPI_LINUX_LINKEDSEMI_OTBN_H

#include <linux/types.h>
#include <linux/ioctl.h>

#define OTBN_IOC_MAGIC		'O'

/* Values written to the OTBN CMD register. */
#define OTBN_CMD_EXECUTE	0xd8
#define OTBN_CMD_SEC_WIPE_DMEM	0xc3
#define OTBN_CMD_SEC_WIPE_IMEM	0x1e

struct otbn_xfer {
	__u32 offset;	/* byte offset within the target memory */
	__u32 len;	/* byte length; offset and len must be 4-byte aligned */
	__u64 buf;	/* user pointer to the data */
};

struct otbn_exec {
	__u32 cmd;		/* in: CMD value */
	__u32 timeout_ms;	/* in: 0 uses the driver default */
	__u32 status;		/* out: STATUS register */
	__u32 err_bits;		/* out: ERR_BITS register */
};

struct otbn_status_regs {
	__u32 status;
	__u32 err_bits;
	__u32 intr_state;
	__u32 reserved;
};

#define OTBN_IOC_LOAD_IMEM	_IOW(OTBN_IOC_MAGIC, 0, struct otbn_xfer)
#define OTBN_IOC_LOAD_DMEM	_IOW(OTBN_IOC_MAGIC, 1, struct otbn_xfer)
#define OTBN_IOC_EXEC		_IOWR(OTBN_IOC_MAGIC, 2, struct otbn_exec)
#define OTBN_IOC_READ_DMEM	_IOWR(OTBN_IOC_MAGIC, 3, struct otbn_xfer)
#define OTBN_IOC_WIPE_DMEM	_IO(OTBN_IOC_MAGIC, 4)
#define OTBN_IOC_WIPE_IMEM	_IO(OTBN_IOC_MAGIC, 5)
#define OTBN_IOC_GET_STATUS	_IOR(OTBN_IOC_MAGIC, 6, struct otbn_status_regs)

#endif /* _UAPI_LINUX_LINKEDSEMI_OTBN_H */
