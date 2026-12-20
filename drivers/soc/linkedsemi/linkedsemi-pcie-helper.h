/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Linkedsemi LS2010 PCIe helper functions
 */

#ifndef __LINKEDSEMI_PCIE_HELPER_H
#define __LINKEDSEMI_PCIE_HELPER_H

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dmaengine.h>
#include <linux/types.h>
#include <linux/regmap.h>

struct pcie_msi_info {
	void __iomem *msi_addr_virt;
	struct regmap *syscon_msi_addr;
	struct regmap *syscon_msi_data;
	u16 msi_addr_reg_offset;
	u16 msi_data_reg_offset;
	u32 msi_addr_phys;
};

struct pcie_atu_info {
	struct regmap *syscon_atu;
	u8 atu_idx;
	bool inbound;
};

/*
 * The consumer device tree node must reference one of the PCIe DMA
 * controllers (pcie0_dma or pcie1_dma) through the standard dmas and
 * dma-names properties, e.g.:
 *
 *   dmas = <&pcie0_dma 0>, <&pcie0_dma 8>;
 *   dma-names = "tx", "rx";
 *
 * For pcie1_dma use the same channel numbers with &pcie1_dma instead.
 * Channel 0-7 are the write (Tx) channels, 8-15 the read (Rx) channels.
 *
 * linkedsemi_pcie_dma_request_chan() requests "tx" (write=true) or "rx"
 * (write=false) and returns the channel pointer or an ERR_PTR() on
 * failure, like dma_request_chan().
 *
 * linkedsemi_pcie_dma_transfer() derives the transfer direction from
 * the channel capabilities reported by dma_get_slave_caps().
 *
 * MSI registers are described with syscon phandle + offset pairs:
 *
 *   msi-addr-syscon = <&pipe_syscon 0x1234>;
 *   msi-data-syscon = <&pipe_syscon 0x5678>;
 *
 * linkedsemi_pcie_msi_info_init() fills syscon_msi_addr,
 * syscon_msi_data, msi_addr_reg_offset and msi_data_reg_offset from
 * those properties.
 *
 * linkedsemi_pcie_msi_raise_irq() reads the MSI target address from the
 * address syscon, maps it when needed, reads the MSI data from the data
 * syscon and writes it to the mapped address. A zero address is ignored.
 *
 * linkedsemi_pcie_msi_clean_up() unmaps the MSI address and clears the
 * cached physical and virtual addresses.
 *
 * ATU info is described by a syscon phandle followed by the ATU index
 * and the inbound flag:
 *
 *   <propname> = <&pcie0_atu 16 1>;
 *
 * Use &pcie1_atu for the second PCIe controller. Linux only uses the
 * last 16 ATUs (indices 16-31) by default.
 *
 * linkedsemi_pcie_atu_info_init() parses the named property into
 * syscon_atu, atu_idx and inbound.
 *
 * linkedsemi_pcie_atu_config_inbound() programs the inbound ATU region
 * referenced by info with the given ctrl1/ctrl2, target, base and limit
 * addresses, and enables it.
 *
 * linkedsemi_pcie_atu_config_outbound() programs the outbound ATU region
 * referenced by info for the given function, type, message code, local
 * address, PCIe address and size, and enables it.
 *
 * linkedsemi_pcie_atu_update_outbound_msg() updates the message type,
 * target address and tag substitution fields of an outbound ATU region
 * without reprogramming the whole window.
 *
 * linkedsemi_pcie_atu_disable() disables the ATU region referenced by
 * info.
 */

int linkedsemi_pcie_atu_info_init(struct device *dev,
				  struct pcie_atu_info *info,
				  const char *propname);
int linkedsemi_pcie_atu_config_inbound(struct pcie_atu_info *info,
				       u32 ctrl1, u32 ctrl2,
				       u64 target_addr, u64 base_addr,
				       u64 limit_addr);
int linkedsemi_pcie_atu_config_outbound(struct pcie_atu_info *info,
					u8 function, u32 type, u8 code,
					u64 local_addr, u64 pcie_addr,
					u64 size);
int linkedsemi_pcie_atu_update_outbound_msg(struct pcie_atu_info *info,
					    u32 type, u64 target_addr, u8 tag);
int linkedsemi_pcie_atu_disable(struct pcie_atu_info *info);
int linkedsemi_pcie_msi_info_init(struct device *dev,
				  struct pcie_msi_info *info);
int linkedsemi_pcie_msi_raise_irq(struct pcie_msi_info *info);
void linkedsemi_pcie_msi_clean_up(struct pcie_msi_info *info);

struct dma_chan *linkedsemi_pcie_dma_request_chan(struct device *dev,
						  bool write);
struct dma_chan *linkedsemi_pcie_dma_request_chan_by_name(struct device *dev,
							  const char *name);
void linkedsemi_pcie_dma_release_chan(struct dma_chan *chan);
int linkedsemi_pcie_dma_transfer(struct dma_chan *chan, phys_addr_t dst,
				 phys_addr_t src, size_t len,
				 dma_async_tx_callback callback,
				 void *callback_param,
				 struct completion *completion_ptr);

#endif /* __LINKEDSEMI_PCIE_HELPER_H */
