# SPDX-License-Identifier: GPL-2.0
obj-$(CONFIG_MCTP_PCIE_LINKEDSEMI) += linkedsemi-pcie-mctp.o
obj-$(CONFIG_ESPI_VW_LINKEDSEMI) += linkedsemi-espi-vw.o
obj-$(CONFIG_PCC_LINKEDSEMI) += linkedsemi-pcc.o
obj-$(CONFIG_MMBI_LINKEDSEMI) += linkedsemi-mmbi.o
obj-$(CONFIG_ESPI_MMBI_LINKEDSEMI) += linkedsemi-espi-mmbi.o
obj-$(CONFIG_PCIE_MMBI_LINKEDSEMI) += linkedsemi-pcie-mmbi.o
obj-$(CONFIG_LINKEDSEMI_SYSC) += linkedsemi-sysc.o
obj-$(CONFIG_CLK_LS2010) += ../../clk/linkedsemi/clk_ls2010.o
obj-$(CONFIG_GPIO_LINKEDSEMI) += ../../gpio/linkedsemi/gpio_linkedsemi.o
obj-$(CONFIG_PINCTRL_LS2010) += ../../pinctrl/linkedsemi/pinctrl_ls2010.o
obj-$(CONFIG_RESET_LS2010) += ../../reset/reset-ls2010.o
obj-$(CONFIG_MMC_SDHCI_OF_DWCMSHC_LS2010) += ../../mmc/host/sdhci-of-dwcmshc-ls2010.o
obj-$(CONFIG_DWMAC_LS2010) += ../../net/ethernet/stmicro/stmmac/dwmac-ls2010.o
obj-$(CONFIG_JTAG_LS2010) += ../../jtag/linkedsemi-jtag-ls2010.o

CFLAGS_linkedsemi-pcie-mctp.o := -I$(srctree)/drivers/pci/controller/dwc -I$(srctree)/drivers/dma/dw-edma
