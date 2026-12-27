#include <linux/clk.h>
#include <linux/compiler.h>
#include <linux/ptr_ring.h>
#include <linux/err.h>
#include <linux/miscdevice.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/list_sort.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_pci.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/pci.h>
#include <linux/pci_regs.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/resource.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/poll.h>
#include <linux/dma-mapping.h>
#include <linux/property.h>
#include <linux/rtnetlink.h>
#include <linux/sizes.h>
#include <linux/log2.h>
#if IS_ENABLED(CONFIG_MCTP_TRANSPORT_PCIE_VDM)
#include <linux/mctp-pcie-vdm.h>
#endif
#include <uapi/linux/poll.h>
#include <uapi/linux/aspeed-mctp.h>
#include "linkedsemi-pcie-helper.h"
#define MCTP_RX_FIFO_CTRL_OFFSET 0x0
#define MCTP_RX_FIFO_POP_BIT BIT(6)
#define MCTP_RX_FIFO_WCLR_BIT BIT(7)
#define MCTP_RX_FIFO_RCLR_BIT BIT(8)
#define MCTP_RX_FIFO_WARN_LEVEL_OFFSET 0x3c
/* PCIE0_MCTP_FIFO_WARN_LEVEL_REG: bits [9:4] (SDK reg_pipe_sys.h mask 0x3f0) */
#define MCTP_RX_FIFO_WARN_LEVEL_MASK GENMASK(9, 4)
#define MCTP_RX_FIFO_WARN_LEVEL_SHIFT 4
#define MCTP_RX_ATU_MATCH_MASK_OFFSET 0x40
#define MCTP_RX_FIFO_DATA0_OFFSET 0x44
#define MCTP_RX_DATA0_ROUTE_TYPE_MASK GENMASK(2,0)
#define MCTP_RX_DATA0_LENGTH_HIGH_MASK GENMASK(1,0)
#define MCTP_RX_FIFO_DATA1_OFFSET 0x48
#define MCTP_RX_FIFO_INT_OFFSET 0x4c
#define MCTP_RX_FIFO_INT_STT_MASK GENMASK(20,18)
#define MCTP_RX_FIFO_FULL_INT_STT_BIT BIT(18)
#define MCTP_RX_FIFO_EMPTY_INT_STT_BIT BIT(19)
#define MCTP_RX_FIFO_WARN_LEVEL_INT_STT_BIT BIT(20)
#define MCTP_RX_FIFO_FULL_INT_MASK BIT(12)
#define MCTP_RX_FIFO_EMPTY_INT_MASK BIT(13)
#define MCTP_RX_FIFO_WARN_LEVEL_INT_MASK BIT(14)
#define MCTP_RX_FIFO_LEVEL_MASK GENMASK(5,0)
#define CBUF_INCR_512 8
#define CBUF_INCR_SIZE(incr) (2U << (incr))
#define RX_CBUF_INCR CBUF_INCR_512

#define LS_PCIE_MCTP_ATU_REGION_SIZE SZ_4K
#define PCIE_ATU_TYPE_MSG 0x10
#define PCIE_IN_ATU_FUZZY_TYPE_MATCH_EN BIT(27)
#define PCIE_IN_ATU_SINGLE_ADDR_LOC_TRANS_EN BIT(23)
#define PCIE_IN_ATU_MSG_TYPE_MATCH_EN BIT(13)
#define LS_PCIE_MCTP_MSG_CODE 0x7f

#define PCIE_VDM_HDR_SIZE 16
#define LS_PCIE_MCTP_MTU 256
#define PCIE_VDM_DATA_SIZE_DW (LS_PCIE_MCTP_MTU / 4)
#define PCIE_VDM_HDR_SIZE_DW (PCIE_VDM_HDR_SIZE / 4)
#define PCIE_MCTP_MIN_PACKET_SIZE (PCIE_VDM_HDR_SIZE + 4)

#define MCTP_MSG_TYPE_CONTROL 0x00
#define MCTP_MSG_TYPE_SPDM 0x05
#define MCTP_MSG_TYPE_BASE_LAST MCTP_MSG_TYPE_SPDM
#define MCTP_MSG_TYPE_VDM_PCI 0x7e
#define MCTP_MSG_TYPE_MASK GENMASK(6, 0)
#define MCTP_PAYLOAD_TYPE_OFFSET 0
#define MCTP_PAYLOAD_VENDOR_OFFSET 1
#define MCTP_PAYLOAD_VDM_TYPE_OFFSET 3
#define MCTP_HDR_DST_EID_OFFSET 13
#define MCTP_HDR_SRC_EID_OFFSET 14
#define MCTP_TRANSPORT_HDR_SIZE 4
#define MCTP_TAG_OWNER BIT(3)
#define MCTP_CTRL_HDR_RQ BIT(7)
#define MCTP_CTRL_CMD_SET_ENDPOINT_ID 0x01
#define MCTP_CTRL_CMD_GET_ENDPOINT_ID 0x02
#define MCTP_CTRL_CMD_ENDPOINT_DISCOVERY 0x0c
#define MCTP_CTRL_CC_SUCCESS 0x00
#define PCIE_VDM_ROUTE_TYPE_MASK GENMASK(2, 0)

#define MCTP_EID_INFO_MAX 256
#define MCTP_PAYLOAD_SIZE(hdr) (4*(((((uint8_t *)hdr)[2] & MCTP_RX_DATA0_LENGTH_HIGH_MASK) << 8) | ((uint8_t *)hdr)[3]))

/*
 * 一条报文能落到 rx_pkt 里的最大字节数：hdr[2] 起是 cbuf 里的 header[8:15] + payload，
 * 即 (16 - 8) + MTU。length 字段是 10 bit（最大 4092 字节），不夹住会直接写穿 rx_pkt。
 */
#define MCTP_RX_MAX_LEN ((PCIE_VDM_HDR_SIZE - 8) + LS_PCIE_MCTP_MTU)

static bool mctp_dbg_pkts;
module_param_named(dbg_pkts, mctp_dbg_pkts, bool, 0644);
MODULE_PARM_DESC(dbg_pkts, "Print every RX/TX MCTP packet as hex (very verbose, S2 bring-up only)");

enum mctp_pcie_vdm_route_type {
	MCTP_PCIE_VDM_ROUTE_TO_RC = 0,
	MCTP_PCIE_VDM_ROUTE_BY_ID = 2,
	MCTP_PCIE_VDM_BROADCAST_FROM_RC = 3,
};

enum mctp_address_type {
	MCTP_GENERIC_ADDR_FORMAT = 0,
	MCTP_EXTENDED_ADDR_FORMAT = 1
};

union mctp_eid_data_info {
	struct aspeed_mctp_eid_info eid_info;
	struct aspeed_mctp_eid_ext_info eid_ext_info;
};

struct ls_mctp_endpoint {
	struct list_head link;
	union mctp_eid_data_info data;
};

struct ls_pcie_mctp;
struct ls_pcie_mctp_client;

struct mctp_pcie_payload {
	u32 payload[PCIE_VDM_DATA_SIZE_DW];
};

struct mctp_pcie_tx_packet {
	struct list_head head;
	struct mctp_pcie_payload *payload;
	dma_addr_t payload_dma_addr;
	u32 hdr[PCIE_VDM_HDR_SIZE_DW];
	u32 size;
};

struct mctp_pcie_rx_packet {
	struct list_head head;
	struct ls_pcie_mctp *priv;
	u32 hdr[PCIE_VDM_HDR_SIZE_DW];
	u32 payload[PCIE_VDM_DATA_SIZE_DW];
};

struct ls_mctp_type_handler {
	u8 mctp_type;
	u16 pci_vendor_id;
	u16 vdm_type;
	u16 vdm_mask;
	struct ls_pcie_mctp_client *client;
	struct list_head link;
};

struct ls_pcie_mctp_client {
	struct kref ref;
	struct list_head head;
	struct list_head rx_q;
	struct ls_pcie_mctp *priv;
	wait_queue_head_t wait_queue;
};

struct ls_pcie_mctp {
	struct device *dev;
	struct regmap *syscon_rx;
	struct regmap *syscon_bdf;
	struct pcie_atu_info msgd_inbound;
	struct pcie_atu_info msgd_outbound;
	u64 msgd_tx_addr;
	struct dma_chan *dma_write_chan;
	struct task_struct *tx_thread;
	void *rx_circular_buffer;
	dma_addr_t rx_dma_handle;
	struct ls_pcie_mctp_client *default_client;
#if IS_ENABLED(CONFIG_MCTP_TRANSPORT_PCIE_VDM)
	struct ls_pcie_mctp_client *ndev_client;
	struct net_device *ndev;
#endif
	wait_queue_head_t tx_thread_wait_queue;
	struct miscdevice mctp_miscdev;
	struct completion tx_completion;
	struct list_head clients;
	struct list_head mctp_type_handlers;
	struct list_head tx_q;
	struct list_head rx_packet_free_list;
	struct list_head endpoints;
	size_t endpoints_count;
	struct mutex endpoints_lock;
	spinlock_t clients_lock;
	u32 bdf_reg_offset;
	u32 rx_buffer_size;
	u32 rx_reg_offset;
	u16 rx_ring_count;
	u16 rx_idx;
	int irq;
	u8 eid;
	u8 eid_filter;
	bool eid_filter_enable;
	bool stopping;
};

static void ls_pcie_mctp_client_free(struct kref *ref)
{
	struct ls_pcie_mctp_client *client =
		container_of(ref, struct ls_pcie_mctp_client, ref);

	kfree(client);
}

static struct ls_pcie_mctp_client *
ls_mctp_client_create(struct ls_pcie_mctp *priv)
{
	struct ls_pcie_mctp_client *client;
	unsigned long flags;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return NULL;

	kref_init(&client->ref);
	client->priv = priv;
	INIT_LIST_HEAD(&client->head);
	INIT_LIST_HEAD(&client->rx_q);
	init_waitqueue_head(&client->wait_queue);

	spin_lock_irqsave(&priv->clients_lock, flags);
	list_add_tail(&client->head, &priv->clients);
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	return client;
}

static void ls_mctp_client_delete(struct ls_pcie_mctp_client *client)
{
	struct ls_pcie_mctp *priv = client->priv;
	struct mctp_pcie_rx_packet *rx_pkt, *rx_tmp;
	struct ls_mctp_type_handler *handler, *handler_tmp;
	unsigned long flags;

	spin_lock_irqsave(&priv->clients_lock, flags);
	list_del(&client->head);
	if (priv->default_client == client)
		priv->default_client = NULL;
#if IS_ENABLED(CONFIG_MCTP_TRANSPORT_PCIE_VDM)
	if (priv->ndev_client == client)
		priv->ndev_client = NULL;
#endif
	list_for_each_entry_safe(handler, handler_tmp,
				 &priv->mctp_type_handlers, link) {
		if (handler->client == client) {
			list_del(&handler->link);
			kfree(handler);
		}
	}
	list_for_each_entry_safe(rx_pkt, rx_tmp, &client->rx_q, head) {
		list_del_init(&rx_pkt->head);
		list_add_tail(&rx_pkt->head, &priv->rx_packet_free_list);
	}
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	kref_put(&client->ref, ls_pcie_mctp_client_free);
}

static struct mctp_pcie_tx_packet *
ls_mctp_alloc_tx_packet(struct ls_pcie_mctp *priv, gfp_t gfp)
{
	struct mctp_pcie_tx_packet *tx_packet;

	tx_packet = kzalloc(sizeof(*tx_packet), gfp);
	if (!tx_packet)
		return ERR_PTR(-ENOMEM);

	tx_packet->payload = dma_alloc_coherent(priv->dev,
						sizeof(*tx_packet->payload),
						&tx_packet->payload_dma_addr,
						gfp);
	if (!tx_packet->payload) {
		kfree(tx_packet);
		return ERR_PTR(-ENOMEM);
	}

	return tx_packet;
}

static void ls_mctp_free_tx_packet(struct ls_pcie_mctp *priv,
				   struct mctp_pcie_tx_packet *tx_packet)
{
	dma_free_coherent(priv->dev, sizeof(*tx_packet->payload),
			  tx_packet->payload, tx_packet->payload_dma_addr);
	kfree(tx_packet);
}

static void ls_mctp_queue_tx_packet(struct ls_pcie_mctp *priv,
				    struct mctp_pcie_tx_packet *tx_packet)
{
	unsigned long flags;

	spin_lock_irqsave(&priv->clients_lock, flags);
	list_add_tail(&tx_packet->head, &priv->tx_q);
	spin_unlock_irqrestore(&priv->clients_lock, flags);
	wake_up_interruptible(&priv->tx_thread_wait_queue);
}

/*
 * Match ASPEED char-device behavior: when an own EID has been configured,
 * fill the source EID in the MCTP transport header for non-control
 * messages. Control messages are left alone so discovery can use the
 * source EID supplied by userspace.
 */
static void ls_mctp_apply_tx_eid(struct ls_pcie_mctp *priv,
				 struct mctp_pcie_tx_packet *tx_packet)
{
	u8 eid = READ_ONCE(priv->eid);

	if (eid && tx_packet->size &&
	    ((u8 *)tx_packet->payload->payload)[MCTP_PAYLOAD_TYPE_OFFSET] !=
		    MCTP_MSG_TYPE_CONTROL)
		((u8 *)tx_packet->hdr)[MCTP_HDR_SRC_EID_OFFSET] = eid;
}

static int ls_pcie_mctp_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct platform_device *pdev = to_platform_device(misc->parent);
	struct ls_pcie_mctp *priv = platform_get_drvdata(pdev);
	struct ls_pcie_mctp_client *client;

	client = ls_mctp_client_create(priv);
	if (!client) {
		dev_err(priv->dev, "Failed to allocate memory for client\n");
		return -ENOMEM;
	}

	file->private_data = client;
	return 0;
}

static int ls_pcie_mctp_release(struct inode *inode, struct file *file)
{
	ls_mctp_client_delete(file->private_data);
	return 0;
}

static ssize_t ls_pcie_mctp_read(struct file *file, char __user *buf,
				size_t count, loff_t *ppos)
{
	struct ls_pcie_mctp_client *client = file->private_data;
	struct ls_pcie_mctp *priv = client->priv;
	struct mctp_pcie_rx_packet *rx_pkt;
	ssize_t ret;
	unsigned long flags;

	if (count < PCIE_MCTP_MIN_PACKET_SIZE)
		return -EINVAL;

	/* hdr[] 与 payload[] 在结构体里连续存放，一次拷出即可 */
	if (count > PCIE_VDM_HDR_SIZE + LS_PCIE_MCTP_MTU)
		count = PCIE_VDM_HDR_SIZE + LS_PCIE_MCTP_MTU;
	ret = count;

	/*
	 * 必须先在锁内 list_empty() 再 list_first_entry()：
	 * list_first_entry() 对空链表不会返回 NULL，只会算出 head 的容器地址，
	 * 原来的 if (!rx_pkt) 判断永远不成立，队列空时会拿伪指针去 copy_to_user。
	 * 同时改为「先从队列摘下、再在锁外拷贝」，避免两个读者拿到同一份报文。
	 */
	spin_lock_irqsave(&priv->clients_lock, flags);
	if (list_empty(&client->rx_q)) {
		spin_unlock_irqrestore(&priv->clients_lock, flags);
		return -EAGAIN;
	}
	rx_pkt = list_first_entry(&client->rx_q, struct mctp_pcie_rx_packet, head);
	list_del_init(&rx_pkt->head);
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	if (copy_to_user(buf, rx_pkt->hdr, count)) {
		dev_err(priv->dev, "Failed to copy data to user\n");
		ret = -EFAULT;
	}

	/*
	 * 无论拷贝成功与否都要归还到 free_list，否则读失败一次就永久漏一个槽，
	 * rx_ring_count 个包之后 IRQ 里的 list_first_entry() 会拿到伪指针。
	 */
	spin_lock_irqsave(&priv->clients_lock, flags);
	list_add_tail(&rx_pkt->head, &priv->rx_packet_free_list);
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	return ret;
}

static ssize_t ls_pcie_mctp_write(struct file *file, const char __user *buf,
				 size_t count, loff_t *ppos)
{
	struct ls_pcie_mctp_client *client = file->private_data;
	struct ls_pcie_mctp *priv = client->priv;
	struct mctp_pcie_tx_packet *tx_packet;
	int ret;

	if (count < PCIE_MCTP_MIN_PACKET_SIZE)
		return -EINVAL;

	/* 上限 = 16 字节头 + MTU，用类型求 sizeof，不要拿未初始化的指针去 sizeof */
	if (count > PCIE_VDM_HDR_SIZE + LS_PCIE_MCTP_MTU)
		return -ENOSPC;

	tx_packet = ls_mctp_alloc_tx_packet(priv, GFP_KERNEL);
	if (IS_ERR(tx_packet)) {
		dev_err(priv->dev, "Failed to allocate TX packet\n");
		return PTR_ERR(tx_packet);
	}

	/*
	 * ATU 在 header substitute 模式下自己生成 4DW 头，DMA 搬的只有 data payload，
	 * 所以这里必须是 count - PCIE_VDM_HDR_SIZE。
	 * 原来写 count 会让 TLP 的 LENGTH 多出 4 个 DW，且满包(256B)时 DMA 会读过
	 * 256B 的 payload 分配区 16 字节。
	 */
	tx_packet->size = count - PCIE_VDM_HDR_SIZE;
	//TODO update packet header if needed

	if (copy_from_user(&tx_packet->hdr, buf, PCIE_VDM_HDR_SIZE)) {
		ret = -EFAULT;
		goto free_tx_packet;
	}
	if (copy_from_user(tx_packet->payload->payload, buf + PCIE_VDM_HDR_SIZE,
			   count - PCIE_VDM_HDR_SIZE)) {
		ret = -EFAULT;
		goto free_tx_packet;
	}

	ls_mctp_apply_tx_eid(priv, tx_packet);
	ls_mctp_queue_tx_packet(priv, tx_packet);
	return count;

free_tx_packet:
	ls_mctp_free_tx_packet(priv, tx_packet);
	return ret;
}

static int ls_mctp_filter_eid(struct ls_pcie_mctp *priv, void __user *userbuf)
{
	struct aspeed_mctp_filter_eid eid;
	unsigned long flags;

	if (copy_from_user(&eid, userbuf, sizeof(eid))) {
		dev_err(priv->dev, "copy from user failed\n");
		return -EFAULT;
	}

	/*
	 * LS2010 has no documented hardware equivalent of ASPEED's
	 * ASPEED_MCTP_CTRL.MATCHING_EID, so implement FILTER_EID in software
	 * on the RX path using the MCTP transport header destination EID.
	 */
	spin_lock_irqsave(&priv->clients_lock, flags);
	if (eid.enable) {
		priv->eid_filter = eid.eid;
		WRITE_ONCE(priv->eid_filter_enable, true);
	} else {
		WRITE_ONCE(priv->eid_filter_enable, false);
	}
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	return 0;
}

/* 只有 ioctl 一个调用者，regmap 出错时返回错误码，不要 BUG_ON 掉整个内核 */
static int _get_bdf(struct ls_pcie_mctp *priv, u16 *bdf)
{
    u32 val[2];
    int err;

    err = regmap_read(priv->syscon_bdf, priv->bdf_reg_offset, &val[0]);
    if (err)
        return err;
    err = regmap_read(priv->syscon_bdf, priv->bdf_reg_offset + 8, &val[1]);
    if (err)
        return err;

    *bdf = ((val[0] & 0xff) << 8) | ((val[1] & 0x1f) << 3);
    return 0;
}

static int ls_mctp_get_bdf(struct ls_pcie_mctp *priv, void __user *userbuf)
{
	struct aspeed_mctp_get_bdf bdf;
	u16 bdf_val;
	int ret;

	ret = _get_bdf(priv, &bdf_val);
	if (ret)
		return ret;
	bdf.bdf = bdf_val;

	if (copy_to_user(userbuf, &bdf, sizeof(bdf))) {
		dev_err(priv->dev, "copy to user failed\n");
		return -EFAULT;
	}
	return 0;
}

static int ls_mctp_get_medium_id(struct ls_pcie_mctp *priv, void __user *userbuf)
{
	struct aspeed_mctp_get_medium_id id = { 0x09 }; /* PCIe revision 2.0 */

	if (copy_to_user(userbuf, &id, sizeof(id))) {
		dev_err(priv->dev, "copy to user failed\n");
		return -EFAULT;
	}
	return 0;
}

static int ls_mctp_get_mtu(struct ls_pcie_mctp *priv, void __user *userbuf)
{
	struct aspeed_mctp_get_mtu id = { LS_PCIE_MCTP_MTU };

	if (copy_to_user(userbuf, &id, sizeof(id))) {
		dev_err(priv->dev, "copy to user failed\n");
		return -EFAULT;
	}
	return 0;
}

static int ls_mctp_register_default_handler(struct ls_pcie_mctp_client *client)
{
	struct ls_pcie_mctp *priv = client->priv;
	int ret = 0;
    unsigned long flags;
	spin_lock_irqsave(&priv->clients_lock, flags);

	if (!priv->default_client)
		priv->default_client = client;
	else if (priv->default_client != client)
		ret = -EBUSY;

	spin_unlock_irqrestore(&priv->clients_lock, flags);

	return ret;
}

static int ls_mctp_add_type_handler(struct ls_pcie_mctp_client *client,
				    u8 mctp_type, u16 pci_vendor_id,
				    u16 vdm_type, u16 vdm_mask)
{
	struct ls_pcie_mctp *priv = client->priv;
	struct ls_mctp_type_handler *handler, *new_handler;
	unsigned long flags;
	int ret = 0;

	if (mctp_type <= MCTP_MSG_TYPE_BASE_LAST) {
		/* Vendor, type and type mask must be zero for types 0-5 */
		if (pci_vendor_id != 0 || vdm_type != 0 || vdm_mask != 0)
			return -EINVAL;
	} else if (mctp_type == MCTP_MSG_TYPE_VDM_PCI) {
		/* For Vendor Defined PCI type the vendor ID must be nonzero */
		if (pci_vendor_id == 0 || pci_vendor_id == 0xffff)
			return -EINVAL;
	} else {
		return -EINVAL;
	}

	new_handler = kzalloc(sizeof(*new_handler), GFP_KERNEL);
	if (!new_handler)
		return -ENOMEM;
	new_handler->mctp_type = mctp_type;
	new_handler->pci_vendor_id = pci_vendor_id;
	new_handler->vdm_type = vdm_type & vdm_mask;
	new_handler->vdm_mask = vdm_mask;
	new_handler->client = client;

	spin_lock_irqsave(&priv->clients_lock, flags);
	list_for_each_entry(handler, &priv->mctp_type_handlers, link) {
		if (handler->mctp_type == new_handler->mctp_type &&
		    handler->pci_vendor_id == new_handler->pci_vendor_id &&
		    handler->vdm_type == new_handler->vdm_type) {
			if (handler->client != new_handler->client)
				ret = -EBUSY;
			kfree(new_handler);
			goto out_unlock;
		}
	}
	list_add_tail(&new_handler->link, &priv->mctp_type_handlers);
out_unlock:
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	return ret;
}

static int ls_mctp_remove_type_handler(struct ls_pcie_mctp_client *client,
				       u8 mctp_type, u16 pci_vendor_id,
				       u16 vdm_type, u16 vdm_mask)
{
	struct ls_pcie_mctp *priv = client->priv;
	struct ls_mctp_type_handler *handler, *tmp;
	unsigned long flags;
	int ret = -EINVAL;

	vdm_type &= vdm_mask;

	spin_lock_irqsave(&priv->clients_lock, flags);
	list_for_each_entry_safe(handler, tmp, &priv->mctp_type_handlers,
				 link) {
		if (handler->client == client &&
		    handler->mctp_type == mctp_type &&
		    handler->pci_vendor_id == pci_vendor_id &&
		    handler->vdm_type == vdm_type) {
			list_del(&handler->link);
			kfree(handler);
			ret = 0;
			break;
		}
	}
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	return ret;
}

static int ls_mctp_register_type_handler(struct ls_pcie_mctp_client *client,
				  void __user *userbuf)
{
	struct ls_pcie_mctp *priv = client->priv;
	struct aspeed_mctp_type_handler_ioctl handler;

	if (copy_from_user(&handler, userbuf, sizeof(handler))) {
		dev_err(priv->dev, "copy from user failed\n");
		return -EFAULT;
	}

	return ls_mctp_add_type_handler(client, handler.mctp_type,
					handler.pci_vendor_id,
					handler.vendor_type,
					handler.vendor_type_mask);
}

static int ls_mctp_unregister_type_handler(struct ls_pcie_mctp_client *client,
				    void __user *userbuf)
{
	struct ls_pcie_mctp *priv = client->priv;
	struct aspeed_mctp_type_handler_ioctl handler;

	if (copy_from_user(&handler, userbuf, sizeof(handler))) {
		dev_err(priv->dev, "copy from user failed\n");
		return -EFAULT;
	}
	return ls_mctp_remove_type_handler(client, handler.mctp_type,
					   handler.pci_vendor_id,
					   handler.vendor_type,
					   handler.vendor_type_mask);
}

static int ls_mctp_get_eid_info(struct ls_pcie_mctp *priv, void __user *userbuf,
				enum mctp_address_type addr_format)
{
	struct aspeed_mctp_get_eid_info get_eid;
	struct ls_mctp_endpoint *endpoint;
	void *user_ptr;
	size_t count = 0;
	size_t count_to_copy;
	int ret = 0;

	if (copy_from_user(&get_eid, userbuf, sizeof(get_eid))) {
		dev_err(priv->dev, "copy from user failed\n");
		return -EFAULT;
	}

	mutex_lock(&priv->endpoints_lock);

	if (get_eid.count == 0) {
		count = priv->endpoints_count;
		goto out_unlock;
	}

	user_ptr = u64_to_user_ptr(get_eid.ptr);
	count_to_copy = min_t(size_t, get_eid.count, priv->endpoints_count);
	list_for_each_entry(endpoint, &priv->endpoints, link) {
		if (endpoint->data.eid_info.eid < get_eid.start_eid)
			continue;
		if (count >= count_to_copy)
			break;

		if (addr_format == MCTP_EXTENDED_ADDR_FORMAT)
			ret = copy_to_user(&((struct aspeed_mctp_eid_ext_info *)
					     user_ptr)[count],
					   &endpoint->data,
					   sizeof(struct aspeed_mctp_eid_ext_info));
		else
			ret = copy_to_user(&((struct aspeed_mctp_eid_info *)
					     user_ptr)[count],
					   &endpoint->data,
					   sizeof(struct aspeed_mctp_eid_info));

		if (ret) {
			dev_err(priv->dev, "copy to user failed\n");
			ret = -EFAULT;
			goto out_unlock;
		}
		count++;
	}

out_unlock:
	get_eid.count = count;
	if (copy_to_user(userbuf, &get_eid, sizeof(get_eid))) {
		dev_err(priv->dev, "copy to user failed\n");
		ret = -EFAULT;
	}

	mutex_unlock(&priv->endpoints_lock);
	return ret;
}

static int ls_mctp_eid_info_cmp(void *priv, const struct list_head *a,
				const struct list_head *b)
{
	struct ls_mctp_endpoint *endpoint_a;
	struct ls_mctp_endpoint *endpoint_b;

	if (a == b)
		return 0;

	endpoint_a = list_entry(a, struct ls_mctp_endpoint, link);
	endpoint_b = list_entry(b, struct ls_mctp_endpoint, link);

	if (endpoint_a->data.eid_info.eid < endpoint_b->data.eid_info.eid)
		return -1;
	if (endpoint_a->data.eid_info.eid > endpoint_b->data.eid_info.eid)
		return 1;
	return 0;
}

static void ls_mctp_eid_info_list_remove(struct list_head *list)
{
	struct ls_mctp_endpoint *endpoint, *tmp;

	list_for_each_entry_safe(endpoint, tmp, list, link) {
		list_del(&endpoint->link);
		kfree(endpoint);
	}
}

static bool ls_mctp_eid_info_list_valid(struct list_head *list)
{
	struct ls_mctp_endpoint *endpoint, *next;

	list_for_each_entry(endpoint, list, link) {
		if (list_is_last(&endpoint->link, list))
			break;
		next = list_next_entry(endpoint, link);
		/* duplicated eids */
		if (next->data.eid_info.eid == endpoint->data.eid_info.eid)
			return false;
	}

	return true;
}

static int ls_mctp_set_eid_info(struct ls_pcie_mctp *priv, void __user *userbuf,
				enum mctp_address_type addr_format)
{
	struct list_head list = LIST_HEAD_INIT(list);
	struct aspeed_mctp_set_eid_info set_eid;
	struct ls_mctp_endpoint *endpoint;
	void *user_ptr;
	u16 bdf = 0;
	bool bdf_valid;
	u8 eid = 0;
	size_t i;
	int ret = 0;

	if (copy_from_user(&set_eid, userbuf, sizeof(set_eid))) {
		dev_err(priv->dev, "copy from user failed\n");
		return -EFAULT;
	}

	if (set_eid.count > MCTP_EID_INFO_MAX)
		return -EINVAL;

	bdf_valid = _get_bdf(priv, &bdf) == 0;
	user_ptr = u64_to_user_ptr(set_eid.ptr);
	for (i = 0; i < set_eid.count; i++) {
		endpoint = kzalloc(sizeof(*endpoint), GFP_KERNEL);
		if (!endpoint) {
			ret = -ENOMEM;
			goto out;
		}

		if (addr_format == MCTP_EXTENDED_ADDR_FORMAT)
			ret = copy_from_user(&endpoint->data,
					     &((struct aspeed_mctp_eid_ext_info *)
					       user_ptr)[i],
					     sizeof(struct aspeed_mctp_eid_ext_info));
		else
			ret = copy_from_user(&endpoint->data,
					     &((struct aspeed_mctp_eid_info *)
					       user_ptr)[i],
					     sizeof(struct aspeed_mctp_eid_info));

		if (ret) {
			dev_err(priv->dev, "copy from user failed\n");
			kfree(endpoint);
			ret = -EFAULT;
			goto out;
		}

		/* Detect self EID */
		if (bdf_valid && endpoint->data.eid_info.bdf == bdf) {
			/*
			 * Use smallest EID with matching BDF. On some platforms
			 * there could be multiple endpoints with the same BDF.
			 */
			if (eid == 0 || endpoint->data.eid_info.eid < eid)
				eid = endpoint->data.eid_info.eid;
		}

		list_add_tail(&endpoint->link, &list);
	}

	list_sort(NULL, &list, ls_mctp_eid_info_cmp);
	if (!ls_mctp_eid_info_list_valid(&list)) {
		ret = -EINVAL;
		goto out;
	}

	mutex_lock(&priv->endpoints_lock);
	if (list_empty(&priv->endpoints))
		list_splice_init(&list, &priv->endpoints);
	else
		list_swap(&list, &priv->endpoints);
	priv->endpoints_count = set_eid.count;
	WRITE_ONCE(priv->eid, eid);
	mutex_unlock(&priv->endpoints_lock);
out:
	ls_mctp_eid_info_list_remove(&list);
	return ret;
}

static int ls_mctp_set_own_eid(struct ls_pcie_mctp *priv, void __user *userbuf)
{
	struct aspeed_mctp_set_own_eid data;

	if (copy_from_user(&data, userbuf, sizeof(data))) {
		dev_err(priv->dev, "copy from user failed\n");
		return -EFAULT;
	}
	WRITE_ONCE(priv->eid, data.eid);
	return 0;
}

static long ls_pcie_mctp_ioctl(struct file *file,unsigned int cmd,unsigned long arg)
{
    struct ls_pcie_mctp_client *client = file->private_data;
    struct ls_pcie_mctp *priv = client->priv;
    void __user *userbuf = (void __user *)arg;
    int ret = 0;
	switch (cmd) {
	case ASPEED_MCTP_IOCTL_FILTER_EID:
		ret = ls_mctp_filter_eid(priv, userbuf);
	break;

	case ASPEED_MCTP_IOCTL_GET_BDF:
		ret = ls_mctp_get_bdf(priv, userbuf);
	break;

	case ASPEED_MCTP_IOCTL_GET_MEDIUM_ID:
		ret = ls_mctp_get_medium_id(priv, userbuf);
	break;

	case ASPEED_MCTP_IOCTL_GET_MTU:
		ret = ls_mctp_get_mtu(priv, userbuf);
	break;

	case ASPEED_MCTP_IOCTL_REGISTER_DEFAULT_HANDLER:
		ret = ls_mctp_register_default_handler(client);
	break;

	case ASPEED_MCTP_IOCTL_REGISTER_TYPE_HANDLER:
		ret = ls_mctp_register_type_handler(client, userbuf);
	break;

	case ASPEED_MCTP_IOCTL_UNREGISTER_TYPE_HANDLER:
		ret = ls_mctp_unregister_type_handler(client, userbuf);
	break;

	case ASPEED_MCTP_IOCTL_GET_EID_INFO:
		ret = ls_mctp_get_eid_info(priv, userbuf, MCTP_GENERIC_ADDR_FORMAT);
	break;

	case ASPEED_MCTP_IOCTL_GET_EID_EXT_INFO:
		ret = ls_mctp_get_eid_info(priv, userbuf, MCTP_EXTENDED_ADDR_FORMAT);
	break;

	case ASPEED_MCTP_IOCTL_SET_EID_INFO:
		ret = ls_mctp_set_eid_info(priv, userbuf, MCTP_GENERIC_ADDR_FORMAT);
	break;

	case ASPEED_MCTP_IOCTL_SET_EID_EXT_INFO:
		ret = ls_mctp_set_eid_info(priv, userbuf, MCTP_EXTENDED_ADDR_FORMAT);
	break;

	case ASPEED_MCTP_IOCTL_SET_OWN_EID:
		ret = ls_mctp_set_own_eid(priv, userbuf);
	break;

	default:
		dev_err(priv->dev, "Command not found\n");
		ret = -ENOTTY;
	}
    return ret;
}

static __poll_t ls_pcie_mctp_poll(struct file *file, struct poll_table_struct *pt)
{
	struct ls_pcie_mctp_client *client = file->private_data;
	struct ls_pcie_mctp *priv = client->priv;
	unsigned long flags;
	__poll_t ret = 0;

	poll_wait(file, &client->wait_queue, pt);

	spin_lock_irqsave(&priv->clients_lock, flags);
	if (!list_empty(&client->rx_q))
		ret |= POLLIN;
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	return ret | POLLOUT;
}

#if IS_ENABLED(CONFIG_MCTP_TRANSPORT_PCIE_VDM)
static int ls_mctp_pcie_vdm_op_send_pkt(struct device *dev, u8 *data,
					size_t size)
{
	struct ls_pcie_mctp *priv = dev_get_drvdata(dev);
	struct mctp_pcie_tx_packet *tx_packet;

	if (!priv)
		return -ENODEV;
	if (READ_ONCE(priv->stopping))
		return -ENODEV;
	if (!size || size > LS_PCIE_MCTP_MTU)
		return -EMSGSIZE;

	tx_packet = ls_mctp_alloc_tx_packet(priv, GFP_ATOMIC);
	if (IS_ERR(tx_packet))
		return PTR_ERR(tx_packet);

	memcpy(tx_packet->hdr, data, PCIE_VDM_HDR_SIZE);
	memcpy(tx_packet->payload->payload, data + PCIE_VDM_HDR_SIZE, size);
	tx_packet->size = size;

	ls_mctp_apply_tx_eid(priv, tx_packet);
	ls_mctp_queue_tx_packet(priv, tx_packet);
	return 0;
}

static u8 *ls_mctp_pcie_vdm_op_recv_pkt(struct device *dev)
{
	struct ls_pcie_mctp *priv = dev_get_drvdata(dev);
	struct mctp_pcie_rx_packet *rx_pkt;
	struct ls_pcie_mctp_client *client;
	unsigned long flags;
	u8 *hdr;
	u16 len_dw;

	if (!priv)
		return ERR_PTR(-ENODEV);

	for (;;) {
		rx_pkt = NULL;
		spin_lock_irqsave(&priv->clients_lock, flags);
		client = priv->ndev_client;
		if (client && !list_empty(&client->rx_q)) {
			rx_pkt = list_first_entry(&client->rx_q,
						  struct mctp_pcie_rx_packet,
						  head);
			list_del_init(&rx_pkt->head);
		}
		spin_unlock_irqrestore(&priv->clients_lock, flags);

		if (!rx_pkt)
			return ERR_PTR(-ETIME);

		hdr = (u8 *)rx_pkt->hdr;
		len_dw = ((hdr[2] & MCTP_RX_DATA0_LENGTH_HIGH_MASK) << 8) |
			 hdr[3];
		if (!len_dw || len_dw > LS_PCIE_MCTP_MTU / 4) {
			dev_warn_ratelimited(priv->dev,
					     "mctppci: dropping RX packet with invalid length %u DW\n",
					     len_dw);
			spin_lock_irqsave(&priv->clients_lock, flags);
			list_add_tail(&rx_pkt->head, &priv->rx_packet_free_list);
			spin_unlock_irqrestore(&priv->clients_lock, flags);
			continue;
		}

		return hdr;
	}
}

static void ls_mctp_pcie_vdm_op_free_pkt(void *packet)
{
	struct mctp_pcie_rx_packet *rx_pkt =
		container_of(packet, struct mctp_pcie_rx_packet, hdr);
	struct ls_pcie_mctp *priv = rx_pkt->priv;
	unsigned long flags;

	if (WARN_ON_ONCE(!priv))
		return;

	spin_lock_irqsave(&priv->clients_lock, flags);
	list_add_tail(&rx_pkt->head, &priv->rx_packet_free_list);
	spin_unlock_irqrestore(&priv->clients_lock, flags);
}

static struct ls_pcie_mctp_client *
ls_mctp_pcie_vdm_take_client(struct ls_pcie_mctp *priv,
			     struct ls_pcie_mctp_client *match)
{
	struct ls_pcie_mctp_client *client = NULL;
	unsigned long flags;

	spin_lock_irqsave(&priv->clients_lock, flags);
	if (priv->ndev_client &&
	    (!match || priv->ndev_client == match)) {
		client = priv->ndev_client;
		priv->ndev_client = NULL;
	}
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	return client;
}

static void ls_mctp_pcie_vdm_op_uninit(struct device *dev)
{
	struct ls_pcie_mctp *priv = dev_get_drvdata(dev);
	struct ls_pcie_mctp_client *client;

	if (!priv)
		return;

	client = ls_mctp_pcie_vdm_take_client(priv, NULL);
	if (client)
		ls_mctp_client_delete(client);
}

static const struct mctp_pcie_vdm_ops ls_mctp_pcie_vdm_ops = {
	.send_packet = ls_mctp_pcie_vdm_op_send_pkt,
	.recv_packet = ls_mctp_pcie_vdm_op_recv_pkt,
	.free_packet = ls_mctp_pcie_vdm_op_free_pkt,
	.uninit = ls_mctp_pcie_vdm_op_uninit,
};

static int ls_mctp_pcie_vdm_register(struct ls_pcie_mctp *priv)
{
	struct ls_pcie_mctp_client *client;
	struct net_device *ndev;
	unsigned long flags;
	int ret;

	/*
	 * Use a dedicated MCTP client as the netdev fallback handler, matching
	 * the AST2700 driver: typed char-device handlers still get their own
	 * message types, and everything else is delivered to AF_MCTP.
	 */
	client = ls_mctp_client_create(priv);
	if (!client)
		return -ENOMEM;

	ret = ls_mctp_register_default_handler(client);
	if (ret) {
		dev_err(priv->dev, "Failed to register default MCTP client: %d\n",
			ret);
		ls_mctp_client_delete(client);
		return ret;
	}

	spin_lock_irqsave(&priv->clients_lock, flags);
	priv->ndev_client = client;
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	ndev = mctp_pcie_vdm_add_dev(priv->dev, &ls_mctp_pcie_vdm_ops, NULL);
	if (IS_ERR(ndev)) {
		ret = PTR_ERR(ndev);
		dev_err(priv->dev, "Failed to add MCTP PCIe VDM device: %d\n",
			ret);
		/*
		 * register_netdevice() may run ndo_uninit() on failure, which
		 * has already detached and freed our client. Only delete it if
		 * it is still attached to priv->ndev_client.
		 */
		client = ls_mctp_pcie_vdm_take_client(priv, client);
		if (client)
			ls_mctp_client_delete(client);
		return ret;
	}

	priv->ndev = ndev;

	/* LS2010 supports up to LS_PCIE_MCTP_MTU bytes of MCTP message. */
	rtnl_lock();
	ndev->max_mtu = LS_PCIE_MCTP_MTU + MCTP_TRANSPORT_HDR_SIZE;
	rtnl_unlock();

	return 0;
}
#endif

static void ls_pcie_mctp_remove(struct platform_device *pdev)
{
	struct ls_pcie_mctp *priv = platform_get_drvdata(pdev);

	WRITE_ONCE(priv->stopping, true);
	regmap_write(priv->syscon_rx,
		     priv->rx_reg_offset + MCTP_RX_FIFO_INT_OFFSET, 0);
	if (priv->irq)
		devm_free_irq(priv->dev, priv->irq, priv);

#if IS_ENABLED(CONFIG_MCTP_TRANSPORT_PCIE_VDM)
	if (priv->ndev) {
		mctp_pcie_vdm_set_carrier(priv->ndev, false);
		mctp_pcie_vdm_remove_dev(priv->ndev);
		priv->ndev = NULL;
	}
#endif

	kthread_stop(priv->tx_thread);
	misc_deregister(&priv->mctp_miscdev);
	mutex_lock(&priv->endpoints_lock);
	ls_mctp_eid_info_list_remove(&priv->endpoints);
	priv->endpoints_count = 0;
	mutex_unlock(&priv->endpoints_lock);
	linkedsemi_pcie_dma_release_chan(priv->dma_write_chan);
	linkedsemi_pcie_atu_disable(&priv->msgd_outbound);
	linkedsemi_pcie_atu_disable(&priv->msgd_inbound);
	dma_unmap_single(priv->dev, priv->rx_dma_handle, priv->rx_buffer_size,
			 DMA_FROM_DEVICE);
}

static const struct file_operations ls_pcie_mctp_fops = {
	.owner = THIS_MODULE,
	.open = ls_pcie_mctp_open,
	.release = ls_pcie_mctp_release,
	.read = ls_pcie_mctp_read,
	.write = ls_pcie_mctp_write,
	.unlocked_ioctl = ls_pcie_mctp_ioctl,
	.poll = ls_pcie_mctp_poll,
};

static struct ls_pcie_mctp_client *
ls_mctp_find_handler_locked(struct ls_pcie_mctp *priv,
			    struct mctp_pcie_rx_packet *rx_pkt,
			    u16 payload_len)
{
	struct ls_mctp_type_handler *handler;
	struct ls_pcie_mctp_client *client = NULL;
	u8 *payload = (u8 *)rx_pkt->payload;
	u8 mctp_type;
	u16 vendor = 0;
	u16 vdm_type = 0;

	lockdep_assert_held(&priv->clients_lock);

	if (!payload_len)
		return NULL;

	mctp_type = payload[MCTP_PAYLOAD_TYPE_OFFSET];
	if (mctp_type == MCTP_MSG_TYPE_VDM_PCI) {
		if (payload_len <
		    MCTP_PAYLOAD_VDM_TYPE_OFFSET + sizeof(u16))
			return NULL;
		vendor = get_unaligned_le16(&payload[MCTP_PAYLOAD_VENDOR_OFFSET]);
		vdm_type = get_unaligned_le16(&payload[MCTP_PAYLOAD_VDM_TYPE_OFFSET]);
	}

	list_for_each_entry(handler, &priv->mctp_type_handlers, link) {
		if (handler->mctp_type == mctp_type &&
		    handler->pci_vendor_id == vendor &&
		    handler->vdm_type == (vdm_type & handler->vdm_mask)) {
			client = handler->client;
			break;
		}
	}

	return client;
}

static bool ls_mctp_eid_filtered(struct ls_pcie_mctp *priv,
				 struct mctp_pcie_rx_packet *rx_pkt)
{
	unsigned long flags;
	bool filtered;

	spin_lock_irqsave(&priv->clients_lock, flags);
	filtered = priv->eid_filter_enable &&
		   ((u8 *)rx_pkt->hdr)[MCTP_HDR_DST_EID_OFFSET] !=
			   priv->eid_filter;
	spin_unlock_irqrestore(&priv->clients_lock, flags);

	return filtered;
}

static void ls_mctp_dispatch_rx_packet(struct ls_pcie_mctp *priv,
				       struct mctp_pcie_rx_packet *rx_pkt,
				       u16 payload_len)
{
	struct ls_pcie_mctp_client *client;
	unsigned long flags;

	spin_lock_irqsave(&priv->clients_lock, flags);

	client = ls_mctp_find_handler_locked(priv, rx_pkt, payload_len);
	if (!client)
		client = priv->default_client;

	if (!client) {
		list_add_tail(&rx_pkt->head, &priv->rx_packet_free_list);
		spin_unlock_irqrestore(&priv->clients_lock, flags);
		return;
	}

	kref_get(&client->ref);
	list_add_tail(&rx_pkt->head, &client->rx_q);
	spin_unlock_irqrestore(&priv->clients_lock, flags);

#if IS_ENABLED(CONFIG_MCTP_TRANSPORT_PCIE_VDM)
	if (priv->ndev)
		mctp_pcie_vdm_receive_packet(priv->ndev);
#endif

	wake_up_interruptible(&client->wait_queue);
	kref_put(&client->ref, ls_pcie_mctp_client_free);
}

static void print_rx_pkt(struct device *dev, struct mctp_pcie_rx_packet *rx_pkt)
{
    uint8_t *hdr = (uint8_t *)rx_pkt->hdr;
    uint8_t *payload = (uint8_t *)rx_pkt->payload;

    printk(KERN_INFO "mctp rx"
        "  %2.2x %2.2x %2.2x %2.2x"
        "  %2.2x %2.2x %2.2x %2.2x"
        "  %2.2x %2.2x %2.2x %2.2x"
        "  %2.2x %2.2x %2.2x %2.2x",
        hdr[0], hdr[1], hdr[2], hdr[3],
        hdr[4], hdr[5], hdr[6], hdr[7],
        hdr[8], hdr[9], hdr[10], hdr[11],
        hdr[12], hdr[13], hdr[14], hdr[15]);
    /* hdr 的 length 字段与实际收包长度不一定一致，打印时按 payload 容量夹住，避免越界读 */
    for (int i = 0; i < min_t(u32, MCTP_PAYLOAD_SIZE(hdr), LS_PCIE_MCTP_MTU); i++) {
        printk(KERN_CONT " %2.2x", payload[i]);
    }
    printk(KERN_CONT "\n");
}

static void print_tx_pkt(struct device *dev, struct mctp_pcie_tx_packet *tx_pkt)
{
    uint8_t *hdr = (uint8_t *)tx_pkt->hdr;
    uint8_t *payload = (uint8_t *)tx_pkt->payload;

    printk(KERN_INFO "mctp tx"
        "  %2.2x %2.2x %2.2x %2.2x"
        "  %2.2x %2.2x %2.2x %2.2x"
        "  %2.2x %2.2x %2.2x %2.2x"
        "  %2.2x %2.2x %2.2x %2.2x",
        hdr[0], hdr[1], hdr[2], hdr[3],
        hdr[4], hdr[5], hdr[6], hdr[7],
        hdr[8], hdr[9], hdr[10], hdr[11],
        hdr[12], hdr[13], hdr[14], hdr[15]);
    for (int i = 0; i < tx_pkt->size; i++) {
        printk(KERN_CONT " %2.2x", payload[i]);
    }
    printk(KERN_CONT "\n");
}

#if defined(DEBUG_MCTP_DISCOVERY)
static int ls_mctp_queue_ctrl_response(struct ls_pcie_mctp *priv,
                                       struct mctp_pcie_rx_packet *rx_pkt,
                                       u16 rx_data_len)
{
    struct device *pcie_dev = priv->dev;
    struct mctp_pcie_tx_packet *tx_pkt;
    unsigned long flags;
    u8 *req_hdr;
    u8 *req_data;
    u8 *resp_hdr;
    u8 *resp_data;
    u8 cmd;
    u32 resp_data_len;

    req_hdr = (u8 *)rx_pkt->hdr;
    req_data = (u8 *)rx_pkt->payload;
    if ((req_data[0] & MCTP_MSG_TYPE_MASK) != MCTP_MSG_TYPE_CONTROL) {
        dev_err(priv->dev, "Invalid message type\n");
        return 0;
    }

    if (!(req_data[1] & MCTP_CTRL_HDR_RQ)) {
        dev_err(priv->dev, "Invalid control header request: 0x%2.2x\n", req_data[1]);
        return 0;
    }

    cmd = req_data[2];
    if (cmd != MCTP_CTRL_CMD_ENDPOINT_DISCOVERY
        && cmd != MCTP_CTRL_CMD_SET_ENDPOINT_ID
        && cmd != MCTP_CTRL_CMD_GET_ENDPOINT_ID) {
        dev_err(priv->dev, "Invalid command\n");
        return 0;
    }

    tx_pkt = kzalloc(sizeof(*tx_pkt), GFP_ATOMIC);
    if (!tx_pkt) {
        dev_err(priv->dev, "Failed to allocate memory for tx packet\n");
        return -ENOMEM;
    }

    /*
     * Always allocate the full fixed-size payload: the memset below and the
     * TX thread's dma_free_coherent() both use sizeof(*tx_pkt->payload).
     * Allocating only rx_data_len bytes would overflow on the memset and free
     * with a mismatched size.
     */
    tx_pkt->payload = dma_alloc_coherent(pcie_dev, sizeof(*tx_pkt->payload),
                                         &tx_pkt->payload_dma_addr,
                                         GFP_ATOMIC);
    if (!tx_pkt->payload) {
        dev_err(priv->dev, "Failed to allocate memory for tx payload\n");
        kfree(tx_pkt);
        return -ENOMEM;
    }

    memcpy(tx_pkt->hdr, rx_pkt->hdr, sizeof(tx_pkt->hdr));
    resp_hdr = (u8 *)tx_pkt->hdr;
    resp_data = (u8 *)tx_pkt->payload->payload;
    memset(resp_data, 0, sizeof(*tx_pkt->payload));

    /* target bdf */
    resp_hdr[4] = req_hdr[8];
    resp_hdr[5] = req_hdr[9];
    resp_hdr[8] = req_hdr[4];
    resp_hdr[9] = req_hdr[5];

    /* MCTP transport header */
    resp_hdr[13] = req_hdr[14]; /* dst eid */
    resp_hdr[14] = 0;
    resp_hdr[15] &= ~MCTP_TAG_OWNER;

    /* MCTP control header */
    resp_data[0] = req_data[0];
    resp_data[1] = req_data[1] & ~MCTP_CTRL_HDR_RQ;
    resp_data[2] = req_data[2];
    resp_data[3] = MCTP_CTRL_CC_SUCCESS;

    resp_hdr[0] &= ~MCTP_RX_DATA0_ROUTE_TYPE_MASK;
    if (cmd == MCTP_CTRL_CMD_SET_ENDPOINT_ID) {
        /*
         * rx_data_len 是 MCTP payload 长度：4 字节 control 头 + command data。
         * Set Endpoint ID 的 command data 第一个字节就是新 EID，这里只需要
         * 确认它存在。
         */
        if (rx_data_len >= 5 && req_data[4] != 0) {
            priv->eid = req_data[4];
        }
        resp_hdr[0] |= MCTP_PCIE_VDM_ROUTE_BY_ID;
        resp_hdr[6] = 0x10;
        resp_data[4] = 0x00;
        resp_data[5] = priv->eid;
        resp_data[6] = 0x00;
        resp_data[7] = 0x00;
        resp_data_len = 8;
        dev_info(priv->dev, "MCTP_CTRL_CMD_SET_ENDPOINT_ID: own_eid=%d\n", priv->eid);
    } else if (cmd == MCTP_CTRL_CMD_GET_ENDPOINT_ID) {
        resp_hdr[0] |= MCTP_PCIE_VDM_ROUTE_BY_ID;
        resp_hdr[6] = 0x10;
        resp_data[4] = 0x00;
        resp_data[5] = 0x00;
        resp_data[6] = 0x00;
        resp_data[7] = 0x00;
        resp_data_len = 8;
    } else if (cmd == MCTP_CTRL_CMD_ENDPOINT_DISCOVERY) {
        /* Route discovery response to Root Complex (R_RC = 0). */
        resp_hdr[0] |= MCTP_PCIE_VDM_ROUTE_TO_RC;
        resp_data_len = 4;
    }

    tx_pkt->size = resp_data_len;
    resp_hdr[3] = resp_data_len / 4;

    print_tx_pkt(priv->dev, tx_pkt);
    spin_lock_irqsave(&priv->clients_lock, flags);
    list_add_tail(&tx_pkt->head, &priv->tx_q);
    spin_unlock_irqrestore(&priv->clients_lock, flags);
    wake_up_interruptible(&priv->tx_thread_wait_queue);

    return 0;
}
#endif /* DEBUG_MCTP_DISCOVERY */

/*
 * 清中断的方式待硬件确认：D:\文档 里只有 DWC 的 PCIe 手册，没有这块 MCTP
 * 胶合寄存器的规格说明，所以不臆造清位定义。这里把刚读到的值原样写回：
 *   - 若该寄存器是 W1C，写 1 即清掉已置位的 status；
 *   - 若 status 是只读或随 FIFO 水位自动清零，写回也不会破坏 mask 位
 *     （写回去的 mask 正是刚读到的值）。
 * 回片实测若发现中断反复触发，先确认这一点，再改成显式清位。
 */
static void ls_mctp_ack_irq(struct ls_pcie_mctp *priv, u32 int_reg)
{
    int err = regmap_write(priv->syscon_rx,
                           priv->rx_reg_offset + MCTP_RX_FIFO_INT_OFFSET, int_reg);

    if (err)
        dev_err_ratelimited(priv->dev, "MCTP IRQ: ack failed (%d)\n", err);
}

static irqreturn_t ls_pcie_mctp_irq(int irq, void *arg)
{
    struct ls_pcie_mctp *priv = arg;
    irqreturn_t ret = IRQ_NONE;
    int budget = 64;    /* 防止 status 不清时在中断里活锁 */
    int err;

    if (READ_ONCE(priv->stopping))
        return IRQ_NONE;

    while (budget--) {
        struct mctp_pcie_rx_packet *rx_pkt = NULL;
        u32 int_reg;
        u8 fifo_lvl;

        err = regmap_read(priv->syscon_rx,
                          priv->rx_reg_offset + MCTP_RX_FIFO_INT_OFFSET, &int_reg);
        if (err) {
            dev_err_ratelimited(priv->dev, "MCTP IRQ: read status failed (%d)\n", err);
            break;
        }

        fifo_lvl = int_reg & MCTP_RX_FIFO_LEVEL_MASK;

        /*
         * 退出条件同时看 status 和 FIFO 水位：ack 挪到本轮 drain 之后才写，
         * 期间新到包的 status 位可能被这次写 1 一起清掉；只要水位非 0 就说明
         * FIFO 里还有包，下一轮继续 drain，不会漏中断。
         */
        if ((int_reg & MCTP_RX_FIFO_INT_STT_MASK) == 0 && !fifo_lvl)
            break;

        ret = IRQ_HANDLED;

        if (int_reg & MCTP_RX_FIFO_FULL_INT_STT_BIT)
            dev_warn_ratelimited(priv->dev, "MCTP RX FIFO full, packet(s) lost\n");

        for (u8 drain_cnt = fifo_lvl; drain_cnt; drain_cnt--) {
            void *slot;
            u32 hdr0, hdr1;
            u16 length;
            unsigned long flags;

            /*
             * 取一个空闲节点。free_list 空了也必须继续 pop FIFO，否则硬件
             * 队列不前进、中断永远清不掉。原来的 list_first_entry() +
             * BUG_ON(!rx_pkt) 在空链表时拿到的是 head 的容器地址（非 NULL），
             * BUG_ON 不会触发，会直接往伪指针里写。
             */
            spin_lock_irqsave(&priv->clients_lock, flags);
            if (list_empty(&priv->rx_packet_free_list)) {
                rx_pkt = NULL;
            } else {
                rx_pkt = list_first_entry(&priv->rx_packet_free_list,
                                          struct mctp_pcie_rx_packet, head);
                list_del_init(&rx_pkt->head);
            }
            spin_unlock_irqrestore(&priv->clients_lock, flags);

            err = regmap_read(priv->syscon_rx,
                              priv->rx_reg_offset + MCTP_RX_FIFO_DATA0_OFFSET, &hdr0);
            if (err)
                goto rx_pkt_put;
            hdr0 = be32_to_cpu(hdr0);

            err = regmap_read(priv->syscon_rx,
                              priv->rx_reg_offset + MCTP_RX_FIFO_DATA1_OFFSET, &hdr1);
            if (err)
                goto rx_pkt_put;
            hdr1 = be32_to_cpu(hdr1);

            err = regmap_write(priv->syscon_rx,
                               priv->rx_reg_offset + MCTP_RX_FIFO_CTRL_OFFSET,
                               MCTP_RX_FIFO_POP_BIT);
            if (err)
                goto rx_pkt_put;

            length = MCTP_PAYLOAD_SIZE((uint8_t *)&hdr0) + 8;
            if (length > MCTP_RX_MAX_LEN) {
                dev_warn_ratelimited(priv->dev,
                        "MCTP RX: bogus length %u, truncated to %u\n",
                        length, MCTP_RX_MAX_LEN);
                length = MCTP_RX_MAX_LEN;
            }

            slot = (u8 *)priv->rx_circular_buffer + priv->rx_idx * CBUF_INCR_SIZE(RX_CBUF_INCR);
            dma_sync_single_for_cpu(priv->dev,
                    priv->rx_dma_handle + priv->rx_idx * CBUF_INCR_SIZE(RX_CBUF_INCR),
                    CBUF_INCR_SIZE(RX_CBUF_INCR), DMA_FROM_DEVICE);
            if (rx_pkt) {
                rx_pkt->hdr[0] = hdr0;
                rx_pkt->hdr[1] = hdr1;
                /* hdr[2] 起连续存放 header[8:15] + payload，正好填满 hdr[16B] + payload[256B] */
                memcpy(&rx_pkt->hdr[2], slot, length);
            }
            dma_sync_single_for_device(priv->dev,
                    priv->rx_dma_handle + priv->rx_idx * CBUF_INCR_SIZE(RX_CBUF_INCR),
                    CBUF_INCR_SIZE(RX_CBUF_INCR), DMA_FROM_DEVICE);

            /* 丢包也要推进软件索引，否则和硬件写指针彻底错位 */
            priv->rx_idx = (priv->rx_idx + 1) % priv->rx_ring_count;

            if (!rx_pkt) {
                dev_warn_ratelimited(priv->dev, "MCTP RX: no free slot, packet dropped\n");
                continue;
            }

            if (ls_mctp_eid_filtered(priv, rx_pkt)) {
                spin_lock_irqsave(&priv->clients_lock, flags);
                list_add_tail(&rx_pkt->head, &priv->rx_packet_free_list);
                spin_unlock_irqrestore(&priv->clients_lock, flags);
                rx_pkt = NULL;
                continue;
            }

            if (mctp_dbg_pkts)
                print_rx_pkt(priv->dev, rx_pkt);

#if defined(DEBUG_MCTP_DISCOVERY)
            if (length >= 8)
                ls_mctp_queue_ctrl_response(priv, rx_pkt, length - 8);
#endif

            /* dispatch 接管 rx_pkt（入队或还回 free_list） */
            ls_mctp_dispatch_rx_packet(priv, rx_pkt,
                                       length > 8 ? length - 8 : 0);
            rx_pkt = NULL;
            continue;

rx_pkt_put:
            /*
             * FIFO 读/弹出失败：rx_pkt 已从 free_list 摘出但还没交给
             * dispatch，还回 free_list，避免泄漏。
             */
            if (rx_pkt) {
                spin_lock_irqsave(&priv->clients_lock, flags);
                list_add_tail(&rx_pkt->head, &priv->rx_packet_free_list);
                spin_unlock_irqrestore(&priv->clients_lock, flags);
                rx_pkt = NULL;
            }
            break;
        }

        if (err) {
            dev_err_ratelimited(priv->dev, "MCTP IRQ: FIFO access failed (%d)\n", err);
            break;
        }

        /*
         * drain 之后再 ack：ack 放前面时，W1C 会连带清掉 drain 期间新到包
         * 刚置起的 status。ack 写回的是本轮读到的值，只清本轮已知的
         * status 位；新到包的 status 即使被一起清掉，下一轮也会因为水位
         * 非 0 继续 drain。
         */
        if (int_reg & MCTP_RX_FIFO_INT_STT_MASK)
            ls_mctp_ack_irq(priv, int_reg);

        /*
         * 本轮一个包都没有（FIFO 空：只有 EMPTY/FULL 或粘滞状态位）：ack 后
         * 直接退出，避免状态位清不掉时在中断里空转到 budget 耗尽。
         */
        if (!fifo_lvl)
            break;
    }

    return ret;
}

static void mctp_pkt_tx(struct ls_pcie_mctp *priv, struct mctp_pcie_tx_packet *tx_pkt)
{
#if 0
    tx_pkt->hdr[2] = 0x5aa50000;
    tx_pkt->hdr[3] = 0x00005aa5;
    tx_pkt->size = 256;
    for (int i = 0; i < tx_pkt->size / 4; i++) {
        tx_pkt->payload->payload[i] = 0x10000000 + i;
    }
#endif
    u32 type = PCIE_ATU_TYPE_MSG |
               (tx_pkt->hdr[0] & MCTP_RX_DATA0_ROUTE_TYPE_MASK);
    u64 target_addr = ((u64)cpu_to_be32(tx_pkt->hdr[2]) << 32) |
                      cpu_to_be32(tx_pkt->hdr[3]);
    int ret;

    /*
     * 回片验证 S2 用：把「驱动看到的头」和「真正送进 ATU / eDMA 的字段」一起打出来。
     * 注意用户态那 16 字节头只有下面这几项会生效，其余（length、msg code）由 ATU 生成。
     */
    if (mctp_dbg_pkts) {
        dev_info(priv->dev,
                 "mctp tx: route=%u tag=%u lwr=0x%08x upr=0x%08x dma_len=%u tlp_len=%u\n",
                 (u32)(type & PCIE_VDM_ROUTE_TYPE_MASK), ((u8 *)tx_pkt->hdr)[6],
                 tx_pkt->hdr[3], tx_pkt->hdr[2], tx_pkt->size,
                 PCIE_VDM_HDR_SIZE + tx_pkt->size);
        print_tx_pkt(priv->dev, tx_pkt);
    }

    ret = linkedsemi_pcie_atu_update_outbound_msg(&priv->msgd_outbound,
                                                  type, target_addr,
                                                  ((u8 *)tx_pkt->hdr)[6]);
    if (ret)
        dev_err(priv->dev, "Failed to update MSGD outbound ATU: %d\n", ret);

    linkedsemi_pcie_dma_transfer(priv->dma_write_chan, priv->msgd_tx_addr,
                                 tx_pkt->payload_dma_addr, tx_pkt->size,
                                 NULL, NULL, &priv->tx_completion);
}

static inline bool tx_trigger_condition(struct ls_pcie_mctp *priv)
{
    return !list_empty(&priv->tx_q);
}

static int tx_thread_func(void *param)
{
    struct ls_pcie_mctp *priv = (struct ls_pcie_mctp *)param;
    struct device *pcie_dev = priv->dev;
    unsigned long flags;
    dev_dbg(priv->dev, "MCTP TX thread started\n");
    while(!kthread_should_stop()){
        /*
         * init_waitqueue_head() 已挪到 probe（kthread_run 之前）。
         * 这里如果条件里不带 kthread_should_stop()，队列为空时线程会一直睡在
         * wait_event 里，kthread_stop() 只能把任务置醒一次，醒来发现条件不成立
         * 又睡回去，rmmod 时 kthread_stop() 就永久卡住。
         */
        wait_event_interruptible(priv->tx_thread_wait_queue,
                tx_trigger_condition(priv) || kthread_should_stop());
        if (kthread_should_stop())
            break;
        if(tx_trigger_condition(priv)) {
            struct mctp_pcie_tx_packet *cur_tx;
            spin_lock_irqsave(&priv->clients_lock, flags);
            cur_tx = list_first_entry(&priv->tx_q, struct mctp_pcie_tx_packet, head);
            list_del(&cur_tx->head);
            spin_unlock_irqrestore(&priv->clients_lock, flags);
            dev_dbg(priv->dev, "MCTP TX thread woke up\n");
            mctp_pkt_tx(priv, cur_tx);
            dma_free_coherent(pcie_dev, sizeof(*cur_tx->payload), cur_tx->payload, cur_tx->payload_dma_addr);
            kfree(cur_tx);
        }
    }
    return 0;
}

static int ls_pcie_mctp_probe(struct platform_device *pdev)
{
    struct device *dev = &pdev->dev;
    struct ls_pcie_mctp *priv;
    struct mctp_pcie_rx_packet *rx_pkt;
    unsigned int offset;
    u64 limit_addr;
    int ret, irq, order;

    priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
    if (!priv)
        return -ENOMEM;

    ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
    if (ret)
        return dev_err_probe(dev, ret, "Failed to set DMA mask\n");

    priv->syscon_rx = syscon_regmap_lookup_by_phandle_args(dev->of_node,
                                                          "syscon-rx", 1,
                                                          &offset);
    if (IS_ERR(priv->syscon_rx))
        return dev_err_probe(dev, PTR_ERR(priv->syscon_rx),
                             "Failed to get syscon-rx\n");
    priv->rx_reg_offset = offset;

    priv->syscon_bdf = syscon_regmap_lookup_by_phandle_args(dev->of_node,
                                                           "syscon-bdf", 1,
                                                           &offset);
    if (IS_ERR(priv->syscon_bdf))
        return dev_err_probe(dev, PTR_ERR(priv->syscon_bdf),
                             "Failed to get syscon-bdf\n");
    priv->bdf_reg_offset = offset;

    ret = linkedsemi_pcie_atu_info_init(dev, &priv->msgd_inbound,
                                        "msgd-inbound");
    if (ret)
        return ret;

    ret = linkedsemi_pcie_atu_info_init(dev, &priv->msgd_outbound,
                                        "msgd-outbound");
    if (ret)
        return ret;

    ret = device_property_read_u64(dev, "msgd-tx-addr", &priv->msgd_tx_addr);
    if (ret)
        return dev_err_probe(dev, ret, "Failed to read msgd-tx-addr\n");

    irq = platform_get_irq(pdev, 0);
    if (irq < 0) {
        dev_err(dev, "cannot get irq\n");
        return irq;
    }

    priv->dev = dev;
    platform_set_drvdata(pdev, priv);

    if (of_property_read_u32(dev->of_node, "linkedsemi,rx-buffer-size",
                             &priv->rx_buffer_size))
        priv->rx_buffer_size = LS_PCIE_MCTP_ATU_REGION_SIZE;

    /*
     * Default to 4K, but allow the board DTS to choose a real cbuf size.
     * The size must be a power of two and a whole number of 512-byte cbuf
     * slots, otherwise the hardware write pointer and the software ring
     * index cannot match.
     */
    if (priv->rx_buffer_size < CBUF_INCR_SIZE(RX_CBUF_INCR) ||
        !IS_ALIGNED(priv->rx_buffer_size, CBUF_INCR_SIZE(RX_CBUF_INCR)) ||
        !is_power_of_2(priv->rx_buffer_size)) {
        dev_err(dev,
                "invalid rx-buffer-size %u (must be a power of two and a multiple of %u)\n",
                priv->rx_buffer_size, CBUF_INCR_SIZE(RX_CBUF_INCR));
        return -EINVAL;
    }

    order = get_order(priv->rx_buffer_size);
    priv->rx_circular_buffer = (void *)devm_get_free_pages(dev, GFP_KERNEL,
                                                           order);
    if (!priv->rx_circular_buffer) {
        dev_err(dev, "Failed to remap MCTP RX buffer\n");
        return -ENOMEM;
    }

    priv->rx_idx = 0;
    priv->rx_ring_count = priv->rx_buffer_size / CBUF_INCR_SIZE(RX_CBUF_INCR);

    /*
     * 回片第一眼要看的数字：cbuf 窗口大小和槽数。
     * 默认取 4K，可用 linkedsemi,rx-buffer-size 覆盖；ATU size /
     * dma_map 长度 / 槽数三者必须一致。
     */
    dev_info(dev, "MCTP RX: cbuf=%u bytes, cbuf_incr=%u, slots=%u, bdf_off=0x%x\n",
             priv->rx_buffer_size, CBUF_INCR_SIZE(RX_CBUF_INCR),
             priv->rx_ring_count, priv->bdf_reg_offset);

    rx_pkt = devm_kzalloc(dev, priv->rx_ring_count * sizeof(*rx_pkt),
                          GFP_KERNEL);
    if (!rx_pkt) {
        dev_err(dev, "Failed to allocate rx packet buffer\n");
        return -ENOMEM;
    }
    INIT_LIST_HEAD(&priv->rx_packet_free_list);
    for (int i = 0; i < priv->rx_ring_count; i++) {
        rx_pkt[i].priv = priv;
        list_add_tail(&rx_pkt[i].head, &priv->rx_packet_free_list);
    }

    priv->rx_dma_handle = dma_map_single(dev, priv->rx_circular_buffer,
                                         priv->rx_buffer_size, DMA_FROM_DEVICE);
    if (dma_mapping_error(dev, priv->rx_dma_handle)) {
        dev_err(dev, "Failed to map MCTP RX buffer DMA\n");
        return -ENOMEM;
    }

    limit_addr = ((u64)priv->rx_dma_handle + priv->rx_buffer_size - 1) &
                 ~0xfULL;
    limit_addr |= RX_CBUF_INCR;
    ret = linkedsemi_pcie_atu_config_inbound(&priv->msgd_inbound,
                                             PCIE_ATU_TYPE_MSG,
                                             PCIE_IN_ATU_FUZZY_TYPE_MATCH_EN |
                                             PCIE_IN_ATU_SINGLE_ADDR_LOC_TRANS_EN |
                                             PCIE_IN_ATU_MSG_TYPE_MATCH_EN,
                                             priv->rx_dma_handle, 0,
                                             limit_addr);
    if (ret) {
        dev_err(dev, "Failed to set MSGD inbound ATU\n");
        goto dma_ummap;
    }

    ret = linkedsemi_pcie_atu_config_outbound(&priv->msgd_outbound, 0,
                                              PCIE_ATU_TYPE_MSG,
                                              LS_PCIE_MCTP_MSG_CODE,
                                              priv->msgd_tx_addr, 0,
                                              priv->rx_buffer_size);
    if (ret) {
        dev_err(dev, "Failed to set MSGD outbound ATU\n");
        goto clear_ib_atu;
    }

    priv->dma_write_chan = linkedsemi_pcie_dma_request_chan(dev, true);
    if (IS_ERR(priv->dma_write_chan)) {
        ret = PTR_ERR(priv->dma_write_chan);
        dev_err(dev, "Failed to request DMA write channel\n");
        goto clear_ob_atu;
    }

    /*
     * 所有队列/锁/等待队列必须在 misc_register() 之前初始化：
     * misc_register() 之后 /dev 节点立刻可被打开，用户态 open() + write() 会
     * 在 tx_q / clients_lock 还没初始化时就去 list_add_tail()、spin_lock()。
     */
    INIT_LIST_HEAD(&priv->clients);
    INIT_LIST_HEAD(&priv->mctp_type_handlers);
    INIT_LIST_HEAD(&priv->tx_q);
    INIT_LIST_HEAD(&priv->endpoints);
    mutex_init(&priv->endpoints_lock);
    spin_lock_init(&priv->clients_lock);
    init_waitqueue_head(&priv->tx_thread_wait_queue);

    priv->mctp_miscdev.parent = priv->dev;
    priv->mctp_miscdev.minor = MISC_DYNAMIC_MINOR;
    priv->mctp_miscdev.name = devm_kasprintf(dev, GFP_KERNEL,
                                             "linkedsemi-mctp@%x",
                                             priv->rx_reg_offset);
    if (!priv->mctp_miscdev.name) {
        ret = -ENOMEM;
        goto release_dma_chan;
    }
    priv->mctp_miscdev.fops = &ls_pcie_mctp_fops;
    ret = misc_register(&priv->mctp_miscdev);
    if (ret) {
        dev_err(dev, "Failed to register miscdev\n");
        goto release_dma_chan;
    }

    ret = devm_request_irq(dev, irq, ls_pcie_mctp_irq, IRQF_SHARED,
                           dev_name(dev), priv);
    if (ret) {
        dev_err(dev, "cannot request irq\n");
        goto unregister_miscdev;
    }
    priv->irq = irq;

    regmap_write(priv->syscon_rx,
                 priv->rx_reg_offset + MCTP_RX_ATU_MATCH_MASK_OFFSET,
                 0xffffffff);
    regmap_write(priv->syscon_rx,
                 priv->rx_reg_offset + MCTP_RX_FIFO_CTRL_OFFSET,
                 MCTP_RX_FIFO_WCLR_BIT | MCTP_RX_FIFO_RCLR_BIT);
    /*
     * WARN_LEVEL 字段在 bits[9:4]（mask 0x3f0），该寄存器低 4 位是
     * PCIE_AUX_INT_RAW_2/STA_2，必须用 update_bits 只改本字段。
     * 手册（pcie0_reg318）：复位值 0，比较关系为 "fifo > warn level"，
     * 所以写 0 表示 FIFO 非空（> 0，至少 1 条消息）就触发 warn 中断。
     * 显式清 0，避免依赖复位值或 bootloader 残留配置。
     */
    regmap_update_bits(priv->syscon_rx,
                       priv->rx_reg_offset + MCTP_RX_FIFO_WARN_LEVEL_OFFSET,
                       MCTP_RX_FIFO_WARN_LEVEL_MASK, 0);
    regmap_write(priv->syscon_rx,
                 priv->rx_reg_offset + MCTP_RX_FIFO_INT_OFFSET,
                 MCTP_RX_FIFO_WARN_LEVEL_INT_MASK);

    priv->tx_thread = kthread_run(tx_thread_func, priv,
                                  "ls_pcie_mctp_tx_thread@%x",
                                  priv->rx_reg_offset);
    if (IS_ERR(priv->tx_thread)) {
        dev_err(dev, "Failed to create tx thread\n");
        ret = PTR_ERR(priv->tx_thread);
        goto free_irq;
    }

#if IS_ENABLED(CONFIG_MCTP_TRANSPORT_PCIE_VDM)
    ret = ls_mctp_pcie_vdm_register(priv);
    if (ret) {
        kthread_stop(priv->tx_thread);
        goto free_irq;
    }

    /*
     * LS2010 has no separate PCIe link-state notification routed to this
     * driver. Advertise carrier once the transport is ready; if the link is
     * down, TX will fail at the DMA/ATU layer.
     */
    mctp_pcie_vdm_set_carrier(priv->ndev, true);
#endif

    return 0;

free_irq:
    WRITE_ONCE(priv->stopping, true);
    regmap_write(priv->syscon_rx,
                 priv->rx_reg_offset + MCTP_RX_FIFO_INT_OFFSET, 0);
    devm_free_irq(dev, irq, priv);
unregister_miscdev:
    misc_deregister(&priv->mctp_miscdev);
release_dma_chan:
    linkedsemi_pcie_dma_release_chan(priv->dma_write_chan);
clear_ob_atu:
    linkedsemi_pcie_atu_disable(&priv->msgd_outbound);
clear_ib_atu:
    linkedsemi_pcie_atu_disable(&priv->msgd_inbound);
dma_ummap:
    dma_unmap_single(dev, priv->rx_dma_handle, priv->rx_buffer_size,
                     DMA_FROM_DEVICE);
    return ret;
}

static const struct of_device_id ls_pcie_mctp_match_table[] = {
	{ .compatible = "linkedsemi,ls-pcie-mctp", .data = NULL},
	{ }
};

static struct platform_driver ls_pcie_mctp_driver = {
	.driver	= {
		.name		= "ls-pcie-mctp",
		.of_match_table	= of_match_ptr(ls_pcie_mctp_match_table),
	},
	.probe	= ls_pcie_mctp_probe,
	.remove	= ls_pcie_mctp_remove,
};

static int __init ls_pcie_mctp_init(void)
{
	return platform_driver_register(&ls_pcie_mctp_driver);
}

static void __exit ls_pcie_mctp_exit(void)
{
	platform_driver_unregister(&ls_pcie_mctp_driver);
}

module_init(ls_pcie_mctp_init)
module_exit(ls_pcie_mctp_exit)

MODULE_DEVICE_TABLE(of, ls_pcie_mctp_match_table);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Linkedsemi PCIE MCTP driver");
