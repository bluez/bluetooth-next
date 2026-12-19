/* SPDX-License-Identifier: ISC */
/* Copyright (C) 2021 MediaTek Inc. */

#define FIRMWARE_MT7622		"mediatek/mt7622pr2h.bin"
#define FIRMWARE_MT7663		"mediatek/mt7663pr2h.bin"
#define FIRMWARE_MT7668		"mediatek/mt7668pr2h.bin"
#define FIRMWARE_MT7922		"mediatek/BT_RAM_CODE_MT7922_1_1_hdr.bin"
#define FIRMWARE_MT7902		"mediatek/BT_RAM_CODE_MT7902_1_1_hdr.bin"
#define FIRMWARE_MT7961		"mediatek/BT_RAM_CODE_MT7961_1_2_hdr.bin"
#define FIRMWARE_MT7920		"mediatek/BT_RAM_CODE_MT7961_1a_2_hdr.bin"
#define FIRMWARE_MT7925		"mediatek/mt7925/BT_RAM_CODE_MT7925_1_1_hdr.bin"
#define FIRMWARE_MT7927		"mediatek/mt7927/BT_RAM_CODE_MT6639_2_1_hdr.bin"
#define FIRMWARE_MT7928		"mediatek/mt7928/BT_RAM_CODE_MT7935_1_1_hdr.bin"
#define FIRMWARE_MT7928_CBMCU	"mediatek/mt7928/CBMCU_CODE_MT7935_1_1.bin"

#define HCI_EV_WMT 0xe4
#define HCI_WMT_MAX_EVENT_SIZE		64

#define BTMTK_WMT_REG_WRITE 0x1
#define BTMTK_WMT_REG_READ 0x2

#define MT7921_BTSYS_RST 0x70002610
#define MT7921_BTSYS_RST_WITH_GPIO BIT(7)

#define MT7921_PINMUX_0 0x70005050
#define MT7921_PINMUX_1 0x70005054

#define MT7921_DLSTATUS 0x7c053c10
#define BT_DL_STATE BIT(1)

#define MTK_COREDUMP_SIZE		(1024 * 1000)
#define MTK_COREDUMP_END		"coredump end"
#define MTK_COREDUMP_END_LEN		(sizeof(MTK_COREDUMP_END))
#define MTK_COREDUMP_NUM		255

/* UHW CR mapping */
#define MTK_BT_MISC		0x70002510
#define MTK_BT_SUBSYS_RST	0x70002610
#define MTK_UDMA_INT_STA_BT	0x74000024
#define MTK_UDMA_INT_STA_BT1	0x74000308
#define MTK_BT_WDT_STATUS	0x740003A0
#define MTK_EP_RST_OPT		0x74011890
#define MTK_EP_RST_IN_OUT_OPT	0x00010001
#define MTK_BT_RST_DONE		0x00000100
#define MTK_BT_RESET_REG_CONNV3	0x70028610
#define MTK_BT_READ_DEV_ID	0x70010200

/* GDMA completion status. It is reached through the UHW window: a select word
 * is written to one register and the status is then read from another. The
 * registers and the busy bit depend on the connectivity generation (CONNV2 is
 * CONNAC2, CONNV3 is CONNAC3), and so does the select word, except for the
 * chips that have a value of their own.
 */
#define MTK_GDMA_SEL_REG_CONNV2		0x74000a0c
#define MTK_GDMA_STA_REG_CONNV2		0x74000a08
#define MTK_GDMA_STA_BUSY_CONNV2	BIT(2)
#define MTK_GDMA_SEL_7961		0x00403fa9
#define MTK_GDMA_SEL_CONNV2		0x00403ea9

#define MTK_GDMA_SEL_REG_CONNV3		0x18023a0c
#define MTK_GDMA_STA_REG_CONNV3		0x18023a10
#define MTK_GDMA_STA_BUSY_CONNV3	BIT(30)
#define MTK_GDMA_STA_BUSY_7935		BIT(16)
#define MTK_GDMA_SEL_CONNV3		0xc0040900
#define MTK_GDMA_SEL_7935		0xc0042603

/* Download mode requested by a firmware section, held in the low byte of its
 * dlmodecrctype field. In bulk mode the payload bypasses WMT framing entirely
 * and the controller's DMA engine copies it straight into SRAM, which is far
 * faster than feeding it through the control endpoint 250 bytes at a time.
 */
#define MTK_FW_DL_MODE_MASK	0xff
#define MTK_FW_DL_MODE_WMT	0
#define MTK_FW_DL_MODE_BULK	1

/* Payload per bulk transfer, kept a multiple of 16 bytes to satisfy the
 * controller's DMA alignment.
 */
#define MTK_FW_BULK_UNIT	1984

/* Timeout of one bulk transfer, in milliseconds */
#define MTK_FW_BULK_TIMEOUT	5000

/* The controller does not acknowledge bulk payload, so completion is read back
 * from a status register instead. Together these bound the wait at two seconds
 * per section.
 */
#define MTK_FW_DMA_POLL_MS	20
#define MTK_FW_DMA_POLL_MAX	100

/* Grace period before the first status read, so the controller has time to
 * take in the bulk payload it was just sent.
 */
#define MTK_FW_DMA_DONE_LATENCY_US	10000

/* Time the controller needs after the opening WMT command of a section before
 * it can take in bulk payload.
 */
#define MTK_FW_BULK_START_DELAY_MS	20

/* MediaTek ISO Interface */
#define MTK_ISO_IFNUM		2

enum {
	BTMTK_WMT_PATCH_DWNLD = 0x1,
	BTMTK_WMT_TEST = 0x2,
	BTMTK_WMT_WAKEUP = 0x3,
	BTMTK_WMT_HIF = 0x4,
	BTMTK_WMT_FUNC_CTRL = 0x6,
	BTMTK_WMT_RST = 0x7,
	BTMTK_WMT_REGISTER = 0x8,
	BTMTK_WMT_SEMAPHORE = 0x17,
	BTMTK_WMT_CBMCU_DWNLD = 0x58,
};

enum {
	BTMTK_WMT_INVALID,
	BTMTK_WMT_PATCH_UNDONE,
	BTMTK_WMT_PATCH_PROGRESS,
	BTMTK_WMT_PATCH_DONE,
	BTMTK_WMT_ON_UNDONE,
	BTMTK_WMT_ON_DONE,
	BTMTK_WMT_ON_PROGRESS,
};

/* Position of a BTMTK_WMT_PATCH_DWNLD packet within a download sequence,
 * carried in struct btmtk_wmt_hdr's flag field.
 */
enum btmtk_wmt_pkt_flag {
	BTMTK_WMT_PKT_START = 1,
	BTMTK_WMT_PKT_CONTINUE = 2,
	BTMTK_WMT_PKT_END = 3,
};

struct btmtk_wmt_hdr {
	u8	dir;
	u8	op;
	__le16	dlen;
	u8	flag;
} __packed;

struct btmtk_hci_wmt_cmd {
	struct btmtk_wmt_hdr hdr;
	u8 data[];
} __packed;

struct btmtk_hci_wmt_evt {
	struct hci_event_hdr hhdr;
	struct btmtk_wmt_hdr whdr;
} __packed;

struct btmtk_hci_wmt_evt_funcc {
	struct btmtk_hci_wmt_evt hwhdr;
	__be16 status;
} __packed;

struct btmtk_hci_wmt_evt_reg {
	struct btmtk_hci_wmt_evt hwhdr;
	u8 rsv[2];
	u8 num;
	__le32 addr;
	__le32 val;
} __packed;

struct btmtk_tci_sleep {
	u8 mode;
	__le16 duration;
	__le16 host_duration;
	u8 host_wakeup_pin;
	u8 time_compensation;
} __packed;

struct btmtk_wakeon {
	u8 mode;
	u8 gpo;
	u8 active_high;
	__le16 enable_delay;
	__le16 wakeup_delay;
} __packed;

struct btmtk_sco {
	u8 clock_config;
	u8 transmit_format_config;
	u8 channel_format_config;
	u8 channel_select_config;
} __packed;

struct reg_read_cmd {
	u8 type;
	u8 rsv;
	u8 num;
	__le32 addr;
} __packed;

struct reg_write_cmd {
	u8 type;
	u8 rsv;
	u8 num;
	__le32 addr;
	__le32 data;
	__le32 mask;
} __packed;

struct btmtk_hci_wmt_params {
	u8 op;
	u8 flag;
	u16 dlen;
	const void *data;
	u32 *status;
};

enum {
	BTMTK_TX_WAIT_VND_EVT,
	BTMTK_FIRMWARE_LOADED,
	BTMTK_HW_RESET_ACTIVE,
	BTMTK_ISOPKT_OVER_INTR,
	BTMTK_ISOPKT_RUNNING,
	BTMTK_FIRMWARE_DL_RETRY,
};

typedef int (*btmtk_reset_sync_func_t)(struct hci_dev *, void *);

/* Writes an unframed byte stream to the transport. @buf must be suitable for
 * DMA, so a caller holding firmware data has to stage it in a kmalloc'd buffer
 * first. Transports without such a path leave this NULL, which keeps firmware
 * download on the WMT packet route.
 */
typedef int (*btmtk_bulk_out_func_t)(struct hci_dev *hdev, void *buf, int len);

/* Submits @urb and waits up to @timeout ms for it, in a way the transport can
 * cancel on suspend. Returns the URB status, or a negative errno if it could
 * not be submitted or timed out. @actual_len, if given, gets the transferred
 * length.
 */
typedef int (*btmtk_submit_sync_urb_func_t)(struct hci_dev *hdev,
					    struct urb *urb, int timeout,
					    int *actual_len);

struct btmtk_coredump_info {
	const char *driver_name;
	u32 fw_version;
	u16 cnt;
	int state;
};

struct btmtk_data {
	const char *drv_name;
	unsigned long flags;
	u32 dev_id;
	btmtk_reset_sync_func_t reset_sync;
	btmtk_bulk_out_func_t bulk_out;
	btmtk_submit_sync_urb_func_t submit_sync_urb;
	struct btmtk_coredump_info cd_info;

	struct usb_device *udev;
	struct usb_interface *intf;
	struct usb_anchor *ctrl_anchor;
	struct sk_buff *evt_skb;
	struct usb_endpoint_descriptor *isopkt_tx_ep;
	struct usb_endpoint_descriptor *isopkt_rx_ep;
	struct usb_interface *isopkt_intf;
	struct usb_anchor isopkt_anchor;
	struct sk_buff *isopkt_skb;

	/* spinlock for ISO data transmission */
	spinlock_t isorxlock;
};

typedef int (*wmt_cmd_sync_func_t)(struct hci_dev *,
				   struct btmtk_hci_wmt_params *);

#if IS_ENABLED(CONFIG_BT_MTK)

int btmtk_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr);

int btmtk_setup_firmware_79xx(struct hci_dev *hdev, const char *fwname,
			      wmt_cmd_sync_func_t wmt_cmd_sync,
			      btmtk_bulk_out_func_t bulk_out,
			      u32 dev_id);

int btmtk_setup_firmware(struct hci_dev *hdev, const char *fwname,
			 wmt_cmd_sync_func_t wmt_cmd_sync);

void btmtk_reset_sync(struct hci_dev *hdev);

int btmtk_register_coredump(struct hci_dev *hdev, const char *name,
			    u32 fw_version);

int btmtk_process_coredump(struct hci_dev *hdev, struct sk_buff *skb);

void btmtk_fw_get_filename(char *buf, size_t size, u32 dev_id, u32 fw_ver,
			   u32 fw_flavor);

int btmtk_usb_subsys_reset(struct hci_dev *hdev, u32 dev_id);

int btmtk_usb_recv_acl(struct hci_dev *hdev, struct sk_buff *skb);

struct urb *alloc_mtk_intr_urb(struct hci_dev *hdev, struct sk_buff *skb,
			       usb_complete_t tx_complete);

int btmtk_usb_resume(struct hci_dev *hdev);

int btmtk_usb_suspend(struct hci_dev *hdev);

int btmtk_usb_setup(struct hci_dev *hdev);

int btmtk_usb_shutdown(struct hci_dev *hdev);

int btmtk_recv_event(struct hci_dev *hdev, struct sk_buff *skb);
#else

static inline int btmtk_set_bdaddr(struct hci_dev *hdev,
				   const bdaddr_t *bdaddr)
{
	return -EOPNOTSUPP;
}

static inline int btmtk_setup_firmware_79xx(struct hci_dev *hdev,
					    const char *fwname,
					    wmt_cmd_sync_func_t wmt_cmd_sync,
					    btmtk_bulk_out_func_t bulk_out,
					    u32 dev_id)
{
	return -EOPNOTSUPP;
}

static inline int btmtk_setup_firmware(struct hci_dev *hdev, const char *fwname,
				       wmt_cmd_sync_func_t wmt_cmd_sync)
{
	return -EOPNOTSUPP;
}

static inline void btmtk_reset_sync(struct hci_dev *hdev)
{
}

static inline int btmtk_register_coredump(struct hci_dev *hdev,
					  const char *name, u32 fw_version)
{
	return -EOPNOTSUPP;
}

static inline int btmtk_process_coredump(struct hci_dev *hdev,
					 struct sk_buff *skb)
{
	return -EOPNOTSUPP;
}

static inline void btmtk_fw_get_filename(char *buf, size_t size, u32 dev_id,
					 u32 fw_ver, u32 fw_flavor)
{
}

static inline int btmtk_usb_subsys_reset(struct hci_dev *hdev, u32 dev_id)
{
	return -EOPNOTSUPP;
}

static inline int btmtk_usb_recv_acl(struct hci_dev *hdev, struct sk_buff *skb)
{
	return -EOPNOTSUPP;
}

static inline struct urb *alloc_mtk_intr_urb(struct hci_dev *hdev,
					     struct sk_buff *skb,
					     usb_complete_t tx_complete)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static inline int btmtk_usb_resume(struct hci_dev *hdev)
{
	return -EOPNOTSUPP;
}

static inline int btmtk_usb_suspend(struct hci_dev *hdev)
{
	return -EOPNOTSUPP;
}

static inline int btmtk_usb_setup(struct hci_dev *hdev)
{
	return -EOPNOTSUPP;
}

static inline int btmtk_usb_shutdown(struct hci_dev *hdev)
{
	return -EOPNOTSUPP;
}

static inline int btmtk_recv_event(struct hci_dev *hdev, struct sk_buff *skb)
{
	return hci_recv_frame(hdev, skb);
}
#endif
