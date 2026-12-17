// SPDX-License-Identifier: GPL-2.0-only
/* Included by btintel_pcie.c to exercise private reset paths. */
#include <kunit/test.h>

struct btintel_test_reset {
	struct btintel_pcie_data data;
	unsigned int flrs, pldrs, boots, downloads;
	int flr_err, pldr_err, boot_err, download_err;
	bool remove, saw_scratch, wifi, exception;
	bool split, interleave, new_header;
	u32 on_unmask, reply, late_causes;
	u32 regs[SZ_16K / sizeof(u32)];
};

static struct btintel_test_reset *btintel_ctx(struct btintel_pcie_data *data)
{
	return container_of(data, struct btintel_test_reset, data);
}

/* Only the synchronous test task has KUnit static stubs. Never dispatch
 * real MMIO or PCI operations to a system workqueue from these tests.
 */
#define CSR(ctx, reg) ((ctx)->regs[BTINTEL_PCIE_CSR_##reg / sizeof(u32)])

static u32 btintel_test_read(struct btintel_pcie_data *data, u32 offset)
{
	if (WARN_ON_ONCE(offset >= sizeof(btintel_ctx(data)->regs)))
		return U32_MAX;
	return btintel_ctx(data)->regs[offset / sizeof(u32)];
}

static void btintel_test_write(struct btintel_pcie_data *data, u32 offset,
			       u32 value)
{
	struct btintel_test_reset *ctx = btintel_ctx(data);
	u32 *reg;

	if (WARN_ON_ONCE(offset >= sizeof(ctx->regs)))
		return;
	reg = &ctx->regs[offset / sizeof(u32)];
	if (offset == BTINTEL_PCIE_CSR_MSIX_HW_INT_MASK &&
	    (*reg & ~value & ctx->on_unmask)) {
		CSR(ctx, MSIX_HW_INT_CAUSES) |= ctx->on_unmask;
		ctx->on_unmask = 0;
	}
	if (offset == BTINTEL_PCIE_CSR_IPC_DOORBELL_VEC_REG &&
	    (value & BTINTEL_PCIE_CSR_DOORBELL_MBOX_READ_CONFIRM) &&
	    (ctx->split || ctx->new_header)) {
		u32 status;

		if (ctx->interleave) {
			ctx->interleave = false;
			status = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX3;
		} else if (ctx->split) {
			ctx->split = false;
			status = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
			CSR(ctx, MBOX_2_REG) = ctx->new_header ?
				BTINTEL_PCIE_TOP_RESET_WIFI_ACK :
				BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
		} else {
			ctx->new_header = false;
			ctx->split = true;
			status = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1;
		}
		CSR(ctx, MBOX_STATUS_REG) = status;
		CSR(ctx, MSIX_HW_INT_CAUSES) |=
			BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	}
	if (offset == BTINTEL_PCIE_CSR_MSIX_HW_INT_CAUSES ||
	    offset == BTINTEL_PCIE_CSR_MSIX_FH_INT_CAUSES) {
		*reg &= ~value;
		return;
	}
	*reg = value;
}

static int btintel_test_download(struct hci_dev *hdev, bool *fips)
{
	struct btintel_pcie_data *data = hci_get_drvdata(hdev);
	struct btintel_test_reset *ctx = btintel_ctx(data);

	*fips = false;
	ctx->downloads++;
	if (ctx->wifi)
		btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	if (ctx->exception)
		btintel_pcie_msix_hw_exp_handler(data);
	if (ctx->download_err ||
	    !btintel_test_flag(hdev, INTEL_TOP_RESET))
		return ctx->download_err;
	/* Emulate the intentional stop in btintel_boot(). */
	btintel_clear_flag(hdev, INTEL_TOP_RESET);
	return -ECANCELED;
}

static int btintel_test_boot(struct hci_dev *hdev, u32 addr)
{
	struct btintel_pcie_data *data = hci_get_drvdata(hdev);
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->boots++;
	ctx->saw_scratch = CSR(ctx, FUNC_SCRATCH_CSR) &
			   BTINTEL_PCIE_TOP_SILENT_REQUEST;
	if (ctx->remove) {
		set_bit(BTINTEL_PCIE_REMOVING, &data->flags);
		complete(&data->top.reply);
	}
	if (ctx->reply)
		btintel_top_reply(data, ctx->reply);
	return ctx->boot_err;
}

static int btintel_test_flr(struct btintel_pcie_data *data)
{
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->flrs++;
	if (ctx->remove)
		set_bit(BTINTEL_PCIE_REMOVING, &data->flags);
	CSR(ctx, MSIX_HW_INT_CAUSES) |= ctx->late_causes;
	return ctx->flr_err;
}

static int btintel_test_pldr(struct btintel_pcie_data *data)
{
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->pldrs++;
	if (ctx->remove)
		set_bit(BTINTEL_PCIE_REMOVING, &data->flags);
	return ctx->pldr_err;
}

static void btintel_test_noop(struct work_struct *work)
{
}

static void btintel_test_release(struct device *dev)
{
	kfree(to_pci_dev(dev));
}

static void btintel_test_work(struct work_struct *work)
{
	struct btintel_pcie_data *data;

	data = container_of(work, struct btintel_pcie_data, reset_work);
	pci_dev_put(data->pdev);
}

static bool btintel_test_dispatch(struct btintel_pcie_data *data)
{
	return queue_work(data->dump_workqueue, &data->reset_work);
}

static void btintel_test_run(struct btintel_pcie_data *data)
{
	flush_work(&data->reset_work);
	pci_dev_get(data->pdev);
	btintel_pcie_reset_work(&data->reset_work);
}

KUNIT_DEFINE_ACTION_WRAPPER(btintel_test_put, pci_dev_put, struct pci_dev *);
KUNIT_DEFINE_ACTION_WRAPPER(btintel_test_destroy, destroy_workqueue,
			    struct workqueue_struct *);

static int btintel_test_init(struct kunit *test)
{
	struct btintel_pcie_data *data;
	struct btintel_test_reset *ctx;
	struct btintel_data *intel;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	data = &ctx->data;
	data->hdev = kunit_kzalloc(test, sizeof(*data->hdev) + sizeof(*intel),
				  GFP_KERNEL);
	if (!data->hdev)
		return -ENOMEM;

	data->pdev = kzalloc_obj(*data->pdev);
	if (!data->pdev)
		return -ENOMEM;
	device_initialize(&data->pdev->dev);
	data->pdev->dev.release = btintel_test_release;
	if (kunit_add_action_or_reset(test, btintel_test_put, data->pdev))
		return -ENOMEM;
	data->dump_workqueue = alloc_ordered_workqueue("btintel_test", 0);
	if (!data->dump_workqueue)
		return -ENOMEM;
	if (kunit_add_action_or_reset(test, btintel_test_destroy,
				      data->dump_workqueue))
		return -ENOMEM;
	data->pdev->bus = kunit_kzalloc(test, sizeof(*data->pdev->bus),
				       GFP_KERNEL);
	if (!data->pdev->bus)
		return -ENOMEM;
	pci_set_drvdata(data->pdev, data);
	data->pdev->subsystem_device = BTINTEL_PCIE_SUBSYSTEM_ID_PEP;
	hci_set_drvdata(data->hdev, data);
	data->hdev->bus = HCI_PCI;
	intel = hci_get_priv(data->hdev);
	data->dmp_hdr.cnvi_bt = BTINTEL_HWID_SCP2 << 16;
	intel->boot_addr = 0x1234;
	mutex_init(&data->top.setup);
	mutex_init(&data->top.rx_lock);
	mutex_init(&data->top.gp1_lock);
	init_completion(&data->top.reply);
	init_waitqueue_head(&data->gp0_wait_q);
	INIT_WORK(&data->reset_work, btintel_test_work);
	spin_lock_init(&data->irq_lock);
	spin_lock_init(&data->ipc_lock);
	spin_lock_init(&data->dev_mem_lock);
	mutex_init(&data->yoyo.lock);
	init_waitqueue_head(&data->user_dump_wait_q);
	init_waitqueue_head(&data->rfkill_wait_q);
	init_waitqueue_head(&data->tx_wait_q);
	INIT_WORK(&data->rx_work, btintel_test_noop);
	INIT_WORK(&data->user_dump_req_work, btintel_test_noop);
	INIT_WORK(&data->mbox_work, btintel_test_noop);
	INIT_WORK(&data->fwtrigger_work, btintel_test_noop);
	INIT_WORK(&data->coredump_work, btintel_test_noop);
	INIT_WORK(&data->hwexp_work, btintel_test_noop);
	INIT_DELAYED_WORK(&data->hw_rfkill_work, btintel_test_noop);
	INIT_DELAYED_WORK(&data->user_dump_work, btintel_test_noop);
	kunit_activate_static_stub(test, btintel_pcie_rd_reg32,
				   btintel_test_read);
	kunit_activate_static_stub(test, btintel_pcie_wr_reg32,
				   btintel_test_write);
	kunit_activate_static_stub(test, btintel_pcie_dispatch,
				   btintel_test_dispatch);
	kunit_activate_static_stub(test, btintel_pcie_setup_internal,
				   btintel_test_download);
	kunit_activate_static_stub(test, btintel_send_intel_reset,
				   btintel_test_boot);
	kunit_activate_static_stub(test, btintel_pcie_retry_flr,
				   btintel_test_flr);
	kunit_activate_static_stub(test, btintel_pcie_perform_pldr,
				   btintel_test_pldr);
	test->priv = data;
	return 0;
}

static void btintel_test_split_reply(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_top *r = &data->top;

	r->waiting = true;
	data->mbox.mbox_status = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1;
	data->mbox.mbox1 = BTINTEL_PCIE_TOP_SILENT_RESET;
	data->mbox.mbox2 = BTINTEL_PCIE_TOP_RESET_WIFI_NACK;
	btintel_top_mailbox(data);
	KUNIT_EXPECT_FALSE(test, completion_done(&r->reply));

	data->mbox.mbox_status = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
	data->mbox.mbox2 = BTINTEL_PCIE_TOP_RESET_WIFI_ACK;
	btintel_top_mailbox(data);
	KUNIT_EXPECT_TRUE(test, try_wait_for_completion(&r->reply));
	KUNIT_EXPECT_EQ(test, r->response, TOP_ACK);

	/* No new header: this word does not belong to our handshake. */
	data->mbox.mbox2 = BTINTEL_PCIE_TOP_RESET_WIFI_NACK;
	btintel_top_mailbox(data);
	KUNIT_EXPECT_EQ(test, r->response, TOP_ACK);
}

static void btintel_test_role_switch(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_top *r = &data->top;
	unsigned long start = jiffies;

	r->waiting = true;
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_ACK);
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQ_ROLE_SWITCH);
	KUNIT_EXPECT_EQ(test, r->response, TOP_SWITCH);
	KUNIT_EXPECT_TRUE(test, time_after_eq(r->deadline, start +
					msecs_to_jiffies(TOP_ROLE_SWITCH_MS)));

	/* Simulate a nearly expired deadline without sleeping. */
	r->deadline = start + 1;
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQ_ROLE_SWITCH);
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_ACK);
	KUNIT_EXPECT_EQ(test, r->deadline, start + 1);
	KUNIT_EXPECT_EQ(test, r->response, TOP_SWITCH);
}

static void btintel_test_terminal_nack(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_top *r = &data->top;

	r->waiting = true;
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_NACK);
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_ACK);
	KUNIT_EXPECT_EQ(test, r->response, TOP_NACK);
	KUNIT_EXPECT_TRUE(test, completion_done(&r->reply));
}

/* R2: real completion and boot-stage waits, including timeout cleanup. */
struct btintel_handshake {
	const char *name;
	u32 reply;
	int boot_err;
	bool busy, remove;
	enum btintel_pcie_reset_type type;
};

static const struct btintel_handshake handshakes[] = {
	{ "ack", BTINTEL_PCIE_TOP_RESET_WIFI_ACK, 0, false, false,
	  BTINTEL_PCIE_TOP_COMPLETE },
	{ "nack", BTINTEL_PCIE_TOP_RESET_WIFI_NACK, 0, false, false,
	  BTINTEL_PCIE_IOSF_PRR_PLDR },
	{ "unknown", 0xff, 0, false, false, BTINTEL_PCIE_IOSF_PRR_PLDR },
	{ "no_reply", 0, 0, false, false, BTINTEL_PCIE_IOSF_PRR_PLDR },
	{ "stage_timeout", BTINTEL_PCIE_TOP_RESET_WIFI_ACK, 0, true, false,
	  BTINTEL_PCIE_IOSF_PRR_PLDR },
	{ "command_failure", 0, -EIO, false, false,
	  BTINTEL_PCIE_IOSF_PRR_PLDR },
	{ "remove", 0, 0, true, true, BTINTEL_PCIE_IOSF_PRR_FLR },
	{ "wifi", BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST, 0, false, false,
	  BTINTEL_PCIE_IOSF_PRR_PLDR },
};

static void btintel_handshake_name(const struct btintel_handshake *p, char *s)
{
	strscpy(s, p->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(btintel_handshake, handshakes, btintel_handshake_name);

static void btintel_test_handshake(struct kunit *test)
{
	const struct btintel_handshake *p = test->param_value;
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	struct btintel_pcie_top *r = &data->top;
	int err;

	r->prepare = true;
	ctx->reply = p->reply;
	ctx->boot_err = p->boot_err;
	ctx->remove = p->remove;
	CSR(ctx, BOOT_STAGE_REG) = p->busy;
	CSR(ctx, FUNC_SCRATCH_CSR) = BIT(2);
	err = btintel_pcie_setup(data->hdev);
	KUNIT_EXPECT_EQ(test, err, p->remove ? -ENODEV : -ECANCELED);
	KUNIT_EXPECT_EQ(test, data->reset_type, p->type);
	KUNIT_EXPECT_EQ(test, !p->remove,
			test_bit(BTINTEL_PCIE_RECOVERY_IN_PROGRESS,
				 &data->flags));
	KUNIT_EXPECT_EQ(test, ctx->boots, 1);
	KUNIT_EXPECT_TRUE(test, ctx->saw_scratch);
	KUNIT_EXPECT_EQ(test, CSR(ctx, FUNC_SCRATCH_CSR), BIT(2));
	KUNIT_EXPECT_FALSE(test, r->prepare);
}

static void btintel_test_image_guard(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct hci_dev *hdev = data->hdev;
	struct btintel_data *intel = hci_get_priv(hdev);
	u8 images[] = { BTINTEL_IMG_IML, BTINTEL_IMG_OP, 0xff };

	for (int i = 0; i < ARRAY_SIZE(images); i++) {
		struct intel_version_tlv ver = { .img_type = images[i] };
		int err;

		btintel_set_flag(hdev, INTEL_TOP_RESET);
		err = btintel_bootloader_setup_tlv(hdev, &ver);
		KUNIT_EXPECT_EQ(test, err, -EALREADY);
		KUNIT_EXPECT_TRUE(test,
				  btintel_test_flag(hdev, INTEL_TOP_RESET));
	}
	intel->boot_addr = 0;
	data->top.prepare = true;
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(hdev), -ECANCELED);
	KUNIT_EXPECT_EQ(test, data->reset_type,
			BTINTEL_PCIE_IOSF_PRR_PLDR);
	KUNIT_EXPECT_EQ(test, btintel_ctx(data)->boots, 0);
}

static void btintel_test_boot_address(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct hci_dev *hdev = data->hdev;
	struct btintel_data *intel = hci_get_priv(hdev);
	/* Intel Write Boot Params, matching the running version. */
	const u8 params[] = { 0x0e, 0xfc, 7, 0x78, 0x56, 0x34, 0x12, 0, 0, 0 };
	struct firmware fw = { .data = params, .size = sizeof(params) };
	struct intel_version ver = { .fw_variant = 0x23 };
	u32 addr = 0;
	int err;

	err = btintel_download_firmware(hdev, &ver, &fw, &addr);
	KUNIT_EXPECT_EQ(test, err, -EALREADY);
	KUNIT_EXPECT_EQ(test, intel->boot_addr, 0x12345678);
	KUNIT_EXPECT_EQ(test, addr, intel->boot_addr);
	/* The following image has no boot parameters. */
	fw.size = 0;
	err = btintel_download_firmware(hdev, &ver, &fw, &addr);
	KUNIT_EXPECT_EQ(test, err, -EINVAL);
	KUNIT_EXPECT_EQ(test, intel->boot_addr, 0);
}

static void btintel_test_version_tlv(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	const u8 value[] = { 0, INTEL_TLV_CNVI_BT, 3, 1, 2, 3 };
	struct intel_version_tlv ver = {};
	struct sk_buff *skb;
	int err;

	skb = bt_skb_alloc(sizeof(value), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, skb);
	skb_put_data(skb, value, sizeof(value));
	err = btintel_parse_version_tlv(data->hdev, &ver, skb);
	kfree_skb(skb);
	KUNIT_EXPECT_EQ(test, err, -EINVAL);
	KUNIT_EXPECT_EQ(test, ver.cnvi_bt, 0);
}

static void btintel_test_boot_mapping(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1 |
				    BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2 |
				    BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX3;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_BUILD_SPECIFIC_RESOURCES_MAPPING;
	CSR(ctx, MBOX_2_REG) = 0x8100;
	CSR(ctx, MBOX_3_REG) = 128;
	btintel_pcie_msix_gp1_handler(data);
	KUNIT_EXPECT_EQ(test, data->debug_table_addr, 0x8100);
	KUNIT_EXPECT_EQ(test, data->debug_table_size, 128);
	KUNIT_EXPECT_TRUE(test, CSR(ctx, IPC_DOORBELL_VEC_REG) &
			  BTINTEL_PCIE_CSR_DOORBELL_MBOX_READ_CONFIRM);
}

static void btintel_test_gp0(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	data->alive_intr_ctxt = BTINTEL_PCIE_ROM;
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_ROM;
	btintel_pcie_msix_gp0_handler(data);
	KUNIT_EXPECT_EQ(test, data->alive_intr_ctxt, BTINTEL_PCIE_FW_DL);
	data->top.waiting = true;
	KUNIT_EXPECT_FALSE(test, btintel_top_finished(data));
	CSR(ctx, BOOT_STAGE_REG) = 0;
	btintel_pcie_msix_gp0_handler(data);
	KUNIT_EXPECT_TRUE(test, btintel_top_finished(data));
	KUNIT_EXPECT_FALSE(test, completion_done(&data->top.reply));
	KUNIT_EXPECT_EQ(test, data->alive_intr_ctxt, BTINTEL_PCIE_FW_DL);
}

static void btintel_test_rom_ring(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct data_buf bufs[8] = {};
	struct frbd desc[8] = {};
	u16 idx[4][BTINTEL_PCIE_NUM_QUEUES] = {};

	data->ia = (struct ia) {
		.tr_hia = idx[0], .tr_tia = idx[1],
		.cr_hia = idx[2], .cr_tia = idx[3],
	};
	data->rxq.count = ARRAY_SIZE(desc);
	data->rxq.frbds = desc;
	data->rxq.bufs = bufs;
	for (int i = 0; i < ARRAY_SIZE(bufs); i++)
		bufs[i].data_p_addr = (i + 1) * 4096;
	KUNIT_ASSERT_EQ(test, btintel_pcie_start_rx(data), 0);
	KUNIT_EXPECT_EQ(test, data->ia.tr_hia[BTINTEL_PCIE_RXQ_NUM], 5);
	for (int i = 0; i < 5; i++)
		KUNIT_EXPECT_EQ(test, desc[i].addr, bufs[i].data_p_addr);
	KUNIT_EXPECT_EQ(test, desc[5].addr, 0);
}

static void btintel_test_exception_wait(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_top *r = &data->top;

	r->waiting = true;
	set_bit(BTINTEL_PCIE_USER_TRIGGERED_DUMP, &data->flags);
	btintel_pcie_msix_hw_exp_handler(data);
	KUNIT_EXPECT_TRUE(test, completion_done(&r->reply));
	KUNIT_EXPECT_TRUE(test, btintel_top_finished(data));
	KUNIT_EXPECT_FALSE(test, btintel_pcie_consume_user_dump(data));
	KUNIT_EXPECT_TRUE(test, test_bit(BTINTEL_PCIE_CORE_HALTED,
					 &data->flags));
}

static void btintel_test_variant(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	u8 variants[] = { 0, BTINTEL_HWID_SCP2 - 1, BTINTEL_HWID_BZRIW };

	for (int i = 0; i < ARRAY_SIZE(variants); i++) {
		data->dmp_hdr.cnvi_bt = variants[i] << 16;
		KUNIT_EXPECT_EQ(test, btintel_top_select(data, 0x13),
				BTINTEL_PCIE_IOSF_PRR_PLDR);
	}
	data->dmp_hdr.cnvi_bt = BTINTEL_HWID_SCP2 << 16;
	KUNIT_EXPECT_EQ(test, btintel_top_select(data, 0x13),
			BTINTEL_PCIE_TOP_PREPARE);
	KUNIT_EXPECT_EQ(test, btintel_top_select(data, 0x01),
			BTINTEL_PCIE_IOSF_PRR_FLR);
	data->pdev->subsystem_device = 0;
	KUNIT_EXPECT_EQ(test, btintel_top_select(data, 0x13),
			BTINTEL_PCIE_IOSF_PRR_PLDR);
}

static void btintel_test_masked_split(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->interleave = true;
	ctx->split = true;
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	data->top.ready = true;
	set_bit(BTINTEL_PCIE_SETUP_DONE, &data->flags);
	btintel_pcie_hci_reset(data->hdev);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 0);
}

static void btintel_test_unmask_gp1(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	data->top.ready = true;
	btintel_pcie_disable_interrupts(data);
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1 |
				    BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	CSR(ctx, MBOX_2_REG) = BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
	ctx->on_unmask = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	btintel_top_replay(data);
	KUNIT_EXPECT_EQ(test, data->reset_type,
			BTINTEL_PCIE_IOSF_PRR_PLDR);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
}

static void btintel_test_split_restore(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->split = true;
	ctx->flr_err = -EIO;
	ctx->late_causes = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	data->top.ready = true;
	set_bit(BTINTEL_PCIE_SETUP_DONE, &data->flags);
	btintel_pcie_hci_reset(data->hdev);
	btintel_test_run(data);
	KUNIT_EXPECT_FALSE(test, data->top.fragment);
	KUNIT_EXPECT_EQ(test, data->reset_type,
			BTINTEL_PCIE_IOSF_PRR_PLDR);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
}

static void btintel_test_wifi_setup(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	btintel_ctx(data)->wifi = true;
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(data->hdev), -ECANCELED);
	KUNIT_EXPECT_EQ(test, btintel_ctx(data)->downloads, 1);
	KUNIT_EXPECT_EQ(test, data->reset_type, BTINTEL_PCIE_IOSF_PRR_PLDR);
}

static void btintel_test_early_wifi(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(data->hdev), -ECANCELED);
	KUNIT_EXPECT_EQ(test, btintel_ctx(data)->downloads, 0);
	KUNIT_EXPECT_EQ(test, data->reset_type, BTINTEL_PCIE_IOSF_PRR_PLDR);
}

static void btintel_test_wifi_suspend(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	data->top.ready = true;
	data->top.suspended = true;
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	KUNIT_EXPECT_FALSE(test, test_bit(BTINTEL_PCIE_RECOVERY_IN_PROGRESS,
					  &data->flags));
	btintel_top_resume(data);
	KUNIT_EXPECT_EQ(test, data->reset_type, BTINTEL_PCIE_IOSF_PRR_PLDR);
}

static void btintel_test_fallback(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->flr_err = -EIO;
	btintel_pcie_queue_reset(data, BTINTEL_PCIE_TOP_COMPLETE);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, 1);
}

static void btintel_test_late_rx(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	KUNIT_EXPECT_EQ(test, btintel_pcie_restart_rx(data), -ECANCELED);
	set_bit(BTINTEL_PCIE_REMOVING, &data->flags);
	KUNIT_EXPECT_EQ(test, btintel_pcie_restart_rx(data), -ENODEV);
}

static void btintel_test_prepare_exception(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	data->top.prepare = true;
	btintel_ctx(data)->exception = true;
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(data->hdev), -ECANCELED);
	KUNIT_EXPECT_EQ(test, btintel_ctx(data)->boots, 0);
	KUNIT_EXPECT_EQ(test, data->reset_type, BTINTEL_PCIE_IOSF_PRR_PLDR);
}

static void btintel_test_handoff(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_dev_recovery *rec;
	static const char name[] = "kunit-top";
	bool unrelated, first, second;

	KUNIT_ASSERT_EQ(test, dev_set_name(&data->pdev->dev, name), 0);
	rec = kunit_kzalloc(test, struct_size(rec, name, sizeof(name)),
			    GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, rec);
	memcpy(rec->name, name, sizeof(name));
	scoped_guard(spinlock, &btintel_pcie_recovery_lock)
		list_add(&rec->list, &btintel_pcie_recovery_list);
	unrelated = btintel_top_claim(data->pdev);
	scoped_guard(spinlock, &btintel_pcie_recovery_lock)
		rec->top_owner = current;
	first = btintel_top_claim(data->pdev);
	second = btintel_top_claim(data->pdev);
	scoped_guard(spinlock, &btintel_pcie_recovery_lock)
		list_del(&rec->list);
	KUNIT_EXPECT_FALSE(test, unrelated);
	KUNIT_EXPECT_TRUE(test, first);
	KUNIT_EXPECT_FALSE(test, second);
}

static void btintel_test_cancelled_download(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	data->top.prepare = true;
	btintel_ctx(data)->download_err = -ECANCELED;
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(data->hdev), -ECANCELED);
	KUNIT_EXPECT_EQ(test, btintel_ctx(data)->boots, 0);
	KUNIT_EXPECT_EQ(test, data->reset_type, BTINTEL_PCIE_IOSF_PRR_PLDR);
	KUNIT_EXPECT_FALSE(test,
			   btintel_test_flag(data->hdev, INTEL_TOP_RESET));
}

static void btintel_test_new_header(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->new_header = true;
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX3;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	btintel_top_drain(data);
	btintel_top_replay(data);
	KUNIT_EXPECT_TRUE(test, data->top.wifi);
	KUNIT_EXPECT_FALSE(test, data->top.fragment);
}

static void btintel_test_preempt_prepare(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	data->top.ready = true;
	data->top.prepare = true;
	ctx->pldr_err = -EIO;
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, 1);
	KUNIT_EXPECT_FALSE(test, data->top.prepare);
	KUNIT_EXPECT_FALSE(test, data->top.wifi);
}

static struct kunit_case btintel_reset_cases[] = {
	KUNIT_CASE(btintel_test_preempt_prepare),
	KUNIT_CASE(btintel_test_handoff),
	KUNIT_CASE(btintel_test_cancelled_download),
	KUNIT_CASE(btintel_test_new_header),
	KUNIT_CASE(btintel_test_split_reply),
	KUNIT_CASE(btintel_test_role_switch),
	KUNIT_CASE(btintel_test_terminal_nack),
	KUNIT_CASE_PARAM(btintel_test_handshake, btintel_handshake_gen_params),
	KUNIT_CASE(btintel_test_image_guard),
	KUNIT_CASE(btintel_test_boot_address),
	KUNIT_CASE(btintel_test_version_tlv),
	KUNIT_CASE(btintel_test_boot_mapping),
	KUNIT_CASE(btintel_test_gp0),
	KUNIT_CASE(btintel_test_rom_ring),
	KUNIT_CASE(btintel_test_exception_wait),
	KUNIT_CASE(btintel_test_variant),
	KUNIT_CASE(btintel_test_masked_split),
	KUNIT_CASE(btintel_test_unmask_gp1),
	KUNIT_CASE(btintel_test_split_restore),
	KUNIT_CASE(btintel_test_wifi_setup),
	KUNIT_CASE(btintel_test_early_wifi),
	KUNIT_CASE(btintel_test_wifi_suspend),
	KUNIT_CASE(btintel_test_fallback),
	KUNIT_CASE(btintel_test_late_rx),
	KUNIT_CASE(btintel_test_prepare_exception),
	{}
};

static struct kunit_suite btintel_reset_suite = {
	.name = "btintel_pcie_reset",
	.init = btintel_test_init,
	.test_cases = btintel_reset_cases,
};
kunit_test_suite(btintel_reset_suite);
