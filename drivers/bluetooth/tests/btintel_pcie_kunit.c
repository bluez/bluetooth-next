// SPDX-License-Identifier: GPL-2.0-only
/* Included by btintel_pcie.c to exercise private reset paths. */
#include <kunit/test.h>

struct btintel_test_reset {
	struct btintel_reset reset;
	struct completion dispatched;
	unsigned int flrs, pldrs, probes, downloads, boots;
	unsigned int dumps, errors;
	unsigned int cause_reads;
	int flr_err, pldr_err, probe_err, boot_err, download_err, pm_err;
	bool wifi, exception, remove, saw_scratch, bad_order;
	bool split;
	u32 on_unmask;
	u32 reply, late_causes;
	u8 dump[32];
	u32 regs[SZ_16K / sizeof(u32)];
};

static struct btintel_test_reset *btintel_ctx(struct btintel_pcie_data *data)
{
	return container_of(data->reset, struct btintel_test_reset, reset);
}

/* Only the synchronous test task has KUnit static stubs. Never dispatch
 * real MMIO or PCI operations to a system workqueue from these tests.
 */
#define CSR(ctx, reg) ((ctx)->regs[BTINTEL_PCIE_CSR_##reg / sizeof(u32)])

static u32 btintel_test_read(struct btintel_pcie_data *data, u32 offset)
{
	if (WARN_ON_ONCE(offset >= sizeof(btintel_ctx(data)->regs)))
		return U32_MAX;
	if (offset == BTINTEL_PCIE_CSR_MSIX_HW_INT_CAUSES)
		btintel_ctx(data)->cause_reads++;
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
	if (ctx->split && offset == BTINTEL_PCIE_CSR_IPC_DOORBELL_VEC_REG &&
	    (value & BTINTEL_PCIE_CSR_DOORBELL_MBOX_READ_CONFIRM)) {
		ctx->split = false;
		CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
		CSR(ctx, MBOX_2_REG) = BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
		CSR(ctx, MSIX_HW_INT_CAUSES) |=
			BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	}
	if (offset == BTINTEL_PCIE_CSR_MSIX_HW_INT_CAUSES ||
	    offset == BTINTEL_PCIE_CSR_MSIX_FH_INT_CAUSES) {
		*reg &= ~value;
		return;
	}
	if (offset == BTINTEL_PCIE_CSR_MSIX_HW_INT_MASK &&
	    (*reg & BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1) &&
	    !(value & BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1) &&
	    !((u8 *)ctx->regs)[BTINTEL_PCIE_CSR_MSIX_IVAR(0x21)])
		ctx->bad_order = true;
	*reg = value;
}

static void btintel_test_ivar(struct btintel_pcie_data *data, u32 offset,
			      u8 value)
{
	if (WARN_ON_ONCE(offset >= sizeof(btintel_ctx(data)->regs)))
		return;
	((u8 *)btintel_ctx(data)->regs)[offset] = value;
}

static int btintel_test_dx(struct btintel_pcie_data *data, u32 state)
{
	return btintel_ctx(data)->pm_err;
}

static int btintel_test_download(struct hci_dev *hdev, bool top)
{
	struct btintel_pcie_data *data = hci_get_drvdata(hdev);
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->downloads++;
	if (ctx->wifi)
		btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	if (ctx->exception)
		btintel_pcie_msix_hw_exp_handler(data);
	if (ctx->download_err || !top)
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
		complete(&data->reset->reply);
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

static int btintel_test_reprobe(struct pci_dev *pdev)
{
	struct btintel_test_reset *ctx = btintel_ctx(pci_get_drvdata(pdev));

	ctx->probes++;
	return ctx->probe_err;
}

static int btintel_test_mem(struct btintel_pcie_data *data, void *buf,
			    u32 addr, int len)
{
	struct btintel_test_reset *ctx = btintel_ctx(data);

	if (len > sizeof(ctx->dump))
		return -EIO;
	memcpy(buf, ctx->dump, len);
	return 0;
}

static void btintel_test_dump_work(struct work_struct *work)
{
	struct btintel_pcie_data *data;

	data = container_of(work, struct btintel_pcie_data, coredump_work);
	btintel_ctx(data)->dumps++;
	clear_bit(BTINTEL_PCIE_COREDUMP_INPROGRESS, &data->flags);
}

static void btintel_test_error_work(struct work_struct *work)
{
	struct btintel_pcie_data *data;

	data = container_of(work, struct btintel_pcie_data, hwexp_work);
	btintel_ctx(data)->errors++;
}

static void btintel_test_noop(struct work_struct *work)
{
}

static void btintel_test_release(struct device *dev)
{
	kfree(to_pci_dev(dev));
}

/* Consume the queued reference without touching PCI hardware. */
static void btintel_test_work(struct work_struct *work)
{
	struct btintel_test_reset *ctx;

	ctx = container_of(work, struct btintel_test_reset, reset.work);
	complete(&ctx->dispatched);
	btintel_reset_put(&ctx->reset);
}

KUNIT_DEFINE_ACTION_WRAPPER(btintel_test_put, pci_dev_put, struct pci_dev *);
KUNIT_DEFINE_ACTION_WRAPPER(btintel_test_destroy, destroy_workqueue,
			    struct workqueue_struct *);

static int btintel_test_init(struct kunit *test)
{
	struct btintel_pcie_data *data;
	struct btintel_test_reset *ctx;
	struct btintel_reset *r;
	struct btintel_data *intel;

	data = kunit_kzalloc(test, sizeof(*data), GFP_KERNEL);
	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	if (!data || !ctx)
		return -ENOMEM;
	init_completion(&ctx->dispatched);
	r = &ctx->reset;
	r->history = kunit_kzalloc(test, sizeof(*r->history), GFP_KERNEL);
	data->hdev = kunit_kzalloc(test, sizeof(*data->hdev) + sizeof(*intel),
				  GFP_KERNEL);
	if (!r->history || !data->hdev)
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
	r->wq = data->dump_workqueue;
	pci_set_drvdata(data->pdev, data);
	data->pdev->subsystem_device = BTINTEL_PCIE_SUBSYSTEM_ID_PEP;
	hci_set_drvdata(data->hdev, data);
	data->hdev->bus = HCI_PCI;
	data->hdev->workqueue = data->dump_workqueue;
	skb_queue_head_init(&data->hdev->rx_q);
	INIT_WORK(&data->hdev->rx_work, btintel_test_noop);
	intel = hci_get_priv(data->hdev);
	data->dmp_hdr.cnvi_bt = BTINTEL_HWID_SCP2 << 16;
	intel->boot_addr = 0x1234;
	ctx->probe_err = -EPROBE_DEFER;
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
	INIT_WORK(&data->coredump_work, btintel_test_dump_work);
	INIT_WORK(&data->hwexp_work, btintel_test_error_work);
	INIT_DELAYED_WORK(&data->hw_rfkill_work, btintel_test_noop);
	INIT_DELAYED_WORK(&data->user_dump_work, btintel_test_noop);
	kunit_activate_static_stub(test, btintel_pcie_rd_reg32,
				   btintel_test_read);
	kunit_activate_static_stub(test, btintel_pcie_wr_reg32,
				   btintel_test_write);
	kunit_activate_static_stub(test, btintel_pcie_wr_reg8,
				   btintel_test_ivar);
	kunit_activate_static_stub(test, btintel_pcie_download,
				   btintel_test_download);
	kunit_activate_static_stub(test, btintel_send_intel_reset,
				   btintel_test_boot);
	kunit_activate_static_stub(test, btintel_pcie_retry_flr,
				   btintel_test_flr);
	kunit_activate_static_stub(test, btintel_pcie_perform_pldr,
				   btintel_test_pldr);
	kunit_activate_static_stub(test, btintel_reprobe, btintel_test_reprobe);
	kunit_activate_static_stub(test, btintel_pcie_set_dxstate,
				   btintel_test_dx);
	kunit_activate_static_stub(test, btintel_pcie_read_device_mem,
				   btintel_test_mem);
	data->reset = r;
	r->owner = data;
	r->phase = RESET_IDLE;
	mutex_init(&r->run);
	mutex_init(&r->setup);
	mutex_init(&r->rx_lock);
	mutex_init(&r->gp1_lock);
	spin_lock_init(&r->lock);
	init_completion(&r->reply);
	init_waitqueue_head(&data->gp0_wait_q);
	refcount_set(&r->refs, 1);
	INIT_WORK(&r->work, btintel_test_work);
	test->priv = data;
	return 0;
}

static void btintel_test_exit(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r;

	if (!data)
		return;
	r = data->reset;
	flush_work(&r->work);
	cancel_delayed_work_sync(&data->hw_rfkill_work);
	cancel_delayed_work_sync(&data->user_dump_work);
	flush_workqueue(data->dump_workqueue);
	skb_queue_purge(&data->hdev->rx_q);
	KUNIT_EXPECT_EQ(test, refcount_read(&r->refs), 1);
}

/* Wait for the dispatch observer, then run the real worker in the test
 * task so all hardware callbacks use this test's stubs.
 */
static void btintel_test_run(struct btintel_pcie_data *data)
{
	struct btintel_reset *r = data->reset;

	flush_work(&r->work);
	refcount_inc(&r->refs);
	btintel_pcie_reset_work(&r->work);
}

static void btintel_test_split_reply(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;

	r->phase = TOP_WAIT;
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
	struct btintel_reset *r = data->reset;
	unsigned long start = jiffies;

	r->phase = TOP_WAIT;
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
	struct btintel_reset *r = data->reset;

	r->phase = TOP_WAIT;
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_NACK);
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_ACK);
	KUNIT_EXPECT_EQ(test, r->response, TOP_NACK);
	KUNIT_EXPECT_TRUE(test, completion_done(&r->reply));
}

static void btintel_test_wifi_preempts_flr(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;

	btintel_pcie_reset(data, RESET_FLR, false);
	data->mbox.mbox_status = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1 |
				 BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
	data->mbox.mbox1 = BTINTEL_PCIE_TOP_SILENT_RESET;
	data->mbox.mbox2 = BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
	btintel_top_mailbox(data);
	KUNIT_EXPECT_EQ(test, btintel_reset_action(r), RESET_PLDR);
	KUNIT_EXPECT_FALSE(test, r->history->wifi);
	KUNIT_EXPECT_EQ(test, r->history->expires, 0);
}

static void btintel_test_budget(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;

	r->history->expires = TIME64_MAX;
	btintel_pcie_reset(data, TOP_PREPARE, true);
	KUNIT_EXPECT_EQ(test, r->phase, RESET_IDLE);
	r->history->extra = true;
	btintel_pcie_reset(data, TOP_PREPARE, true);
	KUNIT_EXPECT_EQ(test, r->phase, RESET_PLDR);
	KUNIT_EXPECT_FALSE(test, r->history->extra);
}

static void btintel_test_suspend(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;
	struct btintel_test_reset *ctx;

	ctx = container_of(r, struct btintel_test_reset, reset);
	r->phase = TOP_WAIT;
	KUNIT_EXPECT_EQ(test, btintel_pcie_suspend_begin(data), -EBUSY);
	r->phase = RESET_NEW;
	r->history->next = TOP_WAIT;
	r->history->extra = true;
	KUNIT_ASSERT_EQ(test, btintel_pcie_suspend_begin(data), 0);
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	KUNIT_EXPECT_EQ(test, r->phase, RESET_PLDR);
	flush_work(&r->work);
	KUNIT_EXPECT_FALSE(test, completion_done(&ctx->dispatched));
	btintel_pcie_suspend_end(data, true);
	flush_work(&r->work);
	KUNIT_EXPECT_TRUE(test, completion_done(&ctx->dispatched));
	KUNIT_EXPECT_EQ(test, r->phase, RESET_PLDR);
	KUNIT_EXPECT_EQ(test, r->history->next, RESET_NEW);
	KUNIT_EXPECT_FALSE(test, r->history->extra);
}

static void btintel_test_removing(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	set_bit(BTINTEL_PCIE_REMOVING, &data->flags);
	KUNIT_EXPECT_EQ(test, btintel_pcie_restart_rx(data), -ENODEV);
	KUNIT_EXPECT_TRUE(test, btintel_retry_blocked(data));
	btintel_pcie_reset(data, TOP_PREPARE, true);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_IDLE);
	KUNIT_EXPECT_EQ(test, data->reset->history->expires, 0);
}

/* R1: exercise both sides of setup's publication point. */
static void btintel_test_wifi_setup(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	struct btintel_reset *r = data->reset;

	ctx->wifi = true;
	ctx->download_err = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(data->hdev), -ECANCELED);
	KUNIT_EXPECT_TRUE(test, btintel_retry_blocked(data));
	KUNIT_EXPECT_FALSE(test, test_bit(BTINTEL_PCIE_SETUP_DONE,
					  &data->flags));
	KUNIT_EXPECT_EQ(test, r->phase, RESET_PLDR);
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->downloads, 1);
	KUNIT_EXPECT_EQ(test, r->history->expires, 0);
}

static void btintel_test_early_wifi(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct hci_dev *hdev = data->hdev;

	data->hdev = NULL;
	data->reset->phase = RESET_NEW;
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_NEW);
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(hdev), -ECANCELED);
	KUNIT_EXPECT_PTR_EQ(test, data->hdev, hdev);
	data->hdev = hdev;
	KUNIT_EXPECT_EQ(test, btintel_ctx(data)->downloads, 0);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_PLDR);
}

static void btintel_test_setup_exception(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->exception = true;
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(data->hdev), -ECANCELED);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_PLDR);
	KUNIT_EXPECT_TRUE(test, btintel_retry_blocked(data));
	flush_workqueue(data->dump_workqueue);
	KUNIT_EXPECT_EQ(test, ctx->errors, 1);
	KUNIT_EXPECT_EQ(test, ctx->dumps, 1);
}

/* R2: real completion and boot-stage waits, including timeout cleanup. */
struct btintel_handshake {
	const char *name;
	u32 reply;
	int boot_err;
	bool busy, remove;
	enum btintel_phase phase;
};

static const struct btintel_handshake handshakes[] = {
	{ "ack", BTINTEL_PCIE_TOP_RESET_WIFI_ACK, 0, false, false,
	  TOP_COMPLETE },
	{ "nack", BTINTEL_PCIE_TOP_RESET_WIFI_NACK, 0, false, false,
	  RESET_PLDR },
	{ "unknown", 0xff, 0, false, false, RESET_PLDR },
	{ "no_reply", 0, 0, false, false, RESET_PLDR },
	{ "stage_timeout", BTINTEL_PCIE_TOP_RESET_WIFI_ACK, 0, true, false,
	  RESET_PLDR },
	{ "command_failure", 0, -EIO, false, false, RESET_PLDR },
	{ "remove", 0, 0, true, true, RESET_FAILED },
	{ "wifi", BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST, 0, false, false,
	  RESET_PLDR },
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
	struct btintel_reset *r = data->reset;
	int err;

	r->history->next = TOP_WAIT;
	ctx->reply = p->reply;
	ctx->boot_err = p->boot_err;
	ctx->remove = p->remove;
	CSR(ctx, BOOT_STAGE_REG) = p->busy;
	CSR(ctx, FUNC_SCRATCH_CSR) = BIT(2);
	err = btintel_pcie_setup(data->hdev);
	KUNIT_EXPECT_EQ(test, err, p->remove ? -ENODEV : -ECANCELED);
	KUNIT_EXPECT_EQ(test, r->phase, p->phase);
	KUNIT_EXPECT_EQ(test, ctx->boots, 1);
	KUNIT_EXPECT_TRUE(test, ctx->saw_scratch);
	KUNIT_EXPECT_EQ(test, CSR(ctx, FUNC_SCRATCH_CSR), BIT(2));
	KUNIT_EXPECT_EQ(test, r->history->next, RESET_NEW);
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
	data->reset->history->next = TOP_WAIT;
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(hdev), -ECANCELED);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_PLDR);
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

	data->reset->phase = RESET_NEW;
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
	data->reset->phase = TOP_WAIT;
	KUNIT_EXPECT_FALSE(test, btintel_top_finished(data));
	CSR(ctx, BOOT_STAGE_REG) = 0;
	btintel_pcie_msix_gp0_handler(data);
	KUNIT_EXPECT_TRUE(test, btintel_top_finished(data));
	KUNIT_EXPECT_FALSE(test, completion_done(&data->reset->reply));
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

/* R3/R4: drive the worker through quiesce, fallback and handoff. */
struct btintel_attempt {
	const char *name;
	enum btintel_phase phase;
	int flr_err, pldr_err, probe_err;
	unsigned int flrs, pldrs, probes;
	enum btintel_phase next;
};

static const struct btintel_attempt attempts[] = {
	{ "prepare", TOP_PREPARE, 0, 0, -EPROBE_DEFER, 1, 0, 1, TOP_WAIT },
	{ "complete", TOP_COMPLETE, 0, 0, -EPROBE_DEFER, 1, 0, 1,
	  TOP_COMPLETE },
	{ "unbound", TOP_COMPLETE, 0, 0, 0, 1, 0, 1, RESET_NEW },
	{ "probe_failed", TOP_PREPARE, 0, 0, -ENOMEM, 1, 0, 1, RESET_NEW },
	{ "first_flr_failed", TOP_PREPARE, -EIO, 0, -EPROBE_DEFER,
	  1, 1, 1, RESET_NEW },
	{ "final_flr_failed", TOP_COMPLETE, -ETIMEDOUT, 0, -EPROBE_DEFER,
	  1, 1, 1, RESET_NEW },
	{ "unsupported", RESET_PLDR, 0, -EOPNOTSUPP, -EPROBE_DEFER,
	  1, 1, 1, RESET_NEW },
	{ "both_failed", RESET_PLDR, -EIO, -EIO, 0, 1, 1, 0, RESET_NEW },
	{ "busy_flr", TOP_COMPLETE, -EAGAIN, 0, 0, 1, 0, 0, RESET_NEW },
	{ "busy_pldr", RESET_PLDR, 0, -EBUSY, 0, 0, 1, 0, RESET_NEW },
};

static void btintel_attempt_name(const struct btintel_attempt *p, char *s)
{
	strscpy(s, p->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(btintel_attempt, attempts, btintel_attempt_name);

static void btintel_test_attempt(struct kunit *test)
{
	const struct btintel_attempt *p = test->param_value;
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	struct btintel_reset *r = data->reset;

	ctx->flr_err = p->flr_err;
	ctx->pldr_err = p->pldr_err;
	ctx->probe_err = p->probe_err;
	r->phase = p->phase;
	r->history->recovering = true;
	if (p->phase == RESET_PLDR) {
		r->history->next = TOP_WAIT;
		r->history->extra = true;
	}
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->flrs, p->flrs);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, p->pldrs);
	KUNIT_EXPECT_EQ(test, ctx->probes, p->probes);
	KUNIT_EXPECT_EQ(test, r->history->next, p->next);
	KUNIT_EXPECT_EQ(test, r->history->recovering,
			p->probe_err == -EPROBE_DEFER);
	KUNIT_EXPECT_EQ(test, r->history->expires, 0);
	if (!p->probes) {
		KUNIT_EXPECT_FALSE(test, r->history->extra);
		KUNIT_EXPECT_EQ(test, r->phase, RESET_FAILED);
		KUNIT_EXPECT_PTR_EQ(test, r->owner, data);
	} else {
		KUNIT_EXPECT_NULL(test, r->owner);
	}
}

static void btintel_test_variant(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;
	u8 variants[] = { 0, BTINTEL_HWID_SCP2 - 1, BTINTEL_HWID_BZRIW };

	for (int i = 0; i < ARRAY_SIZE(variants); i++) {
		data->dmp_hdr.cnvi_bt = variants[i] << 16;
		btintel_pcie_hw_error(data->hdev, 0x13);
		KUNIT_EXPECT_EQ(test, r->phase, RESET_PLDR);
		flush_work(&r->work);
		r->phase = RESET_IDLE;
		r->history->recovering = false;
		r->history->expires = 0;
	}
	data->dmp_hdr.cnvi_bt = BTINTEL_HWID_SCP2 << 16;
	data->pdev->subsystem_device = 0;
	btintel_pcie_hw_error(data->hdev, 0x13);
	KUNIT_EXPECT_EQ(test, r->phase, RESET_PLDR);
}

static void btintel_test_post_top_budget(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;
	time64_t start = ktime_get_boottime_seconds();

	r->history->next = TOP_COMPLETE;
	r->history->recovering = true;
	KUNIT_ASSERT_EQ(test, btintel_pcie_setup(data->hdev), 0);
	KUNIT_EXPECT_FALSE(test, r->history->recovering);
	KUNIT_EXPECT_GE(test, r->history->expires,
			start + BTINTEL_PCIE_RESET_WINDOW_SECS);
	data->dmp_hdr.cnvi_bt = 0;
	btintel_pcie_hw_error(data->hdev, 0x13);
	KUNIT_EXPECT_EQ(test, r->phase, RESET_PLDR);
	btintel_ctx(data)->pldr_err = -EBUSY;
	btintel_test_run(data);
	KUNIT_EXPECT_FALSE(test, r->history->recovering);
	btintel_pcie_hw_error(data->hdev, 0x13);
	KUNIT_EXPECT_EQ(test, r->phase, RESET_FAILED);
	r->history->expires = start;
	data->dmp_hdr.cnvi_bt = BTINTEL_HWID_SCP2 << 16;
	btintel_pcie_hw_error(data->hdev, 0x13);
	KUNIT_EXPECT_EQ(test, r->phase, TOP_PREPARE);
}

static void btintel_test_persistent_exception(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;

	/* Even if the window expired during probe, this is the same
	 * recovery sequence. A second failure cannot buy a new reset.
	 */
	r->history->recovering = true;
	r->history->expires = 0;
	btintel_ctx(data)->exception = true;
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(data->hdev), -ENOSPC);
	KUNIT_EXPECT_EQ(test, r->phase, RESET_FAILED);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, btintel_ctx(data)->pldrs, 0);
}

static void btintel_test_latched_wifi(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	data->reset->phase = TOP_COMPLETE;
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	btintel_pcie_msix_gp1_handler(data);
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
	CSR(ctx, MBOX_2_REG) = BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 0);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
	KUNIT_EXPECT_EQ(test, data->reset->history->next, RESET_NEW);
}

static void btintel_test_late_wifi(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	data->reset->phase = RESET_FLR;
	ctx->late_causes = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	ctx->flr_err = -EIO;
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1 |
				    BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	CSR(ctx, MBOX_2_REG) = BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
	btintel_test_run(data);
	KUNIT_ASSERT_EQ(test, data->reset->phase, RESET_PLDR);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, 1);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
}

static void btintel_test_revoked_worker(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	btintel_pcie_reset(data, RESET_FLR, false);
	data->reset->owner = NULL;
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 0);
	KUNIT_EXPECT_EQ(test, ctx->probes, 0);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_MASK), 0);
}

static void btintel_test_deferred_bind(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_dev_recovery *rec = data->reset->history;

	/* A deferred probe may leave device_reprobe() returning zero. */
	data->reset->phase = TOP_PREPARE;
	btintel_ctx(data)->probe_err = 0;
	rec->recovering = true;
	rec->deferred = true;
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, rec->next, TOP_WAIT);
	KUNIT_EXPECT_TRUE(test, rec->recovering);
	rec->wifi = true;
	btintel_drop_intent(rec);
	KUNIT_EXPECT_EQ(test, rec->next, RESET_NEW);
	KUNIT_EXPECT_FALSE(test, rec->deferred || rec->recovering || rec->wifi);
}

/* R5: setup, cancelled power-on, S0ix and power loss. */
static void btintel_test_power_on(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;

	r->phase = RESET_SETUP;
	KUNIT_EXPECT_EQ(test, btintel_pcie_suspend_begin(data), -EBUSY);
	r->phase = RESET_NEW;
	INIT_WORK(&data->hdev->power_on, btintel_test_noop);
	hci_dev_set_flag(data->hdev, HCI_SETUP);
	cancel_work_sync(&data->hdev->power_on);
	KUNIT_ASSERT_EQ(test, btintel_pcie_suspend_begin(data), 0);
	KUNIT_EXPECT_EQ(test, btintel_pcie_setup(data->hdev), -EBUSY);
	KUNIT_EXPECT_EQ(test, btintel_ctx(data)->downloads, 0);
	btintel_pcie_suspend_end(data, false);
	KUNIT_EXPECT_FALSE(test, r->suspended);
	KUNIT_EXPECT_EQ(test, r->phase, RESET_NEW);
}

static void btintel_test_power_loss(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	struct btintel_reset *r = data->reset;
	enum btintel_phase phases[] = { TOP_PREPARE, TOP_COMPLETE };

	for (int i = 0; i < ARRAY_SIZE(phases); i++) {
		r->phase = phases[i];
		KUNIT_ASSERT_EQ(test, btintel_pcie_suspend_begin(data), 0);
		btintel_test_run(data);
		KUNIT_EXPECT_EQ(test, ctx->flrs, 0);
		KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_MASK), 0);
		btintel_pcie_suspend_end(data, true);
		KUNIT_EXPECT_EQ(test, r->phase, RESET_FLR);
		flush_work(&r->work);
	}
}

static void btintel_test_thaw(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	btintel_pcie_config_msix(data);
	KUNIT_ASSERT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), 0);
	KUNIT_EXPECT_TRUE(test, data->reset->suspended);
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_ROM;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1 |
		BTINTEL_PCIE_MSIX_HW_INT_CAUSES_FWTRIG;
	KUNIT_ASSERT_EQ(test, btintel_pcie_thaw(&data->pdev->dev), 0);
	KUNIT_EXPECT_FALSE(test, data->reset->suspended);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
	KUNIT_EXPECT_TRUE(test, CSR(ctx, IPC_DOORBELL_VEC_REG) &
			  BTINTEL_PCIE_CSR_DOORBELL_MBOX_READ_CONFIRM);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_MASK) &
			BTINTEL_ASYNC_CAUSES, 0);
}

static void btintel_test_abort_suspend(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	u32 mask;

	ctx->pm_err = -EBUSY;
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_ROM;
	btintel_pcie_config_msix(data);
	KUNIT_EXPECT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), -EBUSY);
	KUNIT_EXPECT_FALSE(test, data->reset->suspended);
	mask = CSR(ctx, MSIX_HW_INT_MASK);
	KUNIT_EXPECT_EQ(test, mask & BTINTEL_ASYNC_CAUSES, 0);
	KUNIT_EXPECT_NE(test, mask & BTINTEL_PCIE_MSIX_HW_INT_CAUSES_HW_RFKILL,
			0);
}

static void btintel_test_resume_lost_fw(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	set_bit(BTINTEL_PCIE_SETUP_DONE, &data->flags);
	KUNIT_ASSERT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), 0);
	ctx->pm_err = -EBUSY;
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_ROM;
	btintel_pcie_thaw(&data->pdev->dev);
	KUNIT_EXPECT_FALSE(test, data->reset->suspended);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_FLR);
	flush_workqueue(data->dump_workqueue);
	KUNIT_EXPECT_EQ(test, ctx->dumps, 1);
}

static void btintel_test_blocked_tx(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct hci_dev *hdev = data->hdev;
	struct sk_buff *skb;

	skb = bt_skb_alloc(0, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, skb);
	data->reset->phase = RESET_SETUP;
	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	KUNIT_EXPECT_EQ(test, btintel_pcie_send_frame(hdev, skb), -ENODEV);
	data->reset->history->wifi = false;
	set_bit(BTINTEL_PCIE_CORE_HALTED, &data->flags);
	KUNIT_EXPECT_EQ(test, btintel_pcie_send_frame(hdev, skb), -ENODEV);
	kfree_skb(skb);
}

/* R6: the boot stage after a failed reset, not a cached value, decides
 * whether the original binding can resume interrupt delivery.
 */
struct btintel_stage {
	const char *name;
	u32 stage;
	bool setup, ready;
};

static const struct btintel_stage stages[] = {
	{ "rom", BTINTEL_PCIE_CSR_BOOT_STAGE_ROM, false, true },
	{ "iml", BTINTEL_PCIE_CSR_BOOT_STAGE_IML, false, true },
	{ "operational", BTINTEL_PCIE_CSR_BOOT_STAGE_OPFW, true, true },
	{ "lost_firmware", BTINTEL_PCIE_CSR_BOOT_STAGE_ROM, true, false },
	{ "bar_unavailable", U32_MAX, true, false },
	{ "halted", BTINTEL_PCIE_CSR_BOOT_STAGE_OPFW |
		    BTINTEL_PCIE_CSR_BOOT_STAGE_DEVICE_HALTED, true, false },
	{ "d3", BTINTEL_PCIE_CSR_BOOT_STAGE_ROM |
		BTINTEL_PCIE_CSR_BOOT_STAGE_D3_STATE_READY, false, false },
	{ "locked", BTINTEL_PCIE_CSR_BOOT_STAGE_IML |
		    BTINTEL_PCIE_CSR_BOOT_STAGE_IML_LOCKDOWN, false, false },
};

static void btintel_stage_name(const struct btintel_stage *p, char *s)
{
	strscpy(s, p->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(btintel_stage, stages, btintel_stage_name);

static void btintel_test_stage(struct kunit *test)
{
	const struct btintel_stage *p = test->param_value;
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	u32 mask;

	if (p->setup)
		set_bit(BTINTEL_PCIE_SETUP_DONE, &data->flags);
	data->reset->phase = RESET_FLR;
	ctx->flr_err = -ETIMEDOUT;
	CSR(ctx, BOOT_STAGE_REG) = p->stage;
	if (p->stage == U32_MAX)
		CSR(ctx, MSIX_HW_INT_CAUSES) = U32_MAX;
	btintel_test_run(data);
	mask = CSR(ctx, MSIX_HW_INT_MASK);
	KUNIT_EXPECT_FALSE(test, data->reset->exception);
	KUNIT_EXPECT_EQ(test, test_bit(BTINTEL_PCIE_CORE_HALTED, &data->flags),
			!p->ready);
	if (!p->ready) {
		u32 expected = U32_MAX;

		if (p->stage != U32_MAX &&
		    !(p->stage & BTINTEL_PCIE_CSR_BOOT_STAGE_D3_STATE_READY))
			expected &= ~BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
		KUNIT_EXPECT_EQ(test, mask, expected);
		KUNIT_EXPECT_TRUE(test, btintel_retry_blocked(data));
		return;
	}
	KUNIT_EXPECT_FALSE(test, ctx->bad_order);
	KUNIT_EXPECT_EQ(test, mask & BTINTEL_ASYNC_CAUSES, 0);
	KUNIT_EXPECT_EQ(test, !p->setup,
			!!(mask & BTINTEL_PCIE_MSIX_HW_INT_CAUSES_HW_RFKILL));
	KUNIT_EXPECT_EQ(test, data->reset->phase,
			p->setup ? RESET_IDLE : RESET_FAILED);
}

#ifdef CONFIG_ACPI
static void btintel_test_wifi_ownership(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_wifi_unbind unbind = {
		.dev = &data->pdev->dev,
		.task = current,
	};
	unsigned long event = BUS_NOTIFY_UNBOUND_DRIVER;

	btintel_pcie_wifi_notify(&unbind.nb, event, &data->hdev->dev);
	KUNIT_EXPECT_FALSE(test, unbind.detached);
	btintel_pcie_wifi_notify(&unbind.nb, BUS_NOTIFY_UNBIND_DRIVER,
				 unbind.dev);
	KUNIT_EXPECT_FALSE(test, unbind.detached);
	btintel_pcie_wifi_notify(&unbind.nb, event, unbind.dev);
	KUNIT_EXPECT_TRUE(test, unbind.detached);
	/* A concurrent unbind is not ours to reverse. */
	unbind.task = &init_task;
	btintel_pcie_wifi_notify(&unbind.nb, event, unbind.dev);
	KUNIT_EXPECT_FALSE(test, unbind.detached);
}
#endif

static void btintel_test_latched_exception(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	set_bit(BTINTEL_PCIE_SETUP_DONE, &data->flags);
	data->reset->phase = RESET_FLR;
	ctx->flr_err = -EIO;
	ctx->late_causes = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_HWEXP;
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_OPFW;
	btintel_test_run(data);
	KUNIT_EXPECT_TRUE(test, data->reset->exception);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
	btintel_pcie_msix_hw_exp_handler(data);
	flush_workqueue(data->dump_workqueue);
	KUNIT_EXPECT_EQ(test, ctx->errors, 1);
	KUNIT_EXPECT_EQ(test, ctx->dumps, 1);
	data->dbg_path_cache = BTINTEL_PCIE_DRAM;
	btintel_pcie_user_dump_req_worker(&data->user_dump_req_work);
	flush_workqueue(data->dump_workqueue);
	KUNIT_EXPECT_EQ(test, ctx->dumps, 2);
	KUNIT_EXPECT_EQ(test, CSR(ctx, IPC_CONTROL_REG), 0);
}

/* R7: the exception reader gets bytes from a synthetic memory window. */
static void btintel_test_dump_tlv(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	const u8 stream[] = {
		2, 1, 0, 0xaa,
		1, 3, 0, HCI_EV_HARDWARE_ERROR, 1, 0x13,
		2, 1, 0, 0xbb,
		1, 3, 0, HCI_EV_HARDWARE_ERROR, 1, 0x00,
	};

	data->dmp_hdr.cnvi_top = BTINTEL_CNVI_SCP2;
	data->dump_info.exception_dump_addr = 0x100;
	data->dump_info.exception_dump_len = sizeof(ctx->dump);
	put_unaligned_le32(BTINTEL_PCIE_MAGIC_NUM, ctx->dump);
	memcpy(ctx->dump + 4, stream, sizeof(stream));
	btintel_pcie_read_hwexp(data);
	KUNIT_EXPECT_EQ(test, data->reset->phase, TOP_PREPARE);
}

static void btintel_test_truncated_dump(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	data->dmp_hdr.cnvi_top = BTINTEL_CNVI_SCP2;
	data->dump_info.exception_dump_addr = 0x100;
	data->dump_info.exception_dump_len = 8;
	put_unaligned_le32(BTINTEL_PCIE_MAGIC_NUM, ctx->dump);
	ctx->dump[4] = 1;
	ctx->dump[5] = 3;
	ctx->dump[7] = HCI_EV_HARDWARE_ERROR;
	btintel_pcie_read_hwexp(data);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_FLR);
}

static void btintel_test_exception_wait(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;

	r->phase = TOP_WAIT;
	set_bit(BTINTEL_PCIE_USER_TRIGGERED_DUMP, &data->flags);
	btintel_pcie_msix_hw_exp_handler(data);
	KUNIT_EXPECT_TRUE(test, completion_done(&r->reply));
	KUNIT_EXPECT_TRUE(test, btintel_top_finished(data));
	KUNIT_EXPECT_FALSE(test, btintel_pcie_consume_user_dump(data));
	KUNIT_EXPECT_TRUE(test, test_bit(BTINTEL_PCIE_CORE_HALTED,
					 &data->flags));
}

static void btintel_test_unreadable_dump(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	data->dmp_hdr.cnvi_top = BTINTEL_CNVI_SCP2;
	data->dump_info.exception_dump_addr = 0x100;
	data->dump_info.exception_dump_len = 64;
	btintel_pcie_read_hwexp(data);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_FLR);
}

static void btintel_test_hci_delivery(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct hci_dev *hdev = data->hdev;
	const u8 event[] = { HCI_EV_HARDWARE_ERROR, 1, 0x13 };
	struct sk_buff *skb;

	/* Stop at the real HCI RX queue, before socket fanout. */
	set_bit(HCI_INIT, &hdev->flags);
	btintel_pcie_deliver_hw_error(data, 0x13);
	clear_bit(HCI_INIT, &hdev->flags);
	hci_dev_set_flag(hdev, HCI_USER_CHANNEL);
	set_bit(HCI_UP, &hdev->flags);
	btintel_pcie_deliver_hw_error(data, 0x13);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_IDLE);
	KUNIT_ASSERT_EQ(test, skb_queue_len(&hdev->rx_q), 2);
	skb_queue_walk(&hdev->rx_q, skb) {
		KUNIT_EXPECT_EQ(test, hci_skb_pkt_type(skb), HCI_EVENT_PKT);
		KUNIT_ASSERT_EQ(test, skb->len, sizeof(event));
		KUNIT_EXPECT_MEMEQ(test, skb->data, event, sizeof(event));
	}

	/* The user-channel flag can outlive the receiver during close. */
	clear_bit(HCI_UP, &hdev->flags);
	btintel_pcie_deliver_hw_error(data, 0x13);
	KUNIT_EXPECT_EQ(test, skb_queue_len(&hdev->rx_q), 2);
	KUNIT_EXPECT_EQ(test, data->reset->phase, TOP_PREPARE);
}

static void btintel_test_unbudgeted_reset(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_dev_recovery *rec = data->reset->history;

	rec->extra = true;
	btintel_pcie_hci_reset(data->hdev);
	btintel_test_run(data);
	KUNIT_EXPECT_FALSE(test, rec->recovering);
	KUNIT_EXPECT_FALSE(test, rec->extra);
}

static void btintel_test_wifi_budget(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	btintel_top_reply(data, BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST);
	btintel_test_run(data);
	KUNIT_EXPECT_FALSE(test, data->reset->history->recovering);
	KUNIT_EXPECT_EQ(test, data->reset->history->expires, 0);
}

static void btintel_test_setup_failure(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	data->reset->history->recovering = true;
	btintel_ctx(data)->download_err = -EIO;
	KUNIT_ASSERT_EQ(test, btintel_pcie_setup(data->hdev), -EIO);
	btintel_pcie_hw_error(data->hdev, 0x13);
	KUNIT_EXPECT_EQ(test, data->reset->phase, TOP_PREPARE);
}

static void btintel_test_remove_flr(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->remove = true;
	btintel_pcie_hci_reset(data->hdev);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->probes, 0);
}

static void btintel_test_remove_pldr(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->remove = true;
	ctx->pldr_err = -EIO;
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_ROM;
	btintel_pcie_reset(data, RESET_PLDR, false);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 0);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_MASK), U32_MAX);
}

static void btintel_test_abort_hwexp(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->pm_err = -EBUSY;
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_DEVICE_HALTED;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_HWEXP;
	KUNIT_EXPECT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), -EBUSY);
	flush_workqueue(data->dump_workqueue);
	KUNIT_EXPECT_EQ(test, ctx->errors, 1);
	KUNIT_EXPECT_EQ(test, ctx->dumps, 1);
	KUNIT_EXPECT_TRUE(test, data->reset->exception);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
}

static void btintel_test_abort_wifi(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	u32 gp1 = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;

	ctx->pm_err = -EBUSY;
	set_bit(BTINTEL_PCIE_CORE_HALTED, &data->flags);
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_DEVICE_HALTED;
	KUNIT_EXPECT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), -EBUSY);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_MASK) & gp1, 0);
}

static void btintel_test_masked_split(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->split = true;
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	btintel_pcie_hci_reset(data->hdev);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 0);
}

static void btintel_test_vendor_reset(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->pldr_err = -EOPNOTSUPP;
	vendor_reset_store(&data->pdev->dev, NULL, "0", 1);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->pldrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 0);
}

static void btintel_test_retry_wifi(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	data->reset->phase = RESET_SETUP;
	btintel_pcie_config_msix(data);
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1 |
				    BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	CSR(ctx, MBOX_2_REG) = BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	KUNIT_EXPECT_FALSE(test, btintel_pcie_quiesce_download(data));
	KUNIT_EXPECT_TRUE(test, data->reset->history->wifi);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_MASK), ~data->hw_init_mask);
}

static void btintel_test_abort_lost_fw(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	btintel_ctx(data)->pm_err = -EBUSY;
	KUNIT_EXPECT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), -EBUSY);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_FLR);
}

static void btintel_test_late_rx(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	data->reset->phase = RESET_PLDR;
	KUNIT_EXPECT_EQ(test, btintel_pcie_restart_rx(data), -ECANCELED);
}

/* Model the request lock taken by fatal error injection from rfkill. */
static void btintel_test_rfkill(struct work_struct *work)
{
	struct btintel_pcie_data *data;

	data = container_of(work, struct btintel_pcie_data,
			    hw_rfkill_work.work);
	mutex_lock(&data->hdev->req_lock);
	mutex_unlock(&data->hdev->req_lock);
}

static void btintel_test_rfkill_locking(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct hci_dev *hdev = data->hdev;
	int err;

	mutex_init(&hdev->req_lock);
	INIT_DELAYED_WORK(&data->hw_rfkill_work, btintel_test_rfkill);
	mutex_lock(&hdev->req_lock);
	err = btintel_pcie_setup(hdev);
	mutex_unlock(&hdev->req_lock);
	KUNIT_ASSERT_EQ(test, err, 0);
	flush_delayed_work(&data->hw_rfkill_work);
	btintel_pcie_hci_reset(hdev);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, btintel_ctx(data)->flrs, 1);
}

static void btintel_test_rejected_owner(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_dev_recovery *rec = data->reset->history;

	rec->recovering = true;
	rec->expires = TIME64_MAX;
	btintel_ctx(data)->exception = true;
	KUNIT_ASSERT_EQ(test, btintel_pcie_setup(data->hdev), -ENOSPC);
	KUNIT_EXPECT_FALSE(test, rec->recovering);
	btintel_pcie_hw_error(data->hdev, 0);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_FAILED);
	/* Independent, unbudgeted recovery remains available. */
	btintel_pcie_hci_reset(data->hdev);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_FLR);
}

static void btintel_test_setup_contention(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_reset *r = data->reset;
	int err;

	/* Suspend holds run but has not yet claimed the device. */
	r->phase = RESET_NEW;
	mutex_lock(&r->run);
	err = btintel_pcie_setup(data->hdev);
	mutex_unlock(&r->run);
	KUNIT_EXPECT_EQ(test, err, 0);
	KUNIT_EXPECT_EQ(test, r->phase, RESET_IDLE);
}

static void btintel_test_resume_hwexp(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	set_bit(BTINTEL_PCIE_SETUP_DONE, &data->flags);
	KUNIT_ASSERT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), 0);
	ctx->pm_err = -EBUSY;
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_DEVICE_HALTED;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_HWEXP;
	KUNIT_EXPECT_EQ(test, btintel_pcie_thaw(&data->pdev->dev), -EBUSY);
	flush_workqueue(data->dump_workqueue);
	KUNIT_EXPECT_EQ(test, ctx->errors, 1);
	KUNIT_EXPECT_EQ(test, ctx->dumps, 1);
	KUNIT_EXPECT_TRUE(test, data->reset->exception);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
	KUNIT_EXPECT_FALSE(test, data->reset->suspended);
	KUNIT_EXPECT_FALSE(test, btintel_pcie_resetting(data));
}

static void btintel_test_wifi_preempts_complete(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_dev_recovery *rec = data->reset->history;

	rec->recovering = true;
	rec->next = TOP_COMPLETE;
	btintel_ctx(data)->wifi = true;
	KUNIT_ASSERT_EQ(test, btintel_pcie_setup(data->hdev), -ECANCELED);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_PLDR);
	KUNIT_EXPECT_EQ(test, rec->expires, 0);
	KUNIT_EXPECT_FALSE(test, rec->extra);
}

static void btintel_test_early_variant(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_data *intel = hci_get_priv(data->hdev);

	/* Running firmware can skip the common download preparation. */
	intel->cnvi_bt = 0;
	data->dmp_hdr.cnvi_bt = BTINTEL_HWID_SCP2 << 16;
	btintel_pcie_hw_error(data->hdev, 0x13);
	KUNIT_EXPECT_EQ(test, data->reset->phase, TOP_PREPARE);
}

static void btintel_test_gp1_only(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	u16 idx[BTINTEL_PCIE_NUM_QUEUES] = {};
	u32 masked = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP0 |
		     BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP2;

	data->ia.cr_hia = idx;
	data->ia.cr_tia = idx;
	data->alive_intr_ctxt = BTINTEL_PCIE_ROM;
	btintel_pcie_disable_interrupts(data);
	btintel_pcie_restore_gp1(data);
	CSR(ctx, MSIX_FH_INT_CAUSES) = 3;
	CSR(ctx, MSIX_HW_INT_CAUSES) = masked |
		BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	btintel_pcie_irq_msix_handler(0, &data->msix_entries[0]);
	KUNIT_EXPECT_TRUE(test, data->reset->fragment);
	KUNIT_EXPECT_FALSE(test, data->gp0_received);
	KUNIT_EXPECT_FALSE(test, data->rfkill_wait_done);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), masked);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_FH_INT_CAUSES), 3);
}

static void btintel_test_inaccessible_irq(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	u16 idx[BTINTEL_PCIE_NUM_QUEUES] = {};

	data->ia.cr_hia = idx;
	data->ia.cr_tia = idx;
	CSR(ctx, MSIX_HW_INT_CAUSES) = U32_MAX;
	CSR(ctx, MSIX_FH_INT_CAUSES) = U32_MAX;
	CSR(ctx, MSIX_HW_INT_MASK) = U32_MAX;
	CSR(ctx, MSIX_FH_INT_MASK) = U32_MAX;
	btintel_pcie_irq_msix_handler(0, &data->msix_entries[0]);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), U32_MAX);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_FH_INT_CAUSES), U32_MAX);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_AUTOMASK_ST), 0);
}

static void btintel_test_fragment_timeout(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	KUNIT_ASSERT_TRUE(test, btintel_pcie_quiesce_download(data));
	KUNIT_EXPECT_FALSE(test, data->reset->fragment);
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
	CSR(ctx, MBOX_2_REG) = BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
	btintel_pcie_msix_gp1_handler(data);
	KUNIT_EXPECT_FALSE(test, data->reset->history->wifi);
}

static void btintel_test_fragment_abort(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	data->reset->fragment = true;
	CSR(ctx, MSIX_HW_INT_CAUSES) = U32_MAX;
	btintel_pcie_finish_gp1(data);
	KUNIT_EXPECT_FALSE(test, data->reset->fragment);
	KUNIT_EXPECT_EQ(test, ctx->cause_reads, 1);
	set_bit(BTINTEL_PCIE_REMOVING, &data->flags);
	data->reset->fragment = true;
	btintel_pcie_finish_gp1(data);
	KUNIT_EXPECT_FALSE(test, data->reset->fragment);
	KUNIT_EXPECT_EQ(test, ctx->cause_reads, 1);
}

static void btintel_test_post_top_exception(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_dev_recovery *rec = data->reset->history;

	rec->recovering = true;
	rec->next = TOP_COMPLETE;
	btintel_ctx(data)->exception = true;
	KUNIT_ASSERT_EQ(test, btintel_pcie_setup(data->hdev), -ECANCELED);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_PLDR);
	KUNIT_EXPECT_FALSE(test, rec->extra);
	KUNIT_EXPECT_TRUE(test, rec->recovering);
}

static void btintel_test_quiesced_suspend(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;

	data->reset->phase = RESET_FLR;
	data->reset->quiesced = true;
	KUNIT_EXPECT_EQ(test, btintel_pcie_suspend_begin(data), -EBUSY);
	KUNIT_EXPECT_FALSE(test, data->reset->suspended);
}

static void btintel_test_delayed_exception(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	data->reset->history->recovering = true;
	ctx->exception = true;
	KUNIT_ASSERT_EQ(test, btintel_pcie_setup(data->hdev), -ENOSPC);
	flush_workqueue(data->dump_workqueue);
	KUNIT_ASSERT_EQ(test, ctx->errors, 1);
	/* The dump finishes after the window expired. Its event must
	 * still be delivered, but it cannot start a second sequence.
	 */
	btintel_pcie_deliver_hw_error(data, 0x13);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->pldrs + ctx->flrs, 0);
	KUNIT_EXPECT_EQ(test, ctx->probes, 0);
}

static void btintel_test_expired_exception(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_pcie_dev_recovery *rec = data->reset->history;

	rec->expires = TIME64_MAX;
	btintel_ctx(data)->exception = true;
	KUNIT_ASSERT_EQ(test, btintel_pcie_setup(data->hdev), -ENOSPC);
	rec->expires = 0;
	set_bit(HCI_INIT, &data->hdev->flags);
	btintel_pcie_deliver_hw_error(data, 0x13);
	KUNIT_EXPECT_EQ(test, skb_queue_len(&data->hdev->rx_q), 1);
	btintel_pcie_hw_error(data->hdev, 0x13);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_FAILED);
	KUNIT_EXPECT_FALSE(test, rec->recovering);
}

static void btintel_test_vendor_power_loss(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->pldr_err = -EOPNOTSUPP;
	KUNIT_ASSERT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), 0);
	vendor_reset_store(&data->pdev->dev, NULL, "0", 1);
	btintel_pcie_restore(&data->pdev->dev);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->probes, 1);
}

static void btintel_test_vendor_resume_failure(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	ctx->pldr_err = -EOPNOTSUPP;
	KUNIT_ASSERT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), 0);
	vendor_reset_store(&data->pdev->dev, NULL, "0", 1);
	ctx->pm_err = -EBUSY;
	btintel_pcie_thaw(&data->pdev->dev);
	btintel_test_run(data);
	KUNIT_EXPECT_EQ(test, ctx->flrs, 1);
	KUNIT_EXPECT_EQ(test, ctx->probes, 1);
}

static void btintel_test_thaw_hwexp(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	set_bit(BTINTEL_PCIE_SETUP_DONE, &data->flags);
	KUNIT_ASSERT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), 0);
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_DEVICE_HALTED;
	CSR(ctx, MSIX_HW_INT_CAUSES) = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_HWEXP;
	KUNIT_EXPECT_EQ(test, btintel_pcie_thaw(&data->pdev->dev), 0);
	flush_workqueue(data->dump_workqueue);
	KUNIT_EXPECT_EQ(test, ctx->errors, 1);
	KUNIT_EXPECT_EQ(test, ctx->dumps, 1);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&data->hw_rfkill_work));
}

static void btintel_test_unmask_hwexp(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	KUNIT_ASSERT_EQ(test, btintel_pcie_freeze(&data->pdev->dev), 0);
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_OPFW;
	ctx->on_unmask = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_HWEXP;
	KUNIT_ASSERT_EQ(test, btintel_pcie_thaw(&data->pdev->dev), 0);
	flush_workqueue(data->dump_workqueue);
	KUNIT_EXPECT_EQ(test, ctx->errors, 1);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_MASK) &
			BTINTEL_ASYNC_CAUSES,
			BTINTEL_PCIE_MSIX_HW_INT_CAUSES_HWEXP);
}

static void btintel_test_d3_gp1(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	u32 gp1 = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;

	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_D3_STATE_READY;
	CSR(ctx, MSIX_HW_INT_CAUSES) = gp1;
	btintel_pcie_drain_gp1(data);
	btintel_pcie_irq_msix_handler(0, &data->msix_entries[0]);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), gp1);
	KUNIT_EXPECT_EQ(test, CSR(ctx, IPC_DOORBELL_VEC_REG), 0);
}

static void btintel_test_unmask_gp1(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);

	btintel_pcie_disable_interrupts(data);
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1 |
				    BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	CSR(ctx, MBOX_2_REG) = BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
	ctx->on_unmask = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;
	btintel_pcie_restore_gp1(data);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_PLDR);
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
	btintel_pcie_hci_reset(data->hdev);
	btintel_test_run(data);
	KUNIT_EXPECT_FALSE(test, data->reset->fragment);
	KUNIT_EXPECT_EQ(test, data->reset->phase, RESET_PLDR);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
}

static void btintel_test_download_reset_failure(struct kunit *test)
{
	struct btintel_pcie_data *data = test->priv;
	struct btintel_test_reset *ctx = btintel_ctx(data);
	u32 gp1 = BTINTEL_PCIE_MSIX_HW_INT_CAUSES_GP1;

	data->reset->phase = RESET_SETUP;
	KUNIT_ASSERT_TRUE(test, btintel_pcie_quiesce_download(data));
	CSR(ctx, FUNC_CTRL_REG) = BTINTEL_PCIE_CSR_FUNC_CTRL_BUS_MASTER_STS;
	CSR(ctx, BOOT_STAGE_REG) = BTINTEL_PCIE_CSR_BOOT_STAGE_DEVICE_HALTED;
	CSR(ctx, MBOX_STATUS_REG) = BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX1 |
				    BTINTEL_PCIE_CSR_MBOX_STATUS_MBOX2;
	CSR(ctx, MBOX_1_REG) = BTINTEL_PCIE_TOP_SILENT_RESET;
	CSR(ctx, MBOX_2_REG) = BTINTEL_PCIE_TOP_RESET_WIFI_REQUEST;
	ctx->on_unmask = gp1;
	KUNIT_EXPECT_EQ(test, btintel_pcie_reset_download(data), -ENODEV);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_MASK), ~gp1);
	KUNIT_EXPECT_FALSE(test, ctx->bad_order);
	KUNIT_EXPECT_TRUE(test, data->reset->history->wifi);
	KUNIT_EXPECT_EQ(test, CSR(ctx, MSIX_HW_INT_CAUSES), 0);
}

static struct kunit_case btintel_reset_cases[] = {
	KUNIT_CASE(btintel_test_download_reset_failure),
	KUNIT_CASE(btintel_test_delayed_exception),
	KUNIT_CASE(btintel_test_expired_exception),
	KUNIT_CASE(btintel_test_vendor_power_loss),
	KUNIT_CASE(btintel_test_vendor_resume_failure),
	KUNIT_CASE(btintel_test_thaw_hwexp),
	KUNIT_CASE(btintel_test_unmask_hwexp),
	KUNIT_CASE(btintel_test_d3_gp1),
	KUNIT_CASE(btintel_test_unmask_gp1),
	KUNIT_CASE(btintel_test_split_restore),
	KUNIT_CASE(btintel_test_quiesced_suspend),
	KUNIT_CASE(btintel_test_fragment_abort),
	KUNIT_CASE(btintel_test_post_top_exception),
	KUNIT_CASE(btintel_test_rejected_owner),
	KUNIT_CASE(btintel_test_setup_contention),
	KUNIT_CASE(btintel_test_resume_hwexp),
	KUNIT_CASE(btintel_test_wifi_preempts_complete),
	KUNIT_CASE(btintel_test_early_variant),
	KUNIT_CASE(btintel_test_gp1_only),
	KUNIT_CASE(btintel_test_inaccessible_irq),
	KUNIT_CASE(btintel_test_fragment_timeout),
	KUNIT_CASE(btintel_test_rfkill_locking),
	KUNIT_CASE(btintel_test_late_rx),
	KUNIT_CASE(btintel_test_abort_lost_fw),
	KUNIT_CASE(btintel_test_retry_wifi),
	KUNIT_CASE(btintel_test_unbudgeted_reset),
	KUNIT_CASE(btintel_test_wifi_budget),
	KUNIT_CASE(btintel_test_setup_failure),
	KUNIT_CASE(btintel_test_remove_flr),
	KUNIT_CASE(btintel_test_remove_pldr),
	KUNIT_CASE(btintel_test_abort_hwexp),
	KUNIT_CASE(btintel_test_abort_wifi),
	KUNIT_CASE(btintel_test_masked_split),
	KUNIT_CASE(btintel_test_vendor_reset),
	KUNIT_CASE(btintel_test_wifi_setup),
	KUNIT_CASE(btintel_test_early_wifi),
	KUNIT_CASE(btintel_test_setup_exception),
	KUNIT_CASE(btintel_test_wifi_preempts_flr),
	KUNIT_CASE(btintel_test_latched_wifi),
	KUNIT_CASE(btintel_test_late_wifi),
	KUNIT_CASE(btintel_test_blocked_tx),
	KUNIT_CASE(btintel_test_boot_address),
	KUNIT_CASE(btintel_test_version_tlv),
	KUNIT_CASE(btintel_test_image_guard),
	KUNIT_CASE(btintel_test_boot_mapping),
	KUNIT_CASE(btintel_test_gp0),
	KUNIT_CASE(btintel_test_rom_ring),
	KUNIT_CASE(btintel_test_split_reply),
	KUNIT_CASE(btintel_test_role_switch),
	KUNIT_CASE(btintel_test_terminal_nack),
	KUNIT_CASE_PARAM(btintel_test_handshake, btintel_handshake_gen_params),
	KUNIT_CASE(btintel_test_variant),
	KUNIT_CASE(btintel_test_budget),
	KUNIT_CASE(btintel_test_post_top_budget),
	KUNIT_CASE(btintel_test_persistent_exception),
	KUNIT_CASE_PARAM(btintel_test_attempt, btintel_attempt_gen_params),
	KUNIT_CASE(btintel_test_removing),
	KUNIT_CASE(btintel_test_revoked_worker),
	KUNIT_CASE(btintel_test_deferred_bind),
	KUNIT_CASE(btintel_test_suspend),
	KUNIT_CASE(btintel_test_power_on),
	KUNIT_CASE(btintel_test_power_loss),
	KUNIT_CASE(btintel_test_thaw),
	KUNIT_CASE(btintel_test_abort_suspend),
	KUNIT_CASE(btintel_test_resume_lost_fw),
#ifdef CONFIG_ACPI
	KUNIT_CASE(btintel_test_wifi_ownership),
#endif
	KUNIT_CASE_PARAM(btintel_test_stage, btintel_stage_gen_params),
	KUNIT_CASE(btintel_test_latched_exception),
	KUNIT_CASE(btintel_test_dump_tlv),
	KUNIT_CASE(btintel_test_truncated_dump),
	KUNIT_CASE(btintel_test_unreadable_dump),
	KUNIT_CASE(btintel_test_exception_wait),
	KUNIT_CASE(btintel_test_hci_delivery),
	{}
};

static struct kunit_suite btintel_reset_suite = {
	.name = "btintel_pcie_reset",
	.init = btintel_test_init,
	.exit = btintel_test_exit,
	.test_cases = btintel_reset_cases,
};
kunit_test_suite(btintel_reset_suite);
