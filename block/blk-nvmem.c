// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * block device NVMEM provider
 *
 * Copyright (c) 2024 Daniel Golle <daniel@makrotopia.org>
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Useful on devices using a whole disk or a partition (e.g. an eMMC boot
 * partition) to store MAC addresses, Bluetooth addresses or Wi-Fi
 * calibration EEPROM data.
 *
 * The NVMEM device is a read-only side channel onto a block device. It never
 * opens or claims the device, so non-exclusive users keep working. Exclusive
 * access is refused while the NVMEM device exists (-EBUSY).
 */

#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/device.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/slab.h>

#include "blk.h"

static int blk_nvmem_reg_read(void *priv, unsigned int from,
			      void *val, size_t bytes)
{
	struct block_device *bdev = priv;
	unsigned int bsize = bdev_logical_block_size(bdev);
	size_t bufsize = max_t(size_t, bsize, PAGE_SIZE);
	loff_t size = bdev_nr_bytes(bdev);
	loff_t pos = from;
	void *buf;
	int ret = 0;

	if (bytes > size || pos > size - bytes)
		return -EIO;

	buf = kmalloc(bufsize, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	while (bytes) {
		loff_t start = round_down(pos, bsize);
		size_t offset = pos - start;
		size_t len = min(bytes, bufsize - offset);

		ret = bdev_rw_virt(bdev, start >> SECTOR_SHIFT, buf,
				   round_up(offset + len, bsize), REQ_OP_READ);
		if (ret)
			break;

		memcpy(val, buf + offset, len);

		val += len;
		pos += len;
		bytes -= len;
	}

	kfree(buf);

	return ret;
}

/*
 * Test whether claiming @bdev exclusively would conflict with an NVMEM device,
 * the whole disk overlaps every partition, partitions do not overlap each other.
 */
bool bdev_overlaps_nvmem(struct block_device *bdev)
{
	struct gendisk *disk = bdev->bd_disk;
	struct block_device *part;
	unsigned long idx;

	lockdep_assert_held(&disk->open_mutex);

	/* Is the part already exported as NVMEM or part of a NVMEM disk? */
	if (bdev_is_partition(bdev)) {
		part = xa_load(&disk->part_tbl, bdev_partno(bdev));

		return (part && part->bd_nvmem) || bdev_whole(bdev)->bd_nvmem;
	}

	/* Is there an NVMEM anywhere on this disk? */
	xa_for_each(&disk->part_tbl, idx, part)
		if (part->bd_nvmem)
			return true;

	return false;
}

/* Register @bdev as an NVMEM device if the device tree describes it as one */
void blk_nvmem_add(struct block_device *bdev)
{
	struct device *dev = &bdev->bd_device;
	struct device_node *np = dev_of_node(dev);
	unsigned int bsize = bdev_logical_block_size(bdev);
	loff_t size = bdev_nr_bytes(bdev);
	struct nvmem_config config = {
		.id		= NVMEM_DEVID_NONE,
		.owner		= THIS_MODULE,
		.word_size	= 1,
		.stride		= 1,
		.read_only	= true,
		.root_only	= true,
		.ignore_wp	= true,
		.dev		= dev,
		.name		= dev_name(dev),
		.of_node	= np,
		.priv		= bdev,
		.reg_read	= blk_nvmem_reg_read,
	};
	struct nvmem_device *nvmem;
	struct device_node *child;

	/* skip devices which do not have a device tree node */
	if (!np)
		return;

	/*
	 * Only register devices which the device tree describes a layout for,
	 * either in an "nvmem-layout" child node or on the node itself, as
	 * of_nvmem_layout_get_container() looks it up.
	 */
	child = of_get_child_by_name(np, "nvmem-layout");
	if (child)
		of_node_put(child);
	else if (!of_device_is_compatible(np, "fixed-layout"))
		return;

	/* nvmem_config.size is an int, so reject anything that would overflow */
	if (size > INT_MAX) {
		dev_warn(dev, "block device too large to be an NVMEM\n");
		return;
	}

	/* Reads are done in whole logical blocks, both ends must be aligned */
	if (!IS_ALIGNED(bdev->bd_start_sect << SECTOR_SHIFT, bsize) ||
	    !IS_ALIGNED(size, bsize)) {
		dev_warn(dev, "not an NVMEM, not aligned to the %u byte logical block size\n",
			 bsize);
		return;
	}

	if (bdev_whole(bdev)->bd_holders) {
		dev_warn(dev, "not an NVMEM, block device is already claimed\n");
		return;
	}

	config.size = size;

	nvmem = nvmem_register(&config);
	if (IS_ERR(nvmem)) {
		dev_err(dev, "Failed to register NVMEM device (%pe)\n", nvmem);
		return;
	}

	bdev->bd_nvmem = nvmem;
}

/*
 * Relies on GD_DEAD being set before, so that the readers nvmem_unregister()
 * waits for error out instead of waiting for the queue to be unfrozen.
 */
void blk_nvmem_del(struct block_device *bdev)
{
	lockdep_assert_held(&bdev->bd_disk->open_mutex);

	if (!bdev->bd_nvmem)
		return;

	nvmem_unregister(bdev->bd_nvmem);
	bdev->bd_nvmem = NULL;
}
