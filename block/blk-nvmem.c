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
 * The NVMEM device is a read-only side channel onto a block device that stays
 * fully usable, and never takes ownership of it. Reads go through the page
 * cache of the block device, so they are coherent with the other users of that
 * same block device, but the data is only as stable as whatever owns the block
 * device keeps it.
 */

#include <linux/device.h>
#include <linux/highmem.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/pagemap.h>
#include <linux/property.h>

#include "blk.h"

static int blk_nvmem_reg_read(void *priv, unsigned int from,
			      void *val, size_t bytes)
{
	struct block_device *bdev = priv;
	struct address_space *mapping = bdev->bd_mapping;
	loff_t pos = from;

	/* the device may have shrunk since the NVMEM device was registered */
	if (pos + bytes > bdev_nr_bytes(bdev))
		return -EIO;

	while (bytes) {
		struct folio *folio;
		size_t offset, len;

		folio = read_mapping_folio(mapping, pos >> PAGE_SHIFT, NULL);
		if (IS_ERR(folio))
			return PTR_ERR(folio);

		offset = offset_in_folio(folio, pos);
		len = min(bytes, folio_size(folio) - offset);
		memcpy_from_folio(val, folio, offset, len);
		folio_put(folio);

		val += len;
		pos += len;
		bytes -= len;
	}

	return 0;
}

void blk_nvmem_add(struct block_device *bdev)
{
	struct device *dev = &bdev->bd_device;
	struct device_node *np = dev_of_node(dev);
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

	lockdep_assert_held(&bdev->bd_disk->open_mutex);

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

	config.size = size;

	bdev_init_blocksize(bdev);

	/*
	 * The block device owns the firmware node but never binds a driver to it,
	 * so the consumers of the cells would wait for a driver that never shows up.
	 * Flag the node as initialized without one, like the other non-drv providers.
	 */
	fwnode_dev_initialized(dev_fwnode(dev), true);

	nvmem = nvmem_register(&config);
	if (IS_ERR(nvmem)) {
		dev_err(dev, "Failed to register NVMEM device (%pe)\n", nvmem);
		fwnode_dev_initialized(dev_fwnode(dev), false);
		return;
	}

	bdev->bd_nvmem = nvmem;
}

/*
 * Relies on GD_DEAD being set before, so that nvmem readers error out
 * instead of waiting for the unfreeze.
 */
void blk_nvmem_del(struct block_device *bdev)
{
	if (!bdev->bd_nvmem)
		return;

	nvmem_unregister(bdev->bd_nvmem);
	bdev->bd_nvmem = NULL;
	fwnode_dev_initialized(dev_fwnode(&bdev->bd_device), false);
}
