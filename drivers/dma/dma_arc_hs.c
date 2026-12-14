/*
 * Copyright (c) 2025 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/dma/dma_arc_hs.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/util.h>
#include <zephyr/irq.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/arch/arc/v2/aux_regs.h>
#include <zephyr/arch/common/ffs.h>
#include <zephyr/sys/__assert.h>

#define DT_DRV_COMPAT snps_designware_dma_arc_hs

#ifdef CONFIG_DMA_64BIT
#define dma_addr_t uint64_t
#else
#define dma_addr_t uint32_t
#endif

#define DMA_AUX_BASE           (0xd00)
#define DMA_C_CTRL_AUX         (0xd00 + 0x0)
#define DMA_C_CHAN_AUX         (0xd00 + 0x1)
#define DMA_C_SRC_AUX          (0xd00 + 0x2)
#define DMA_C_SRC_HI_AUX       (0xd00 + 0x3)
#define DMA_C_DST_AUX          (0xd00 + 0x4)
#define DMA_C_DST_HI_AUX       (0xd00 + 0x5)
#define DMA_C_ATTR_AUX         (0xd00 + 0x6)
#define DMA_C_LEN_AUX          (0xd00 + 0x7)
#define DMA_C_HANDLE_AUX       (0xd00 + 0x8)
#define DMA_C_STAT_AUX         (0xd00 + 0xc)
#define DMA_C_INTSTAT_AUX      (0xd00 + 0xd)
#define DMA_C_INTSTAT_CLR_AUX  (0xd00 + 0xe)
/* DMA_C_INTSTAT_AUX bit definitions */
#define DMA_C_INTSTAT_DONE     (1 << 0) /* D: Transfer complete */
#define DMA_C_INTSTAT_BUS_ERR  (1 << 1) /* B: Bus error */
#define DMA_C_INTSTAT_OVERFLOW (1 << 2) /* O: Channel overflow */

#define DMA_S_CTRL_AUX      (0xd00 + 0x10)
#define DMA_S_BASEC_AUX(ch) (0xd00 + 0x83 + ((ch) * 8))
#define DMA_S_LASTC_AUX(ch) (0xd00 + 0x84 + ((ch) * 8))
#define DMA_S_STATC_AUX(ch) (0xd00 + 0x86 + ((ch) * 8))
#define DMA_S_DONESTATD_AUX(d)                                                                     \
	(0xd00 + 0x20 + (d)) /* Descriptor selection. Each D stores descriptors d*32 +: 32 */
#define DMA_S_DONESTATD_CLR_AUX(d) (0xd00 + 0x40 + (d))

/* Macros for shift, mask, and bit operations */
#define DMA_ARC_HS_GET_GROUP(handle)   ((handle) >> 5)   /* Extract group index (upper bits) */
#define DMA_ARC_HS_GET_BIT_POS(handle) ((handle) & 0x1f) /* Extract bit position (lower 5 bits) */
#define DMA_ARC_HS_BITMASK(handle)                                                                 \
	(1U << DMA_ARC_HS_GET_BIT_POS(handle)) /* Set bit at position                              \
						*/

/* ARC DMA Attribute Flags */
#define ARC_DMA_NP_ATTR             (1 << 3) /* Enable non posted writes */
#define ARC_DMA_SET_DONE_ATTR       (1 << 0) /* Set done without triggering interrupt */
#define ARC_DMA_INT_EN_ATTR         (1 << 1) /* Enable interrupt on completion */
#define ARC_DMA_MAX_CHANNELS        16
#define ARC_DMA_MAX_DESCRIPTORS     256
/* Use the actual configured channels for this instance */
#define ARC_DMA_CONFIGURED_CHANNELS DT_INST_PROP(0, dma_channels)
#define ARC_DMA_ATOMIC_WORDS        ATOMIC_BITMAP_SIZE(ARC_DMA_MAX_CHANNELS)

LOG_MODULE_REGISTER(dma_arc, CONFIG_DMA_LOG_LEVEL);

enum arc_dma_channel_state {
	ARC_DMA_FREE = 0,  /* Channel not allocated */
	ARC_DMA_IDLE,      /* Allocated but stopped */
	ARC_DMA_PREPARED,  /* Configured, ready to start */
	ARC_DMA_ACTIVE,    /* Transfer in progress */
	ARC_DMA_SUSPENDED, /* Transfer suspended */
};

struct arc_dma_channel {
	enum arc_dma_channel_state state;
	dma_callback_t callback;
	void *callback_arg;
	struct dma_config config;
	struct dma_block_config block_config; /* Copy of first block config */
	uint32_t handle;
	uint32_t block_count; /* Total number of blocks */
};

struct arc_dma_config {
	uint32_t base;
	uint32_t channels;
	uint32_t descriptors;
	uint32_t max_burst_size;
	uint32_t max_pending_transactions;
	uint32_t buffer_size;
	uint32_t max_block_size;
	bool coherency_support;
	uint32_t buffer_address_alignment;
	bool interrupts_available;
	void (*irq_config)(void);
};

/* We'll define per-instance data structures with the actual channel count */
struct arc_dma_data {
	struct dma_context dma_ctx;
	/* Array of channels - will point to instance-specific array */
	struct arc_dma_channel *channels;
	atomic_t channels_atomic[ARC_DMA_ATOMIC_WORDS];
	/*
	 * Protects channel state and the server's done bits, and keeps a push sequence on this
	 * core's DMA client registers (no migration while held). Taken by the ISR.
	 */
	struct k_spinlock lock;
	/* Serializes dma_arc_hs_transfer(), which owns transfer_blocks */
	struct k_mutex transfer_lock;
	/* Static block array for splitting large transfers - sized by max descriptors */
	struct dma_block_config *transfer_blocks;
	/* Polling support - only used when interrupts are not available */
	struct k_work_delayable completion_work;
	const struct device *dev;
};

static void dma_arc_hs_config_hw(void)
{
	uint32_t reg = 0;

	reg = (0xf << 4);  /* Set LBU read transaction limit to max */
	reg |= (0x4 << 8); /* Set max burst length to 16 (max supported) */
	z_arc_v2_aux_reg_write(DMA_S_CTRL_AUX, reg); /* Apply settings above */
}

static void dma_arc_hs_init_channel_hw(uint32_t dma_ch, uint32_t base, uint32_t last)
{
	z_arc_v2_aux_reg_write(DMA_S_BASEC_AUX(dma_ch), base);
	z_arc_v2_aux_reg_write(DMA_S_LASTC_AUX(dma_ch), last);
	z_arc_v2_aux_reg_write(DMA_S_STATC_AUX(dma_ch), 0x1); /* Enable dma_ch */
}

static void dma_arc_hs_start_hw(uint32_t dma_ch, const void *p_src, void *p_dst, uint32_t len,
				uint32_t attr)
{
	z_arc_v2_aux_reg_write(DMA_C_CHAN_AUX, dma_ch);
	z_arc_v2_aux_reg_write(DMA_C_SRC_AUX, (uint32_t)p_src);
	z_arc_v2_aux_reg_write(DMA_C_DST_AUX, (uint32_t)p_dst);
	z_arc_v2_aux_reg_write(DMA_C_ATTR_AUX, attr);
	z_arc_v2_aux_reg_write(DMA_C_LEN_AUX, len);
}

/* Queue a transfer on the currently selected channel (for multi-block) */
static void dma_arc_hs_next_hw(const void *p_src, void *p_dst, uint32_t len, uint32_t attr)
{
	/* Don't write DMA_C_CHAN_AUX - use currently selected channel */
	z_arc_v2_aux_reg_write(DMA_C_SRC_AUX, (uint32_t)p_src);
	z_arc_v2_aux_reg_write(DMA_C_DST_AUX, (uint32_t)p_dst);
	z_arc_v2_aux_reg_write(DMA_C_ATTR_AUX, attr);
	z_arc_v2_aux_reg_write(DMA_C_LEN_AUX, len);
}

static uint32_t dma_arc_hs_get_handle_hw(void)
{
	return z_arc_v2_aux_reg_read(DMA_C_HANDLE_AUX);
}

static inline uint32_t dma_arc_hs_poll_busy_hw(void)
{
	return z_arc_v2_aux_reg_read(DMA_C_STAT_AUX);
}

static void dma_arc_hs_clear_done_hw(uint32_t handle)
{
	z_arc_v2_aux_reg_write(DMA_S_DONESTATD_CLR_AUX(DMA_ARC_HS_GET_GROUP(handle)),
			       DMA_ARC_HS_BITMASK(handle));
}

#if !DT_ALL_INST_HAS_PROP_STATUS_OKAY(interrupts)
static uint32_t dma_arc_hs_get_done_hw(uint32_t handle)
{
	uint32_t volatile state =
		(z_arc_v2_aux_reg_read(DMA_S_DONESTATD_AUX(DMA_ARC_HS_GET_GROUP(handle) & 0x7))) >>
		DMA_ARC_HS_GET_BIT_POS(handle);

	return state & 0x1;
}
#endif /* !DT_ALL_INST_HAS_PROP_STATUS_OKAY(interrupts) */

static uint32_t dma_arc_hs_attr(const struct arc_dma_config *dev_config)
{
	if (dev_config->interrupts_available) {
		return ARC_DMA_INT_EN_ATTR | ARC_DMA_NP_ATTR;
	}

	return ARC_DMA_SET_DONE_ATTR | ARC_DMA_NP_ATTR;
}

static int dma_arc_hs_config(const struct device *dev, uint32_t channel, struct dma_config *config)
{
	const struct arc_dma_config *dev_config = dev->config;
	struct arc_dma_data *data = dev->data;
	struct arc_dma_channel *chan;
	bool allocated = false;

	if (channel >= dev_config->channels) {
		LOG_ERR("Invalid channel %u", channel);
		return -EINVAL;
	}

	__ASSERT(config != NULL, "Invalid config pointer");
	__ASSERT(dev_config->descriptors <= ARC_DMA_MAX_DESCRIPTORS,
		 "Driver supports up to 256 descriptors (8 groups)");
	__ASSERT(dev_config->channels <= ARC_DMA_MAX_CHANNELS, "Driver supports up to 16 channels");

	if (config->block_count == 0) {
		LOG_ERR("block_count must be at least 1");
		return -EINVAL;
	}

	if (config->block_count > dev_config->descriptors) {
		LOG_ERR("block_count %u exceeds max descriptors %u", config->block_count,
			dev_config->descriptors);
		return -EINVAL;
	}

	if (config->channel_direction != MEMORY_TO_MEMORY) {
		LOG_ERR("Only memory-to-memory transfers supported");
		return -ENOTSUP;
	}

	if (!config->head_block) {
		LOG_ERR("head_block cannot be NULL");
		return -EINVAL;
	}

	K_SPINLOCK(&data->lock) {
		chan = &data->channels[channel];

		/* Implicit channel allocation - allocate if not already allocated */
		if (chan->state == ARC_DMA_FREE) {
			/* Update atomic bitmap for consistency with DMA framework */
			atomic_set_bit(data->channels_atomic, channel);
			allocated = true;
		}

		chan->config = *config;
		chan->callback = config->dma_callback;
		chan->callback_arg = config->user_data;
		chan->state = ARC_DMA_PREPARED;

		/* Make a copy of the first block configuration */
		chan->block_config = *config->head_block;
		/* Update the config to point to our copy */
		chan->config.head_block = &chan->block_config;
	}

	LOG_DBG("Configured channel %u%s", channel, allocated ? " (implicitly allocated)" : "");
	return 0;
}

static int dma_arc_hs_start(const struct device *dev, uint32_t channel)
{
	const struct arc_dma_config *dev_config = dev->config;
	struct arc_dma_data *data = dev->data;
	const uint32_t attr = dma_arc_hs_attr(dev_config);
	struct arc_dma_channel *chan;
	struct dma_block_config *block;
	uint32_t current_channel = channel;
	uint32_t block_idx = 0;
	bool already_active = false;
	k_spinlock_key_t key;
	int ret = 0;

	if (channel >= dev_config->channels) {
		LOG_ERR("Invalid channel %u", channel);
		return -EINVAL;
	}

	chan = &data->channels[channel];

	/*
	 * Held from the first push until the handle is stored: the pushes go through this core's
	 * DMA client registers, and the ISR must not see the done bit before the handle.
	 */
	key = k_spin_lock(&data->lock);

	/* Every channel in the linking chain must be allocated */
	for (uint32_t i = 0; i < dev_config->channels; i++) {
		struct arc_dma_channel *c = &data->channels[current_channel];

		if (c->state == ARC_DMA_FREE) {
			ret = -EINVAL;
			break;
		}

		if (!c->config.source_chaining_en && !c->config.dest_chaining_en) {
			break;
		}

		current_channel = c->config.linked_channel;
		if (current_channel >= dev_config->channels) {
			ret = -EINVAL;
			break;
		}
	}

	block = chan->config.head_block;

	if (ret == 0 && chan->state == ARC_DMA_ACTIVE) {
		already_active = true;
	} else if (ret == 0 && block == NULL) {
		ret = -ENODATA;
	} else if (ret == 0) {
		/* Queue all blocks in the scatter-gather list */
		dma_arc_hs_start_hw(channel, (const void *)block->source_address,
				    (void *)block->dest_address, block->block_size, attr);

		/* Queue remaining blocks using dma_next (channel already selected) */
		for (block_idx = 1, block = block->next_block;
		     block != NULL && block_idx < chan->config.block_count;
		     block_idx++, block = block->next_block) {
			dma_arc_hs_next_hw((const void *)block->source_address,
					   (void *)block->dest_address, block->block_size, attr);
		}

		/* Handle of the last block - when it completes, all blocks are done */
		chan->handle = dma_arc_hs_get_handle_hw();
		chan->state = ARC_DMA_ACTIVE;
		chan->block_count = chan->config.block_count;
	}

	k_spin_unlock(&data->lock, key);

	if (ret == -EINVAL) {
		LOG_ERR("Channel %u not allocated or linked to an invalid channel",
			current_channel);
		return ret;
	}
	if (ret == -ENODATA) {
		LOG_ERR("No block configuration for channel %u", channel);
		return -EINVAL;
	}
	if (already_active) {
		LOG_WRN("Channel %u already active", channel);
		return 0;
	}

	/* Schedule completion work for polling mode if interrupts are not available */
	if (!dev_config->interrupts_available) {
		k_work_schedule(&data->completion_work, K_MSEC(1));
	}

	LOG_DBG("Started %u block(s) on channel %u", block_idx, channel);
	return 0;
}

static int dma_arc_hs_stop(const struct device *dev, uint32_t channel)
{
	const struct arc_dma_config *dev_config = dev->config;
	struct arc_dma_data *data = dev->data;
	struct arc_dma_channel *chan;
	int ret = 0;

	if (channel >= dev_config->channels) {
		LOG_ERR("Invalid channel %u", channel);
		return -EINVAL;
	}

	K_SPINLOCK(&data->lock) {
		chan = &data->channels[channel];

		if (chan->state == ARC_DMA_FREE) {
			ret = -EINVAL;
		} else if (chan->state == ARC_DMA_ACTIVE) {
			chan->state = ARC_DMA_IDLE;
			dma_arc_hs_clear_done_hw(chan->handle);
		}
	}

	if (ret < 0) {
		LOG_ERR("Channel %u not allocated", channel);
		return ret;
	}

	LOG_DBG("Stopped DMA transfer on channel %u", channel);
	return 0;
}

static size_t dma_arc_hs_calc_linked_transfer_size(struct arc_dma_channel *chan,
						   struct dma_block_config *block,
						   uint32_t burst_len)
{
	size_t transfer_size;

	if (chan->config.source_chaining_en && chan->config.dest_chaining_en) {
		/* Both source and dest chaining: full block */
		transfer_size = block->block_size;
	} else if (chan->config.source_chaining_en) {
		/* Source (minor) chaining: all but last burst */
		/* Minor loops trigger on all but the last loop */
		uint32_t num_bursts = block->block_size / burst_len;

		transfer_size = (num_bursts - 1) * burst_len;
		if (!transfer_size) {
			transfer_size = burst_len;
		}
	} else if (chan->config.dest_chaining_en) {
		/* Dest (major) chaining: transfer one burst */
		transfer_size = (block->block_size < burst_len) ? block->block_size : burst_len;
	} else {
		/* No chaining - default to one burst */
		transfer_size = (block->block_size < burst_len) ? block->block_size : burst_len;
	}

	return transfer_size;
}

static void dma_arc_hs_trigger_linked_channel(const struct device *dev, struct arc_dma_data *data,
					      struct arc_dma_channel *triggering_chan,
					      uint32_t linked_ch_id)
{
	const uint32_t attr = dma_arc_hs_attr(dev->config);
	struct arc_dma_channel *linked_chan = &data->channels[linked_ch_id];
	enum arc_dma_channel_state state = ARC_DMA_FREE;
	size_t transfer_size = 0;

	K_SPINLOCK(&data->lock) {
		state = linked_chan->state;
		if (state != ARC_DMA_PREPARED) {
			K_SPINLOCK_BREAK;
		}

		struct dma_block_config *block = linked_chan->config.head_block;

		transfer_size = dma_arc_hs_calc_linked_transfer_size(
			triggering_chan, block, linked_chan->config.source_burst_length);

		dma_arc_hs_start_hw(linked_ch_id, (const void *)block->source_address,
				    (void *)(uintptr_t)block->dest_address, transfer_size, attr);

		linked_chan->handle = dma_arc_hs_get_handle_hw();
		linked_chan->state = ARC_DMA_ACTIVE;
		linked_chan->block_count = linked_chan->config.block_count;
	}

	if (state != ARC_DMA_PREPARED) {
		LOG_WRN("Linked channel %u not ready (state=%d)", linked_ch_id, state);
		return;
	}

	LOG_DBG("Linked channel %u started (size %zu)", linked_ch_id, transfer_size);
}

/* What to do for a channel whose transfer completed, captured under data->lock */
struct arc_dma_completion {
	dma_callback_t callback;
	void *callback_arg;
	uint32_t linked_ch;
	bool trigger_linked;
};

/* Caller holds data->lock */
static void dma_arc_hs_complete_locked(struct arc_dma_channel *chan,
				       struct arc_dma_completion *done)
{
	chan->state = ARC_DMA_IDLE;
	done->callback = chan->callback;
	done->callback_arg = chan->callback_arg;
	done->linked_ch = chan->config.linked_channel;
	done->trigger_linked = chan->config.source_chaining_en || chan->config.dest_chaining_en;
}

/* Caller must not hold data->lock */
static void dma_arc_hs_dispatch(const struct device *dev, struct arc_dma_data *data,
				uint32_t channel, const struct arc_dma_completion *done)
{
	const struct arc_dma_config *dev_config = dev->config;

	if (done->callback != NULL) {
		done->callback(dev, done->callback_arg, channel, 0);
	}

	/* Trigger linked channel if channel linking is enabled */
	if (done->trigger_linked && done->linked_ch < dev_config->channels) {
		dma_arc_hs_trigger_linked_channel(dev, data, &data->channels[channel],
						  done->linked_ch);
	}
}

#if !DT_ALL_INST_HAS_PROP_STATUS_OKAY(interrupts)
static int dma_arc_hs_status_poll(const struct device *dev, struct arc_dma_channel *chan,
				  struct dma_status *stat)
{
	struct arc_dma_data *data = dev->data;
	uint32_t channel = chan - data->channels;
	struct arc_dma_completion done = {0};
	bool completed = false;

	K_SPINLOCK(&data->lock) {
		if (chan->state != ARC_DMA_ACTIVE) {
			stat->busy = false;
			K_SPINLOCK_BREAK;
		}

		if (dma_arc_hs_get_done_hw(chan->handle) == 0) {
			/* Transfer still in progress */
			stat->busy = true;
			if (chan->config.head_block) {
				stat->pending_length = chan->config.head_block->block_size;
			}
			K_SPINLOCK_BREAK;
		}

		dma_arc_hs_clear_done_hw(chan->handle);
		dma_arc_hs_complete_locked(chan, &done);
		stat->busy = false;
		completed = true;
	}

	if (completed) {
		LOG_DBG("Channel %u transfer completed", channel);
		dma_arc_hs_dispatch(dev, data, channel, &done);
	}

	return 0;
}
#else
static int dma_arc_hs_status_poll(const struct device *dev, struct arc_dma_channel *chan,
				  struct dma_status *stat)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(chan);
	ARG_UNUSED(stat);
	return 0;
}
#endif

static int dma_arc_hs_get_status(const struct device *dev, uint32_t channel,
				 struct dma_status *stat)
{
	const struct arc_dma_config *dev_config = dev->config;
	struct arc_dma_data *data = dev->data;
	struct arc_dma_channel *chan;
	bool poll = false;
	int ret = 0;

	/* Validate inputs */
	if (channel >= dev_config->channels || !stat) {
		return -EINVAL;
	}

	/* Initialize status structure */
	stat->pending_length = 0;
	stat->dir = MEMORY_TO_MEMORY;
	stat->busy = false;

	chan = &data->channels[channel];

	K_SPINLOCK(&data->lock) {
		if (chan->state == ARC_DMA_FREE) {
			ret = -EINVAL;
		} else if (chan->state != ARC_DMA_ACTIVE) {
			/* Idle or prepared: not busy */
		} else if (dev_config->interrupts_available) {
			/* The interrupt handler manages state changes and callbacks */
			stat->busy = true;
			if (chan->config.head_block) {
				stat->pending_length = chan->config.head_block->block_size;
			}
		} else {
			poll = true;
		}
	}

	if (poll) {
		return dma_arc_hs_status_poll(dev, chan, stat);
	}

	return ret;
}

static int dma_arc_hs_get_attribute(const struct device *dev, uint32_t type, uint32_t *value)
{
	const struct arc_dma_config *dev_config = dev->config;

	switch (type) {
	case DMA_ATTR_BUFFER_ADDRESS_ALIGNMENT:
		*value = dev_config->buffer_address_alignment;
		break;
	default:
		return -ENOTSUP;
	}

	return 0;
}

/* Caller holds data->transfer_lock, which owns data->transfer_blocks */
static int dma_arc_hs_transfer_locked(const struct device *dev, uint32_t channel,
				      uintptr_t src_addr, uintptr_t dst_addr, size_t len,
				      size_t num_blocks, k_timeout_t timeout)
{
	const struct arc_dma_config *dev_config = dev->config;
	struct arc_dma_data *data = dev->data;
	struct dma_block_config *blocks = data->transfer_blocks;
	size_t max_block_size = dev_config->max_block_size;
	struct dma_config cfg = {0};
	struct dma_status stat;
	k_timepoint_t end_time;
	size_t remaining = len;
	int rc;

	/* Split the transfer into multiple blocks */
	for (size_t i = 0; i < num_blocks; i++) {
		size_t block_len = (remaining > max_block_size) ? max_block_size : remaining;

		memset(&blocks[i], 0, sizeof(struct dma_block_config));
		blocks[i].source_address = (dma_addr_t)src_addr;
		blocks[i].dest_address = (dma_addr_t)dst_addr;
		blocks[i].block_size = block_len;
		blocks[i].next_block = (i < num_blocks - 1) ? &blocks[i + 1] : NULL;

		src_addr += block_len;
		dst_addr += block_len;
		remaining -= block_len;
	}

	if (num_blocks > 1) {
		LOG_DBG("Split %zu-byte transfer into %zu blocks of max %zu bytes", len, num_blocks,
			max_block_size);
	}

	cfg.channel_direction = MEMORY_TO_MEMORY;
	cfg.head_block = blocks;
	cfg.block_count = num_blocks;

	rc = dma_config(dev, channel, &cfg);
	if (rc < 0) {
		return rc;
	}

	rc = dma_start(dev, channel);
	if (rc < 0) {
		return rc;
	}

	end_time = sys_timepoint_calc(timeout);

	do {
		if (dma_get_status(dev, channel, &stat) == 0 && !stat.busy) {
			dma_stop(dev, channel);
			return 0;
		}

		/* Update timeout with remaining time */
		timeout = sys_timepoint_timeout(end_time);

		/* Busy wait for a short period */
		if (!K_TIMEOUT_EQ(timeout, K_NO_WAIT)) {
			k_busy_wait(100);
		}
	} while (!K_TIMEOUT_EQ(timeout, K_NO_WAIT));

	/* Timeout expired */
	dma_stop(dev, channel);
	return -ETIMEDOUT;
}

int dma_arc_hs_transfer(const struct device *dev, uint32_t channel, const void *src, void *dst,
			size_t len, k_timeout_t timeout)
{
	const struct arc_dma_config *dev_config = dev->config;
	struct arc_dma_data *data = dev->data;
	size_t num_blocks;
	size_t max_block_size;
	int rc;

	if (!device_is_ready(dev)) {
		LOG_ERR("DMA device not ready");
		return -ENODEV;
	}

	if (len == 0) {
		return 0;
	}

	/* Get alignment requirement from driver */
	uint32_t required_alignment;
	int ret = dma_get_attribute(dev, DMA_ATTR_BUFFER_ADDRESS_ALIGNMENT, &required_alignment);

	if (ret < 0) {
		LOG_ERR("Failed to get buffer address alignment: %d", ret);
		return ret;
	}

	/* Validate address alignment */
	uint32_t alignment_mask = required_alignment - 1;

	if (((uintptr_t)src & alignment_mask) || ((uintptr_t)dst & alignment_mask)) {
		LOG_ERR("src/dst not aligned to %u bytes", required_alignment);
		return -EINVAL;
	}

	if (channel >= dev_config->channels) {
		LOG_ERR("Invalid channel %u", channel);
		return -EINVAL;
	}

	/* Get maximum block size from device tree configuration */
	max_block_size = dev_config->max_block_size;

	/* Calculate number of blocks needed to split the transfer */
	num_blocks = (len + max_block_size - 1) / max_block_size;

	/* Check if we exceed the maximum number of descriptors */
	if (num_blocks > dev_config->descriptors) {
		LOG_ERR("Transfer size %zu requires %zu blocks but only %u descriptors available",
			len, num_blocks, dev_config->descriptors);
		return -EINVAL;
	}

	/* The channel's config keeps pointers into transfer_blocks until the transfer ends */
	k_mutex_lock(&data->transfer_lock, K_FOREVER);
	rc = dma_arc_hs_transfer_locked(dev, channel, (uintptr_t)src, (uintptr_t)dst, len,
					num_blocks, timeout);
	k_mutex_unlock(&data->transfer_lock);

	return rc;
}

#if !DT_ALL_INST_HAS_PROP_STATUS_OKAY(interrupts)
static void dma_arc_hs_check_completion(const struct device *dev, uint32_t channel)
{
	struct arc_dma_data *data = dev->data;
	struct arc_dma_channel *chan = &data->channels[channel];
	struct arc_dma_completion done = {0};
	bool completed = false;

	K_SPINLOCK(&data->lock) {
		if (chan->state != ARC_DMA_ACTIVE || dma_arc_hs_get_done_hw(chan->handle) == 0) {
			K_SPINLOCK_BREAK;
		}

		dma_arc_hs_clear_done_hw(chan->handle);
		dma_arc_hs_complete_locked(chan, &done);
		completed = true;
	}

	if (completed) {
		LOG_DBG("Channel %u transfer completed", channel);
		dma_arc_hs_dispatch(dev, data, channel, &done);
	}
}

static void dma_arc_hs_completion_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct arc_dma_data *data = CONTAINER_OF(dwork, struct arc_dma_data, completion_work);
	const struct device *dev = data->dev;
	const struct arc_dma_config *config = dev->config;
	bool any_active = false;
	int i;

	/* Check all channels for completion */
	for (i = 0; i < config->channels; i++) {
		if (data->channels[i].state == ARC_DMA_ACTIVE) {
			any_active = true;
			dma_arc_hs_check_completion(dev, i);
		}
	}

	/* Reschedule work if there are still active transfers */
	if (any_active) {
		/* Poll every 1ms when transfers are active */
		k_work_schedule(&data->completion_work, K_MSEC(1));
	} else {
		LOG_DBG("No active transfers, work handler idle");
	}
}
#endif /* !DT_ALL_INST_HAS_PROP_STATUS_OKAY(interrupts) */

#if DT_ALL_INST_HAS_PROP_STATUS_OKAY(interrupts)
/* Caller holds data->lock. Only the last block's handle of a transfer is tracked. */
static int dma_arc_hs_find_active_locked(const struct device *dev, uint32_t handle)
{
	const struct arc_dma_config *config = dev->config;
	struct arc_dma_data *data = dev->data;

	for (uint32_t ch = 0; ch < config->channels; ch++) {
		if (data->channels[ch].state == ARC_DMA_ACTIVE &&
		    data->channels[ch].handle == handle) {
			return ch;
		}
	}

	return -1;
}

/* Caller holds data->lock. Returns the mask of channels whose transfer completed. */
static uint32_t dma_arc_hs_scan_done_locked(const struct device *dev,
					    struct arc_dma_completion *done)
{
	const struct arc_dma_config *config = dev->config;
	struct arc_dma_data *data = dev->data;
	uint32_t done_channels = 0;

	for (uint32_t group = 0; group < DIV_ROUND_UP(config->descriptors, 32); group++) {
		uint32_t bits = z_arc_v2_aux_reg_read(DMA_S_DONESTATD_AUX(group));

		if (bits != 0) {
			z_arc_v2_aux_reg_write(DMA_S_DONESTATD_CLR_AUX(group), bits);
		}

		while (bits != 0) {
			unsigned int bit = find_lsb_set(bits) - 1;
			int ch = dma_arc_hs_find_active_locked(dev, (group * 32) + bit);

			bits &= ~BIT(bit);
			if (ch >= 0) {
				dma_arc_hs_complete_locked(&data->channels[ch], &done[ch]);
				done_channels |= BIT(ch);
			}
		}
	}

	return done_channels;
}

/*
 * DMA_C_INTSTAT is this core's DMA client, but the done bits are in the DMA server, shared by
 * every core's client: another core's ISR may already have consumed some of them.
 */
static void dma_arc_hs_isr(const struct device *dev)
{
	struct arc_dma_data *data = dev->data;
	struct arc_dma_completion done[ARC_DMA_MAX_CHANNELS];
	uint32_t int_status;

	while (true) {
		uint32_t done_channels = 0;

		int_status = z_arc_v2_aux_reg_read(DMA_C_INTSTAT_AUX);

		if (int_status == 0) {
			break;
		}

		/* clear the interrupt */
		z_arc_v2_aux_reg_write(DMA_C_INTSTAT_CLR_AUX, int_status);

		/* Handle bus error */
		if ((int_status & DMA_C_INTSTAT_BUS_ERR) != 0) {
			LOG_ERR("DMA bus error");
			/* TODO: Implement error handling - abort active channels */
		}

		/* Handle overflow */
		if ((int_status & DMA_C_INTSTAT_OVERFLOW) != 0) {
			LOG_ERR("DMA overflow");
			/* TODO: Implement overflow handling */
		}

		if ((int_status & DMA_C_INTSTAT_DONE) == 0) {
			break;
		}

		/* Read, clear and match done bits atomically against start() and other cores */
		K_SPINLOCK(&data->lock) {
			done_channels = dma_arc_hs_scan_done_locked(dev, done);
		}

		while (done_channels != 0) {
			uint32_t ch = find_lsb_set(done_channels) - 1;

			done_channels &= ~BIT(ch);
			dma_arc_hs_dispatch(dev, data, ch, &done[ch]);
		}
	}
}
#endif /* DT_ALL_INST_HAS_PROP_STATUS_OKAY(interrupts) */

static DEVICE_API(dma, dma_arc_hs_api) = {
	.config = dma_arc_hs_config,
	.start = dma_arc_hs_start,
	.stop = dma_arc_hs_stop,
	.suspend = NULL,
	.resume = NULL,
	.get_status = dma_arc_hs_get_status,
	.get_attribute = dma_arc_hs_get_attribute,
	.chan_filter = NULL,
	.chan_release = NULL,
};

static int dma_arc_hs_init(const struct device *dev)
{
	const struct arc_dma_config *config = dev->config;
	struct arc_dma_data *data = dev->data;
	int i;

	LOG_DBG("Initializing ARC DMA with %u channels", config->channels);

	data->dma_ctx.magic = DMA_MAGIC;
	data->dma_ctx.dma_channels = config->channels;
	data->dma_ctx.atomic = data->channels_atomic;
	memset(data->channels_atomic, 0, sizeof(data->channels_atomic));

	for (i = 0; i < config->channels; i++) {
		data->channels[i].state = ARC_DMA_FREE;
		data->channels[i].callback = NULL;
		data->channels[i].callback_arg = NULL;
		data->channels[i].block_count = 0;
	}

	k_mutex_init(&data->transfer_lock);

	/* Clear all pending DMA done status bits*/
	uint32_t num_groups = DIV_ROUND_UP(config->descriptors, 32);

	for (uint32_t group = 0; group < num_groups; group++) {
		z_arc_v2_aux_reg_write(DMA_S_DONESTATD_CLR_AUX(group), 0xFFFFFFFF);
	}

	/* Disable all channels before reconfiguration*/
	for (i = 0; i < config->channels; i++) {
		z_arc_v2_aux_reg_write(DMA_S_STATC_AUX(i), 0x0);
	}

	dma_arc_hs_config_hw();

	for (i = 0; i < config->channels; i++) {
		dma_arc_hs_init_channel_hw(i, 0, config->descriptors - 1);
	}

	/* Configure and enable interrupt if available */
	if (config->interrupts_available) {
		config->irq_config();
	}
#if !DT_ALL_INST_HAS_PROP_STATUS_OKAY(interrupts)
	if (!config->interrupts_available) {
		/* Initialize polling work for non-interrupt mode */
		data->dev = dev;
		k_work_init_delayable(&data->completion_work, dma_arc_hs_completion_work_handler);
		LOG_DBG("ARC DMA initialized in polling mode (no interrupts)");
	}
#endif /* !DT_ALL_INST_HAS_PROP_STATUS_OKAY(interrupts) */

	LOG_DBG("ARC DMA initialized successfully");
	return 0;
}

#define CONFIGURE_ARC_DMA_IRQ(idx, inst)                                                           \
	IF_ENABLED(DT_INST_IRQ_HAS_IDX(inst, idx), ( \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(inst, idx, irq), \
			    DT_INST_IRQ_BY_IDX(inst, idx, priority), \
			    dma_arc_hs_isr, \
			    DEVICE_DT_INST_GET(inst), 0); \
		irq_enable(DT_INST_IRQ_BY_IDX(inst, idx, irq)); \
	))

/* clang-format off */
#define ARC_DMA_INIT(inst)                                                                         \
	IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, interrupts),                                        \
		   (static void arc_dma_irq_config_##inst(void);)) \
                                                                                                \
	static const struct arc_dma_config arc_dma_config_##inst = {                               \
		.base = DMA_AUX_BASE, /*not in addressable memory*/                                \
		.channels = DT_INST_PROP(inst, dma_channels),                                      \
		.descriptors = DT_INST_PROP(inst, dma_descriptors),                                \
		.max_burst_size = DT_INST_PROP(inst, max_burst_size),                              \
		.max_pending_transactions = DT_INST_PROP(inst, max_pending_transactions),          \
		.buffer_size = DT_INST_PROP(inst, buffer_size),                                    \
		.max_block_size = DT_INST_PROP(inst, dma_max_block_size),                          \
		.coherency_support = DT_INST_PROP(inst, coherency_support),                        \
		.buffer_address_alignment = DT_INST_PROP(inst, buffer_address_alignment),          \
		.interrupts_available = DT_INST_NODE_HAS_PROP(inst, interrupts),                   \
		IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, interrupts), ( \
			.irq_config = arc_dma_irq_config_##inst, \
		)) };        \
                                                                                        \
	/* Allocate only the needed number of channels */                                          \
	static struct arc_dma_channel arc_dma_channels_##inst[DT_INST_PROP(inst, dma_channels)];   \
	/* Statically allocate transfer blocks - sized by max descriptors */                       \
	static struct dma_block_config arc_dma_blocks_##inst[DT_INST_PROP(inst, dma_descriptors)]; \
	static struct arc_dma_data arc_dma_data_##inst = {                                         \
		.channels = arc_dma_channels_##inst,                                               \
		.transfer_blocks = arc_dma_blocks_##inst,                                          \
	};                                                                                         \
                                                                                        \
	DEVICE_DT_INST_DEFINE(inst, dma_arc_hs_init, NULL, &arc_dma_data_##inst,                   \
			      &arc_dma_config_##inst, POST_KERNEL, CONFIG_DMA_INIT_PRIORITY,       \
			      &dma_arc_hs_api);                                                    \
                                                                                        \
	IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, interrupts), ( \
		static void arc_dma_irq_config_##inst(void)                                        \
		{                                                                                  \
			LISTIFY(DT_NUM_IRQS(DT_DRV_INST(inst)),                                    \
				CONFIGURE_ARC_DMA_IRQ, (), inst); \
		} \
	))

/* clang-format on */
DT_INST_FOREACH_STATUS_OKAY(ARC_DMA_INIT)
