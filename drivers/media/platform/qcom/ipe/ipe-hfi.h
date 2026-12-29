/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 IPE - interface to the firmware of the camera processor */

#ifndef __QCOM_IPE_HFI_H__
#define __QCOM_IPE_HFI_H__

#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>

struct device;
struct iommu_domain;

/* Kind of a stream */
enum ipe_hfi_stream {
	IPE_HFI_BPS = 1,
	IPE_HFI_IPE_REALTIME,
	IPE_HFI_IPE_OFFLINE,
};

struct ipe_hfi_ops {
	/* A frame is done or has failed. Called from the interrupt thread. */
	void (*frame_done)(void *priv, u32 cookie, int error);
	/* The firmware has failed and has to be started again */
	void (*crashed)(void *priv);
	/* A line of its log. Called from the interrupt thread. */
	void (*log)(void *priv, const char *text);
};

struct ipe_hfi {
	struct device *dev;
	void __iomem *csr;
	int irq;
	const struct ipe_hfi_ops *ops;
	void *priv;

	/* Firmware image, visible to the processor at address 0 */
	struct iommu_domain *domain;
	phys_addr_t fw_phys;
	void *fw_mem;
	void *fw_image;
	size_t fw_image_size;

	/* Memory shared with the processor */
	void *shared;
	dma_addr_t shared_dma;
	void *heap;
	dma_addr_t heap_dma;

	/* Serializes the writers of the command queue */
	spinlock_t cmd_lock;
	/* Serializes commands that wait for an answer */
	struct mutex call_lock;
	struct completion done;
	u32 wait_type;
	u32 answer[16];

	bool running;
	/* Set if the firmware can't be talked to until the next start */
	bool failed;
};

/* Shared memory: queues first, then room for the packets */
#define IPE_HFI_SHARED_SIZE	0x800000
#define IPE_HFI_PACKETS		0x100000

#define IPE_FIRMWARE_VERSION	"CICP.FW.1.0-00042"

int ipe_hfi_init(struct ipe_hfi *hfi, struct device *dev, void __iomem *csr,
		 int irq, const char *firmware, const struct ipe_hfi_ops *ops,
		 void *priv);
void ipe_hfi_cleanup(struct ipe_hfi *hfi);

int ipe_hfi_start(struct ipe_hfi *hfi);
void ipe_hfi_stop(struct ipe_hfi *hfi);

int ipe_hfi_open(struct ipe_hfi *hfi, enum ipe_hfi_stream stream, u32 *handle);
void ipe_hfi_close(struct ipe_hfi *hfi, enum ipe_hfi_stream stream, u32 handle);
int ipe_hfi_config_io(struct ipe_hfi *hfi, enum ipe_hfi_stream stream,
		      u32 handle, u32 io, u32 *scratch_size);
int ipe_hfi_frame(struct ipe_hfi *hfi, enum ipe_hfi_stream stream, u32 handle,
		  u32 frame, u32 cookie);

#endif
