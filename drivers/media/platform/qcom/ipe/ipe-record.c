// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE and BPS - record what the firmware gets and answers
 *
 * As long as the file "frames" in debugfs is open, it gives a copy of each packet
 * with its register programs, the end of each frame and the log of the firmware.
 * Reading waits for the next record. Without a reader nothing is copied.
 */

#include <linux/debugfs.h>
#include <linux/kfifo.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>

#include "ipe.h"

/* For some 20 frames of the largest images */
#define RECORD_BUFFER_SIZE	SZ_16M

struct ipe_record {
	struct kref ref;
	struct dentry *dir;
	/* Serializes the writers, and the ends of the file against them */
	struct mutex lock;
	bool open;
	bool gone;
	void *buffer;
	/* One reader, which does not need the lock */
	struct kfifo fifo;
	u32 lost;
	wait_queue_head_t wait;
};

static void free_record(struct kref *ref)
{
	kfree(container_of(ref, struct ipe_record, ref));
}

struct part {
	const void *data;
	size_t size;
};

static void write_record(struct ipe_record *rec, struct ipe_record_header *header,
			 const struct part *parts, unsigned int num_parts)
{
	size_t size = 0;
	unsigned int i;

	guard(mutex)(&rec->lock);

	if (!rec->open)
		return;

	for (i = 0; i < num_parts; i++)
		size += parts[i].size;
	if (kfifo_avail(&rec->fifo) < sizeof(*header) + size) {
		rec->lost++;
		return;
	}
	header->magic = IPE_RECORD_MAGIC;
	header->size = sizeof(*header) - offsetof(struct ipe_record_header, type) + size;
	header->lost = rec->lost;
	header->time = ktime_get_ns();
	kfifo_in(&rec->fifo, header, sizeof(*header));
	for (i = 0; i < num_parts; i++)
		kfifo_in(&rec->fifo, parts[i].data, parts[i].size);
	wake_up_interruptible(&rec->wait);
}

static bool is_recording(const struct ipe *ipe)
{
	return ipe->record && READ_ONCE(ipe->record->open);
}

static struct ipe_record_header job_header(const struct ipe_context *ctx,
					   const struct ipe_job *job, u32 type)
{
	const struct vb2_v4l2_buffer *input = &job->buffers[IPE_NODE_INPUT]->vb;

	return (struct ipe_record_header) {
		.sequence = input->sequence,
		.type = type,
		.context = ctx->id,
		.cookie = job->cookie,
		.pass = job->pass,
		.timestamp = input->vb2_buf.timestamp,
	};
}

/* Before the firmware gets the job, so that one that it never ends is there as well */
void ipe_record_frame(struct ipe_context *ctx, const struct ipe_job *job)
{
	struct ipe_record_header header;
	const struct part parts[] = {
		{ &ctx->io, sizeof(ctx->io) },
		{ job->packet, ctx->packet_size },
		{ job->packet + ctx->packet_size, ctx->programs_size },
	};

	if (!is_recording(ctx->ipe))
		return;
	header = job_header(ctx, job, IPE_RECORD_FRAME);
	header.packet_dma = job->packet_dma;
	header.io_size = sizeof(ctx->io);
	header.packet_size = ctx->packet_size;
	write_record(ctx->ipe->record, &header, parts, ARRAY_SIZE(parts));
}

void ipe_record_done(struct ipe_context *ctx, const struct ipe_job *job, int error)
{
	struct ipe_record_header header;

	if (!is_recording(ctx->ipe))
		return;
	header = job_header(ctx, job, IPE_RECORD_DONE);
	header.error = error;
	write_record(ctx->ipe->record, &header, NULL, 0);
}

void ipe_record_log(struct ipe *ipe, const char *text)
{
	struct ipe_record_header header = { .type = IPE_RECORD_LOG };
	const struct part part = { text, strlen(text) };

	if (is_recording(ipe))
		write_record(ipe->record, &header, &part, 1);
}

static int record_open(struct inode *inode, struct file *file)
{
	struct ipe_record *rec = inode->i_private;
	int ret;

	guard(mutex)(&rec->lock);

	if (rec->open)
		return -EBUSY;
	rec->buffer = vmalloc(RECORD_BUFFER_SIZE);
	if (!rec->buffer)
		return -ENOMEM;
	ret = kfifo_init(&rec->fifo, rec->buffer, RECORD_BUFFER_SIZE);
	if (ret) {
		vfree(rec->buffer);
		return ret;
	}
	rec->lost = 0;
	kref_get(&rec->ref);
	file->private_data = rec;
	WRITE_ONCE(rec->open, true);
	return nonseekable_open(inode, file);
}

static int record_release(struct inode *inode, struct file *file)
{
	struct ipe_record *rec = file->private_data;

	scoped_guard(mutex, &rec->lock) {
		WRITE_ONCE(rec->open, false);
		vfree(rec->buffer);
	}
	kref_put(&rec->ref, free_record);
	return 0;
}

static ssize_t record_read(struct file *file, char __user *buf, size_t size,
			   loff_t *pos)
{
	struct ipe_record *rec = file->private_data;
	unsigned int copied;
	int ret;

	if (kfifo_is_empty(&rec->fifo)) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(rec->wait, READ_ONCE(rec->gone) ||
					       !kfifo_is_empty(&rec->fifo));
		if (ret)
			return ret;
	}
	ret = kfifo_to_user(&rec->fifo, buf, min(size, RECORD_BUFFER_SIZE), &copied);
	return ret ?: copied;
}

static __poll_t record_poll(struct file *file, poll_table *wait)
{
	struct ipe_record *rec = file->private_data;

	poll_wait(file, &rec->wait, wait);
	return kfifo_is_empty(&rec->fifo) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static const struct file_operations record_fops = {
	.owner = THIS_MODULE,
	.open = record_open,
	.release = record_release,
	.read = record_read,
	.poll = record_poll,
};

/* The driver works without it */
void ipe_record_init(struct ipe *ipe)
{
	struct ipe_record *rec;

	if (!IS_ENABLED(CONFIG_DEBUG_FS))
		return;
	rec = kzalloc_obj(*rec);
	if (!rec)
		return;
	kref_init(&rec->ref);
	mutex_init(&rec->lock);
	init_waitqueue_head(&rec->wait);
	rec->dir = debugfs_create_dir("qcom-ipe", NULL);
	debugfs_create_file("frames", 0400, rec->dir, rec, &record_fops);
	ipe->record = rec;
}

/* Nothing may use the engine any more */
void ipe_record_cleanup(struct ipe *ipe)
{
	struct ipe_record *rec = ipe->record;

	if (!rec)
		return;
	/* The file can only go when nobody waits in it */
	WRITE_ONCE(rec->gone, true);
	wake_up_interruptible(&rec->wait);
	debugfs_remove_recursive(rec->dir);
	ipe->record = NULL;
	kref_put(&rec->ref, free_record);
}
