/* SPDX-License-Identifier: GPL-2.0 */
/*
 * camss-vfe-17x-isp.h
 *
 * Qualcomm MSM Camera Subsystem - image processing pipeline of VFE v170
 */
#ifndef QC_MSM_CAMSS_VFE_17X_ISP_H
#define QC_MSM_CAMSS_VFE_17X_ISP_H

#include <linux/types.h>

struct v4l2_device;
struct vfe_device;
struct vfe_line;

int vfe170_isp_register(struct vfe_device *vfe, struct v4l2_device *v4l2_dev);
void vfe170_isp_unregister(struct vfe_device *vfe);

int vfe170_isp_start(struct vfe_line *line);
void vfe170_isp_disable(struct vfe_line *line);
bool vfe170_isp_is_last(struct vfe_line *line);
void vfe170_isp_remove_output(struct vfe_line *line);
void vfe170_isp_drain(struct vfe_device *vfe, bool wait);
void vfe170_isp_stopped(struct vfe_device *vfe);

bool vfe170_isp_can_update(struct vfe_device *vfe);
void vfe170_isp_buffer_queued(struct vfe_line *line, unsigned int index);
void vfe170_isp_buffer_done(struct vfe_line *line);
void vfe170_isp_isr_frame(struct vfe_device *vfe, bool sof, bool eof, bool epoch);
void vfe170_isp_isr_sof(struct vfe_device *vfe);
void vfe170_isp_isr_epoch(struct vfe_device *vfe);
void vfe170_isp_isr_stats_done(struct vfe_device *vfe, u32 wms);
u32 vfe170_isp_sequence(struct vfe_device *vfe);

#endif /* QC_MSM_CAMSS_VFE_17X_ISP_H */
