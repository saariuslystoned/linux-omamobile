/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Power domains of the CPM firmware on Google Tensor G6 (Malibu)
 *
 * The values are the firmware's own numbers, so they have gaps.
 */

#ifndef _DT_BINDINGS_POWER_GOOGLE_MBU_CPM_H
#define _DT_BINDINGS_POWER_GOOGLE_MBU_CPM_H

#define MBU_CPM_PD_AURDSP	0x03
#define MBU_CPM_PD_CODEC_3P	0x05
#define MBU_CPM_PD_DPU		0x08
#define MBU_CPM_PD_G2D		0x0e
#define MBU_CPM_PD_GCV		0x0f
#define MBU_CPM_PD_GPU		0x17
#define MBU_CPM_PD_HSIO_N	0x19
#define MBU_CPM_PD_HSIO_S	0x1a
#define MBU_CPM_PD_ISPBE	0x1b
#define MBU_CPM_PD_ISPFE	0x1c
#define MBU_CPM_PD_PCIE		0x20
#define MBU_CPM_PD_TPU		0x21

#endif /* _DT_BINDINGS_POWER_GOOGLE_MBU_CPM_H */
