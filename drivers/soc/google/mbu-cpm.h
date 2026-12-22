/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Message formats of the CPM firmware on Google Tensor G6 (Malibu)
 *
 * They follow Google's GPL-2.0 drivers: goog_mba_q_xport.h, dvfs_helper.c,
 * mbfs_protocol.h, goog_cpm_service_ids.h and power_controller_main.c in
 * google-modules, Copyright 2023-2025 Google LLC.
 */

#ifndef __MBU_CPM_H
#define __MBU_CPM_H

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/soc/google/mbu-cpm.h>
#include <linux/string.h>
#include <linux/types.h>

/* A message is a header and three words of payload */
#define CPM_MSG_WORDS			4
#define CPM_PAYLOAD_WORDS		(CPM_MSG_WORDS - 1)

#define CPM_HDR_VALID			BIT(31)
#define CPM_HDR_TYPE			GENMASK(30, 29)
#define CPM_HDR_TYPE_ONEWAY		0
#define CPM_HDR_TYPE_REQUEST		1
#define CPM_HDR_TYPE_RESPONSE		2
#define CPM_HDR_TOKEN			GENMASK(23, 20)
#define CPM_HDR_SEQ			GENMASK(19, 16)
#define CPM_HDR_SEQ_MIN			1
#define CPM_HDR_SEQ_MAX			13
#define CPM_HDR_SRC			GENMASK(15, 8)
#define CPM_HDR_DST			GENMASK(7, 0)

/* Instead of a header: start over at slot 0 */
#define CPM_QUEUE_RESET			0x100

#define CPM_SERVICE_PWRBLK		14
#define CPM_SERVICE_MBFS		0x14

/* Services of the AP, which the CPM's own messages are addressed to */
#define CPM_AP_SERVICE_POWER		7	/* payload: domain, unknown, latency */

/* CPM_SERVICE_PWRBLK: frequency tables of the DVFS domains */
#define CPM_DVFS_CMD			GENMASK(15, 0)
#define CPM_DVFS_CMD_NUM_DOMAINS	0x003
#define CPM_DVFS_CMD_DOMAIN_INFO	0x103
#define CPM_DVFS_CMD_OPPS		0x203
#define CPM_DVFS_DOMAIN			GENMASK(23, 16)
#define CPM_DVFS_LEVEL			GENMASK(31, 24)
#define CPM_DVFS_COUNT			GENMASK(7, 0)
#define CPM_DVFS_MAX_DOMAINS		48
#define CPM_DVFS_NAME_LEN		8

#define CPM_OPP_FREQ_MHZ		GENMASK(13, 0)
#define CPM_OPP_SUPPORTED		BIT(14)
#define CPM_OPP_VOLT_MV			GENMASK(29, 16)
#define CPM_OPP_VOLT_HIDDEN		0x3fff

/* CPM_SERVICE_MBFS: a file system of 64-bit values */
#define CPM_MBFS_CMD			GENMASK(31, 28)
#define CPM_MBFS_CMD_VERSION		0
#define CPM_MBFS_CMD_ROOT		1
#define CPM_MBFS_CMD_FIND_CHILD		4
#define CPM_MBFS_CMD_FIND_HOMONYM	5
#define CPM_MBFS_CMD_READ		7
#define CPM_MBFS_CMD_WRITE		8
#define CPM_MBFS_HANDLE			GENMASK(27, 0)
#define CPM_MBFS_STATUS			GENMASK(31, 29)
#define CPM_MBFS_VERSION_MAJOR		GENMASK(31, 16)
#define CPM_MBFS_VERSION_MINOR		GENMASK(15, 0)
/* A name is a base name and an extension, padded with zeros */
#define CPM_MBFS_NAME_PART		8
#define CPM_MBFS_NAME_LEN		(2 * CPM_MBFS_NAME_PART)

static inline u32 mbu_cpm_request_header(u8 service, u8 token, u8 seq)
{
	return CPM_HDR_VALID |
	       FIELD_PREP(CPM_HDR_TYPE, CPM_HDR_TYPE_REQUEST) |
	       FIELD_PREP(CPM_HDR_TOKEN, token) |
	       FIELD_PREP(CPM_HDR_SEQ, seq) |
	       FIELD_PREP(CPM_HDR_DST, service);
}

static inline bool mbu_cpm_is_response(u32 header, u8 token)
{
	return (header & CPM_HDR_VALID) &&
	       FIELD_GET(CPM_HDR_TYPE, header) == CPM_HDR_TYPE_RESPONSE &&
	       FIELD_GET(CPM_HDR_TOKEN, header) == token;
}

/* Google's driver accepts a request as well, and does not respond to it either */
static inline bool mbu_cpm_is_power_event(u32 header)
{
	return (header & CPM_HDR_VALID) &&
	       FIELD_GET(CPM_HDR_TYPE, header) <= CPM_HDR_TYPE_REQUEST &&
	       FIELD_GET(CPM_HDR_DST, header) == CPM_AP_SERVICE_POWER;
}

/* Text travels as bytes, in the order of a little-endian CPU's memory */
static inline void mbu_cpm_put_text(u32 *words, const char *text)
{
	__le32 raw[2];

	memcpy(raw, text, sizeof(raw));
	words[0] = le32_to_cpu(raw[0]);
	words[1] = le32_to_cpu(raw[1]);
}

static inline void mbu_cpm_get_text(char *text, const u32 *words)
{
	__le32 raw[2] = { cpu_to_le32(words[0]), cpu_to_le32(words[1]) };

	memcpy(text, raw, sizeof(raw));
}

static inline void mbu_cpm_decode_opp(struct mbu_cpm_opp *opp, u32 raw)
{
	u32 mv = FIELD_GET(CPM_OPP_VOLT_MV, raw);

	opp->freq_mhz = FIELD_GET(CPM_OPP_FREQ_MHZ, raw);
	opp->volt_mv = mv == CPM_OPP_VOLT_HIDDEN ? 0 : mv;
	opp->supported = opp->freq_mhz && (raw & CPM_OPP_SUPPORTED);
}

static inline int mbu_cpm_mbfs_errno(u32 word)
{
	switch (FIELD_GET(CPM_MBFS_STATUS, word)) {
	case 0:
		return 0;
	case 1:			/* unrecognized command */
		return -EBADMSG;
	case 2:			/* not found */
		return -ENOENT;
	case 3:			/* forbidden */
		return -EACCES;
	case 4:			/* illegal operation */
		return -EPERM;
	case 5:			/* accepted, but not finished */
		return -EAGAIN;
	case 6:			/* error of the file itself */
		return -ECANCELED;
	default:
		return -EIO;
	}
}

#endif /* __MBU_CPM_H */
